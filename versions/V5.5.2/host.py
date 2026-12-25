#!/usr/bin/env python3
"""NX host entry point. Existing terminal remains available after start."""
import argparse
import json
import os
try:
    import pwd
except ImportError:  # Windows-only unit tests do not call the sudo path.
    pwd = None
from pathlib import Path
import select
import shlex
import signal
import socket
import subprocess
import sys
import tempfile
import time
import zipfile

CONTAINER = "ros2_foxy"
INSIDE = "/ros2_ws/config/go2_console"
RUNTIME = Path(__file__).resolve().parent / "runtime"


def recording_state_path(directory):
    return Path(directory).resolve().parent.parent / ".go2_recording.json"


def record_worker(directory):
    """Preserve rolling door scans while the recorded interactive shell is open."""
    target = Path(directory) / "door_scans"
    target.mkdir(parents=True, exist_ok=True)
    source = RUNTIME / "door_scans"
    while True:
        try:
            for item in source.glob("door_*.npz"):
                destination = target / item.name
                if not destination.exists() or item.stat().st_size != destination.stat().st_size:
                    tmp = destination.with_suffix(".npz.tmp")
                    tmp.write_bytes(item.read_bytes())
                    tmp.replace(destination)
        except OSError:
            pass
        time.sleep(.4)


def record_stop(directory):
    directory = Path(directory)
    state = recording_state_path(directory)
    try:
        info = json.loads(state.read_text())
    except (OSError, ValueError):
        raise RuntimeError("找不到正在录制的会话")
    if Path(info.get("directory", "")).resolve() != directory.resolve():
        raise RuntimeError("录制会话状态不匹配")
    try:
        os.kill(info["worker_pid"], signal.SIGTERM)
    except (ProcessLookupError, PermissionError):
        pass
    snapshot = directory / "background_logs"
    snapshot.mkdir(exist_ok=True)
    for item in RUNTIME.glob("*.log"):
        try:
            (snapshot / item.name).write_bytes(item.read_bytes())
        except OSError:
            pass
    for name in ("stack.json", "mission.lock"):
        item = RUNTIME / name
        if item.is_file():
            try:
                (snapshot / name).write_bytes(item.read_bytes())
            except OSError:
                pass
    config = Path(__file__).resolve().parent
    for name in ("mission.json", "ros_ops.py", "door.py", "policy.py", "host.py", "stack.py"):
        item = config / name
        if item.is_file():
            (directory / "code_snapshot" / name).parent.mkdir(parents=True, exist_ok=True)
            (directory / "code_snapshot" / name).write_bytes(item.read_bytes())
    (directory / "README.txt").write_text(
        "Go2 test recording\nTerminal transcript: terminal.log\n"
        "Background logs: background_logs/\nCaptured Livox scans: door_scans/*.npz\n"
        "Code/config at recording stop: code_snapshot/\n", encoding="utf-8")
    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime())
    archive = directory.parent.parent / ("go2_test_" + stamp + ".zip")
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED, compresslevel=3) as bundle:
        for item in directory.rglob("*"):
            if item.is_file() and item != archive:
                bundle.write(item, item.relative_to(directory.parent))
    state.unlink(missing_ok=True)
    print("\n[录制完成] 文件：{} ({:.1f} MB)".format(archive, archive.stat().st_size / 1e6), flush=True)


def record_start():
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise RuntimeError("录制需要交互式终端")
    RUNTIME.mkdir(parents=True, exist_ok=True)
    # When this command is prefixed with sudo, keep recordings and the nested
    # shell in the operator's home. Otherwise `~/go2.sh` becomes `/root/go2.sh`.
    operator = os.environ.get("SUDO_USER")
    if operator:
        try:
            operator_home = Path(pwd.getpwnam(operator).pw_dir) if pwd else Path("/home") / operator
        except (KeyError, OSError):
            operator_home = Path("/home") / operator
    else:
        operator_home = Path.home()
    state = operator_home / ".go2_recording.json"
    if state.exists():
        raise RuntimeError("已有录制会话。请在录制终端输入 record-stop")
    stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime())
    directory = operator_home / "go2_recordings" / ("session_" + stamp)
    directory.mkdir(parents=True)
    worker = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), "record-worker",
                               "--directory", str(directory)], stdin=subprocess.DEVNULL,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                              start_new_session=True)
    state.write_text(json.dumps({"directory": str(directory), "worker_pid": worker.pid}), encoding="utf-8")
    rc = directory / "record_rc"
    rc.write_text(
        "export HOME=" + shlex.quote(str(operator_home)) + "\n"
        "export GO2_RECORD_DIR=" + shlex.quote(str(directory)) + "\n"
        "export GO2_RECORDER_HOST=" + shlex.quote(str(Path(__file__).resolve())) + "\n"
        "PS1='[Go2录制]\\u@\\h:\\w\\$ '\n"
        'record-stop() { python3 "$GO2_RECORDER_HOST" record-stop --directory "$GO2_RECORD_DIR"; exit; }\n'
        "echo '录制已开始。测试结束后输入 record-stop 生成归档。'\n", encoding="utf-8")
    transcript = directory / "terminal.log"
    print("[录制] 进入录制终端。测试完成后输入 record-stop。", flush=True)
    try:
        return subprocess.call(["script", "-q", "-f", "-e", "-c",
                                "bash --noprofile --rcfile " + shlex.quote(str(rc)) + " -i",
                                str(transcript)])
    finally:
        if state.exists():
            record_stop(directory)


def docker_args(command, gui=None):
    args = ["docker", "exec"]
    if sys.stdin.isatty() and sys.stdout.isatty():
        args.append("-it")
    for key, value in (gui or {}).items():
        args += ["-e", key + "=" + value]
    args += [CONTAINER, "/bin/bash", "--noprofile", "--norc", "-c",
             "source /ros2_ws/go2_sensor_link/setup.bash && exec " + shlex.join(command)]
    return args


def display_environment():
    if os.geteuid() == 0 and os.environ.get("SUDO_USER"):
        raise RuntimeError("不要用 sudo 启动 RViz/Go2。请用 amov 用户执行 ~/go2.sh start；sudo 会切换 X11 会话并让 Xauthority 变成 root 所有。")
    display = os.environ.get("DISPLAY", "")
    if not display:
        raise RuntimeError("没有 DISPLAY。请在 NoMachine 图形桌面终端执行 ~/go2.sh start，不要在普通 SSH 或 sudo 环境启动 RViz。")
    directory = Path.home() / ".ros2_foxy_x11"
    directory.mkdir(exist_ok=True)
    # xauth leaves -c/-l lock files after a dropped X11 connection. Remove
    # only stale locks owned by this user before attempting the merge.
    for lock in directory.glob("go2_console.Xauthority-[cl]"):
        try:
            if lock.stat().st_uid == os.geteuid():
                lock.unlink()
        except FileNotFoundError:
            pass
    auth = directory / "go2_console.Xauthority"
    try:
        if auth.exists() and auth.stat().st_uid != os.geteuid():
            raise RuntimeError("Xauthority 文件属于其他用户。请执行一次 sudo chown $USER:$USER ~/.ros2_foxy_x11/go2_console.Xauthority")
    except FileNotFoundError:
        pass
    # Continue with the existing desktop/X11 handling below.
    if not display:
        raise RuntimeError("No desktop DISPLAY in this SSH terminal. Run ~/go2.sh start in the NX "
                           "NoMachine desktop terminal, or use --headless for SSH checks.")
    subprocess.run(["xdpyinfo", "-display", display], stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL, check=True, timeout=8)
    # The existing container already mounts this directory read-only at /run/x11.
    if not auth.exists():
        auth.touch(mode=0o600)
    cookies = subprocess.run(["xauth", "nlist", display], capture_output=True, check=True).stdout
    if cookies:
        records = b"\n".join(b"ffff" + line[4:] for line in cookies.splitlines()) + b"\n"
        subprocess.run(["xauth", "-f", str(auth), "nmerge", "-"], input=records, check=True,
                       stdout=subprocess.DEVNULL)
    else:
        subprocess.run(["xhost", "+si:localuser:root"], check=True, stdout=subprocess.DEVNULL)
    return {"DISPLAY": display, "XAUTHORITY": "/run/x11/go2_console.Xauthority",
            "QT_X11_NO_MITSHM": "1", "LIBGL_ALWAYS_SOFTWARE": "1",
            "MESA_GL_VERSION_OVERRIDE": "3.3", "OGRE_RTT_MODE": "Copy"}


def arm_success(code, output, mode='ELEVATOR_CALL_EXECUTE'):
    try:
        result = json.loads(output)
    except (ValueError, TypeError):
        return False
    if not isinstance(result, dict):
        return False
    stance = result.get('dog_stance', {})
    button_ok = (result.get('direction') == 'DOWN' if mode == 'ELEVATOR_CALL_EXECUTE'
                 else result.get('floor') in (3, '3'))
    return (code == 0 and result.get('status') == 'SUCCESS' and isinstance(stance, dict)
            and (not stance.get('enabled') or (stance.get('locked') is True and stance.get('unlocked') is True))
            and result.get('mode') == mode and result.get('press_stage', 'contact') == 'contact'
            and button_ok
            and result.get('homed') is True
            and result.get('motors_locked') is True and not result.get('dog_unlock_error'))


def press_arm(command, link, mode):
    print('[机械臂] 执行按键，保持底盘静止，等待撤回和回零锁止。', flush=True)
    with subprocess.Popen(command,
                          stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, text=True) as arm:
        try:
            while True:
                try:
                    output, _ = arm.communicate(timeout=.15)
                    print(output, flush=True)
                    return arm_success(arm.returncode, output, mode)
                except subprocess.TimeoutExpired:
                    if select.select([link], [], [], 0)[0]:
                        print('[中止] 请求机械臂安全退出，等待原脚本清理。', flush=True)
                        return False
        finally:
            if arm.poll() is None:
                arm.send_signal(signal.SIGINT)
                arm.communicate()


def serve_arm_requests(listener, proc, handler):
    """Serve all arm requests (D=outside call, F=inside floor) until proc exits.

    V5.4 fix: V5.3 broke out of this loop after the first request (D), causing
    the second request (F, inside elevator) in ~/go2.sh elevator --execute to
    hang until arm_timeout.
    """
    while proc.poll() is None:
        if not select.select([listener], [], [], .2)[0]:
            continue
        with listener.accept()[0] as link:
            link.settimeout(3)
            request = link.recv(1)
            if request in (b'D', b'F') and not select.select([link], [], [], 0)[0]:
                success = bool(handler(request, link))
                if not select.select([link], [], [], 0)[0]:
                    link.sendall(b'Y' if success else b'N')
    return proc.wait()


def elevator(command):
    if not sys.stdin.isatty() or not sys.stdout.isatty():
        raise RuntimeError('需要交互终端进行第二点人工核验，未发送目标。')
    script = Path.home() / 'ZM/skills/arm_press_elevator_call/scripts/press_call.sh'
    floor_script = Path.home() / 'ZM/skills/arm_press_elevator_floor/scripts/press_floor.sh'
    if not script.is_file() or not floor_script.is_file():
        raise RuntimeError("找不到机械臂外呼脚本: " + str(script))

    def handle_request(request, link):
        if request == b'D':
            arm_cmd = ['bash', str(script), '--direction', 'DOWN', '--execute']
            mode = 'ELEVATOR_CALL_EXECUTE'
        else:
            arm_cmd = ['bash', str(floor_script), '--floor', '3', '--execute']
            mode = 'ELEVATOR_FLOOR_EXECUTE'
        return press_arm(arm_cmd, link, mode)

    # A private channel on the existing bind mount. ROS retains its mission lock
    # and cancellation handler while the host owns the arm SDK and serves both
    # outside call (D) and inside floor (F) requests in one session.
    with tempfile.TemporaryDirectory(dir=str(Path(__file__).resolve().parent)) as tmp:
        with socket.socket(socket.AF_UNIX) as listener:
            listener.bind(tmp + '/arm')
            listener.listen(1)
            path = INSIDE + '/' + Path(tmp).name + '/arm'
            with subprocess.Popen(docker_args(command, {'GO2_ARM_SOCKET': path})) as proc:
                return serve_arm_requests(listener, proc, handle_request)


def main():
    parser = argparse.ArgumentParser(description="Go2: navigation, verified DOWN call, door monitoring")
    parser.add_argument("--version", action="version", version="go2_console V5.5.1")
    parser.add_argument("command", choices=["start", "status", "check", "pose", "elevator", "elevator-continue", "exit-elevator", "door", "door-exit", "watch", "cancel", "stop", "logs", "rviz", "record-start", "record-stop", "record-worker", "move-test"])
    parser.add_argument("target", nargs="?", default=None, help="Optional pose preset (e.g. home)")
    parser.add_argument("--directory")
    parser.add_argument("--dry-run", action="store_true", help="Start a simulated bridge instead of the real bridge")
    parser.add_argument("--headless", action="store_true", help="SSH check/start without RViz")
    parser.add_argument("--execute", action="store_true", help="Navigate, confirm DOWN press, move left, enter, press floor 3 and exit")
    parser.add_argument("--timeout", type=float, default=60.0, help="Startup readiness deadline (seconds)")
    parser.add_argument("--direction", choices=["forward", "back", "left", "right"], default="forward",
                        help="move-test direction")
    parser.add_argument("--distance", type=float, default=0.5, help="move-test distance in meters")
    parser.add_argument("--speed", type=float, default=0.12, help="move-test speed limit in m/s")
    parser.add_argument("--cancel-nav", action="store_true", help="move-test: cancel active navigation first")
    args = parser.parse_args()
    if args.command == "record-worker":
        if not args.directory:
            parser.error("record-worker requires --directory")
        record_worker(args.directory)
        return 0
    if args.command == "record-stop":
        if not args.directory:
            parser.error("record-stop requires --directory")
        record_stop(args.directory)
        return 0
    if args.command == "record-start":
        return record_start()
    if args.target is not None and args.command != "pose":
        parser.error("仅 pose 命令支持预设参数（如 ~/go2.sh pose home）")
    if args.execute and (args.command not in ('elevator', 'elevator-continue', 'exit-elevator', 'move-test') or args.dry_run):
        parser.error('--execute 仅可用于 elevator / elevator-continue / exit-elevator / move-test，不能同时指定 --dry-run')
    if args.command == 'move-test' and (args.distance <= 0 or args.speed <= 0):
        parser.error('move-test 的 --distance 与 --speed 必须为正数')
    if args.timeout <= 0:
        parser.error("timeout must be positive")
    running = subprocess.run(["docker", "inspect", "-f", "{{.State.Running}}", CONTAINER],
                             capture_output=True, text=True, check=True).stdout.strip()
    if running != "true":
        if args.command != "start":
            raise RuntimeError("ros2_foxy is stopped. Run start first.")
        subprocess.run(["docker", "start", CONTAINER], check=True, stdout=subprocess.DEVNULL)
    gui = display_environment() if args.command in ("start", "rviz") and not args.headless else None
    if args.command in ("elevator", "elevator-continue"):
        command = ["python3", INSIDE + "/ros_ops.py", "mission" if args.command == "elevator" else "continue"]
        if args.execute:
            command.append("--execute")
            return elevator(command)
    elif args.command == "exit-elevator":
        command = ["python3", INSIDE + "/ros_ops.py", "exit"]
        if args.execute:
            command.append("--execute")
    elif args.command == "pose":
        command = ["python3", INSIDE + "/ros_ops.py", "pose"]
        if args.target:
            command += ["--preset", args.target]
    elif args.command in ("door", "door-exit", "check", "watch"):
        command = ["python3", INSIDE + "/ros_ops.py", args.command]
    elif args.command == "move-test":
        command = ["python3", INSIDE + "/ros_ops.py", "move",
                   "--direction", args.direction, "--distance", str(args.distance),
                   "--speed", str(args.speed)]
        if args.cancel_nav:
            command.append("--cancel-nav")
        if args.execute:
            command.append("--execute")
    elif args.command == "logs":
        command = ["python3", INSIDE + "/stack.py", "logs"]
    else:
        command = ["python3", INSIDE + "/stack.py", args.command]
        if args.command == "start":
            command += ["--timeout", str(args.timeout)]
            if args.dry_run:
                command.append("--dry-run")
            if args.headless:
                command.append("--headless")
    return subprocess.run(docker_args(command, gui)).returncode


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (RuntimeError, OSError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
        print("[ERROR] " + str(exc), file=sys.stderr)
        raise SystemExit(1)
