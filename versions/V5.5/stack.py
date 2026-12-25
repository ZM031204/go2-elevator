#!/usr/bin/env python3
"""Container-side process supervisor; controls only its own process groups."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy

from ros_ops import Observer, cancel_navigation

HERE = Path(__file__).resolve().parent
RUNTIME = HERE / "runtime"
STATE = RUNTIME / "stack.json"


def process_start(pid):
    try:
        text = Path("/proc/{}/stat".format(pid)).read_text()
        fields = text[text.rfind(")") + 2:].split()
        return fields[19] if fields[0] != "Z" else None
    except (OSError, IndexError):
        return None


def alive(record):
    return bool(record and record.get("start") is not None
                and process_start(record["pid"]) == record["start"])


def read_state():
    try:
        return json.loads(STATE.read_text())
    except (OSError, ValueError):
        return {}


def write_state(state):
    temporary = STATE.with_suffix(".tmp")
    temporary.write_text(json.dumps(state, indent=2))
    os.replace(str(temporary), str(STATE))


def spawn(name, command):
    logfile = RUNTIME / (name + ".log")
    stream = logfile.open("ab")
    proc = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stream, stderr=stream,
                            start_new_session=True, cwd="/ros2_ws")
    stream.close()
    return {"pid": proc.pid, "start": process_start(proc.pid), "command": command, "log": str(logfile)}


def signal_process(record, signum):
    if alive(record):
        os.killpg(record["pid"], signum)


def interrupt_mission():
    try:
        record = json.loads((RUNTIME / "mission_process.json").read_text())
        if alive(record):
            os.kill(record["pid"], signal.SIGINT)
    except (OSError, ValueError):
        pass


def launch_rviz():
    if not os.environ.get("DISPLAY"):
        raise RuntimeError("No DISPLAY. Start RViz from the NX desktop: ~/go2.sh rviz")
    config = "/ros2_ws/config/planner_lite.rviz"
    if not Path(config).is_file():
        config = "/ros2_ws/src/nav_planning/src/m20_navigation_dog_fidelity_v044/rviz/planner.rviz"
    return spawn("rviz", ["rviz2", "-d", config, "--ros-args", "-r", "__node:=go2_console_rviz"])


def daemon(args):
    lockfile = (RUNTIME / "supervisor.lock").open("a+")
    fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
    state = dict(pid=os.getpid(), start=process_start(os.getpid()), phase="starting",
                 display=os.environ.get('DISPLAY', ''),
                 dry_run=args.dry_run, headless=args.headless, components={}, error=None)
    write_state(state)
    stop = [False]
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    node = None
    try:
        rclpy.init()
        node = Observer()
        end = time.monotonic() + 4
        while time.monotonic() < end:
            node.spin()
        if not node.fresh("lidar") or not node.fresh("imu"):
            raise RuntimeError("MID360 stream is absent. Check Go2 driver/network; no duplicate driver was started.")
        for name in ("lio_localization", "m20_dog_local_planner_v04", "twist_to_go2_bridge"):
            if name in node.get_node_names():
                raise RuntimeError("Existing unmanaged node: " + name)
        if node.count_publishers("/cmd_vel"):
            raise RuntimeError("Existing command publisher; refusing to start a competing controller")
        commands = {
            "localization": ["ros2", "launch", "superlio_localization", "relocation_m20pro.launch.py",
                             "use_rviz:=false", "use_map_server:=false",
                             "map_dir:=/ros2_ws/src/nav_bringup/map/office0824", "map_name:=office_0824.pcd"],
            "navigation": ["ros2", "launch", "m20_navigation_dog_fidelity_v04",
                           "dog_navigation_v04_m20pro.launch.py", "command_output_mode:=cmd_vel", "use_rviz:=false"],
        }
        for name, command in commands.items():
            state["components"][name] = spawn(name, command)
            write_state(state)
        if not args.headless:
            state["components"]["rviz"] = launch_rviz()
            write_state(state)
        # Before arming a bridge, verify the new planners are idle and only their
        # own cmd_vel publisher exists. No navigation goal is issued by startup.
        end = time.monotonic() + args.timeout
        while time.monotonic() < end and not stop[0]:
            node.spin()
            for name, component in state["components"].items():
                if not alive(component):
                    raise RuntimeError(name + " exited. See " + component["log"])
            if not node.infrastructure(bridge_required=False, rviz_required=not args.headless):
                break
        else:
            raise RuntimeError("Startup timed out: " + ", ".join(node.infrastructure(False, not args.headless)))
        if node.active_goals():
            raise RuntimeError("Active goal detected; bridge was NOT enabled")
        for endpoint in node.get_publishers_info_by_topic("/cmd_vel"):
            if endpoint.node_name != "m20_dog_local_planner_v04":
                raise RuntimeError("Unexpected cmd_vel publisher: " + endpoint.node_name)
        if node.commands is not None and not node.zero_command():
            raise RuntimeError("Nonzero/stale velocity before bridge startup")
        state["components"]["bridge"] = spawn("bridge", [
            "ros2", "launch", "nav_bringup", "go2_velocity_bridge.launch.py",
            "dry_run:=" + ("true" if args.dry_run else "false")])
        write_state(state)
        end = time.monotonic() + 10
        while time.monotonic() < end and not stop[0]:
            node.spin()
            if not alive(state["components"]["bridge"]):
                raise RuntimeError("Bridge exited")
            if not node.infrastructure(rviz_required=not args.headless):
                break
        else:
            raise RuntimeError("Bridge discovery timed out")
        actual_mode = node.parameter("/twist_to_go2_bridge", "dry_run")
        if actual_mode is not args.dry_run:
            raise RuntimeError("Bridge mode does not match request")
        state["phase"] = "running"
        state["localization_output"] = node.fresh("odom")
        write_state(state)
        while not stop[0]:
            # Process observation is passive. Stream freshness is shown by status.
            node.spin(0.2)
            state = read_state()  # A later `rviz` command may attach a new owned viewer.
            if state.get("stop_requested"):
                break
            for name, component in list(state["components"].items()):
                if not alive(component):
                    if name == 'rviz':
                        print('[提示] RViz 已关闭或断开，后台定位与导航继续运行（可随时执行 ~/go2.sh rviz 重新打开）。', flush=True)
                        state["components"].pop("rviz", None)
                        state["headless"] = True
                        write_state(state)
                        continue
                    raise RuntimeError(name + " exited; stopping this managed stack")
    except BaseException as exc:
        state["error"] = str(exc)
        print("[STACK FAILED] " + str(exc), flush=True)
    finally:
        interrupt_mission()
        # Stop exploration/tasks via navigation before stopping its bridge.
        if node and "navigation" in state["components"]:
            try:
                cancel_navigation(node)
                until = time.monotonic() + 1
                while time.monotonic() < until:
                    node.spin()
            except Exception as exc:
                print("Cancel during cleanup: " + str(exc), flush=True)
        for name in ("bridge", "navigation", "localization", "rviz"):
            component = state["components"].get(name)
            if not component:
                continue
            signal_process(component, signal.SIGINT)
            until = time.monotonic() + 8
            while alive(component) and time.monotonic() < until:
                time.sleep(0.1)
            if alive(component):
                signal_process(component, signal.SIGTERM)
        state["phase"] = "failed" if state.get("error") else "stopped"
        write_state(state)
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lockfile.close()


def attach_rviz():
    state = read_state()
    if not alive(state) or state.get("phase") != "running":
        raise RuntimeError("Start the managed stack first")
    old = state["components"].get("rviz")
    if alive(old):
        print("RViz is already running; no duplicate viewer started.")
        return
    state["components"]["rviz"] = launch_rviz()
    state['display'] = os.environ.get('DISPLAY', '')
    state["headless"] = False
    write_state(state)
    rclpy.init()
    node = Observer()
    try:
        until = time.monotonic() + 12
        while time.monotonic() < until:
            node.spin()
            if not alive(state["components"]["rviz"]):
                raise RuntimeError("RViz could not connect to DISPLAY; see runtime/rviz.log")
            if "go2_console_rviz" in node.get_node_names():
                print("RViz is running. Terminal is available.")
                return
        raise RuntimeError("RViz discovery timed out")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["start", "daemon", "status", "stop", "cancel", "logs", "rviz"])
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--timeout", type=float, default=60)
    args = parser.parse_args()
    RUNTIME.mkdir(exist_ok=True)
    state = read_state()
    if args.command == "daemon":
        daemon(args)
        return 0
    if args.command == "logs":
        for name in ("supervisor", "localization", "navigation", "bridge", "rviz"):
            path = RUNTIME / (name + ".log")
            if path.exists():
                print("\n" + str(path))
                print("\n".join(path.read_text(errors="replace").splitlines()[-12:]))
        return 0
    if args.command == "rviz":
        attach_rviz()
        return 0
    if args.command == "start":
        if alive(state):
            if state.get("dry_run") != args.dry_run:
                raise RuntimeError("Managed bridge mode differs. Stop this stack before changing mode.")
            if not args.headless and state.get("headless") and state.get("phase") == "running":
                attach_rviz()
            print('[复用后台] 未重复启动，保留原定位。请查看下方实时状态；正常时无需 stop。')
            if not args.headless and state.get('display') and state['display'] != os.environ.get('DISPLAY'):
                print('[提示] RViz 仍在原显示会话 {}，本次未迁移窗口。'.format(state['display']))
        else:
            command = [sys.executable, str(HERE / "stack.py"), "daemon", "--timeout", str(args.timeout)]
            if args.dry_run:
                command.append("--dry-run")
            if args.headless:
                command.append("--headless")
            # Only one foreground caller may create the supervisor.
            with (RUNTIME / "start.lock").open("a+") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                state = read_state()
                if alive(state):
                    raise RuntimeError("Startup already in progress")
                proc = spawn("supervisor", command)
                deadline = time.monotonic() + args.timeout + 20
                while time.monotonic() < deadline:
                    state = read_state()
                    if state.get("pid") == proc["pid"] and state.get("phase") == "running":
                        break
                    if not alive(proc) or (state.get("pid") == proc["pid"] and state.get("phase") == "failed"):
                        raise RuntimeError(state.get("error") or "Supervisor exited; see runtime/supervisor.log")
                    time.sleep(0.2)
                else:
                    signal_process(proc, signal.SIGINT)
                    raise RuntimeError("Startup did not finish. Inspect logs before retrying.")
            print("STARTUP COMPLETE: live MID360 + localization node + navigation + {} + {} bridge.".format(
                "RViz" if not args.headless else "headless mode", "DRY-RUN" if args.dry_run else "REAL"))
            print("[启动完成] 后台服务已就绪（已配置默认起点自动定位；如需重新触发默认重定位可执行 ~/go2.sh pose）。")
        return show_status()
    if args.command == "stop":
        if not alive(state):
            print("No managed stack is running.")
            return 0
        interrupt_mission()
        signal_process(state, signal.SIGINT)
        until = time.monotonic() + 40
        while alive(state) and time.monotonic() < until:
            time.sleep(0.2)
        if alive(state):
            raise RuntimeError("Shutdown not confirmed; inspect logs. No unrelated processes were killed.")
        print("Managed stack stopped; pre-existing MID360 driver kept running.")
        return 0
    if args.command == "cancel":
        # Signal a running mission first so cancellation during the inter-goal
        # stopped check cannot accidentally be followed by dispatch of goal 2.
        interrupt_mission()
        return subprocess.call([sys.executable, str(HERE / "ros_ops.py"), "cancel"])
    return show_status()


def show_status():
    state = read_state()
    if not alive(state):
        print('[未运行] ' + str(state.get('error') or '') + ' 请在 NX 桌面执行 ~/go2.sh start 并核对定位。')
        return 1
    print("Processes: " + ", ".join(name + "=" + ("UP" if alive(value) else "DOWN")
                                   for name, value in state["components"].items()))
    rclpy.init()
    node = Observer()
    try:
        end = time.monotonic() + 2
        while time.monotonic() < end:
            node.spin()
        missing = node.infrastructure(rviz_required=False)
        print("Streams/map/Action: " + ("OK" if not missing else ", ".join(missing)))
        if node.fresh("odom") and node.fresh("obstacles"):
            print("Localization output: LIVE. Verify pose below (re-lock anytime with: ~/go2.sh pose).")
            print(node.pose_text())
        else:
            print("Localization output: WAITING. Run ~/go2.sh pose or set initial pose in RViz; no navigation goal has been sent.")
        print("Terminal is available. Preview: ~/go2.sh elevator | Run: ~/go2.sh elevator --execute")
        print("Cancel: ~/go2.sh cancel | Stop: ~/go2.sh stop | Logs: ~/go2.sh logs")
        return 1 if missing else 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
        print("[ERROR] " + str(exc), flush=True)
        raise SystemExit(1)
