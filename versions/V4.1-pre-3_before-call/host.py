#!/usr/bin/env python3
"""NX host entry point. Existing terminal remains available after start."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys

CONTAINER = "ros2_foxy"
INSIDE = "/ros2_ws/config/go2_console"


def docker(command, gui=None):
    args = ["docker", "exec"]
    if sys.stdin.isatty() and sys.stdout.isatty():
        args.append("-it")
    for key, value in (gui or {}).items():
        args += ["-e", key + "=" + value]
    args += [CONTAINER, "/bin/bash", "--noprofile", "--norc", "-c",
             "source /ros2_ws/go2_sensor_link/setup.bash && exec " + shlex.join(command)]
    return subprocess.run(args).returncode


def display_environment():
    display = os.environ.get("DISPLAY", "")
    if not display:
        raise RuntimeError("No desktop DISPLAY in this SSH terminal. Run ~/go2.sh start in the NX "
                           "NoMachine desktop terminal, or use --headless for SSH checks.")
    subprocess.run(["xdpyinfo", "-display", display], stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL, check=True, timeout=8)
    # The existing container already mounts this directory read-only at /run/x11.
    directory = Path.home() / ".ros2_foxy_x11"
    directory.mkdir(exist_ok=True)
    auth = directory / "go2_console.Xauthority"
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


def main():
    parser = argparse.ArgumentParser(description="Go2: one-terminal startup and sequential elevator mission")
    parser.add_argument("command", choices=["start", "status", "check", "elevator", "door", "cancel", "stop", "logs", "rviz"])
    parser.add_argument("--dry-run", action="store_true", help="Start a simulated bridge instead of the real bridge")
    parser.add_argument("--headless", action="store_true", help="SSH check/start without RViz")
    parser.add_argument("--execute", action="store_true", help="Actually send the two navigation goals")
    parser.add_argument("--timeout", type=float, default=60.0, help="Startup readiness deadline (seconds)")
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("timeout must be positive")
    running = subprocess.run(["docker", "inspect", "-f", "{{.State.Running}}", CONTAINER],
                             capture_output=True, text=True, check=True).stdout.strip()
    if running != "true":
        if args.command != "start":
            raise RuntimeError("ros2_foxy is stopped. Run start first.")
        subprocess.run(["docker", "start", CONTAINER], check=True, stdout=subprocess.DEVNULL)
    gui = display_environment() if args.command in ("start", "rviz") and not args.headless else None
    if args.command == "elevator":
        command = ["python3", INSIDE + "/ros_ops.py", "mission"]
        if args.execute:
            command.append("--execute")
    elif args.command in ("door", "check"):
        command = ["python3", INSIDE + "/ros_ops.py", args.command]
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
    return docker(command, gui)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (RuntimeError, subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
        print("[ERROR] " + str(exc), file=sys.stderr)
        raise SystemExit(1)
