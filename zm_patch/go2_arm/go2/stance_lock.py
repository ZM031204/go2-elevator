"""Unitree GO2 standing-lock (`StandUp`) & unlock (`BalanceStand`) controller.

V5.4 (2026-12-24):
- Merges V5.2 dual-endpoint DDS discovery wait (`request_subs >= 1` AND
  `response_pubs >= 1` settled for 0.25 s).
- Allocates a fresh monotonically increasing `req_id` on every 0.5 s resend
  (matching any `id in sent_ids`) so Go2 never silently deduplicates/ignores
  resent requests after an initial DDS race.
- Makes `StopMove(1003)` best-effort by default (`require_stop_move_ack=False`):
  on StopMove timeout/rejection (e.g. already stationary/idle), logs a warning
  and proceeds to `StandUp(1004)` — which STILL strictly aborts before starting
  the arm if Go2 rejects/fails `StandUp`. Pass `require_stop_move_ack=True`
  (`--strict-stop-move`) to restore strict StopMove gating.

Supported transports:
- `ros2_docker` (default on Jetson NX with running `ros2_foxy` container):
  Spawns a single lightweight `rclpy` helper via `docker exec -i` (isolated in
  its own process group so terminal SIGINT cannot kill it before `BalanceStand`
  runs in `finally`), sourcing `/ros2_ws/go2_sensor_link/setup.bash` and
  publishing/verifying `unitree_api/msg/{Request,Response}` on
  `/api/sport/request` and `/api/sport/response`.
- `unitree_sdk2py`: direct CycloneDDS `SportClient` fallback when installed in
  the host Python runtime.
"""
from __future__ import annotations

import argparse
import json
import os
import shlex
import shutil
import subprocess
import sys
import textwrap
import time
from dataclasses import dataclass
from typing import Any, Optional

SPORT_API_BALANCE_STAND = 1002
SPORT_API_STOP_MOVE = 1003
SPORT_API_STAND_UP = 1004

DEFAULT_DOCKER_CONTAINER = os.environ.get("REBOT_GO2_DOCKER_CONTAINER", "ros2_foxy")
DEFAULT_ROS_SETUP = os.environ.get("REBOT_GO2_ROS_SETUP", "/ros2_ws/go2_sensor_link/setup.bash")
DEFAULT_LOCK_SETTLE_S = 1.5
DEFAULT_STOP_PAUSE_S = 0.3
DEFAULT_STOP_MOVE_TIMEOUT_S = 3.0
DEFAULT_STAND_UP_TIMEOUT_S = 6.0
DEFAULT_UNLOCK_TIMEOUT_S = 4.0
REQUEST_RESEND_INTERVAL_S = 0.5
DISCOVERY_SETTLE_S = 0.25


@dataclass
class StanceCommandResult:
    ok: bool
    api_id: int
    action: str
    code: Optional[int] = None
    data: str = ""
    backend: str = ""
    elapsed_s: float = 0.0
    error: Optional[str] = None

    def to_dict(self) -> dict[str, Any]:
        out: dict[str, Any] = {
            "ok": self.ok,
            "api_id": self.api_id,
            "action": self.action,
            "code": self.code,
            "backend": self.backend,
            "elapsed_s": round(self.elapsed_s, 3),
        }
        if self.data:
            out["data"] = self.data
        if self.error:
            out["error"] = self.error
        return out


# Self-contained ROS 2 Foxy helper executed inside the `ros2_foxy` container.
# Keeps ONE DDS participant alive for the duration of a skill run so discovery
# happens once (~0.5s) and post-home BalanceStand unlock executes in ~20ms.
_ROS2_DOCKER_HELPER_CODE = textwrap.dedent(
    """\
    import json
    import sys
    import time
    import rclpy
    from unitree_api.msg import Request, Response

    REQUEST_TOPIC = "/api/sport/request"
    RESPONSE_TOPIC = "/api/sport/response"


    def emit(obj):
        sys.stdout.write(json.dumps(obj, ensure_ascii=False, separators=(",", ":")) + "\\n")
        sys.stdout.flush()


    def main():
        rclpy.init()
        node = rclpy.create_node("go2_arm_stance_lock_bridge")
        responses = {}
        next_req_id = [max(1, int(time.time() * 1_000_000) & 0x7FFFFFFFFFFFFFFF)]

        def alloc_req_id():
            now_id = max(1, int(time.time() * 1_000_000) & 0x7FFFFFFFFFFFFFFF)
            req_id = now_id if now_id > next_req_id[0] else (next_req_id[0] + 1)
            next_req_id[0] = req_id
            return req_id

        def _on_resp(msg):
            try:
                req_id = int(msg.header.identity.id)
                api_id = int(msg.header.identity.api_id)
                code = int(msg.header.status.code)
                responses[req_id] = {
                    "id": req_id,
                    "api_id": api_id,
                    "code": code,
                    "data": str(msg.data),
                }
            except Exception:
                pass

        pub = node.create_publisher(Request, REQUEST_TOPIC, 10)
        sub = node.create_subscription(Response, RESPONSE_TOPIC, _on_resp, 10)
        _ = sub  # keep reference alive

        def wait_discovery(timeout_s):
            deadline = time.monotonic() + max(0.1, float(timeout_s))
            matched_at = None
            while True:
                rclpy.spin_once(node, timeout_sec=0.05)
                subs = int(node.count_subscribers(REQUEST_TOPIC))
                pubs = int(node.count_publishers(RESPONSE_TOPIC))
                now = time.monotonic()
                if subs >= 1 and pubs >= 1:
                    if matched_at is None:
                        matched_at = now
                    elif now - matched_at >= 0.25:
                        return subs, pubs
                else:
                    matched_at = None
                if now >= deadline:
                    return subs, pubs

        def send_api(api_id, parameter, timeout_s, discovery_timeout_s):
            t0 = time.monotonic()
            subs, pubs = wait_discovery(discovery_timeout_s)
            if subs < 1 or pubs < 1:
                return {
                    "ok": False,
                    "api_id": int(api_id),
                    "code": None,
                    "error": f"no sport endpoint after {discovery_timeout_s:.1f}s (request_subs={subs}, response_pubs={pubs})",
                    "elapsed_s": round(time.monotonic() - t0, 3),
                }
            param_text = json.dumps(parameter, ensure_ascii=False) if isinstance(parameter, dict) else str(parameter)
            deadline = time.monotonic() + max(0.2, float(timeout_s))
            next_send = 0.0
            sent_ids = []
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_send:
                    req_id = alloc_req_id()
                    msg = Request()
                    msg.header.identity.id = req_id
                    msg.header.identity.api_id = int(api_id)
                    if hasattr(msg.header, "lease") and hasattr(msg.header.lease, "id"):
                        msg.header.lease.id = 0
                    if hasattr(msg.header, "policy"):
                        if hasattr(msg.header.policy, "priority"):
                            msg.header.policy.priority = 0
                        if hasattr(msg.header.policy, "noreply"):
                            msg.header.policy.noreply = False
                    msg.parameter = param_text
                    pub.publish(msg)
                    sent_ids.append(req_id)
                    next_send = now + 0.5
                rclpy.spin_once(node, timeout_sec=0.05)
                for rid in sent_ids:
                    if rid in responses:
                        resp = responses.pop(rid)
                        code = resp["code"]
                        return {
                            "ok": code == 0,
                            "api_id": int(api_id),
                            "code": code,
                            "data": resp.get("data", ""),
                            "error": None if code == 0 else f"Go2 sport API {api_id} rejected with code={code}",
                            "elapsed_s": round(time.monotonic() - t0, 3),
                        }
            last_id = sent_ids[-1] if sent_ids else 0
            return {
                "ok": False,
                "api_id": int(api_id),
                "code": None,
                "error": f"timeout waiting for {RESPONSE_TOPIC} for api_id={api_id} (last_req_id={last_id}, sends={len(sent_ids)})",
                "elapsed_s": round(time.monotonic() - t0, 3),
            }

        try:
            emit({"ready": True})
            for raw_line in sys.stdin:
                line = raw_line.strip()
                if not line:
                    continue
                try:
                    cmd = json.loads(line)
                except Exception as exc:
                    emit({"ok": False, "error": f"invalid json command: {exc}"})
                    continue
                op = cmd.get("op")
                if op == "quit":
                    emit({"ok": True, "op": "quit"})
                    break
                if op == "probe":
                    subs, pubs = wait_discovery(cmd.get("discovery_timeout_s", 4.0))
                    emit({
                        "ok": subs >= 1 and pubs >= 1,
                        "op": "probe",
                        "sport_request_subscribers": subs,
                        "sport_response_publishers": pubs,
                        "error": None if (subs >= 1 and pubs >= 1) else f"sport endpoints incomplete (subs={subs}, pubs={pubs})",
                    })
                    continue
                if op == "call":
                    res = send_api(
                        api_id=cmd["api_id"],
                        parameter=cmd.get("parameter", {}),
                        timeout_s=cmd.get("timeout_s", 3.0),
                        discovery_timeout_s=cmd.get("discovery_timeout_s", 4.0),
                    )
                    emit(res)
                    continue
                emit({"ok": False, "error": f"unknown op: {op!r}"})
        finally:
            try:
                node.destroy_node()
            except Exception:
                pass
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass


    if __name__ == "__main__":
        main()
    """
)


class _Ros2DockerSportTransport:
    """Line-buffered RPC bridge to `unitree_api` inside a running ROS 2 container."""

    name = "ros2_docker"

    def __init__(
        self,
        *,
        container: str = DEFAULT_DOCKER_CONTAINER,
        ros_setup: str = DEFAULT_ROS_SETUP,
        discovery_timeout_s: float = 4.0,
    ) -> None:
        self.container = str(container)
        self.ros_setup = str(ros_setup)
        self.discovery_timeout_s = float(discovery_timeout_s)
        self._proc: Optional[subprocess.Popen[str]] = None

    @staticmethod
    def is_available(container: str = DEFAULT_DOCKER_CONTAINER) -> bool:
        if not shutil.which("docker"):
            return False
        try:
            res = subprocess.run(
                ["docker", "inspect", "-f", "{{.State.Running}}", container],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=3.0,
                check=False,
            )
            return res.returncode == 0 and res.stdout.strip().lower() == "true"
        except Exception:
            return False

    def _ensure_started(self, startup_timeout_s: float = 10.0) -> None:
        if self._proc is not None and self._proc.poll() is None:
            return
        self.close()
        docker_bin = shutil.which("docker")
        if not docker_bin:
            raise RuntimeError("docker CLI not found for ros2_docker Go2 transport")
        cmd = [
            docker_bin,
            "exec",
            "-i",
            self.container,
            "bash",
            "-lc",
            f"source {shlex.quote(self.ros_setup)} >/dev/null 2>&1 && python3 -u -c {shlex.quote(_ROS2_DOCKER_HELPER_CODE)}",
        ]
        # Isolate process group so a terminal SIGINT does not kill the bridge
        # before `finally` sends BalanceStand (1002) to unlock the dog!
        proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self._proc = proc
        ready_msg = self._read_json_line(timeout_s=startup_timeout_s)
        if not ready_msg.get("ready"):
            err = self._drain_stderr()
            self.close()
            raise RuntimeError(f"ros2_docker bridge failed to start: {ready_msg} {err}".strip())

    def _drain_stderr(self) -> str:
        if self._proc is None or self._proc.stderr is None:
            return ""
        try:
            if self._proc.poll() is not None:
                return self._proc.stderr.read().strip()
        except Exception:
            pass
        return ""

    def _read_json_line(self, timeout_s: float) -> dict[str, Any]:
        import select

        if self._proc is None or self._proc.stdout is None:
            raise RuntimeError("ros2_docker bridge is not running")
        fd = self._proc.stdout.fileno()
        deadline = time.monotonic() + max(0.2, float(timeout_s))
        while time.monotonic() < deadline:
            remaining = max(0.05, deadline - time.monotonic())
            ready, _, _ = select.select([fd], [], [], min(0.2, remaining))
            if not ready:
                if self._proc.poll() is not None:
                    err = self._drain_stderr()
                    raise RuntimeError(f"ros2_docker bridge exited unexpectedly (rc={self._proc.returncode}): {err}")
                continue
            line = self._proc.stdout.readline()
            if not line:
                err = self._drain_stderr()
                raise RuntimeError(f"ros2_docker bridge closed stdout (rc={self._proc.poll()}): {err}")
            text = line.strip()
            if not text:
                continue
            try:
                return json.loads(text)
            except json.JSONDecodeError:
                # Ignore any stray non-JSON ROS stdout banner lines; wait for JSON reply.
                continue
        raise TimeoutError(f"timed out after {timeout_s:.1f}s waiting for ros2_docker bridge reply")

    def _rpc(self, payload: dict[str, Any], timeout_s: float) -> dict[str, Any]:
        self._ensure_started()
        assert self._proc is not None and self._proc.stdin is not None
        self._proc.stdin.write(json.dumps(payload, ensure_ascii=False, separators=(",", ":")) + "\n")
        self._proc.stdin.flush()
        return self._read_json_line(timeout_s=timeout_s)

    def probe(self) -> dict[str, Any]:
        resp = self._rpc(
            {"op": "probe", "discovery_timeout_s": self.discovery_timeout_s},
            timeout_s=self.discovery_timeout_s + 5.0,
        )
        resp["backend"] = self.name
        resp["container"] = self.container
        return resp

    def call_api(self, api_id: int, action: str, *, parameter: Optional[dict[str, Any]] = None, timeout_s: float = 3.0) -> StanceCommandResult:
        t0 = time.monotonic()
        try:
            resp = self._rpc(
                {
                    "op": "call",
                    "api_id": int(api_id),
                    "parameter": {} if parameter is None else parameter,
                    "timeout_s": float(timeout_s),
                    "discovery_timeout_s": self.discovery_timeout_s,
                },
                timeout_s=float(timeout_s) + self.discovery_timeout_s + 5.0,
            )
            return StanceCommandResult(
                ok=bool(resp.get("ok")),
                api_id=int(api_id),
                action=action,
                code=resp.get("code"),
                data=str(resp.get("data", "")),
                backend=self.name,
                elapsed_s=float(resp.get("elapsed_s", time.monotonic() - t0)),
                error=resp.get("error"),
            )
        except Exception as exc:
            # Close broken worker so a retry can spawn a clean fresh bridge.
            self.close()
            return StanceCommandResult(
                ok=False,
                api_id=int(api_id),
                action=action,
                backend=self.name,
                elapsed_s=time.monotonic() - t0,
                error=f"{type(exc).__name__}: {exc}",
            )

    def close(self) -> None:
        proc = self._proc
        self._proc = None
        if proc is None:
            return
        try:
            if proc.poll() is None and proc.stdin is not None:
                try:
                    proc.stdin.write('{"op":"quit"}\n')
                    proc.stdin.flush()
                except Exception:
                    pass
                try:
                    proc.stdin.close()
                except Exception:
                    pass
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    try:
                        proc.wait(timeout=1.5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
        except Exception:
            pass


class _UnitreeSdk2PySportTransport:
    """Direct CycloneDDS `unitree_sdk2py` SportClient transport (when installed)."""

    name = "unitree_sdk2py"

    def __init__(self, *, iface: str = "eth_go2", timeout_s: float = 5.0) -> None:
        self.iface = str(iface)
        self.timeout_s = float(timeout_s)
        self._client: Any = None

    @staticmethod
    def is_available() -> bool:
        try:
            import unitree_sdk2py.go2.sport.sport_client  # noqa: F401
            return True
        except Exception:
            return False

    def _ensure_client(self) -> Any:
        if self._client is not None:
            return self._client
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.go2.sport.sport_client import SportClient

        ChannelFactoryInitialize(0, self.iface)
        client = SportClient()
        client.SetTimeout(self.timeout_s)
        client.Init()
        self._client = client
        return client

    def probe(self) -> dict[str, Any]:
        self._ensure_client()
        return {"ok": True, "backend": self.name, "iface": self.iface}

    def call_api(self, api_id: int, action: str, *, parameter: Optional[dict[str, Any]] = None, timeout_s: float = 3.0) -> StanceCommandResult:
        _ = (parameter, timeout_s)
        t0 = time.monotonic()
        try:
            client = self._ensure_client()
            method_map = {
                SPORT_API_STOP_MOVE: client.StopMove,
                SPORT_API_STAND_UP: client.StandUp,
                SPORT_API_BALANCE_STAND: client.BalanceStand,
            }
            fn = method_map.get(int(api_id))
            if fn is None:
                raise ValueError(f"unsupported sport api_id={api_id} for unitree_sdk2py")
            code = int(fn())
            return StanceCommandResult(
                ok=code == 0,
                api_id=int(api_id),
                action=action,
                code=code,
                backend=self.name,
                elapsed_s=time.monotonic() - t0,
                error=None if code == 0 else f"SportClient.{action} returned code={code}",
            )
        except Exception as exc:
            return StanceCommandResult(
                ok=False,
                api_id=int(api_id),
                action=action,
                backend=self.name,
                elapsed_s=time.monotonic() - t0,
                error=f"{type(exc).__name__}: {exc}",
            )

    def close(self) -> None:
        self._client = None


class Go2StanceLocker:
    """High-level stance lock/unlock guard around arm manipulation."""

    def __init__(
        self,
        *,
        backend: str = "auto",
        container: str = DEFAULT_DOCKER_CONTAINER,
        ros_setup: str = DEFAULT_ROS_SETUP,
        iface: str = "eth_go2",
        settle_s: float = DEFAULT_LOCK_SETTLE_S,
        stop_pause_s: float = DEFAULT_STOP_PAUSE_S,
        discovery_timeout_s: float = 4.0,
        require_stop_move_ack: bool = False,
        transport: Any = None,
    ) -> None:
        self.backend_choice = str(backend)
        self.container = str(container)
        self.ros_setup = str(ros_setup)
        self.iface = str(iface)
        self.settle_s = max(0.0, float(settle_s))
        self.stop_pause_s = max(0.0, float(stop_pause_s))
        self.discovery_timeout_s = float(discovery_timeout_s)
        self.require_stop_move_ack = bool(require_stop_move_ack)
        self._transport = transport
        self._locked = False

    def _resolve_transport(self) -> Any:
        if self._transport is not None:
            return self._transport
        choice = self.backend_choice
        if choice == "ros2_docker":
            self._transport = _Ros2DockerSportTransport(
                container=self.container,
                ros_setup=self.ros_setup,
                discovery_timeout_s=self.discovery_timeout_s,
            )
            return self._transport
        if choice == "unitree_sdk2py":
            self._transport = _UnitreeSdk2PySportTransport(iface=self.iface)
            return self._transport
        if choice == "auto":
            if _Ros2DockerSportTransport.is_available(self.container):
                self._transport = _Ros2DockerSportTransport(
                    container=self.container,
                    ros_setup=self.ros_setup,
                    discovery_timeout_s=self.discovery_timeout_s,
                )
                return self._transport
            if _UnitreeSdk2PySportTransport.is_available():
                self._transport = _UnitreeSdk2PySportTransport(iface=self.iface)
                return self._transport
            raise RuntimeError(
                f"No available Go2 sport backend (checked running docker container {self.container!r} and unitree_sdk2py); "
                "pass --no-dog-lock when testing the arm without the quadruped."
            )
        raise ValueError(f"unsupported dog backend: {choice!r}")

    @property
    def locked(self) -> bool:
        return self._locked

    def probe(self) -> dict[str, Any]:
        transport = self._resolve_transport()
        return transport.probe()

    def lock_stand(self) -> dict[str, Any]:
        """Stop locomotion (`StopMove`) then lock legs rigidly (`StandUp`) and settle.

        V5.4: StopMove(1003) is best-effort by default (`require_stop_move_ack=False`)
        so an idle/stationary dog returning code=-1 or dropping a StopMove reply does
        not block the arm call. StandUp(1004) STILL strictly fails and aborts before
        arm startup if Go2 is unavailable or refuses to lock legs.
        """
        t0 = time.monotonic()
        transport = self._resolve_transport()
        stop_res = transport.call_api(SPORT_API_STOP_MOVE, "StopMove", timeout_s=DEFAULT_STOP_MOVE_TIMEOUT_S)
        print(
            f"[Go2Stance] StopMove(1003) ok={stop_res.ok} code={stop_res.code} ({stop_res.elapsed_s:.2f}s)",
            file=sys.stderr,
            flush=True,
        )
        stop_warning: Optional[str] = None
        if not stop_res.ok:
            if self.require_stop_move_ack:
                raise RuntimeError(f"Go2 StopMove(1003) failed before StandUp: {stop_res.error}")
            stop_warning = f"StopMove(1003) unconfirmed ({stop_res.error}); proceeding to StandUp(1004)"
            print(f"[Go2Stance] WARNING: {stop_warning}", file=sys.stderr, flush=True)
        if self.stop_pause_s > 0:
            time.sleep(self.stop_pause_s)

        stand_res = transport.call_api(SPORT_API_STAND_UP, "StandUp", timeout_s=DEFAULT_STAND_UP_TIMEOUT_S)
        print(
            f"[Go2Stance] StandUp(1004) ok={stand_res.ok} code={stand_res.code} ({stand_res.elapsed_s:.2f}s)",
            file=sys.stderr,
            flush=True,
        )
        if not stand_res.ok:
            raise RuntimeError(f"Go2 StandUp(1004) failed: {stand_res.error}")
        self._locked = True
        if self.settle_s > 0:
            time.sleep(self.settle_s)
        out: dict[str, Any] = {
            "backend": transport.name,
            "stop_move": stop_res.to_dict(),
            "stand_up": stand_res.to_dict(),
            "settle_s": self.settle_s,
            "elapsed_s": round(time.monotonic() - t0, 3),
        }
        if stop_warning:
            out["stop_move_warning"] = stop_warning
        return out

    def unlock_balance(self, *, retries: int = 2) -> dict[str, Any]:
        """Release locked legs back to active `BalanceStand(1002)` with retry."""
        t0 = time.monotonic()
        transport = self._resolve_transport()
        last_res: Optional[StanceCommandResult] = None
        for attempt in range(1, max(1, int(retries)) + 1):
            last_res = transport.call_api(SPORT_API_BALANCE_STAND, "BalanceStand", timeout_s=DEFAULT_UNLOCK_TIMEOUT_S)
            print(
                f"[Go2Stance] BalanceStand(1002) attempt={attempt} ok={last_res.ok} "
                f"code={last_res.code} ({last_res.elapsed_s:.2f}s)",
                file=sys.stderr,
                flush=True,
            )
            if last_res.ok:
                self._locked = False
                return {
                    "backend": transport.name,
                    "attempts": attempt,
                    "balance_stand": last_res.to_dict(),
                    "elapsed_s": round(time.monotonic() - t0, 3),
                }
            if attempt < retries:
                time.sleep(0.3)
        err = last_res.error if last_res is not None else "unknown unlock error"
        raise RuntimeError(f"Go2 BalanceStand(1002) unlock failed after {retries} attempt(s): {err}")

    def close(self) -> None:
        if self._transport is not None:
            try:
                self._transport.close()
            finally:
                self._transport = None


def _parse_cli(argv: Optional[list[str]] = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Unitree GO2 standing-lock bridge CLI")
    p.add_argument("action", choices=("probe", "lock", "unlock"))
    p.add_argument("--backend", choices=("auto", "ros2_docker", "unitree_sdk2py"), default="auto")
    p.add_argument("--container", default=DEFAULT_DOCKER_CONTAINER)
    p.add_argument("--ros-setup", default=DEFAULT_ROS_SETUP)
    p.add_argument("--iface", default="eth_go2")
    p.add_argument("--settle", type=float, default=DEFAULT_LOCK_SETTLE_S)
    p.add_argument(
        "--strict-stop-move",
        action="store_true",
        help="Abort lock if StopMove(1003) is rejected/times out instead of proceeding to StandUp(1004)",
    )
    return p.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> int:
    args = _parse_cli(argv)
    locker = Go2StanceLocker(
        backend=args.backend,
        container=args.container,
        ros_setup=args.ros_setup,
        iface=args.iface,
        settle_s=args.settle,
        require_stop_move_ack=args.strict_stop_move,
    )
    try:
        if args.action == "probe":
            out = locker.probe()
        elif args.action == "lock":
            out = {"ok": True, "action": "lock", **locker.lock_stand()}
        else:
            out = {"ok": True, "action": "unlock", **locker.unlock_balance()}
        print(json.dumps(out, ensure_ascii=False, separators=(",", ":")))
        return 0 if out.get("ok", True) else 1
    except Exception as exc:
        print(json.dumps({"ok": False, "action": args.action, "error": f"{type(exc).__name__}: {exc}"}, ensure_ascii=False))
        return 1
    finally:
        locker.close()


if __name__ == "__main__":
    raise SystemExit(main())
