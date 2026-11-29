#!/usr/bin/env python3
"""Unix-socket IPC between MuJoCo bridge and workflow process."""

from __future__ import annotations

import json
import socket
import threading
from pathlib import Path
from typing import Any, Protocol


def normalize_robot_sn(robot_sn: str) -> str:
    sn = robot_sn.strip().replace(" ", "")
    if sn.startswith("[SIM]"):
        sn = sn[len("[SIM]") :]
    return sn


def default_ipc_socket_path(robot_sn: str, *, root: Path | None = None) -> Path:
    base = root or Path(__file__).resolve().parents[1]
    runtime = base / ".runtime"
    runtime.mkdir(parents=True, exist_ok=True)
    return runtime / f"bridge_{normalize_robot_sn(robot_sn)}.sock"


class GraspBridge(Protocol):
    def attach_to_gripper(self, body_name: str = "hex_bolt") -> None: ...
    def detach_from_gripper(self, body_name: str | None = None) -> None: ...
    def reset_free_body(self, body_name: str = "hex_bolt") -> None: ...
    def start_recording(self, out_path: str, meta: dict[str, Any] | None = None) -> dict[str, Any]: ...
    def stop_recording(self) -> dict[str, Any]: ...
    def record_status(self) -> dict[str, Any]: ...
    def mark_event(self, label: str) -> dict[str, Any]: ...
    def bridge_info(self) -> dict[str, Any]: ...
    @property
    def attached_bodies(self) -> tuple[str, ...]: ...
    @property
    def free_body_pos(self) -> dict[str, list[float]]: ...


class BridgeIpcServer:
    """JSON-line RPC server; bridge grasp ops run on the physics thread."""

    def __init__(self, socket_path: Path, bridge: GraspBridge) -> None:
        self.socket_path = Path(socket_path)
        self.bridge = bridge
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self.socket_path.exists():
            self.socket_path.unlink()
        self._thread = threading.Thread(
            target=self._serve, name="bridge-ipc", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self.socket_path.exists():
            try:
                self.socket_path.unlink()
            except OSError:
                pass

    def _dispatch(self, req: dict[str, Any]) -> dict[str, Any]:
        cmd = req.get("cmd")
        extra: dict[str, Any] = {}
        try:
            if cmd == "attach":
                body = str(req.get("body", "hex_bolt"))
                self.bridge.attach_to_gripper(body)
            elif cmd == "detach":
                body = req.get("body")
                self.bridge.detach_from_gripper(
                    str(body) if body is not None else None
                )
            elif cmd == "status":
                extra = {"bridge": self.bridge.bridge_info()}
            elif cmd == "reset_body":
                body = str(req.get("body", "hex_bolt"))
                self.bridge.reset_free_body(body)
            elif cmd == "start_record":
                out = str(req.get("out") or "")
                if not out:
                    return {"ok": False, "error": "start_record needs 'out'"}
                meta = req.get("meta") or {}
                extra = self.bridge.start_recording(out, meta)
            elif cmd == "stop_record":
                extra = self.bridge.stop_recording()
            elif cmd == "record_status":
                extra = self.bridge.record_status()
            elif cmd == "mark_event":
                label = str(req.get("label") or "")
                if not label:
                    return {"ok": False, "error": "mark_event needs 'label'"}
                extra = self.bridge.mark_event(label)
            else:
                return {"ok": False, "error": f"unknown cmd: {cmd!r}"}
            return {
                "ok": True,
                "attached": list(self.bridge.attached_bodies),
                "positions": self.bridge.free_body_pos,
                **extra,
            }
        except Exception as exc:
            return {"ok": False, "error": str(exc)}

    def _serve(self) -> None:
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.bind(str(self.socket_path))
        sock.listen(8)
        sock.settimeout(0.25)
        try:
            while not self._stop.is_set():
                try:
                    conn, _ = sock.accept()
                except socket.timeout:
                    continue
                with conn:
                    try:
                        conn.settimeout(1.0)
                        chunks: list[bytes] = []
                        req: Any = None
                        parsed = False
                        while True:
                            part = conn.recv(4096)
                            if not part:
                                break
                            chunks.append(part)
                            try:
                                req = json.loads(b"".join(chunks).decode("utf-8"))
                                parsed = True
                                break
                            except (UnicodeDecodeError, ValueError):
                                if len(part) < 4096:
                                    break
                        if not parsed:
                            raw = b"".join(chunks).decode("utf-8")
                            req = json.loads(raw) if raw else {}
                        if not isinstance(req, dict):
                            resp = {"ok": False, "error": "request must be a JSON object"}
                        else:
                            resp = self._dispatch(req)
                        conn.sendall(json.dumps(resp).encode("utf-8"))
                    except (ValueError, TypeError) as exc:
                        try:
                            conn.sendall(
                                json.dumps({"ok": False, "error": f"invalid request: {exc}"}).encode("utf-8")
                            )
                        except OSError:
                            pass
                    except OSError:
                        pass
        finally:
            sock.close()


class BridgeIpcClient:
    """Workflow-side client for bridge attach/detach."""

    def __init__(
        self,
        robot_sn: str,
        *,
        socket_path: Path | None = None,
        timeout_s: float = 2.0,
    ) -> None:
        self.socket_path = socket_path or default_ipc_socket_path(robot_sn)
        self.timeout_s = float(timeout_s)

    def _request(self, req: dict[str, Any], timeout_s: float | None = None) -> dict[str, Any]:
        if not self.socket_path.is_socket():
            raise ConnectionError(
                f"Bridge IPC socket not found: {self.socket_path} "
                "(start run_bridge.py first)"
            )
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(self.timeout_s if timeout_s is None else timeout_s)
            sock.connect(str(self.socket_path))
            sock.sendall(json.dumps(req).encode("utf-8"))
            try:
                sock.shutdown(socket.SHUT_WR)
            except OSError:
                pass
            chunks: list[bytes] = []
            while True:
                part = sock.recv(8192)
                if not part:
                    break
                chunks.append(part)
        return json.loads(b"".join(chunks).decode("utf-8"))

    def attach_to_gripper(self, body_name: str = "hex_bolt") -> None:
        resp = self._request({"cmd": "attach", "body": body_name})
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "attach failed"))

    def detach_from_gripper(self, body_name: str | None = "hex_bolt") -> None:
        req: dict[str, Any] = {"cmd": "detach"}
        if body_name is not None:
            req["body"] = body_name
        resp = self._request(req)
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "detach failed"))

    def attached_bodies(self) -> list[str]:
        resp = self._request({"cmd": "status"})
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "status failed"))
        return list(resp.get("attached", []))

    def reset_body(self, body_name: str = "hex_bolt") -> None:
        """Put a free body back to its MJCF pose; queues the op on the physics thread."""
        resp = self._request({"cmd": "reset_body", "body": body_name})
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "reset_body failed"))

    def free_body_positions(self) -> dict[str, list[float]]:
        """World positions of the free bodies, e.g. ``{"hex_bolt_free": [x, y, z]}``."""
        resp = self._request({"cmd": "status"})
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "status failed"))
        return dict(resp.get("positions", {}))

    # Part 3 recording commands.
    def start_record(self, out_path: str | Path, meta: dict[str, Any] | None = None, *, timeout_s: float | None = None) -> dict[str, Any]:
        """Arm the bridge recorder; samples are captured once per physics step until stop_record and decimated to 1 kHz on save."""
        resp = self._request({"cmd": "start_record", "out": str(out_path), "meta": dict(meta or {})}, timeout_s)
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "start_record failed"))
        return resp

    def stop_record(self, *, timeout_s: float | None = None) -> dict[str, Any]:
        """Stop sampling; the bridge writes the file in the background (poll record_status)."""
        resp = self._request({"cmd": "stop_record"}, timeout_s)
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "stop_record failed"))
        return resp

    def record_status(self) -> dict[str, Any]:
        resp = self._request({"cmd": "record_status"})
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "record_status failed"))
        return resp

    def mark_event(self, label: str) -> dict[str, Any]:
        """Write a named marker into the active bridge recording (no-op otherwise)."""
        resp = self._request({"cmd": "mark_event", "label": str(label)})
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "mark_event failed"))
        return resp

    def bridge_info(self) -> dict[str, Any]:
        """Physics rate and command-wait mode of the running bridge."""
        resp = self._request({"cmd": "status"})
        if not resp.get("ok"):
            raise RuntimeError(resp.get("error", "status failed"))
        return dict(resp.get("bridge", {}))
