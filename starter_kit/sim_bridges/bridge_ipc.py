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
                pass
            elif cmd == "reset_body":
                body = str(req.get("body", "hex_bolt"))
                self.bridge.reset_free_body(body)
            else:
                return {"ok": False, "error": f"unknown cmd: {cmd!r}"}
            return {
                "ok": True,
                "attached": list(self.bridge.attached_bodies),
                "positions": self.bridge.free_body_pos,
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
                    conn.settimeout(1.0)
                    chunks: list[bytes] = []
                    while True:
                        part = conn.recv(4096)
                        if not part:
                            break
                        chunks.append(part)
                        if len(part) < 4096:
                            break
                    raw = b"".join(chunks).decode()
                    req = json.loads(raw) if raw else {}
                    resp = self._dispatch(req)
                    conn.sendall(json.dumps(resp).encode())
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

    def _request(self, req: dict[str, Any]) -> dict[str, Any]:
        if not self.socket_path.is_socket():
            raise ConnectionError(
                f"Bridge IPC socket not found: {self.socket_path} "
                "(start run_bridge.py first)"
            )
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(self.timeout_s)
            sock.connect(str(self.socket_path))
            sock.sendall(json.dumps(req).encode())
            data = sock.recv(8192).decode()
        return json.loads(data)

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
