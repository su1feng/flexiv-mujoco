#!/usr/bin/env python3
"""Record one assembly run for Part 3: bridge truth at 1 kHz + RDK estimates (~330 Hz).

Start the bridge first, then this script, then ``run_assembly.py`` in a third terminal::

    python3 scripts/record_task.py Rizon4-1fNpx0 --until-idle 20
    python3 scripts/record_task.py Rizon4-1fNpx0 --duration 60          # fixed length
    python3 scripts/record_task.py Rizon4-1fNpx0 --duration 10 --no-rdk   # bridge only

``--until-idle N`` waits until the robot has left IDLE at least once and then stayed IDLE
for N seconds, so one run of ``run_assembly.py`` is captured without timing anything by hand.
Ctrl+C also stops cleanly. Outputs go to ``--out-dir`` (default ``starter_kit/logs``):

    rec_<stamp>_sim.npz   bridge: q dq tau_cmd qfrc_constraint tcp bolt gripper wrench_truth, 1 kHz
    rec_<stamp>_1khz.npz  normalized bridge log, 1 kHz by wall clock (+ stage markers)
    rec_<stamp>_rdk.npz   RDK: q dq tau tau_ext tcp_pose tcp_vel ext_wrench_in_world, ~330 Hz
    rec_<stamp>_stats.json  both channels' rate/gap statistics and the wall-clock overlap

The bridge writes its file in the background; the script waits for it before deriving the
    1 kHz log. ``--require-wall-1khz`` is used to enforce the required 1 kHz wall-clock rate.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "starter_kit", ROOT / "starter_kit" / "sim_bridges"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from bridge_ipc import BridgeIpcClient, default_ipc_socket_path  # noqa: E402
from recorder import RdkCapture, recording_stats, write_1khz  # noqa: E402


def bridge_file_stats(path: Path) -> dict:
    """Wall-clock rate statistics of the fixed-rate bridge file."""
    return recording_stats(path)


def wait_for_bridge_file(sim: BridgeIpcClient, timeout_s: float = 180.0) -> dict:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        st = sim.record_status()
        if st.get("state") in ("idle", "stopped"):
            return st
        time.sleep(0.5)
    return sim.record_status()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("robot_sn")
    parser.add_argument("--out-dir", type=Path, default=ROOT / "starter_kit" / "logs")
    parser.add_argument("--tag", default="", help="appended to the file names")
    parser.add_argument("--duration", type=float, default=None, help="stop after this many seconds")
    parser.add_argument(
        "--until-idle",
        type=float,
        default=None,
        metavar="SECONDS",
        help="stop once the robot has been non-IDLE and then IDLE for SECONDS",
    )
    parser.add_argument("--poll-interval", type=float, default=0.0005, help="RDK poll sleep [s]")
    parser.add_argument("--no-sim", action="store_true", help="skip the bridge recorder")
    parser.add_argument("--no-rdk", action="store_true", help="skip the RDK recorder")
    parser.add_argument(
        "--require-1khz",
        action="store_true",
        help="fail if the derived 1 kHz log has a simulation-clock median rate below 990 Hz",
    )
    parser.add_argument(
        "--require-wall-1khz",
        action="store_true",
        help="fail if the derived 1 kHz log has a wall-clock median rate below 990 Hz",
    )
    args = parser.parse_args()
    if args.duration is None and args.until_idle is None:
        parser.error("give --duration or --until-idle")
    if args.duration is not None and not (args.duration > 0):
        parser.error("--duration must be > 0")
    if args.until_idle is not None and not (args.until_idle >= 0):
        parser.error("--until-idle must be >= 0")
    if not (args.poll_interval >= 0):
        parser.error("--poll-interval must be >= 0")
    if args.no_rdk and args.until_idle is not None:
        parser.error("--until-idle needs the RDK channel")

    stamp = time.strftime("%Y%m%d_%H%M%S")
    tag = f"_{args.tag}" if args.tag else ""
    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    sim_path = out_dir / f"rec_{stamp}{tag}_sim.npz"
    khz_path = out_dir / f"rec_{stamp}{tag}_1khz.npz"
    rdk_path = out_dir / f"rec_{stamp}{tag}_rdk.npz"
    stats_path = out_dir / f"rec_{stamp}{tag}_stats.json"
    report: dict = {"stamp": stamp, "robot_sn": args.robot_sn, "out_dir": str(out_dir)}

    sim = None
    cap = None
    sim_started = False
    if not args.no_sim:
        if not default_ipc_socket_path(args.robot_sn).is_socket():
            print(f"bridge IPC socket missing: {default_ipc_socket_path(args.robot_sn)} (start run_bridge.py first)")
            return 2
        sim = BridgeIpcClient(args.robot_sn)
        try:
            report["bridge"] = sim.bridge_info()
        except Exception as exc:  # older bridges do not expose this yet
            report["bridge"] = {"error": str(exc)}
    if not args.no_rdk:
        import flexivrdk  # noqa: PLC0415 - only when the RDK channel is used

        cap = RdkCapture(lambda: flexivrdk.Robot(args.robot_sn), poll_interval_s=args.poll_interval)
        print("[rdk ] connecting ...")
        st = cap.connect()
        print(f"[rdk ] connected: {st}")
    if sim is not None:
        info = sim.start_record(sim_path, meta={"robot_sn": args.robot_sn, "tag": args.tag})
        sim_started = True
        print(f"[sim ] recording -> {sim_path}  state={info.get('state')}")

    started = time.time()
    saw_active = False
    idle_since: float | None = None
    reason = "condition met"
    capture_error: Exception | None = None
    sim_stop_resp: dict | None = None
    sim_stop_error: str | None = None

    def should_stop(now: float) -> bool:
        return args.duration is not None and now - started >= args.duration

    def idle_check(c: RdkCapture, now: float) -> bool:
        nonlocal saw_active, idle_since
        mode = c.current_mode()
        if mode is None:
            return False
        if mode != "IDLE":
            saw_active = True
            idle_since = None
            return False
        if not saw_active:
            return False
        if idle_since is None:
            idle_since = now
        return now - idle_since >= args.until_idle

    try:
        if cap is not None:
            cap.run(should_stop, idle_check=idle_check if args.until_idle is not None else None)
        else:
            while not should_stop(time.time()):
                time.sleep(0.1)
    except KeyboardInterrupt:
        reason = "Ctrl+C"
    except Exception as exc:
        capture_error = exc
        reason = f"error: {type(exc).__name__}: {exc}"
    finally:
        if sim is not None and sim_started:
            try:
                sim_stop_resp = sim.stop_record()
            except Exception as stop_exc:
                sim_stop_error = f"{type(stop_exc).__name__}: {stop_exc}"
                print(f"[sim ] ERROR stopping bridge recorder: {sim_stop_error}")

    stopped = time.time()
    print(f"[rec ] stopping ({reason}) after {stopped - started:.1f} s")

    if cap is not None:
        report["rdk"] = cap.save(rdk_path, meta={"robot_sn": args.robot_sn, "tag": args.tag})
    sim_ok = True
    if sim is not None:
        if sim_stop_error is not None:
            report["sim"] = {"state": "error", "saved_path": None, "error": sim_stop_error}
            sim_ok = False
        else:
            st0 = sim_stop_resp or {}
            print(f"[sim ] stopped: n={st0.get('n')} span={st0.get('wall_span_s')} s; waiting for file ...")
            st = wait_for_bridge_file(sim)
            report["sim"] = st
            print(f"[sim ] {st.get('state')} saved={st.get('saved_path')} error={st.get('error')}")
            sim_ok = (
                st.get("state") == "idle"
                and st.get("saved_path") is not None
                and st.get("error") is None
            )
            if not sim_ok and st.get("error") is None:
                print(
                    f"[sim ] FAIL: bridge save did not finish cleanly "
                    f"(state={st.get('state')}, saved_path={st.get('saved_path')})"
                )
            if sim_ok and sim_path.is_file():
                report["sim_stats"] = bridge_file_stats(sim_path)
                report["khz"] = write_1khz(sim_path, khz_path, target_hz=1000)
                k = report["khz"]
                print(
                    f"[1khz] n={k['n']} stride={k['stride']} sim_rate={k['sim_rate_hz']} Hz "
                    f"(sim_span={k['sim_span_s']} s) wall_rate={k['wall_rate_hz']} Hz events={st.get('n_events')}"
                )
                if not k.get("sim_rate_ok", False):
                    print("[1khz] WARNING: sim-clock rate is below 990 Hz")
                if args.require_wall_1khz and not k["wall_rate_ok"]:
                    print("[1khz] WARNING: wall-clock rate is below 990 Hz")

    if (
        "rdk" in report
        and report["rdk"].get("n", 0) > 0
        and "sim" in report
        and report["sim"].get("n")
        and sim_path.is_file()
    ):
        import numpy as np  # noqa: PLC0415

        with np.load(sim_path, allow_pickle=False) as z:
            if len(z["t_wall"]) > 0:
                sim_wall = (float(z["t_wall"][0]), float(z["t_wall"][-1]))
                r = report["rdk"]
                report["overlap_s"] = round(
                    min(sim_wall[1], r["last_t_wall"]) - max(sim_wall[0], r["first_t_wall"]),
                    3,
                )
                report["sim_wall"] = [round(v, 3) for v in sim_wall]
    if capture_error is not None:
        report["capture_error"] = f"{type(capture_error).__name__}: {capture_error}"
    stats_path.write_text(json.dumps(report, indent=2, ensure_ascii=False, default=str), encoding="utf-8")
    if cap is not None:
        s = report["rdk"]
        print(
            f"[rdk ] n={s['n']} rate={s['rate_hz']} Hz dt p50/p99/max="
            f"{s['dt_wall_ms']['p50']}/{s['dt_wall_ms']['p99']}/{s['dt_wall_ms']['max']} ms "
            f"over2ms={s['dt_wall_ms']['over_2ms']} backwards={s['backwards']} -> {rdk_path.name}"
        )
    if report.get("overlap_s") is not None:
        print(f"[rec ] channel overlap {report['overlap_s']} s; stats -> {stats_path.name}")
    if capture_error is not None:
        return 1
    if args.require_1khz and not report.get("khz", {}).get("sim_rate_ok", False):
        print("[check] FAIL: --require-1khz set but sim-clock rate is below 990 Hz")
        return 1
    if args.require_wall_1khz and not report.get("khz", {}).get("wall_rate_ok", False):
        print("[check] FAIL: --require-wall-1khz set but wall-clock rate is below 990 Hz")
        return 1
    return 0 if sim_ok else 1


if __name__ == "__main__":
    sys.exit(main())
