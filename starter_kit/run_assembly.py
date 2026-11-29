#!/usr/bin/env python3
import argparse
import json
import logging
import time
from pathlib import Path

import numpy as np

from assembly import stages
from assembly.session import Session, StageError

STAGES = ["prepare", "grasp", "carry", "locate", "insert", "release"]
ROOT = Path(__file__).resolve().parent


def setup_logging() -> Path:
    log_dir = ROOT / "logs"
    log_dir.mkdir(exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    path = log_dir / ("assembly_%s.log" % stamp)
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
        handlers=[logging.StreamHandler(), logging.FileHandler(path)],
    )
    return path


def run(session: Session, until: str, attempts: int) -> dict:
    results = {}
    log = logging.getLogger("assembly")

    def stage(name, func, *args):
        log.info("===== stage %s =====", name)
        started = time.time()
        session.mark_stage("stage:%s:start" % name)
        try:
            results[name] = func(session, *args)
        except Exception:
            session.mark_stage("stage:%s:error" % name)
            raise
        results[name]["wall_s"] = round(time.time() - started, 1)
        session.mark_stage("stage:%s:done" % name)
        log.info("stage %s done: %s", name, results[name])

    for name in ("prepare", "grasp", "carry"):
        stage(name, getattr(stages, name))
        if until == name:
            return results
    for attempt in range(1, attempts + 1):
        try:
            stage("locate", stages.locate_nut)
            if until == "locate":
                return results
            stage("insert", stages.insert, np.array(results["locate"]["center"]))
            break
        except StageError as exc:
            log.error("attempt %d failed: %s", attempt, exc)
            results["attempt_%d_error" % attempt] = str(exc)
            if attempt == attempts:
                raise
            session.retreat_up()
            stages.rehover(session)
    if until == "insert":
        return results
    stage(
        "release",
        stages.release,
        results["carry"]["fz_loaded"],
        results["carry"].get("fz_loaded_std"),
    )
    return results


def _safe_retreat_on_abort(session: Session, log: logging.Logger) -> bool:
    """Attempt retreat_up() after an abort only when the robot is connected and READY."""
    status_summary = session.safe_status_summary()
    log.info("robot state at abort: %s", status_summary)
    if not session.can_retreat():
        log.warning("skipping retreat_up: robot state unsafe/disconnected (%s)", status_summary)
        return False
    try:
        session.retreat_up()
        return True
    except Exception as exc:
        log.error("retreat after abort failed: %s", exc)
        return False


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("robot_sn")
    parser.add_argument("--until", choices=STAGES, default="release")
    parser.add_argument("--attempts", type=int, default=2)
    args = parser.parse_args()
    if args.attempts < 1:
        parser.error("--attempts must be >= 1")

    log_path = setup_logging()
    log = logging.getLogger("assembly")
    session = Session(args.robot_sn)
    results = {}
    try:
        session.connect()
        results = run(session, args.until, args.attempts)
        log.info("RESULT: %s", json.dumps(results, ensure_ascii=False))
    except Exception:
        log.exception("assembly aborted")
        _safe_retreat_on_abort(session, log)
        raise
    finally:
        session.shutdown()
        log.info("log written to %s", log_path)


if __name__ == "__main__":
    main()
