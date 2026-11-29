#!/usr/bin/env python3
"""Turn a recorded wrench envelope into a suggested ``MAX_CONTACT_WRENCH``.

Usage::

  cd starter_kit && python3 ../scripts/calibrate_wrench_envelope.py logs/envelope_YYYYmmdd_HHMMSS.json

``Session.shutdown()`` writes that file after a run. The script prints f_max / f_p99 /
m_max / m_p99 for every force-control phase, recommends ``max over phases(max(p99, f_max)) *
ENVELOPE_MARGIN`` per axis, and compares that with the ``MAX_CONTACT_WRENCH`` currently
in ``assembly/config.py``. A limit below ``max(p99, f_max) * ENVELOPE_MIN_MARGIN_OK`` would clip
normal contact: the script prints ``TOO TIGHT`` and exits with code 1. Every phase is
listed with the stage name it was recorded under (probe, insert, ...).

Exit codes: 0 = the limit leaves room, 1 = the limit is too tight, 2 = envelope unreadable.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections.abc import Iterable
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "starter_kit"
sys.path.insert(0, str(ROOT))

from assembly import config as C  # noqa: E402

AXES = ("fx", "fy", "fz", "mx", "my", "mz")
UNITS = ("N", "N", "N", "Nm", "Nm", "Nm")


def load_phases(path: Path) -> Iterable[dict]:
    data = json.loads(path.read_text(encoding="utf-8"))
    phases = data["phases"] if isinstance(data, dict) else data
    if not phases:
        raise ValueError("no force-control phase recorded")
    return phases


def fmt(values) -> str:
    return ", ".join("%.3f" % float(v) for v in values)


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("envelope_json", type=Path, help="logs/envelope_<stamp>.json")
    args = parser.parse_args()
    try:
        phases = load_phases(args.envelope_json)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print("cannot read the envelope %s: %s" % (args.envelope_json, exc))
        return 2

    print("wrench envelope %s: %d force-control phases, |wrench| per axis" % (args.envelope_json, len(phases)))
    print(
        "%-14s %4s %7s   %-24s %-24s %-26s %-26s"
        % ("stage", "no", "n", "f_max [N]", "f_p99 [N]", "m_max [Nm]", "m_p99 [Nm]")
    )
    for phase in phases:
        print(
            "%-14s %4d %7d   %-24s %-24s %-26s %-26s"
            % (
                phase.get("label") or "-",
                phase["index"],
                phase["n"],
                fmt(phase["f_max"]),
                fmt(phase["f_p99"]),
                fmt(phase["m_max"]),
                fmt(phase["m_p99"]),
            )
        )

    working = np.array([
        np.maximum(phase["f_p99"] + phase["m_p99"], phase["f_max"] + phase["m_max"])
        for phase in phases
    ], dtype=float)
    highest = working.max(axis=0)
    config = np.array(C.MAX_CONTACT_WRENCH, dtype=float)
    floor = highest * C.ENVELOPE_MIN_MARGIN_OK
    recommended = highest * C.ENVELOPE_MARGIN
    too_tight = config < floor

    print()
    print(
        "MAX_CONTACT_WRENCH in assembly/config.py against the highest max(p99, f_max) over all phases"
    )
    print("%-4s %-4s  %10s  %10s  %16s  %12s   verdict" % ("axis", "unit", "max(p99, f_max)", "config", "peak x %.1f" % C.ENVELOPE_MIN_MARGIN_OK, "recommended"))
    for index, axis in enumerate(AXES):
        print(
            "%-4s %-4s  %10.3f  %10.3f  %16.3f  %12.3f   %s"
            % (axis, UNITS[index], highest[index], config[index], floor[index], recommended[index], "TOO TIGHT" if too_tight[index] else "ok")
        )
    print("recommended = highest max(p99, f_max) x ENVELOPE_MARGIN (%.1f)" % C.ENVELOPE_MARGIN)
    print()
    print("MAX_CONTACT_WRENCH = [%s]" % ", ".join("%.1f" % value for value in recommended))
    if too_tight.any():
        print(
            "TOO TIGHT: the limit would clip normal contact on %s; "
            "paste the line above into assembly/config.py" % ", ".join(AXES[i] for i in np.flatnonzero(too_tight))
        )
        return 1
    print("MAX_CONTACT_WRENCH leaves at least %.1f x max(p99, f_max) on every axis" % C.ENVELOPE_MIN_MARGIN_OK)
    return 0


if __name__ == "__main__":
    sys.exit(main())
