#!/usr/bin/env python3
"""Calibrate manipulability normalization references from the task workspace.

    python3 scripts/calibrate_score_refs.py --samples 200000 --seed 1

Writes ``starter_kit/assembly/score_refs.json``. The same seed/model reproduces the file.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "starter_kit", ROOT / "starter_kit" / "sim_bridges"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from assembly.manipulability import DEFAULT_REFS_PATH, calibrate_refs  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--samples", type=int, default=200_000)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", type=Path, default=DEFAULT_REFS_PATH)
    ap.add_argument("--print", action="store_true", help="print the full JSON as well")
    args = ap.parse_args()
    refs = calibrate_refs(samples=args.samples, seed=args.seed, out_path=args.out)
    print(
        f"wrote {args.out.resolve()}  seed={args.seed}  "
        f"retained={refs['retained']}/{refs['samples']}"
    )
    print("p95:", json.dumps(refs["p95"], indent=2))
    if args.print:
        print(json.dumps(refs, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
