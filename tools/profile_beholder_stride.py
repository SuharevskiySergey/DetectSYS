"""Summarize elapsed game time in a saved Navigator trace, without starting UE."""

import argparse
import json
import math
from collections import Counter
from pathlib import Path


def phase(row):
    if row["phase"] != 3 or row["chosen"] < 0:
        return "other"
    return {
        0: "body_plan",
        1: "body_plan",
        2: "body_motion",
        3: "foot_motion",
        4: "foot_setup",
        5: "foot_plan",
        6: "foot_plan",
    }.get(row["balancePhase"], "other")


def summarize(path):
    trace = json.loads(path.read_text(encoding="utf-8"))
    rows = trace["rows"]
    if trace["errors"] or len(rows) < 2:
        raise ValueError(f"{path}: missing samples or observer errors")
    seconds = Counter()
    intervals = Counter()
    for start, end in zip(rows, rows[1:]):
        elapsed = end["time"] - start["time"]
        if not math.isfinite(elapsed) or elapsed < 0:
            raise ValueError(f"{path}: invalid game time")
        # Several simulation steps can share one observed frame. Attribute
        # the interval to its initial state, without inferring CPU time.
        key = phase(start)
        seconds[key] += elapsed
        intervals[key] += 1
    return {
        "trace": str(path),
        "result": trace["after"]["result"],
        "segments": trace["after"]["segments"],
        "observed_game_seconds": round(sum(seconds.values()), 3),
        "phase_game_seconds": {k: round(v, 3) for k, v in seconds.items()},
        "intervals": dict(intervals),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("traces", nargs="+", type=Path, metavar="*.trace.json")
    args = parser.parse_args()
    print(json.dumps([summarize(path) for path in args.traces], indent=2))
