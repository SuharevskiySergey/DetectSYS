"""Read a rendered -BeholderProfile CSV. Use real-time -game, not fixed time or NullRHI."""
import argparse
import csv
import json
import math
from pathlib import Path


def summarize(path, start, end):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows or int(rows[-1]["result"]) < 0 or float(rows[-1]["x"]) < end:
        raise ValueError(f"{path}: road window incomplete")
    # Keep the entire interval between crossings. A waiting or handoff frame
    # still costs the player time, even when no leg is currently swinging.
    first = next(i for i, r in enumerate(rows) if float(r["x"]) > start)
    last = next(i for i, r in enumerate(rows) if float(r["x"]) >= end)
    rows = rows[first:last]
    seconds = [float(r["dt"]) for r in rows]
    if not all(math.isfinite(t) and t > 0 for t in seconds) or sum(seconds) < 1:
        raise ValueError(f"{path}: invalid or short timing window")
    # For each starting frame, include the first whole frame that reaches 1 s.
    elapsed = 0.
    left = 0
    worst = math.inf
    for right, dt in enumerate(seconds, 1):
        elapsed += dt
        while elapsed >= 1:
            worst = min(worst, (right-left)/elapsed)
            elapsed -= seconds[left]
            left += 1
    ordered = sorted(seconds)
    peak = seconds.index(ordered[-1])
    return {
        "file": path.name,
        "frames": len(rows),
        "mean_fps": round(len(rows)/sum(seconds), 2),
        "worst_second_fps": round(worst, 2),
        "p95_ms": round(1000*ordered[math.ceil(.95*len(rows))-1], 3),
        "peak_ms": round(1000*ordered[-1], 3),
        "peak_game_time": float(rows[peak]["time"]),
        "over_60hz_budget": sum(dt > 1/60 for dt in seconds),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profiles", nargs="+", type=Path)
    parser.add_argument("--start", type=float, default=3200.01)
    parser.add_argument("--end", type=float, default=7000.)
    args = parser.parse_args()
    if not args.start < args.end:
        parser.error("--end must be greater than --start")
    print(json.dumps([summarize(p, args.start, args.end) for p in args.profiles], indent=2))
