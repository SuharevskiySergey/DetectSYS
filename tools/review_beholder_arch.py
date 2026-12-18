"""Review sampled JoinedRoad PIE data, including contact drift during joined lifts."""
import argparse
import json
import math
from pathlib import Path


def review(path):
    receipt = json.loads(path.read_text())
    if not receipt.get("passed") or receipt["finalPIE"]:
        raise ValueError("Incomplete run")
    rows = receipt["samples"]
    joined = 0
    max_drift = max_load_error = 0.
    for before, row in zip(rows, rows[1:]):
        if not any(row["join"]):
            continue
        slot = row["foot"]
        supports = {0, 2, 4, 6} - {slot}
        if (row["bp"] != 2 or slot not in (0, 2, 4, 6) or
                not 0 < row["join"][slot] < row["cur"] <= 32 or
                sum(bool(x) for x in row["join"]) != 1):
            raise ValueError("Invalid joined phase")
        loads = row["loads"]
        if (len(loads) != 8 or any(not math.isfinite(w) or w < 0 for w in loads)
                or abs(sum(loads)-1) > 1.e-6
                or {i for i, w in enumerate(loads) if w > 0} != supports):
            raise ValueError("Expected exactly three loaded lower limbs")
        for axis in (0, 1):
            center = sum(loads[i]*row["tips"][i][axis] for i in supports)
            error = abs(center-row["shell"][axis])
            if not error < .002:
                raise ValueError("Unbalanced transfer")
            max_load_error = max(max_load_error, error)
        if not (before["bp"] == 2 and before["foot"] == slot and before["cur"] < row["cur"]):
            continue
        if math.dist(row["center"], before["center"]) < 1.e-6:
            continue
        if row["legs"][slot//2][4] <= before["legs"][slot//2][4] + 1.e-6:
            continue
        for i in supports:
            drift = math.dist(row["tips"][i], before["tips"][i])
            if not drift < .001:
                raise ValueError(f"Support {i} drifted {drift} cm")
            max_drift = max(max_drift, drift)
        joined += 1
    if not joined:
        raise ValueError("No sampled joint body and foot motion")
    return dict(overlapIntervals=joined, maxDriftCm=max_drift, maxLoadErrorCm=max_load_error,
                segments=rows[-1]["segments"], finalX=rows[-1]["x"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("receipt", type=Path)
    print(json.dumps(review(parser.parse_args().receipt)))
