"""Run the placed UE 5.9 demo in a separate rendered game process and summarize its frame CSV."""
import argparse
import csv
import math
from pathlib import Path
import statistics
import subprocess
import uuid


def cruise_windows(rows):
    """Use complete cycles between two successive touchdown boundaries.

    Include the planning delay at each boundary and don't mix the local
    search, a mode change or a partial cycle into a steady-state window.
    """
    starts = [r for a, r in zip(rows, rows[1:]) if r["segments"] == a["segments"]+1]
    windows = []
    for a, b in zip(starts, starts[1:]):
        if (a["surface"] != 0 or b["surface"] != 0 or a["pace"] != b["pace"]
                or a["serial"] != b["serial"]):
            continue
        if b["segments"] != a["segments"]+1 or b["time"] <= a["time"]:
            continue
        if windows and windows[-1][-1] is a:
            windows[-1].append(b)
        else:
            windows.append([a, b])
    for window in windows:
        if len(window) < 4:
            continue
        # Exclude entry (can include morphing into the telescoping shape).
        a, b = window[1], window[-1]
        dt = [r["dt"] for r in rows if a["time"] < r["time"] <= b["time"]]
        elapsed = b["time"]-a["time"]
        print("mode", int(a["pace"]), "complete cycles after entry", len(window)-2,
              "X", round(a["x"], 1), "to", round(b["x"], 1),
              "cm/s", round((b["x"]-a["x"])/elapsed, 2), "fps", round(len(dt)/elapsed, 2),
              "p95 ms", round(1000*sorted(dt)[math.ceil(.95*len(dt))-1], 2))


def report(path, hud=False):
    with path.open(encoding="utf-8-sig") as stream:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    print(path, rows[-1])
    if hud:
        # The optional PNG readback blocks rendering. Use the entire
        # pre-capture run, including mode changes, for gameplay timings.
        cutoff = next(r["time"] for r in rows if r["x"] >= 4700) + 24
        rows = [r for r in rows if r["time"] < cutoff]
        print("HUD capture excluded from gameplay timings at", round(cutoff, 4))
    active = [row for row in rows if row["gait"] == 1]
    if not active:
        raise RuntimeError("No gait samples")
    start = active[0]["time"]
    print("gait activated at game time (s)", round(start, 4))
    print("frames", len(active), "fps", 1 / statistics.mean(r["dt"] for r in active))
    print("frames over 60 Hz budget", sum(r["dt"] > 1/60 for r in active))
    motion = [(a, b) for a, b in zip(rows, rows[1:]) if b["time"] >= start and
              any(abs(b[k]-a[k]) > 1.e-6 for k in ("x", "y", "z"))]
    if motion:
        print("first displacement after gait (s)", round(motion[0][1]["time"]-start, 4))
        print("maximum gap between movements (s)", round(max(
            (b[1]["time"]-a[1]["time"] for a, b in zip(motion, motion[1:])), default=0.), 4))
        print("net forward cm/s including pauses", round(
            (rows[-1]["x"]-active[0]["x"])/(rows[-1]["time"]-start), 3))
    if "surface" in active[0] and "segments" in active[0]:
        cruise_windows(rows)
        drive = [r for r in active if r["surface"] >= 0 and r["x"] < 3600]
        if len(drive) > 1 and drive[-1]["time"] > drive[0]["time"]:
            print("initial road (x < 3600) net cm/s, fps, p95 ms",
                  round((drive[-1]["x"]-drive[0]["x"])/(drive[-1]["time"]-drive[0]["time"]), 3),
                  round(1/statistics.mean(r["dt"] for r in drive), 2),
                  round(sorted(r["dt"] for r in drive)[math.ceil(.95*len(drive))-1]*1000, 3))
    segments = []
    for r in active:
        if not segments or r.get("serial") != segments[-1][-1].get("serial") or r["orders"] < segments[-1][-1]["orders"]:
            segments.append([])
        segments[-1].append(r)
    if "join_start" in active[0]:
        joined = {(r["serial"], r["orders"]) for r in active
                  if r["phase"] == 2 and 0 < r["join_start"] < r["body"]}
        print("sampled overlapping transfers", len(joined))
    if len(segments) > 1:
        elapsed = rows[-1]["time"] - start
        distance = math.hypot(*(rows[-1][k]-active[0][k] for k in ("x", "y")))
        print("gait commands", len(segments), "net cm", round(distance, 3),
              "net cm/s including planning", round(distance/elapsed, 3))
    if any(r.get("surface", -1) > 0 for r in active):
        by_mode = {}
        for a, b in zip(rows, rows[1:]):
            # The final movement publishes cursor zero of the following
            # cycle; its distance and time belong to the outgoing pace.
            if a["surface"] >= 0 and a["gait"] == 1:
                by_mode.setdefault(int(a["pace"]), []).append((a, b))
        for mode, pairs in sorted(by_mode.items()):
            swings = [b for a, b in pairs if b["swing"] >= 0]
            distance = sum(math.dist([a[k] for k in "xyz"], [b[k] for k in "xyz"]) for a, b in pairs)
            print("mode", mode, "surface path cm/s", round(distance/sum(b["dt"] for a, b in pairs), 3),
                  "swing samples", len(swings), "slots", sorted({int(r["swing"]) for r in swings}))
    elif not any(r["pair"] for r in active):
        # The body cursor stays at 32 during swing. Only count actual advances.
        starts = {}
        plans = {}
        first = segments[0]
        for i, r in enumerate(first):
            step = int(r["orders"])
            plans.setdefault(step, r["time"])
            if r["body"] > 0 and (not i or r["body"] > active[i-1]["body"]):
                starts.setdefault(step, r["time"])
        print("completed feet -> time to next body motion (s)",
              {k: round(t-plans[k], 4) for k, t in starts.items()})
        if "cursor" in active[0]:
            swings = {}
            for r in first:
                if r["phase"] == 3 and r["cursor"] > 0:
                    swings.setdefault(int(r["orders"]), []).append(r)
            for k, swing in swings.items():
                end = starts.get(k+1)
                print("foot", int(swing[0]["foot"]), "last cursor", int(swing[-1]["cursor"]),
                      "last swing sample -> body (s)",
                      round(end-swing[-1]["time"], 4) if end is not None else "unobserved")
            print("first command forecast transitions accepted", int(first[-1]["forecast"]))
            if rows[-1]["result"] == 2:
                feet = [s[0]["foot"] for s in swings.values()]
                if sorted(feet) != [0, 2, 4, 6] or any(
                        r["foot"] != swing[0]["foot"] or not 1 <= r["cursor"] <= 96
                        for swing in swings.values() for r in swing):
                    raise RuntimeError("Expected one swing per lower socket in the placed demo")
        dx, dy = (rows[-1][k]-active[0][k] for k in ("x", "y"))
        length = math.hypot(dx, dy)
        if length:
            side = [((r["y"]-active[0]["y"])*dx-(r["x"]-active[0]["x"])*dy)/length
                    for r in active]
            print("side peak/travel (cm)", round(max(map(abs, side)), 3),
                  round(sum(abs(b-a) for a, b in zip(side, side[1:])), 3))
    moving = [r for r in active if r["executing"] and r["index"] > 0]
    if moving:
        print("first sampled pair motion (s)", round(moving[0]["time"]-start, 4))
        intervals = {}
        for row in moving:
            intervals.setdefault(int(row["orders"]), []).append(row["time"])
        spans = list(intervals.values())
        print("between pair motion samples (s)",
              [round(b[0]-a[-1], 4) for a, b in zip(spans, spans[1:])])
        body = next((r for r in active if r["body"] > 0), None)
        if body:
            print("last pair to body (s)", round(body["time"]-moving[-1]["time"], 4))
    for key in ("dt", "clock_ms", "plan_ms", "sweep_ms", "pose_ms", "skin_ms", "surface_ms"):
        if key not in active[0]:
            continue
        values = sorted(r[key] * (1000 if key == "dt" else 1) for r in active)
        print(key, "ms mean/p95/max", *(round(x, 3) for x in (
            statistics.mean(values), values[math.ceil(.95*len(values))-1], values[-1])))
    if not any(r.get("surface", -1) > 0 for r in active):
        last = None
        for row in active:
            state = (row["orders"], row["pair"], row["executing"], row["body"] > 0)
            if state != last:
                print(round(row["time"]-start, 3), "completed/pair/executing/body", *map(int, state))
                last = state
    if rows[-1]["result"] == 1 and rows[-1]["time"] >= 180:
        print("Profile time limit; route still active, completion unverified")
    elif rows[-1]["result"] == 1 and rows[-1]["x"] >= 4700 and "pace" in rows[-1]:
        print("Road profile stopped during navigation; post-corridor modes",
              sorted({int(r["pace"]) for r in active if r["x"] >= 4700}))
    elif rows[-1]["result"] != 2:
        raise RuntimeError("Demo did not complete")


def run(editor, project, nullrhi=False, keys=False, hud=False):
    saved = project.parent / "Saved"
    before = set(saved.glob("GaitProfile_*.csv"))
    log = saved / f"GameProfile_{uuid.uuid4().hex}.log"
    print("CPU only (-nullrhi)" if nullrhi else "Rendered 1280x720", log, flush=True)
    subprocess.run([str(editor), str(project), "/Game/ThirdPerson/Lvl_ThirdPerson", "-game",
                    "-windowed", "-ResX=1280", "-ResY=720", "-NoSplash", "-unattended",
                    "-NoP4", "-nosound", "-DisablePlugins=EngineWire,BeholderSupportTiming",
                    "-ModelContextProtocolPort=8074",
                    "-BeholderProfile", *(["-nullrhi"] if nullrhi else []),
                    *(["-BeholderProfileKeys"] if keys else []),
                    *(["-BeholderProfileHUD"] if hud else []),
                    f"-abslog={log}"], timeout=420, check=True)
    path, = set(saved.glob("GaitProfile_*.csv")) - before
    return path


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--csv", type=Path)
    mode.add_argument("--keys", action="store_true", help="Simulate Ctrl+1,2,3,4,0 after X=4700 in the standalone game.")
    mode.add_argument("--nullrhi", action="store_true",
                      help="Run without rendering to isolate simulation cost. Not a visual FPS test.")
    parser.add_argument("--editor", type=Path, default=Path(
        "C:/Program Files/Epic Games/UE_5.9/Engine/Binaries/Win64/UnrealEditor.exe"))
    parser.add_argument("--hud", action="store_true", help="Capture one HUD screenshot after the key sequence.")
    args = parser.parse_args()
    if args.hud and not (args.keys or args.csv):
        parser.error("--hud requires --keys or a CSV recorded with --keys --hud")
    path = args.csv or run(args.editor, Path("Detectsystemp.uproject").resolve(), args.nullrhi, args.keys, args.hud)
    report(path, args.hud)
    if args.keys:
        with path.open(encoding="utf-8-sig") as stream:
            changes = []
            for row in csv.DictReader(stream):
                if float(row["x"]) < 4700:
                    continue
                request = int(row["requested"])
                if not changes or changes[-1] != request:
                    changes.append(request)
            if changes != [0, 1, 2, 3, 4, 0]:
                raise RuntimeError(f"Unexpected input sequence: {changes}")
            print("Requested modes:", changes)
