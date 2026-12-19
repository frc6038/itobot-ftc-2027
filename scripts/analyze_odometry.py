"""Replay ITOBOT_ODOMETRY without treating per-loop delta/dh as log intervals."""
import math
import re
import statistics
import sys

sessions = []
for line in open(sys.argv[1], encoding="utf-8"):
    if "raw=" not in line:
        continue
    row = dict(re.findall(r"(\w+)=(.*?)(?= \w+=|$)", line.strip()))
    for k in ("ns", "ms"):
        row[k] = int(row[k])
    for k in ("left", "right", "yaw", "yawRateRadS"):
        row[k] = float(row[k])
    for k in ("raw", "tps"):
        row[k] = list(map(float, row[k].split(",")))
    if not sessions or row["ms"] < sessions[-1][-1]["ms"]:
        sessions.append([])
    row["clean"] = not any(row[k] for k in ("warning", "inhibit", "fault"))
    row["valid"] = all(map(math.isfinite, [*row["raw"], *row["tps"], row["yaw"],
                                          row["left"], row["right"], row["yawRateRadS"]]))
    sessions[-1].append(row)

def center(values):
    return (values[0] + 2 * values[1] + values[2]) / 4

def elapsed(a, b):
    return (b["ns"] - a["ns"]) * 1e-9

rows = [r for session in sessions for r in session if r["valid"]]
print("sessions", list(map(len, sessions)), "finite", len(rows), "clean", sum(r["clean"] for r in rows))
print("peak tps", [max(abs(r["tps"][i]) for r in rows) for i in range(3)],
      "pair", max(abs(r["tps"][0]-r["tps"][2]) for r in rows),
      "yaw", max(abs(r["yawRateRadS"]) for r in rows))
turns = []
rates = []
low_duration = 0
for session in sessions:
    window = []
    low = 0
    for i, (a, b) in enumerate(zip(session, session[1:])):
        dt = elapsed(a, b)
        assert dt > 0
        if dt > .15 or not all(r["clean"] and r["valid"] for r in (a,b)):
            window.clear()
            low = 0
            continue
        dl, dr, rl = [y-x for x,y in zip(a["raw"], b["raw"])]
        dh = math.remainder(b["yaw"]-a["yaw"], 2*math.pi)
        rates.append((max(abs(dl),abs(dr),abs(rl))/dt, abs(dl-rl)/dt, abs(dh)/dt))
        if (all(r["event"] == "SAMPLE" and .18 <= abs(r["left"]) <= .22
                and r["left"] == r["right"] for r in (a, b)) and a["left"] * b["left"] > 0):
            low += dt
            low_duration = max(low_duration, low)
        else:
            low = 0
        # Non-overlapping five-interval windows under constant clockwise demand.
        if all(r["event"] == "SAMPLE" and r["left"] == 1 and r["right"] == -1
               for r in (a, b)) and dh/dt < -3:
            window.append((dr-(dl+rl)/2, dh))
            if len(window) == 5:
                turns.append(sum(x for x, _ in window)/sum(y for _, y in window))
                window.clear()
        else:
            window.clear()
        # STOP itself is the reference. Reject rotation, noise and interrupted coasts.
        if a["event"] == "STOP" and abs(center(a["tps"])) >= 500 and abs(a["yawRateRadS"]) < .1:
            prev = a
            for end in session[i+1:]:
                if elapsed(prev, end) > .15 or not end["clean"] or not end["valid"] or end["left"] or end["right"]:
                    break
                prev = end
                if max(map(abs,end["tps"])) <= 40:
                    v = abs(center(a["tps"]))
                    dist = abs(center(end["raw"])-center(a["raw"]))
                    print("stop",a["ms"],v,dist,elapsed(a,end),v*v/(2*dist) if dist else 0)
                    break
print("longest near .20 straight command (s)", low_duration)
print("raw peaks",list(map(max,zip(*rates))))
print("CW ticks/rad", [round(t, 1) for t in turns], "median", statistics.median(turns))
print("IMU discontinuities", sum("IMU discontinuity" in r["fault"] for s in sessions for r in s))
