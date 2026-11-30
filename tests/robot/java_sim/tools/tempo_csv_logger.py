#!/usr/bin/env python3
"""
live Tempo tuning/diagnostic CSV logger.

Samples robot or simulation NetworkTables into a Google Sheets / Excel-compatible CSV.
Rows contain PID/gain values, pose, speed, tracking error, and wall/obstacle contact points.
the output file is replaced at startup; each sample is written and flushed as a new row.
the active auto name is recorded per row, allowing one session to cover several autos.

usage:
    python3 tempo_csv_logger.py [out.csv] [--server 127.0.0.1] [--hz 20] [--seconds N]

Needs `ntcore` (RobotPy):  pip install robotpy
"""
import argparse
import math
import struct
import sys
import time

import ntcore

RO = "/AdvantageKit/RealOutputs/"
COLS = [
    "t_s", "auto", "lap",
    # live PID / gains
    "simSteerKp", "simDriveKp", "simDriveKs",
    "lapMaxVel", "lapMaxAccel", "lapMaxCentripetal", "lapKpXY", "lapKdXY", "lapKpTheta",
    # motion
    "actualX", "actualY", "headingDeg", "actualSpeed_mps", "cmdSpeed_mps",
    # following error
    "trackErr_m", "trackErrMax_m", "trackErrMean_m", "nearestX", "nearestY",
    # contact
    "wallContact", "wallPen_m", "wallPenMax_m", "contactX", "contactY",
]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out", nargs="?", default="tempo_log.csv")
    ap.add_argument("--server", default="127.0.0.1")
    ap.add_argument("--hz", type=float, default=20.0)
    ap.add_argument("--seconds", type=float, default=0.0, help="0 = run until Ctrl-C")
    args = ap.parse_args()

    inst = ntcore.NetworkTableInstance.getDefault()
    inst.startClient4("tempo-csv-logger")
    inst.setServer(args.server)
    ntcore.MultiSubscriber(inst, ["/"])
    t0 = time.time()
    while not inst.isConnected() and time.time() - t0 < 15:
        time.sleep(0.2)
    if not inst.isConnected():
        print("ERROR: could not connect to NT at", args.server, file=sys.stderr)
        sys.exit(1)

    dbl = lambda p: inst.getTopic(p).genericSubscribe("double")
    raw = lambda p, t: inst.getTopic(p).genericSubscribe(t)
    subs = {
        "auto": raw("/SmartDashboard/Tempo Watch (sim loop)/active", "string"),
        "simSteerKp": dbl("/Tuning/Tuning/SimSteer/kP"),
        "simDriveKp": dbl("/Tuning/Tuning/SimDrive/kP"),
        "simDriveKs": dbl("/Tuning/Tuning/SimDrive/kS"),
        "lapMaxVel": dbl("/Tuning/Tuning/FieldLap/maxVel"),
        "lapMaxAccel": dbl("/Tuning/Tuning/FieldLap/maxAccel"),
        "lapMaxCentripetal": dbl("/Tuning/Tuning/FieldLap/maxCentripetal"),
        "lapKpXY": dbl("/Tuning/Tuning/FieldLap/followerKpXY"),
        "lapKdXY": dbl("/Tuning/Tuning/FieldLap/followerKdXY"),
        "lapKpTheta": dbl("/Tuning/Tuning/FieldLap/followerKpTheta"),
        "pose": raw(RO + "FieldSimulation/RobotPosition", "struct:Pose2d"),
        "cmd": raw(RO + "SwerveChassisSpeeds/Setpoints", "struct:ChassisSpeeds"),
        "te": dbl(RO + "TempoDiag/TrackingErrorM"),
        "teMax": dbl(RO + "TempoDiag/TrackingErrorMaxM"),
        "teMean": dbl(RO + "TempoDiag/TrackingErrorMeanM"),
        "near": raw(RO + "TempoDiag/NearestOnPath", "struct:Pose2d"),
        "pen": dbl(RO + "TempoDiag/WallPenetrationM"),
        "penMax": dbl(RO + "TempoDiag/WallPenetrationMaxM"),
        "contact": raw(RO + "TempoDiag/WallContact", "boolean"),
        "cpt": raw(RO + "TempoDiag/ContactPoint", "struct:Pose2d"),
    }

    def gd(k):
        v = subs[k].get()
        try:
            return round(v.getDouble(), 4) if v.isValid() else ""
        except Exception:
            return ""

    def gstr(k):
        v = subs[k].get()
        try:
            return v.getString() if v.isValid() else ""
        except Exception:
            return ""

    def gbool(k):
        v = subs[k].get()
        try:
            return 1 if (v.isValid() and v.getBoolean()) else 0
        except Exception:
            return 0

    def gpose(k):
        v = subs[k].get()
        try:
            b = v.getRaw() if v.isValid() else None
            return struct.unpack_from("<ddd", b, 0) if b and len(b) >= 24 else None
        except Exception:
            return None

    out = open(args.out, "w", buffering=1)  # line-buffered -> flushes each row
    out.write(",".join(COLS) + "\n")
    print("logging to", args.out, "(Ctrl-C to stop)")

    period = 1.0 / args.hz
    start = time.time()
    prev = None
    prev_t = start
    lap = 0
    armed = False
    START = (3.0, 0.70)
    try:
        while args.seconds == 0.0 or time.time() - start < args.seconds:
            now = time.time()
            pose = gpose("pose")
            ax = ay = ah = aspd = ""
            if pose:
                x, y, th = pose
                ax, ay, ah = round(x, 4), round(y, 4), round(math.degrees(th), 2)
                if prev is not None and now > prev_t:
                    aspd = round(math.hypot(x - prev[0], y - prev[1]) / (now - prev_t), 3)
                prev, prev_t = (x, y), now
                d = math.hypot(x - START[0], y - START[1])
                if d > 3:
                    armed = True
                if armed and d < 0.7:
                    lap += 1
                    armed = False
            cmd = gpose("cmd")  # ChassisSpeeds packs as 3 doubles (vx,vy,omega)
            cspd = round(math.hypot(cmd[0], cmd[1]), 3) if cmd else ""
            near = gpose("near")
            nx, ny = (round(near[0], 3), round(near[1], 3)) if near else ("", "")
            cpt = gpose("cpt")
            cx, cy = (round(cpt[0], 3), round(cpt[1], 3)) if cpt else ("", "")
            row = [
                round(now - start, 2), gstr("auto"), lap,
                gd("simSteerKp"), gd("simDriveKp"), gd("simDriveKs"),
                gd("lapMaxVel"), gd("lapMaxAccel"), gd("lapMaxCentripetal"),
                gd("lapKpXY"), gd("lapKdXY"), gd("lapKpTheta"),
                ax, ay, ah, aspd, cspd,
                gd("te"), gd("teMax"), gd("teMean"), nx, ny,
                gbool("contact"), gd("pen"), gd("penMax"), cx, cy,
            ]
            out.write(",".join(str(c) for c in row) + "\n")
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        out.close()
        print("done:", args.out)


if __name__ == "__main__":
    main()
