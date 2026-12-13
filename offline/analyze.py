"""Read the three synthetic SetupMotor fixtures without opening any devices."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean

ROOT = Path(__file__).resolve().parents[1] / "simulink"


def numeric_rows(path, fields):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for i, row in enumerate(csv.DictReader(stream), 2):
            values = tuple(float(row[k]) for k in fields)
            if not all(map(math.isfinite, values)):
                raise ValueError(f"{path}:{i}: non-finite value")
            yield values


def gait(path):
    rows = list(numeric_rows(path, ["Time", "PositionRad", "VelocityRadPerSec",
                                    "TorqueNm", "AccelerationRadPerSec2"]))
    if len(rows) < 2:
        raise ValueError("Need at least two gait samples")
    t, pos, _, torque, _ = zip(*rows)
    steps = [b - a for a, b in zip(t, t[1:])]
    if min(steps) <= 0:
        raise ValueError("Timestamps must increase strictly")
    return dict(samples=len(t), duration_s=t[-1] - t[0],
                mean_step_ms=1000 * mean(steps), angle_rad=[min(pos), max(pos)],
                torque_nm=[min(torque), max(torque)])


def calibrate(path):
    pairs = list(numeric_rows(path, ["voltage_v", "torque_nm"]))
    if len({v for v, _ in pairs}) < 2:
        raise ValueError("Need two distinct voltages")
    x, y = zip(*pairs)
    mx, my = mean(x), mean(y)
    slope = sum((v-mx)*(t-my) for v, t in pairs) / sum((v-mx)**2 for v in x)
    bias = my - slope * mx
    rmse = math.sqrt(mean((t - (slope*v + bias))**2 for v, t in pairs))
    return dict(slope_nm_per_v=slope, bias_nm=bias, rmse_nm=rmse)


def sync(path):
    times = []
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        if not line.strip() or line.lstrip().startswith(";"):
            continue
        _, stamp, kind, ident, direction, dlc, *data = line.split()
        time = float(stamp)
        if kind != "DT" or not math.isfinite(time) or int(dlc) != len(data):
            raise ValueError("Invalid trace row")
        if int(ident, 16) == 0x80 and direction == "Tx":
            times.append(time)
    intervals = [b-a for a, b in zip(times, times[1:])]
    if not intervals or min(intervals) <= 0:
        raise ValueError("Need increasing SYNC timestamps")
    period = mean(intervals)
    return dict(frames=len(times), rate_hz=1000 / period,
                max_deviation_ms=max(abs(dt-period) for dt in intervals))


def report(root):
    return {"gait": gait(root / "testsetupData2_1ms.csv"),
            "calibration": calibrate(root / "calibration/synthetic_torquemeter.csv"),
            "sync": sync(root / "examples/synthetic_timing.trc")}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT)
    print(json.dumps(report(parser.parse_args().root), indent=2, allow_nan=False))
