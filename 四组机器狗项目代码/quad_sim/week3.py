"""Week 3 left-front leg experiment. Run: python -m quad_sim.week3."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

from .gait import STANCE_CENTERS, standing_angles
from .kinematics import forward_leg, inverse_leg

LEG = "left_front"
T, DUTY, S, H = 1.0, 0.65, 30.0, 20.0
DT_MS = 20
CENTER = np.array(STANCE_CENTERS[LEG])
# Edge slope ensures matching X velocity at the support/swing transitions.
X_SLOPE = -S * (1 - DUTY) / DUTY
CONTROL_XZ = np.array([
    [-S/2, 0], [-S/2 + X_SLOPE/4, 0], [0, 8*H/3],
    [S/2 - X_SLOPE/4, 0], [S/2, 0],
]) + CENTER[[0, 2]]


def foot_target(t):
    phase = (t / T) % 1.0
    if phase < DUTY:
        return CENTER + [S * (0.5 - phase / DUTY), 0, 0]
    u = (phase - DUTY) / (1 - DUTY)
    weights = [math.comb(4, i) * u**i * (1 - u)**(4 - i) for i in range(5)]
    x, z = np.array(weights) @ CONTROL_XZ
    return np.array([x, CENTER[1], z])


def solve_cycle(times):
    seed = standing_angles(LEG)
    q = []
    for t in times:
        seed = inverse_leg(LEG, foot_target(t), initial=seed)
        q.append(seed)
    angles = np.array(q)
    simulated = np.array([forward_leg(LEG, row).foot for row in angles])
    return np.degrees(angles), simulated


def load_measurements(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        data = np.array([
            [float(row[name]) for name in ("t_s", "x_mm", "z_mm")]
            for row in csv.DictReader(stream)
        ])
    if (data.ndim != 2 or len(data) < 2 or not np.isfinite(data).all()
            or np.any(np.diff(data[:, 0]) <= 0) or data[0, 0] < 0 or data[-1, 0] > T):
        raise ValueError("Measurement times must increase within [0, T]; use at least two points.")
    return data


def plot_results(out, times, angles, measured):
    chinese = Path("C:/Windows/Fonts/simhei.ttf")
    if chinese.is_file():
        font_manager.fontManager.addfont(str(chinese))
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=str(chinese)).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(figsize=(8.0, 4.1), layout="constrained")
    for t, color, label in [(np.linspace(0, DUTY*T, 201), "#245e91", "支撑相 · 匀速直线"),
                            (np.linspace(DUTY*T, T, 201), "#cc582c", "摆动相 · 四阶贝塞尔")]:
        points = np.array([foot_target(value) for value in t])
        ax.plot(points[:, 0], points[:, 2], lw=2.4, color=color, label=label)
    for t, label, offset in [
        (0, "起点 / 落足点", (-6, -14)),
        (DUTY*T, "离地起点", (6, -14)),
        ((1+DUTY)*T/2, "最高点", (5, 9)),
    ]:
        x, _, z = foot_target(t)
        ax.scatter(x, z, color="#152f43", zorder=4)
        ax.annotate(label, (x, z), xytext=offset, textcoords="offset points",
                    ha="center", fontsize=10)
    if measured is not None:
        ax.plot(measured[:, 1], measured[:, 2], ".--", color="#0b8767", label="实测轨迹")
    ax.set(xlabel="X 前向 / mm", ylabel="Z 向上 / mm")
    ax.margins(x=0.30, y=0.34)
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(alpha=.2)
    ax.legend(loc="upper left", fontsize=9)
    fig.savefig(out / ("实测轨迹对比.png" if measured is not None else "足端轨迹.png"), dpi=220)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(8.0, 3.4), layout="constrained")
    ax.axvspan(DUTY*T, T, color="#f8e7dc", label="摆动相")
    ax.plot(times, angles)
    ax.legend(["摆动相", "肩横摆", "髋俯仰", "膝俯仰"], ncol=4, loc="best", fontsize=9)
    ax.set(xlabel="周期内时间 / s", ylabel="相对 CAD 零位 / °", xlim=(0,T))
    ax.grid(alpha=.2)
    fig.savefig(out / "关节角曲线.png", dpi=220)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path("output/week3"))
    parser.add_argument("--measured", type=Path, help="CSV columns: t_s,x_mm,z_mm")
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)

    times = np.linspace(0, T, 201)
    desired = np.array([foot_target(t) for t in times])
    angles, simulated = solve_cycle(times)
    residual = np.linalg.norm(simulated - desired, axis=1)
    if np.max(residual) > 1e-4 or not np.allclose(angles[0], angles[-1], atol=1e-5):
        raise RuntimeError("Cycle failed the FK residual or angle closure check.")
    with (out / "仿真轨迹与关节角.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(["t_s", "phase", "x_mm", "y_mm", "z_mm",
                         "q1_deg", "q2_deg", "q3_deg",
                         "fk_x_mm", "fk_y_mm", "fk_z_mm", "fk_error_mm"])
        for t, p, q, p_sim, err in zip(times, desired, angles, simulated, residual):
            phase = "cycle_end" if t == T else "support" if t < DUTY*T else "swing"
            writer.writerow([f"{t:.4f}", phase, *[f"{x:.9f}" for x in (*p, *q, *p_sim, err)]])

    control_times = np.arange(0, round(T * 1000), DT_MS) / 1000
    control_angles, _ = solve_cycle(control_times)
    sketch_dir = out / "Week3SingleLeg"
    sketch_dir.mkdir(exist_ok=True)
    rows = "\n".join("    {" + ", ".join(f"{q:.6f}f" for q in row) + "}," for row in control_angles)
    (sketch_dir / "trajectory.h").write_text(
        "#pragma once\n\n"
        f"constexpr unsigned long SAMPLE_MS = {DT_MS};\n"
        "constexpr float MODEL_ANGLES_DEG[][3] = {\n"
        f"{rows}\n}};\n", encoding="ascii",
    )

    measured = load_measurements(args.measured) if args.measured else None
    plot_results(out, times, angles, measured)
    if measured is not None:
        reference = np.array([foot_target(t)[[0, 2]] for t in measured[:, 0]])
        errors = np.linalg.norm(measured[:, 1:3] - reference, axis=1)
        np.savetxt(out / "实测误差.csv", np.column_stack([measured, reference, errors]),
                   delimiter=",", header="t_s,x_meas_mm,z_meas_mm,x_design_mm,z_design_mm,error_mm",
                   comments="", fmt="%.6f")
        print(f"Measured RMSE {np.sqrt(np.mean(errors**2)):.3f} mm; max {max(errors):.3f} mm")
    print(f"{len(times)} simulation points, {len(control_times)} command frames.")
    print(f"Maximum FK residual: {max(residual):.3e} mm")
    print("Joint minimum (deg):", angles.min(axis=0))
    print("Joint maximum (deg):", angles.max(axis=0))
    print("Peak sampled speed (deg/s):", np.max(np.abs(np.gradient(angles, times, axis=0)), axis=0))


if __name__ == "__main__":
    main()

