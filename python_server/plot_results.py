import csv
import glob
import math
import os
import sys
import matplotlib.pyplot as plt

# Arena dimensions (must match server.py)
ARENA_WIDTH_MM = 2000.0
ARENA_HEIGHT_MM = 1500.0

def get_target_csv() -> str:
    if len(sys.argv) > 1:
        return sys.argv[1]
    files = sorted(glob.glob("logs/run_*.csv"), key=os.path.getmtime)
    if not files:
        raise FileNotFoundError("No CSV logs found in logs/. Click 'REC CSV' on the dashboard first!")
    return files[-1]  # Automatically pick the most recent recording

def load_log(csv_path: str):
    bots = {}
    algo_name = "UNKNOWN"
    const_mode = "0"

    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        t0 = None
        for row in reader:
            ts = float(row["timestamp"])
            if t0 is None:
                t0 = ts
                algo_name = row["algo"]
                const_mode = "ON (6.6V Ref)" if row["const_speed"] == "1" else "OFF (Raw PWM)"

            bid = int(row["bot_id"])
            if bid not in bots:
                bots[bid] = {"t": [], "x": [], "y": [], "v": [], "speed_mms": [], "pwm_l": [], "pwm_r": []}

            b = bots[bid]
            dt = ts - t0
            x, y = float(row["x_mm"]), float(row["y_mm"])
            vb = float(row["v_batt"])

            # Compute instantaneous linear speed (mm/s) from position delta
            if len(b["t"]) > 0 and (dt - b["t"][-1]) > 0.005:
                dist = math.hypot(x - b["x"][-1], y - b["y"][-1])
                spd = dist / (dt - b["t"][-1])
            else:
                spd = 0.0

            b["t"].append(dt)
            b["x"].append(x)
            b["y"].append(y)
            b["v"].append(vb)
            b["speed_mms"].append(spd)
            b["pwm_l"].append(int(row["pwm_l"]))
            b["pwm_r"].append(int(row["pwm_r"]))

    return bots, algo_name, const_mode

def plot_benchmark(csv_path: str):
    bots, algo_name, const_mode = load_log(csv_path)
    colors = {10: "#0284c7", 11: "#9333ea", 12: "#eab308"}

    fig, axes = plt.subplots(1, 3, figsize=(16, 5))
    fig.suptitle(f"SwarmBot Run Analysis | Algo: {algo_name} | Constant Speed: {const_mode}", fontsize=13, fontweight="bold")

    # 1. Top-Down 2D Arena Trajectories
    ax1 = axes[0]
    ax1.set_title("2D Arena Trajectories (mm)")
    ax1.set_xlim(0, ARENA_WIDTH_MM)
    ax1.set_ylim(ARENA_HEIGHT_MM, 0)  # Match top-left (0,0) camera/dashboard coordinates
    ax1.set_xlabel("X Position (mm)")
    ax1.set_ylabel("Y Position (mm)")
    ax1.grid(True, linestyle="--", alpha=0.4)

    for bid, d in sorted(bots.items()):
        if not d["x"]:
            continue
        col = colors.get(bid, "#334155")
        ax1.plot(d["x"], d["y"], label=f"Bot {bid}", color=col, linewidth=2)
        ax1.scatter(d["x"][0], d["y"][0], color=col, marker="o", s=50)   # Start
        ax1.scatter(d["x"][-1], d["y"][-1], color=col, marker="X", s=80) # End
    ax1.legend()

    # 2. 2S Li-Ion Battery Voltage Over Time
    ax2 = axes[1]
    ax2.set_title("2S Li-Ion Pack Voltage (V)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Battery Voltage (V)")
    ax2.axhline(6.60, color="#ef4444", linestyle="--", linewidth=1, label="6.60V Ref Floor")
    ax2.grid(True, linestyle="--", alpha=0.4)

    for bid, d in sorted(bots.items()):
        if not d["t"]:
            continue
        col = colors.get(bid, "#334155")
        ax2.plot(d["t"], d["v"], label=f"Bot {bid} ({d['v'][-1]:.2f}V)", color=col, linewidth=2)
    ax2.legend()

    # 3. Smoothed Physical Speed Stability (mm/s)
    ax3 = axes[2]
    ax3.set_title("Measured Ground Speed (mm/s)")
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("Speed (mm/s)")
    ax3.grid(True, linestyle="--", alpha=0.4)

    for bid, d in sorted(bots.items()):
        if len(d["speed_mms"]) < 5:
            continue
        col = colors.get(bid, "#334155")
        # 5-sample moving average to smooth frame-to-frame camera quantization
        smooth_spd = [
            sum(d["speed_mms"][max(0, i - 2):i + 3]) / len(d["speed_mms"][max(0, i - 2):i + 3])
            for i in range(len(d["speed_mms"]))
        ]
        ax3.plot(d["t"], smooth_spd, label=f"Bot {bid}", color=col, linewidth=2)
    ax3.legend()

    plt.tight_layout()
    out_png = csv_path.replace(".csv", "_report.png")
    plt.savefig(out_png, dpi=200)
    print(f"Saved report chart -> {out_png}")
    plt.show()

if __name__ == "__main__":
    target = get_target_csv()
    print(f"Analyzing log: {target}")
    plot_benchmark(target)
