import csv
import math
import statistics
import time
from pathlib import Path

import serial
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

PORT = "COM9"
BAUD = 115200
OUT_DIR = Path(__file__).resolve().parent.parent / "results"
OUT_DIR.mkdir(parents=True, exist_ok=True)
CSV_PATH = OUT_DIR / "hil_log.csv"
PNG_PATH = OUT_DIR / "hil_results.png"


def shade_state(ax, rows, target_state, color, alpha=0.14):
    start = None
    for r in rows:
        if r["state"] == target_state and start is None:
            start = r["t_s"]
        elif r["state"] != target_state and start is not None:
            ax.axvspan(start, r["t_s"], color=color, alpha=alpha, lw=0)
            start = None
    if start is not None:
        ax.axvspan(start, rows[-1]["t_s"], color=color, alpha=alpha, lw=0)


def main():
    rows = []
    ser = serial.Serial(PORT, BAUD, timeout=0.05)
    time.sleep(2.0)  # Let ESP32 finish booting after serial open
    ser.reset_input_buffer()

    print(f"{'t(s)':>5} | {'vF':>5} {'vR':>5} | {'Req':>4} -> {'Out':>4} | {'Slip':>6} | {'State':<8} | {'RTT(ms)':>7} | EFLG")
    print("-" * 74)

    try:
        for i in range(120):
            t_sim = round(i * 0.1, 1)
            # 0-2s: launch <5 km/h | 2-5s: grip | 5-9s: wheelspin | 9-12s: recovery
            if i < 20:
                vf, vr, thr = round(0.2 * i, 1), round(0.2 * i + 1.0, 1), 100
            elif i < 50:
                vf, vr, thr = 80.0, 82.0, 100
            elif i < 90:
                vf, vr, thr = 80.0, round(85.0 + (i - 50) * 0.7, 1), 100
            else:
                vf, vr, thr = 80.0, round(max(82.0, 112.0 - (i - 90) * 1.5), 1), 100

            seq = i % 256
            t_send = time.perf_counter()
            ser.write(f"{vf:.1f},{vr:.1f},{thr},{seq}\n".encode("ascii"))

            reply = None
            deadline = t_send + 0.08
            while time.perf_counter() < deadline:
                raw = ser.readline().decode("ascii", errors="ignore").strip()
                if raw.startswith("R,"):
                    parts = raw.split(",")
                    if len(parts) == 6:
                        try:
                            if int(parts[1]) == seq:
                                reply = parts
                                break
                        except ValueError:
                            continue

            rtt_ms = (time.perf_counter() - t_send) * 1000.0
            if reply:
                out_pct = int(reply[2])
                slip_pct = float(reply[3])
                flags = int(reply[4])
                eflg = int(reply[5])
                state = "TC CUT" if (flags & 1) else ("LOW SPD" if (flags & 2) else "OK")
                print(f"{t_sim:5.1f} | {vf:5.1f} {vr:5.1f} | {thr:3d}% -> {out_pct:3d}% | {slip_pct:5.1f}% | {state:<8} | {rtt_ms:7.2f} | {eflg}")
                rows.append({
                    "t_s": t_sim,
                    "seq": seq,
                    "v_front_kmh": vf,
                    "v_rear_kmh": vr,
                    "throttle_req_pct": thr,
                    "torque_out_pct": out_pct,
                    "slip_pct": slip_pct,
                    "flags": flags,
                    "state": state,
                    "rtt_ms": round(rtt_ms, 2),
                    "eflg": eflg,
                })
            else:
                print(f"{t_sim:5.1f} | {vf:5.1f} {vr:5.1f} | TIMEOUT (no 0x200 reply)")
                rows.append({
                    "t_s": t_sim,
                    "seq": seq,
                    "v_front_kmh": vf,
                    "v_rear_kmh": vr,
                    "throttle_req_pct": thr,
                    "torque_out_pct": "",
                    "slip_pct": "",
                    "flags": "",
                    "state": "TIMEOUT",
                    "rtt_ms": "",
                    "eflg": "",
                })

            remaining = 0.1 - (time.perf_counter() - t_send)
            if remaining > 0:
                time.sleep(remaining)
    finally:
        ser.close()

    # Save CSV log
    fieldnames = [
        "t_s", "seq", "v_front_kmh", "v_rear_kmh", "throttle_req_pct",
        "torque_out_pct", "slip_pct", "flags", "state", "rtt_ms", "eflg",
    ]
    with CSV_PATH.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    ok_rows = [r for r in rows if r["state"] != "TIMEOUT"]
    timeouts = len(rows) - len(ok_rows)
    if not ok_rows:
        print(f"\nNo valid 0x200 replies received. CSV saved to {CSV_PATH}")
        return

    rtts = [r["rtt_ms"] for r in ok_rows]
    eflg_max = max(r["eflg"] for r in ok_rows)
    stats_line = (
        f"Frames: {len(ok_rows)}/{len(rows)} | Timeouts: {timeouts} | "
        f"Max EFLG: {eflg_max} | "
        f"RTT min/avg/max: {min(rtts):.2f} / {statistics.mean(rtts):.2f} / {max(rtts):.2f} ms"
    )
    print("\n" + stats_line)
    print(f"Saved CSV  -> {CSV_PATH}")

    # Plot two-panel figure
    ts = [r["t_s"] for r in rows]
    vf_list = [r["v_front_kmh"] for r in rows]
    vr_list = [r["v_rear_kmh"] for r in rows]
    slip_list = [r["slip_pct"] if r["slip_pct"] != "" else math.nan for r in rows]
    req_list = [r["throttle_req_pct"] for r in rows]
    out_list = [r["torque_out_pct"] if r["torque_out_pct"] != "" else math.nan for r in rows]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.8), sharex=True, dpi=200)
    fig.patch.set_facecolor("white")

    for ax in (ax1, ax2):
        shade_state(ax, rows, "LOW SPD", "#64748b", 0.14)
        shade_state(ax, rows, "TC CUT", "#ef4444", 0.13)
        ax.grid(True, linestyle="--", alpha=0.4, linewidth=0.7)

    # Panel 1: Wheel speeds (left axis) + Slip % (right axis)
    l1, = ax1.plot(ts, vf_list, color="#2563eb", linewidth=2.0, label="Front speed (vF)")
    l2, = ax1.plot(ts, vr_list, color="#f97316", linewidth=2.0, label="Rear speed (vR)")
    ax1.set_ylabel("Wheel Speed (km/h)", fontsize=10, fontweight="bold")
    ax1.set_ylim(-5, 148)

    ax1_r = ax1.twinx()
    l3, = ax1_r.plot(ts, slip_list, color="#dc2626", linewidth=1.8, linestyle="-.", label="Slip (%)")
    l4 = ax1_r.axhline(12.0, color="#b91c1c", linestyle=":", linewidth=1.2, label="TC threshold (12%)")
    ax1_r.set_ylabel("Wheel Slip (%)", fontsize=10, fontweight="bold", color="#b91c1c")
    ax1_r.tick_params(axis="y", labelcolor="#b91c1c")
    ax1_r.set_ylim(-2, 54)

    lines_1 = [l1, l2, l3, l4]
    ax1.legend(lines_1, [l.get_label() for l in lines_1], loc="upper left", fontsize=8.5, frameon=True)
    ax1.set_title("CAN Bus (500 kbps) HIL Torque Limiter — Synthetic Wheel-Slip Test", fontsize=12, fontweight="bold", pad=10)

    # Panel 2: Requested vs Approved Torque
    ax2.plot(ts, req_list, color="#475569", linewidth=1.8, linestyle="--", label="Requested throttle (%)")
    ax2.plot(ts, out_list, color="#059669", linewidth=2.3, label="ECU approved torque (%)")
    ax2.fill_between(
        ts, out_list, req_list,
        where=[not math.isnan(o) and o < q for o, q in zip(out_list, req_list)],
        color="#ef4444", alpha=0.18, interpolate=True, label="Torque cut",
    )
    ax2.set_xlabel("Test Time (s)", fontsize=10, fontweight="bold")
    ax2.set_ylabel("Torque / Throttle (%)", fontsize=10, fontweight="bold")
    ax2.set_ylim(0, 114)
    ax2.set_xlim(0, 11.9)

    low_patch = mpatches.Patch(color="#64748b", alpha=0.22, label="LOW SPD inhibit (<5 km/h)")
    tc_patch = mpatches.Patch(color="#ef4444", alpha=0.20, label="TC CUT active")
    h2, lbl2 = ax2.get_legend_handles_labels()
    ax2.legend(
        h2 + [low_patch, tc_patch],
        lbl2 + [low_patch.get_label(), tc_patch.get_label()],
        loc="lower left", fontsize=8.2, frameon=True, ncol=2,
    )

    fig.text(
        0.5, 0.012, stats_line, ha="center", va="bottom", fontsize=8.8,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#f8fafc", edgecolor="#cbd5e1"),
    )
    fig.tight_layout(rect=[0, 0.055, 1, 1])
    fig.savefig(PNG_PATH, dpi=200)
    plt.close(fig)
    print(f"Saved Plot -> {PNG_PATH}")


if __name__ == "__main__":
    main()
