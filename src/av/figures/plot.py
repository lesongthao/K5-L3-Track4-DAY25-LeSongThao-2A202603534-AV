"""Vẽ biểu đồ trình bày từ results/*.csv cho báo cáo Day 25 nhánh AV."""
from __future__ import annotations

import csv
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


AV_DIR = Path(__file__).resolve().parents[1]
RES_DIR = AV_DIR / "results"
FIG_DIR = Path(__file__).resolve().parent


def _is_true(val: str) -> bool:
    """Chuyển cờ boolean lưu dạng '0'/'1' hoặc 'True'/'False' trong CSV."""
    return val.strip().lower() in ("1", "true")


def _read_csv(name: str) -> List[Dict[str, str]]:
    """Đọc danh sách dòng từ tệp CSV trong results/."""
    with (RES_DIR / name).open(newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_delay_sweep() -> Path:
    """Vẽ CTE rms theo độ trễ actuator cho từng luật lái ở 3 mức tốc độ."""
    rows = _read_csv("delay_sweep.csv")
    speeds = [15.0, 23.0, 30.0]
    series_spec: List[Tuple[str, str, str, str, str]] = [
        ("pure_pursuit", "0.0", "Pure Pursuit", "#1f77b4", "-"),
        ("stanley", "0.0", "Stanley", "#d62728", "-"),
        ("mpc", "0.0", "MPC (không bù trễ)", "#ff7f0e", "--"),
        ("mpc", "comp", "MPC (+bù trễ)", "#2ca02c", "-"),
    ]

    fig, axes = plt.subplots(1, 3, figsize=(12.5, 4.0), sharey=True, dpi=140)
    for ax, v in zip(axes, speeds):
        for kind, mode, label, color, ls in series_spec:
            pts = []
            for r in rows:
                if r["kind"] != kind or abs(float(r["v_set"]) - v) > 1e-6:
                    continue
                comp = float(r.get("comp_delay") or 0.0)
                if mode == "0.0" and comp > 0.0:
                    continue
                if mode == "comp" and comp <= 0.0:
                    continue
                pts.append((float(r["delay"]), float(r["cte_rms"]), _is_true(r["completed"])))
            pts.sort(key=lambda x: x[0])
            if not pts:
                continue
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            ax.plot(xs, ys, linestyle=ls, color=color, linewidth=1.8, label=label)
            for x, y, ok in pts:
                if ok:
                    ax.scatter([x], [y], color=color, marker="o", s=38, zorder=4)
                else:
                    ax.scatter([x], [y], color=color, marker="x", s=65, linewidths=2.0, zorder=5)

        ax.set_title(f"Tốc độ v = {int(v)} m/s", fontsize=11, fontweight="bold")
        ax.set_xlabel("Độ trễ actuator τ (s)")
        ax.set_xticks([0.0, 0.1, 0.2, 0.3])
        ax.grid(True, linestyle=":", alpha=0.6)

    axes[0].set_ylabel("Sai số ngang CTE rms (m)")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=4, frameon=True, bbox_to_anchor=(0.5, -0.02))
    fig.suptitle("TN A · Ảnh hưởng của trễ actuator tới CTE rms (● hoàn thành, × lệch đường)", fontsize=12, fontweight="bold")
    fig.tight_layout(rect=(0.0, 0.08, 1.0, 0.94))

    out = FIG_DIR / "delay_sweep_cte.png"
    fig.savefig(out, dpi=140, bbox_inches="tight")
    plt.close(fig)
    return out


def plot_eval_safety() -> Path:
    """So sánh Controller gốc và Controller + Safety Filter trên 4 seed eval."""
    rows = _read_csv("eval.csv")
    delays = [0.0, 0.1, 0.2, 0.3]

    def agg(safety_on: bool) -> Tuple[List[float], List[float], List[float]]:
        comp_rates, ctes, jerks = [], [], []
        for d in delays:
            sub = [r for r in rows if abs(float(r["delay"]) - d) < 1e-6 and _is_true(r["safety"]) == safety_on]
            comp_rates.append(100.0 * sum(_is_true(r["completed"]) for r in sub) / max(len(sub), 1))
            ctes.append(float(np.median([float(r["cte_rms"]) for r in sub])))
            jerks.append(float(np.median([float(r["jerk_max_settled"]) for r in sub])))
        return comp_rates, ctes, jerks

    rate_base, cte_base, jerk_base = agg(False)
    rate_safe, cte_safe, jerk_safe = agg(True)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.0), dpi=140)
    x = np.arange(len(delays))
    w = 0.34

    ax1.bar(x - w / 2, cte_base, width=w, color="#d62728", alpha=0.85, label="Controller gốc")
    ax1.bar(x + w / 2, cte_safe, width=w, color="#2ca02c", alpha=0.85, label="Controller + Safety Filter")
    ax1.axhline(0.30, color="#333333", linestyle="--", linewidth=1.2, label="Ngưỡng CTE ≤ 0,30 m")
    for i, (rb, rs) in enumerate(zip(rate_base, rate_safe)):
        ax1.text(i - w / 2, cte_base[i] + 0.03, f"{int(rb)}%", ha="center", va="bottom", fontsize=8, color="#8c1515")
        ax1.text(i + w / 2, cte_safe[i] + 0.03, f"{int(rs)}%", ha="center", va="bottom", fontsize=8, color="#1a6b1a")
    ax1.set_xticks(x, [f"{d:.1f} s" for d in delays])
    ax1.set_xlabel("Độ trễ actuator τ (s)")
    ax1.set_ylabel("CTE rms trung vị (m)")
    ax1.set_title("CTE rms & tỉ lệ hoàn thành (4 seed eval)")
    ax1.set_ylim(0, max(cte_base + cte_safe) * 1.22)
    ax1.grid(True, axis="y", linestyle=":", alpha=0.6)
    ax1.legend(fontsize=8.5)

    ax2.plot(delays, jerk_base, "o-", color="#d62728", linewidth=2.0, label="Controller gốc")
    ax2.plot(delays, jerk_safe, "s-", color="#2ca02c", linewidth=2.0, label="Controller + Safety Filter")
    ax2.axhline(8.0, color="#333333", linestyle="--", linewidth=1.2, label="Ngưỡng jerk ≤ 8 m/s³")
    ax2.set_yscale("log")
    ax2.set_xticks(delays, [f"{d:.1f} s" for d in delays])
    ax2.set_xlabel("Độ trễ actuator τ (s)")
    ax2.set_ylabel("jerk_max_settled trung vị (m/s³, thang log)")
    ax2.set_title("Độ êm (jerk_max_settled) theo độ trễ")
    ax2.grid(True, which="both", linestyle=":", alpha=0.6)
    ax2.legend(fontsize=8.5)

    fig.suptitle("TN B · So sánh Controller gốc và Controller + Safety Filter (k_lat=2,5; k_soft=1,0)", fontsize=11.5, fontweight="bold")
    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.94))

    out = FIG_DIR / "eval_safety_comparison.png"
    fig.savefig(out, dpi=140, bbox_inches="tight")
    plt.close(fig)
    return out


def main() -> None:
    """Sinh toàn bộ biểu đồ từ results/*.csv."""
    for path in (plot_delay_sweep(), plot_eval_safety()):
        size_kb = path.stat().st_size / 1024.0
        print(f"Đã lưu {path.name} ({size_kb:.1f} KB)")


if __name__ == "__main__":
    main()
