import glob
import os
import re
import sys
from pathlib import Path
from typing import List, Tuple

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

LOADCELL_FILENAME_PATTERN = re.compile(r"^loadcell_\d{8}_\d{6}\.csv$", re.IGNORECASE)


def select_loadcell_file(search_dir: str = ".") -> Path:
    """Select a single loadcell_<datetime>.csv file (CLI arg, interactive prompt, or file dialog)."""
    if len(sys.argv) > 1:
        candidate = Path(sys.argv[1])
        if candidate.is_file():
            return candidate
        raise FileNotFoundError(f"Specified file not found: {candidate}")

    files = []
    for p_str in glob.glob(os.path.join(search_dir, "loadcell_*.csv")):
        p = Path(p_str)
        if p.is_file() and LOADCELL_FILENAME_PATTERN.match(p.name):
            files.append(p)
    files.sort(key=lambda p: (p.name, p.stat().st_mtime), reverse=True)

    if files:
        print("\nAvailable loadcell telemetry files:")
        for idx, f in enumerate(files, start=1):
            print(f"  [{idx}] {f.name}")
        print("  [g] Open file dialog")

        while True:
            choice = input("Select file number (or 'g' for dialog) [1]: ").strip().lower()
            if choice == "":
                return files[0]
            if choice == "g":
                break
            if choice.isdigit():
                i = int(choice)
                if 1 <= i <= len(files):
                    return files[i - 1]
            print("Invalid choice. Enter a valid number or 'g'.")

    try:
        import tkinter as tk
        from tkinter import filedialog

        root = tk.Tk()
        root.withdraw()
        chosen = filedialog.askopenfilename(
            title="Select loadcell_<datetime>.csv file",
            initialdir=search_dir,
            filetypes=[("Loadcell CSV files", "loadcell_*.csv"), ("CSV files", "*.csv")],
        )
        root.destroy()
        if chosen:
            return Path(chosen)
    except Exception:
        pass

    raise FileNotFoundError("No loadcell CSV file selected.")


def build_nine_increments() -> List[Tuple[float, float, float, float, float]]:
    """
    Define the 9 PWM increments from 6s to 23s:
      - 8 two-second increments: [6, 8), [8, 10), ..., [20, 22) for PWM 1200..1900 us
        (linear fit over [t0 + 0.2, t1])
      - 1 one-second interval: [22, 23) for PWM 2000 us
        (linear fit over [22.2, 23.0])
    Returns tuples of (t_start, t_end, fit_t_start, fit_t_end, pwm_us).
    """
    increments: List[Tuple[float, float, float, float, float]] = []
    for k in range(8):
        t0 = 6.0 + 2.0 * k
        t1 = t0 + 2.0
        pwm_us = 1200.0 + 100.0 * k
        increments.append((t0, t1, t0 + 0.2, t1, pwm_us))

    # 9th interval: 22s to 23s (2000 us held for 1s), fit from 22.2s to 23.0s
    increments.append((22.0, 23.0, 22.2, 23.0, 2000.0))
    return increments


def analyze_voltage_drop(df: pd.DataFrame) -> Tuple[float, pd.DataFrame, List[float], List[float]]:
    """
    Execute Steps 1-4 on telemetry DataFrame with columns:
    t, battery_voltage, battery_current, battery_power, esc_pwm_us, load_cell_kg.
    """
    required = ["t", "battery_voltage", "battery_current", "esc_pwm_us"]
    missing = [c for c in required if c not in df.columns]
    if missing:
        raise KeyError(f"Missing required columns: {missing}. Found: {list(df.columns)}")

    sub = df.apply(pd.to_numeric, errors="coerce").dropna(subset=required).copy()
    sub = sub.sort_values("t").reset_index(drop=True)

    # Step 3 baseline: average battery voltage over the first 6 seconds (t <= 6.0)
    first_6s = sub[sub["t"] <= 6.0]
    if first_6s.empty:
        raise ValueError("No data points found in the first 6 seconds (t <= 6.0).")
    v_start = float(first_6s["battery_voltage"].mean())

    increments = build_nine_increments()
    cum_depletion_loss = 0.0

    step_rows = []
    flat_step_t: List[float] = []
    flat_step_v: List[float] = []

    for step_idx, (t0, t1, f0, f1, expected_pwm) in enumerate(increments, start=1):
        fit_df = sub[(sub["t"] >= f0) & (sub["t"] <= f1)]
        if len(fit_df) < 2:
            raise ValueError(
                f"Insufficient data points ({len(fit_df)}) in fit window [{f0:.1f}s, {f1:.1f}s] for step {step_idx}."
            )

        # Step 1: linear fit V(t) = slope * t + intercept after skipping first 0.2s transient
        slope, intercept = np.polyfit(fit_df["t"].to_numpy(dtype=float), fit_df["battery_voltage"].to_numpy(dtype=float), 1)
        v_fit_t0 = float(slope * t0 + intercept)
        v_fit_t1 = float(slope * t1 + intercept)

        # Step 2: difference of intersections of start and end points with the linear fit
        fit_diff_end_minus_start = v_fit_t1 - v_fit_t0
        depletion_drop = v_fit_t0 - v_fit_t1  # positive when voltage decreases over [t0, t1]

        # Step 3: average voltage in the post-transient segment and cumulatively remove depletion
        v_raw_step = float(fit_df["battery_voltage"].mean())
        i_mean_step = float(fit_df["battery_current"].mean())
        pwm_mean_step = float(fit_df["esc_pwm_us"].mean())

        v_flat_step = v_raw_step + cum_depletion_loss

        # Step 4: current-draw-induced voltage drop relative to starting battery voltage
        v_drop_current_induced = v_start - v_flat_step

        step_rows.append(
            {
                "step": step_idx,
                "t_start": t0,
                "t_end": t1,
                "fit_start": f0,
                "fit_end": f1,
                "n_fit_pts": int(len(fit_df)),
                "pwm_cmd_us": expected_pwm,
                "pwm_mean_us": pwm_mean_step,
                "current_mean_A": i_mean_step,
                "slope_V_per_s": float(slope),
                "v_fit_t0": v_fit_t0,
                "v_fit_t1": v_fit_t1,
                "fit_diff_t1_minus_t0": fit_diff_end_minus_start,
                "depletion_drop_V": depletion_drop,
                "cum_depletion_prior_V": cum_depletion_loss,
                "v_raw_step_V": v_raw_step,
                "v_flat_step_V": v_flat_step,
                "v_drop_current_V": v_drop_current_induced,
            }
        )

        # Build dotted step segments across [t0, t1] for plotting on 6-23s
        flat_step_t.extend([t0, t1])
        flat_step_v.extend([v_flat_step, v_flat_step])

        # Accumulate depletion drop for subsequent steps
        cum_depletion_loss += depletion_drop

    return v_start, pd.DataFrame(step_rows), flat_step_t, flat_step_v


def plot_results(
    df: pd.DataFrame,
    v_start: float,
    results_df: pd.DataFrame,
    flat_step_t: List[float],
    flat_step_v: List[float],
    title_prefix: str = "",
) -> None:
    """
    1. Plot flattened descending steps (dotted) over 6-23s against raw voltage time history.
    2. Plot correlation between battery current and current-draw-induced voltage drop.
    3. Plot correlation between ESC PWM command and current-draw-induced voltage drop.
    """
    fig, axes = plt.subplots(1, 3, figsize=(16.5, 5.2))
    if title_prefix:
        fig.suptitle(title_prefix, fontsize=12, fontweight="bold")

    # Panel 1: Raw voltage vs. depletion-removed flattened descending steps (6s - 23s)
    ax1 = axes[0]
    mask_6_23 = (df["t"] >= 6.0) & (df["t"] <= 23.0)
    ax1.plot(
        df.loc[mask_6_23, "t"],
        df.loc[mask_6_23, "battery_voltage"],
        color="tab:blue",
        linewidth=1.6,
        label="Raw Bus Voltage (V)",
    )
    ax1.plot(
        flat_step_t,
        flat_step_v,
        color="tab:orange",
        linestyle=":",
        marker="o",
        markersize=4,
        linewidth=2.2,
        label="Flattened Steps (Depletion Removed)",
    )
    ax1.axhline(
        v_start,
        color="dimgray",
        linestyle="--",
        linewidth=1.1,
        label=f"Start Voltage (0–6s): {v_start:.3f} V",
    )
    ax1.set_xlim(6.0, 23.0)
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Voltage (V)")
    ax1.set_title("Voltage Time History (6s – 23s)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="best", fontsize=8)

    # Panel 2: Correlation between battery current and current-draw-induced voltage drop
    ax2 = axes[1]
    curr = results_df["current_mean_A"].to_numpy(dtype=float)
    vdrop = results_df["v_drop_current_V"].to_numpy(dtype=float)

    ax2.scatter(curr, vdrop, color="tab:red", s=45, zorder=3, label="Step Data")
    ax2.plot(curr, vdrop, color="tab:red", linestyle="--", alpha=0.5, linewidth=1.2)

    if len(curr) >= 2 and np.std(curr) > 0:
        slope_i, intercept_i = np.polyfit(curr, vdrop, 1)
        corr_i = float(np.corrcoef(curr, vdrop)[0, 1])
        x_line = np.linspace(float(np.min(curr)), float(np.max(curr)), 100)
        ax2.plot(
            x_line,
            slope_i * x_line + intercept_i,
            color="black",
            linewidth=1.4,
            label=f"Linear Fit: R_eff={slope_i:.4f} Ω (r={corr_i:.4f})",
        )

    ax2.set_xlabel("Battery Current (A)")
    ax2.set_ylabel("Current-Induced Voltage Drop (V)")
    ax2.set_title("Current vs. Current-Induced Voltage Drop")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="best", fontsize=8)

    # Panel 3: Correlation between PWM command and current-draw-induced voltage drop
    ax3 = axes[2]
    pwm = results_df["pwm_cmd_us"].to_numpy(dtype=float)

    ax3.scatter(pwm, vdrop, color="tab:green", s=45, zorder=3, label="Step Data")
    ax3.plot(pwm, vdrop, color="tab:green", linestyle="--", alpha=0.5, linewidth=1.2)

    if len(pwm) >= 2 and np.std(pwm) > 0:
        corr_pwm = float(np.corrcoef(pwm, vdrop)[0, 1])
        ax3.plot([], [], " ", label=f"Pearson r = {corr_pwm:.4f}")

    ax3.set_xlabel("ESC PWM Command (us)")
    ax3.set_ylabel("Current-Induced Voltage Drop (V)")
    ax3.set_title("PWM Command vs. Current-Induced Voltage Drop")
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="best", fontsize=8)

    plt.tight_layout()
    plt.show()


def main() -> None:
    csv_path = select_loadcell_file(search_dir=".")
    print(f"\nAnalyzing file: {csv_path}")

    df = pd.read_csv(csv_path, header=0)
    v_start, results_df, flat_step_t, flat_step_v = analyze_voltage_drop(df)

    print(f"\nStarting Battery Voltage (mean over t <= 6.0s): {v_start:.6f} V\n")
    print(
        results_df[
            [
                "step",
                "t_start",
                "t_end",
                "pwm_cmd_us",
                "current_mean_A",
                "slope_V_per_s",
                "depletion_drop_V",
                "v_flat_step_V",
                "v_drop_current_V",
            ]
        ].to_string(index=False)
    )

    curr = results_df["current_mean_A"].to_numpy(dtype=float)
    pwm = results_df["pwm_cmd_us"].to_numpy(dtype=float)
    vdrop = results_df["v_drop_current_V"].to_numpy(dtype=float)

    corr_i = float(np.corrcoef(curr, vdrop)[0, 1]) if len(curr) >= 2 else np.nan
    corr_pwm = float(np.corrcoef(pwm, vdrop)[0, 1]) if len(pwm) >= 2 else np.nan
    slope_i, intercept_i = np.polyfit(curr, vdrop, 1)

    print("\n--- Correlation & Effective Resistance Summary ---")
    print(f"  Current vs. Current-Induced V Drop : Pearson r = {corr_i:.6f}, linear slope (R_eff) = {slope_i:.6f} V/A, intercept = {intercept_i:+.6f} V")
    print(f"  PWM Cmd vs. Current-Induced V Drop : Pearson r = {corr_pwm:.6f}")

    plot_results(
        df=df,
        v_start=v_start,
        results_df=results_df,
        flat_step_t=flat_step_t,
        flat_step_v=flat_step_v,
        title_prefix=csv_path.name,
    )


if __name__ == "__main__":
    main()