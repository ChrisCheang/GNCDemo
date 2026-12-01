import glob
import os
import re
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

# Exact schema produced by motor_characterization_telemetry.py
EXPECTED_COLUMNS = [
    "t",
    "battery_voltage",
    "battery_current",
    "battery_power",
    "esc_pwm_us",
    "load_cell_kg",
]

LOADCELL_FILENAME_PATTERN = re.compile(r"^loadcell_\d{8}_\d{6}\.csv$", re.IGNORECASE)

# --- USER-CONFIGURABLE VOLTAGE & RESISTANCE SETTINGS ---
# VOLTAGE_MODE: "raw" -> use raw battery_voltage
#               "batcap" -> use v_batcap = battery_voltage + r_eff * battery_current
VOLTAGE_MODE: str = "batcap"
R_EFF_OHMS: float = 0.028

# PLOT_OFFICIAL_STATS: True -> plot Prop 9047 official data & fit mesh/curve
#                      False -> omit Prop 9047 official stats from graphs
PLOT_OFFICIAL_STATS: bool = True

# Official test data for QH2208V2-1300KV, Prop 9047:
# (Voltage_V, Current_A, Power_W, Thrust_g, Efficiency_g_per_W, Throttle_pct)
# Throttle mapping: 0% -> 1000 us, 10% -> 1100 us, ..., 100% -> 2000 us.
PROP_9047_OFFICIAL_ROWS: List[Tuple[float, float, float, float, float, float]] = [
    (11.1, 30.2, 335.22, 1710.0, 5.10, 100.0),
    (12.0, 34.0, 408.00, 1890.0, 4.63, 100.0),
    (12.6,  7.5,  94.50,  730.0, 7.72,  50.0),
    (12.6, 12.0, 151.20,  990.0, 6.55,  60.0),
    (12.6, 16.2, 204.12, 1210.0, 5.93,  70.0),
    (12.6, 21.7, 273.42, 1480.0, 5.41,  80.0),
    (12.6, 27.8, 350.28, 1710.0, 4.88,  90.0),
    (12.6, 35.4, 446.04, 1980.0, 4.44, 100.0),
]


def get_prop_9047_reference_triplets() -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Return (thrust_kg, voltage_v, pwm_us) arrays for QH2208V2-1300KV Prop 9047.
    Throttle percentage maps linearly as pwm_us = 1000 + 10 * throttle_pct.
    """
    v_arr = np.array([r[0] for r in PROP_9047_OFFICIAL_ROWS], dtype=float)
    kg_arr = np.array([r[3] / 1000.0 for r in PROP_9047_OFFICIAL_ROWS], dtype=float)
    pwm_arr = np.array([1000.0 + 10.0 * r[5] for r in PROP_9047_OFFICIAL_ROWS], dtype=float)
    return kg_arr, v_arr, pwm_arr


def prompt_plot_official_stats(default_enabled: bool = PLOT_OFFICIAL_STATS) -> bool:
    """Prompt the user to switch on or off plotting of official stats in all graphs."""
    default_str = "on" if default_enabled else "off"
    while True:
        raw = input(
            f"\nPlot Prop 9047 official stats in graphs ('on'/'off' or 'y'/'n') [{default_str}]: "
        ).strip().lower()
        if raw == "":
            return bool(default_enabled)
        if raw in ("on", "y", "yes", "true", "1"):
            return True
        if raw in ("off", "n", "no", "false", "0"):
            return False
        print("Invalid selection. Enter 'on' or 'off' (or 'y'/'n').")


def prompt_voltage_mode_and_resistance(
    default_mode: str = VOLTAGE_MODE, default_r_eff: float = R_EFF_OHMS
) -> Tuple[str, float]:
    """
    Allow the user to confirm or adjust the voltage mode ('raw' vs 'batcap')
    and effective resistance r_eff (in Ohms) at runtime while preserving
    script-level defaults.
    """
    norm_default = default_mode.strip().lower()
    if norm_default not in ("raw", "batcap"):
        norm_default = "batcap"

    print("\n--- Voltage Mode & Internal Resistance Configuration ---")
    print("  [1] raw    : Use raw battery_voltage")
    print(f"  [2] batcap : Use v_batcap = battery_voltage + r_eff * battery_current (default r_eff = {default_r_eff} Ohm)")

    while True:
        choice = input(f"Select voltage mode ('raw' or 'batcap') [{norm_default}]: ").strip().lower()
        if choice == "":
            mode = norm_default
            break
        if choice in ("1", "raw"):
            mode = "raw"
            break
        if choice in ("2", "batcap", "v_batcap"):
            mode = "batcap"
            break
        print("Invalid selection. Enter 'raw' or 'batcap'.")

    r_eff = float(default_r_eff)
    if mode == "batcap":
        while True:
            raw_r = input(f"Enter effective resistance r_eff in Ohms [{default_r_eff}]: ").strip()
            if raw_r == "":
                r_eff = float(default_r_eff)
                break
            try:
                r_eff = float(raw_r)
                break
            except ValueError:
                print("Invalid number. Enter a numeric value for r_eff (e.g., 0.028).")

    return mode, r_eff


def discover_loadcell_files(search_dir: str = ".") -> List[Path]:
    """Find loadcell_<datetime>.csv files matching motor_characterization_telemetry.py."""
    matches = []
    for p_str in glob.glob(os.path.join(search_dir, "loadcell_*.csv")):
        p = Path(p_str)
        if p.is_file() and LOADCELL_FILENAME_PATTERN.match(p.name):
            matches.append(p)
    matches.sort(key=lambda p: (p.name, p.stat().st_mtime), reverse=True)
    return matches


def select_loadcell_files(search_dir: str = ".") -> List[Path]:
    """
    Prompt the user to choose which loadcell_<datetime>.csv files to include
    in the dataset. Supports numbered indices, ranges, 'all', or file dialog ('g').
    """
    files = discover_loadcell_files(search_dir=search_dir)

    if not files:
        print(f"No 'loadcell_YYYYMMDD_HHMMSS.csv' files found in '{os.path.abspath(search_dir)}'.")
        try:
            import tkinter as tk
            from tkinter import filedialog

            root = tk.Tk()
            root.withdraw()
            chosen = filedialog.askopenfilenames(
                title="Select loadcell_<datetime>.csv files",
                initialdir=search_dir,
                filetypes=[("Loadcell CSV files", "loadcell_*.csv"), ("CSV files", "*.csv")],
            )
            root.destroy()
            return [Path(c) for c in chosen]
        except Exception:
            return []

    print("\nAvailable loadcell telemetry files:")
    for idx, f in enumerate(files, start=1):
        size_kb = f.stat().st_size / 1024.0
        print(f"  [{idx}] {f.name} ({size_kb:.1f} KB)")
    print("  [a] All files")
    print("  [g] Open file dialog")

    while True:
        raw = input("\nSelect files to include in dataset (e.g. '1,2', '1-3', 'a', or 'g'): ").strip().lower()
        if raw == "g":
            try:
                import tkinter as tk
                from tkinter import filedialog

                root = tk.Tk()
                root.withdraw()
                chosen = filedialog.askopenfilenames(
                    title="Select loadcell_<datetime>.csv files",
                    initialdir=search_dir,
                    filetypes=[("Loadcell CSV files", "loadcell_*.csv"), ("CSV files", "*.csv")],
                )
                root.destroy()
                selected = [Path(c) for c in chosen]
                if selected:
                    return selected
            except Exception as exc:
                print(f"File dialog unavailable ({exc}). Enter numbers or 'a' instead.")
                continue

        if raw in ("a", "all"):
            return files

        selected_indices = set()
        valid = True
        for token in raw.replace(";", ",").split(","):
            token = token.strip()
            if not token:
                continue
            if "-" in token:
                parts = token.split("-")
                if len(parts) == 2 and parts[0].isdigit() and parts[1].isdigit():
                    start, end = int(parts[0]), int(parts[1])
                    if 1 <= start <= len(files) and 1 <= end <= len(files) and start <= end:
                        selected_indices.update(range(start, end + 1))
                    else:
                        valid = False
                        break
                else:
                    valid = False
                    break
            elif token.isdigit():
                i = int(token)
                if 1 <= i <= len(files):
                    selected_indices.add(i)
                else:
                    valid = False
                    break
            else:
                valid = False
                break

        if valid and selected_indices:
            return [files[i - 1] for i in sorted(selected_indices)]

        print("Invalid selection. Enter indices like '1,2', a range like '1-3', 'a', or 'g'.")


def condition_loadcell_series(df: pd.DataFrame, file_label: str = "") -> Tuple[pd.DataFrame, float, bool]:
    """
    Replicate motor_telemetry_playback.py load cell conditioning on the full time series:
      1. Average load_cell_kg over 0.0 < t < 5.0 (default 0.0 if none exist).
      2. Subtract baseline average so 0.0 < t < 5.0 averages to 0.
      3. Flip sign so positive thrust increases upward: -(load_cell_kg - baseline_avg).
    """
    out = df.copy()
    baseline_mask = (out["t"] > 0.0) & (out["t"] < 5.0)
    if baseline_mask.any():
        baseline_avg = float(out.loc[baseline_mask, "load_cell_kg"].mean())
        has_baseline = True
    else:
        baseline_avg = 0.0
        has_baseline = False
        prefix = f"[{file_label}] " if file_label else ""
        print(f"  [WARN] {prefix}No samples found in 0 < t < 5; using baseline average 0.0000 kg.")

    out["load_cell_kg"] = -(out["load_cell_kg"] - baseline_avg)
    return out, baseline_avg, has_baseline


def extract_post_step_up_triplets(
    csv_path: Path,
    voltage_mode: str = "batcap",
    r_eff_ohms: float = 0.028,
    settle_delay_s: float = 0.5,
    pwm_step_eps: float = 1e-6,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """
    Read a loadcell_<datetime>.csv file, condition load_cell_kg using the
    motor_telemetry_playback.py baseline zeroing + sign flip, compute voltage
    (raw battery_voltage or v_batcap = battery_voltage + r_eff * battery_current),
    and return (load_cell_kg, selected_voltage, esc_pwm_us) triplets strictly after
    >0.5s of each PWM step-up change in that file.
    """
    df = pd.read_csv(csv_path, header=0)

    required_cols = ["t", "esc_pwm_us", "battery_voltage", "load_cell_kg"]
    if voltage_mode == "batcap":
        required_cols.append("battery_current")

    missing = [c for c in required_cols if c not in df.columns]
    if missing:
        raise KeyError(
            f"{csv_path.name} is missing expected columns {missing}. "
            f"Found {list(df.columns)} (expected {EXPECTED_COLUMNS})."
        )

    sub = df[required_cols].apply(pd.to_numeric, errors="coerce").dropna().copy()
    sub = sub.sort_values("t").reset_index(drop=True)
    meta: Dict[str, Any] = {
        "n_step_ups": 0,
        "step_deltas_us": [],
        "t_steps": [],
        "baseline_avg_kg": 0.0,
        "has_baseline": False,
    }
    if len(sub) < 2:
        return np.empty((0, 3), dtype=float), meta

    sub, baseline_avg, has_baseline = condition_loadcell_series(sub, file_label=csv_path.name)
    meta["baseline_avg_kg"] = baseline_avg
    meta["has_baseline"] = has_baseline

    t = sub["t"].to_numpy(dtype=float)
    pwm = sub["esc_pwm_us"].to_numpy(dtype=float)
    v_raw = sub["battery_voltage"].to_numpy(dtype=float)
    kg = sub["load_cell_kg"].to_numpy(dtype=float)

    if voltage_mode == "batcap":
        i_curr = sub["battery_current"].to_numpy(dtype=float)
        v_selected = v_raw + r_eff_ohms * i_curr
    else:
        v_selected = v_raw

    dpwm = np.diff(pwm)
    change_indices = np.where(np.abs(dpwm) > pwm_step_eps)[0] + 1

    triplets = []
    for idx in change_indices:
        delta_pwm = pwm[idx] - pwm[idx - 1]
        if delta_pwm > pwm_step_eps:
            t_step = t[idx]
            t_window_start = t_step + settle_delay_s

            later_changes = change_indices[change_indices > idx]
            t_window_end = t[later_changes[0]] if len(later_changes) > 0 else np.inf

            mask = (t > t_window_start) & (t <= t_window_end)
            if np.any(mask):
                triplets.append(np.column_stack([kg[mask], v_selected[mask], pwm[mask]]))
                meta["n_step_ups"] += 1
                meta["step_deltas_us"].append(float(delta_pwm))
                meta["t_steps"].append(float(t_step))

    if not triplets:
        return np.empty((0, 3), dtype=float), meta
    return np.vstack(triplets), meta


def prompt_thrust_limits(
    data_min_kg: float, data_max_kg: float
) -> Tuple[Optional[float], Optional[float]]:
    """
    Ask the user for minimum and maximum thrust limits (in kg) to filter triplets.
    Pressing Enter leaves that bound unconstrained (None).
    """
    print(
        f"\nObserved post-step thrust range: [{data_min_kg:.4f}, {data_max_kg:.4f}] kg "
        "(leave blank for no limit, e.g., min (kg) = 1, max (kg) = 2):"
    )

    while True:
        raw_min = input("  min (kg) [none]: ").strip()
        raw_max = input("  max (kg) [none]: ").strip()

        try:
            min_kg = float(raw_min) if raw_min != "" else None
            max_kg = float(raw_max) if raw_max != "" else None
        except ValueError:
            print("  Invalid numeric input. Enter numbers (e.g., 1, 2) or leave blank.")
            continue

        if min_kg is not None and max_kg is not None and min_kg > max_kg:
            print("  min (kg) cannot be greater than max (kg). Please re-enter.")
            continue

        return min_kg, max_kg


def print_dataset_diagnostics(
    x_thrust: np.ndarray, y_voltage: np.ndarray, z_pwm: np.ndarray, voltage_label: str
) -> None:
    """Print summary ranges and warn if load cell or voltage values fall outside expected ranges."""
    print("\n--- Extracted Dataset Summary ---")
    print(f"  load_cell_kg    : min={np.min(x_thrust):.4f}, max={np.max(x_thrust):.4f}, median={np.median(x_thrust):.4f} kg")
    print(f"  {voltage_label:15s} : min={np.min(y_voltage):.4f}, max={np.max(y_voltage):.4f}, median={np.median(y_voltage):.4f} V")
    print(f"  esc_pwm_us      : min={np.min(z_pwm):.1f}, max={np.max(z_pwm):.1f}, median={np.median(z_pwm):.1f} us")

    if np.min(y_voltage) < 5.0 or np.max(y_voltage) > 30.0:
        print(f"  [WARN] {voltage_label} is outside typical pack voltage (~11-12V). Check firmware scaling/units.")
    if np.max(np.abs(x_thrust)) < 0.05:
        print("  [WARN] load_cell_kg magnitudes are very small (<0.05 kg). Check load cell calibration/units.")


def build_poly2d_design_matrix(
    x: np.ndarray, y: np.ndarray, order: int
) -> Tuple[np.ndarray, List[Tuple[int, int]]]:
    """
    Construct design matrix for total-degree 2D polynomial:
        z = sum_{0 <= i+j <= order} c_{i,j} * x^i * y^j
    where x = load_cell_kg (thrust), y = voltage (raw or v_batcap), z = esc_pwm_us.
    """
    terms: List[Tuple[int, int]] = []
    for total_deg in range(order + 1):
        for i in range(total_deg, -1, -1):
            j = total_deg - i
            terms.append((i, j))

    columns = [(x ** i) * (y ** j) for (i, j) in terms]
    return np.column_stack(columns), terms


def fit_poly2d(
    x: np.ndarray, y: np.ndarray, z: np.ndarray, requested_order: int
) -> Tuple[np.ndarray, List[Tuple[int, int]], int, float, float]:
    """
    Fit total-degree 2D polynomial z = f(x, y) using ordinary least squares.
    If requested_order has more terms than sample points (e.g. small official table),
    steps down to the highest order strictly below len(z) so least squares remains well-posed.
    Returns (coeffs, terms, actual_order, r2, rmse).
    """
    actual_order = requested_order
    while actual_order >= 1:
        A, terms = build_poly2d_design_matrix(x, y, actual_order)
        if len(z) > A.shape[1]:
            break
        actual_order -= 1

    if actual_order < 1:
        actual_order = 1
        A, terms = build_poly2d_design_matrix(x, y, actual_order)

    coeffs, _, _, _ = np.linalg.lstsq(A, z, rcond=None)
    z_pred = A @ coeffs
    residuals = z - z_pred
    ss_res = float(np.sum(residuals ** 2))
    ss_tot = float(np.sum((z - np.mean(z)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 0 else np.nan
    rmse = float(np.sqrt(np.mean(residuals ** 2)))
    return coeffs, terms, actual_order, r2, rmse


def format_polynomial_equation(
    coeffs: np.ndarray, terms: List[Tuple[int, int]], y_symbol: str = "y"
) -> str:
    """Format z = f(x, y) as an explicit polynomial equation."""
    parts = []
    for c, (i, j) in zip(coeffs, terms):
        if abs(c) < 1e-12:
            continue
        monomial = ""
        if i == 1:
            monomial += "x"
        elif i > 1:
            monomial += f"x^{i}"

        if j == 1:
            monomial += ("*" if monomial else "") + y_symbol
        elif j > 1:
            monomial += ("*" if monomial else "") + f"{y_symbol}^{j}"

        if not monomial:
            parts.append(f"{c:.6g}")
        else:
            parts.append(f"({c:.6g})*{monomial}")

    rhs = " + ".join(parts) if parts else "0"
    return f"pwm_us = {rhs}"


def prompt_polynomial_order(voltage_label: str) -> int:
    """Prompt user for polynomial order (1, 2, 3, 4, or any positive integer)."""
    while True:
        raw = input(
            f"\nEnter polynomial order for f(load_cell_kg, {voltage_label}) = esc_pwm_us [1-4]: "
        ).strip()
        if raw.isdigit() and int(raw) >= 1:
            order = int(raw)
            if order > 5:
                print("Note: higher polynomial orders can overfit sparse data or lose numerical conditioning.")
            return order
        print("Please enter a valid positive integer (e.g., 1, 2, 3, or 4).")


def plot_3d_surface_and_points(
    x_csv: np.ndarray,
    y_csv: np.ndarray,
    z_csv: np.ndarray,
    coeffs_csv: np.ndarray,
    order_csv: int,
    r2_csv: float,
    x_ref: np.ndarray,
    y_ref: np.ndarray,
    z_ref: np.ndarray,
    coeffs_ref: np.ndarray,
    order_ref: int,
    r2_ref: float,
    voltage_axis_label: str,
    plot_official: bool = True,
) -> None:
    """
    Plot observed CSV triplets (+) and optionally Prop 9047 official test points (o)
    alongside the CSV fitted 3D surface mesh and optionally the Prop 9047 fitted 3D wireframe mesh.
    """
    fig = plt.figure(figsize=(12, 8.5))
    ax = fig.add_subplot(111, projection="3d")

    z_csv_plot = np.clip(z_csv, 1000.0, 2000.0)

    ax.scatter(
        x_csv,
        y_csv,
        z_csv_plot,
        marker="+",
        s=32,
        alpha=0.35,
        linewidths=1.0,
        color="tab:blue",
        label=f"CSV Post-Step Data (n={len(z_csv)})",
    )

    if plot_official:
        z_ref_plot = np.clip(z_ref, 1000.0, 2000.0)
        ax.scatter(
            x_ref,
            y_ref,
            z_ref_plot,
            marker="o",
            s=36,
            alpha=0.90,
            edgecolors="k",
            linewidths=0.5,
            color="crimson",
            label=f"Prop 9047 Official Data (n={len(z_ref)})",
        )
        x_all = np.concatenate([x_csv, x_ref])
        y_all = np.concatenate([y_csv, y_ref])
    else:
        x_all = x_csv
        y_all = y_csv

    x_min, x_max = float(np.min(x_all)), float(np.max(x_all))
    y_min, y_max = float(np.min(y_all)), float(np.max(y_all))
    x_pad = max(0.02 * (x_max - x_min), 1e-3)
    y_pad = max(0.05 * (y_max - y_min), 1e-3)

    grid_x, grid_y = np.meshgrid(
        np.linspace(x_min - x_pad, x_max + x_pad, 40),
        np.linspace(y_min - y_pad, y_max + y_pad, 40),
    )

    A_grid_csv, _ = build_poly2d_design_matrix(grid_x.ravel(), grid_y.ravel(), order_csv)
    grid_z_csv = np.clip((A_grid_csv @ coeffs_csv).reshape(grid_x.shape), 1000.0, 2000.0)

    mesh = ax.plot_surface(
        grid_x,
        grid_y,
        grid_z_csv,
        cmap="viridis",
        alpha=0.50,
        edgecolor="black",
        linewidth=0.25,
        antialiased=True,
    )

    handles, _ = ax.get_legend_handles_labels()
    handles.append(
        Patch(
            facecolor="teal",
            alpha=0.50,
            edgecolor="black",
            label=f"CSV Poly Fit (order {order_csv}, R²={r2_csv:.4f})",
        )
    )

    if plot_official:
        A_grid_ref, _ = build_poly2d_design_matrix(grid_x.ravel(), grid_y.ravel(), order_ref)
        grid_z_ref = np.clip((A_grid_ref @ coeffs_ref).reshape(grid_x.shape), 1000.0, 2000.0)
        ax.plot_wireframe(
            grid_x[::2, ::2],
            grid_y[::2, ::2],
            grid_z_ref[::2, ::2],
            color="crimson",
            linewidth=0.85,
            alpha=0.80,
        )
        handles.append(
            Line2D(
                [0],
                [0],
                color="crimson",
                linewidth=1.6,
                label=f"Prop 9047 Poly Fit (order {order_ref}, R²={r2_ref:.4f})",
            )
        )
        title_str = (
            f"2D Polynomial Fit — CSV (Order {order_csv}) vs. Prop 9047 Official (Order {order_ref})"
        )
    else:
        title_str = f"2D Polynomial Fit (Order {order_csv}) — R² = {r2_csv:.4f}"

    ax.set_zlim(1000.0, 2000.0)
    ax.set_xlabel("Load Cell / Thrust (kg)")
    ax.set_ylabel(voltage_axis_label)
    ax.set_zlabel("ESC PWM Command (us)")
    ax.set_title(title_str)
    ax.legend(handles=handles, loc="upper left", fontsize=8)
    fig.colorbar(mesh, ax=ax, shrink=0.65, pad=0.1, label="CSV Fitted esc_pwm_us")

    plt.tight_layout()
    plt.show()


def plot_2d_pwm_vs_thrust_at_voltage(
    x_thrust: np.ndarray,
    y_voltage: np.ndarray,
    coeffs_csv: np.ndarray,
    order_csv: int,
    x_ref: np.ndarray,
    y_ref: np.ndarray,
    coeffs_ref: np.ndarray,
    order_ref: int,
    voltage_label: str,
    plot_official: bool = True,
) -> None:
    """
    Query the user in terminal for a desired battery voltage, evaluate the
    CSV fitted dual-variable function (and optionally Prop 9047 official fit)
    across thrust, and plot ESC PWM command vs. load cell thrust.
    """
    if plot_official:
        y_all = np.concatenate([y_voltage, y_ref])
        x_all = np.concatenate([x_thrust, x_ref])
    else:
        y_all = y_voltage
        x_all = x_thrust

    y_min, y_max = float(np.min(y_all)), float(np.max(y_all))
    y_med = float(np.median(y_voltage))

    while True:
        raw_v = input(
            f"\nEnter desired battery voltage ({voltage_label}) in V "
            f"[range: {y_min:.3f} to {y_max:.3f} V, CSV median {y_med:.3f}]: "
        ).strip()
        if raw_v == "":
            v_target = y_med
            break
        try:
            v_target = float(raw_v)
            break
        except ValueError:
            print("Invalid voltage input. Enter a numeric value in Volts (e.g., 11.7 or 12.6).")

    if v_target < float(np.min(y_voltage)) or v_target > float(np.max(y_voltage)):
        print(
            f"  [NOTE] Requested voltage {v_target:.4f} V is outside CSV {voltage_label} "
            f"range [{np.min(y_voltage):.4f}, {np.max(y_voltage):.4f}] V."
        )
    if plot_official and (v_target < float(np.min(y_ref)) or v_target > float(np.max(y_ref))):
        print(
            f"  [NOTE] Requested voltage {v_target:.4f} V is outside Prop 9047 official voltage "
            f"range [{np.min(y_ref):.4f}, {np.max(y_ref):.4f}] V."
        )

    x_min, x_max = float(np.min(x_all)), float(np.max(x_all))
    if x_min == x_max:
        x_grid = np.array([x_min], dtype=float)
    else:
        x_grid = np.linspace(x_min, x_max, 200)

    y_const = np.full_like(x_grid, v_target, dtype=float)

    A_slice_csv, _ = build_poly2d_design_matrix(x_grid, y_const, order_csv)
    pwm_pred_csv = np.clip(A_slice_csv @ coeffs_csv, 1000.0, 2000.0)

    fig, ax = plt.subplots(figsize=(9.5, 5.8))
    ax.plot(
        x_grid,
        pwm_pred_csv,
        color="tab:blue",
        linewidth=2.0,
        label=f"CSV Fit (order {order_csv}) @ {v_target:.3f} V",
    )

    if plot_official:
        A_slice_ref, _ = build_poly2d_design_matrix(x_grid, y_const, order_ref)
        pwm_pred_ref = np.clip(A_slice_ref @ coeffs_ref, 1000.0, 2000.0)
        ax.plot(
            x_grid,
            pwm_pred_ref,
            color="crimson",
            linestyle="--",
            linewidth=2.0,
            label=f"Prop 9047 Official Fit (order {order_ref}) @ {v_target:.3f} V",
        )
        ax.scatter(
            x_ref,
            np.clip(
                build_poly2d_design_matrix(x_ref, y_ref, order_ref)[0] @ coeffs_ref,
                1000.0,
                2000.0,
            ),
            color="crimson",
            s=28,
            alpha=0.75,
            label="Prop 9047 Official Points (all voltages)",
        )

    ax.set_ylim(1000.0, 2000.0)
    ax.set_xlabel("Load Cell Thrust (kg)")
    ax.set_ylabel("Predicted ESC PWM Command (us)")
    ax.set_title(f"Predicted ESC PWM vs. Thrust at {voltage_label} = {v_target:.3f} V")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8.5)

    plt.tight_layout()
    plt.show()


def main() -> None:
    search_dir = sys.argv[1] if len(sys.argv) > 1 else "."
    voltage_mode, r_eff_ohms = prompt_voltage_mode_and_resistance(VOLTAGE_MODE, R_EFF_OHMS)
    plot_official = prompt_plot_official_stats(PLOT_OFFICIAL_STATS)

    if voltage_mode == "batcap":
        voltage_label = "v_batcap"
        voltage_axis_label = f"v_batcap = V + {r_eff_ohms:g}*I (V)"
    else:
        voltage_label = "battery_voltage"
        voltage_axis_label = "Battery Voltage (V)"

    selected_files = select_loadcell_files(search_dir=search_dir)

    if not selected_files:
        print("No loadcell files selected. Exiting.")
        return

    print(
        f"\nExtracting post-step-up (>0.5s after PWM increase) data per file "
        f"[mode={voltage_mode}, r_eff={r_eff_ohms:g} Ohm]:"
    )
    all_triplets = []
    for file_path in selected_files:
        block, meta = extract_post_step_up_triplets(
            file_path,
            voltage_mode=voltage_mode,
            r_eff_ohms=r_eff_ohms,
            settle_delay_s=0.5,
        )
        deltas_str = (
            ", ".join(f"+{d:g}us" for d in meta["step_deltas_us"])
            if meta["step_deltas_us"]
            else "none"
        )
        t_steps_str = (
            ", ".join(f"{ts:.2f}s" for ts in meta["t_steps"])
            if meta["t_steps"]
            else "none"
        )
        print(
            f"  {file_path.name}: baseline(0<t<5)={meta['baseline_avg_kg']:.4f} kg (flipped), "
            f"{len(block)} samples across {meta['n_step_ups']} step-up(s) "
            f"at t_step=[{t_steps_str}] [increments: {deltas_str}]"
        )
        if len(block) > 0:
            all_triplets.append(block)

    if not all_triplets:
        print("\nNo valid data samples found strictly >0.5s after a PWM step-up change.")
        return

    dataset = np.vstack(all_triplets)
    x_thrust = dataset[:, 0]   # load_cell_kg (baseline-zeroed & sign-flipped)
    y_voltage = dataset[:, 1]  # raw battery_voltage or v_batcap
    z_pwm = dataset[:, 2]      # esc_pwm_us

    min_kg, max_kg = prompt_thrust_limits(float(np.min(x_thrust)), float(np.max(x_thrust)))
    keep_mask = np.ones(len(dataset), dtype=bool)
    if min_kg is not None:
        keep_mask &= x_thrust >= min_kg
    if max_kg is not None:
        keep_mask &= x_thrust <= max_kg

    dataset = dataset[keep_mask]
    if len(dataset) == 0:
        print("\nNo data points remain after applying thrust limits. Exiting.")
        return

    x_thrust = dataset[:, 0]
    y_voltage = dataset[:, 1]
    z_pwm = dataset[:, 2]

    print(f"\nTotal aggregated triplets after thrust filtering: {len(dataset)}")
    print_dataset_diagnostics(x_thrust, y_voltage, z_pwm, voltage_label=voltage_label)

    requested_order = prompt_polynomial_order(voltage_label=voltage_label)
    A_csv, terms_csv = build_poly2d_design_matrix(x_thrust, y_voltage, requested_order)

    if len(dataset) < A_csv.shape[1]:
        print(
            f"Insufficient points ({len(dataset)}) to fit order-{requested_order} "
            f"polynomial ({A_csv.shape[1]} coefficients)."
        )
        return

    coeffs_csv, terms_csv, actual_order_csv, r2_csv, rmse_csv = fit_poly2d(
        x_thrust, y_voltage, z_pwm, requested_order
    )

    print("\n=== Best-Fit 2D Polynomial Function (CSV Telemetry) ===")
    print(f"Variables: x = load_cell_kg (thrust), y = {voltage_label} (V), z = esc_pwm_us")
    print(format_polynomial_equation(coeffs_csv, terms_csv, y_symbol=voltage_label))
    print(f"R^2  : {r2_csv:.6f}")
    print(f"RMSE : {rmse_csv:.4f} us")
    print("\nCSV Term Coefficients:")
    for c, (i, j) in zip(coeffs_csv, terms_csv):
        print(f"  x^{i} * ({voltage_label})^{j} : {c:+.8e}")

    # Fit Prop 9047 official test data at the corresponding order
    x_ref, y_ref, z_ref = get_prop_9047_reference_triplets()
    coeffs_ref, terms_ref, actual_order_ref, r2_ref, rmse_ref = fit_poly2d(
        x_ref, y_ref, z_ref, actual_order_csv
    )
    if actual_order_ref < actual_order_csv:
        print(
            f"\n[NOTE] Prop 9047 official table has {len(z_ref)} points; "
            f"using order {actual_order_ref} (requested {actual_order_csv}) for well-posed fit."
        )

    print("\n=== Best-Fit 2D Polynomial Function (Prop 9047 Official Data) ===")
    print(f"Variables: x = thrust_kg, y = {voltage_label} (V), z = esc_pwm_us")
    print(format_polynomial_equation(coeffs_ref, terms_ref, y_symbol=voltage_label))
    print(f"R^2  : {r2_ref:.6f}")
    print(f"RMSE : {rmse_ref:.4f} us")
    print("\nProp 9047 Term Coefficients:")
    for c, (i, j) in zip(coeffs_ref, terms_ref):
        print(f"  x^{i} * ({voltage_label})^{j} : {c:+.8e}")

    plot_3d_surface_and_points(
        x_csv=x_thrust,
        y_csv=y_voltage,
        z_csv=z_pwm,
        coeffs_csv=coeffs_csv,
        order_csv=actual_order_csv,
        r2_csv=r2_csv,
        x_ref=x_ref,
        y_ref=y_ref,
        z_ref=z_ref,
        coeffs_ref=coeffs_ref,
        order_ref=actual_order_ref,
        r2_ref=r2_ref,
        voltage_axis_label=voltage_axis_label,
        plot_official=plot_official,
    )

    plot_2d_pwm_vs_thrust_at_voltage(
        x_thrust=x_thrust,
        y_voltage=y_voltage,
        coeffs_csv=coeffs_csv,
        order_csv=actual_order_csv,
        x_ref=x_ref,
        y_ref=y_ref,
        coeffs_ref=coeffs_ref,
        order_ref=actual_order_ref,
        voltage_label=voltage_label,
        plot_official=plot_official,
    )


if __name__ == "__main__":
    main()