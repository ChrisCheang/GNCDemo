import sys
import os
import time
import pandas as pd
import numpy as np
import pyvista as pv
from scipy.spatial.transform import Rotation

DEFAULT_CSV = "telemetry_20261226_233259.csv"


def load_flight_data(filepath):
    """Loads and cleans SD-card flight telemetry CSV data."""
    if not os.path.exists(filepath):
        print(f"[ERROR] Telemetry file not found: {filepath}")
        sys.exit(1)

    df = pd.read_csv(filepath, header=0)
    required = ["t_s", "qw", "qx", "qy", "qz", "px_c", "py_c", "alt"]
    df = df.apply(pd.to_numeric, errors="coerce").dropna(subset=required)
    return df


def build_drone_mesh():
    """Constructs the drone composite mesh (dark grey) using tube primitives for legs."""
    box = pv.Box(bounds=(-0.04, 0.04, -0.04, 0.04, -0.3, 0.5))

    r_leg = 0.006
    z_attach = -0.17
    z_ground = -0.57

    leg1 = pv.Line((-0.04, -0.04, z_attach), (-0.28, -0.28, z_ground)).tube(radius=r_leg)
    leg2 = pv.Line((0.04, -0.04, z_attach), (0.28, -0.28, z_ground)).tube(radius=r_leg)
    leg3 = pv.Line((-0.04, 0.04, z_attach), (-0.28, 0.28, z_ground)).tube(radius=r_leg)
    leg4 = pv.Line((0.04, 0.04, z_attach), (0.28, 0.28, z_ground)).tube(radius=r_leg)

    drone = box + leg1 + leg2 + leg3 + leg4
    return drone


def main():
    csv_path = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_CSV
    print(f"[INFO] Loading flight data from {csv_path}...")
    df = load_flight_data(csv_path)

    t_vals = df["t_s"].values
    qw_vals = df["qw"].values
    qx_vals = df["qx"].values
    qy_vals = df["qy"].values
    qz_vals = df["qz"].values
    x_vals = df["px_c"].values
    y_vals = df["py_c"].values
    z_vals = df["alt"].values

    plotter = pv.Plotter(window_size=(1400, 900))
    plotter.set_background("white")

    floor_size = 6.0
    grid_step = 0.1

    plane = pv.Plane(center=(0, 0, 0), direction=(0, 0, 1), i_size=floor_size, j_size=floor_size)
    plotter.add_mesh(plane, color="white", specular=0.1)

    grid_lines = pv.PolyData()
    for val in np.arange(-floor_size / 2, floor_size / 2 + grid_step, grid_step):
        line_x = pv.Line([val, -floor_size / 2, 0.001], [val, floor_size / 2, 0.001])
        grid_lines += line_x
        line_y = pv.Line([-floor_size / 2, val, 0.001], [floor_size / 2, val, 0.001])
        grid_lines += line_y

    plotter.add_mesh(grid_lines, color="lightgray", line_width=1)

    drone_mesh = build_drone_mesh()
    drone_actor = plotter.add_mesh(drone_mesh, color="darkslategray", smooth_shading=True)

    initial_pts = np.column_stack((x_vals[:1], y_vals[:1], z_vals[:1]))
    traj_poly = pv.lines_from_points(initial_pts)
    plotter.add_mesh(traj_poly, color="magenta", line_width=2.5, label="Flight Path")

    # --- Precise Camera Setup ---
    focal_point = np.array([0.0, 0.0, 0.6])
    angle_rad = np.radians(155.0)
    dist = 7
    cam_x = focal_point[0] + dist * np.cos(angle_rad)
    cam_y = focal_point[1] + dist * np.sin(angle_rad)
    cam_z = focal_point[2]

    plotter.camera.position = (cam_x, cam_y, cam_z)
    plotter.camera.focal_point = focal_point
    plotter.camera.view_up = (0.0, 0.0, 1.0)
    plotter.camera.zoom(2.0)

    plotter.add_axes()
    plotter.show(interactive=False, auto_close=False)

    duration = t_vals[-1] - t_vals[0]
    print(f"[INFO] Starting continuous looping flight playback ({duration:.2f} seconds per loop)...")

    start_wall_time = time.time()
    sim_start_time = t_vals[0]
    num_samples = len(t_vals)
    idx = 0

    try:
        while plotter.render_window is not None:
            current_wall_elapsed = time.time() - start_wall_time
            target_sim_time = sim_start_time + current_wall_elapsed

            while idx < num_samples - 1 and t_vals[idx + 1] <= target_sim_time:
                idx += 1

            # Automatically loop back to start when reaching the end
            if idx >= num_samples - 1:
                idx = 0
                start_wall_time = time.time()

            # Update drone pose
            px = x_vals[idx]
            py = y_vals[idx]
            pz = z_vals[idx]
            qw = qw_vals[idx]
            qx = qx_vals[idx]
            qy = qy_vals[idx]
            qz = qz_vals[idx]

            rot = Rotation.from_quat([qx, qy, qz, qw])
            rot_matrix = rot.as_matrix()

            transform = np.eye(4)
            transform[:3, :3] = rot_matrix
            transform[:3, 3] = [px, py, pz]
            drone_actor.user_matrix = transform

            # Update trajectory trail
            if idx > 0:
                pts = np.column_stack((x_vals[:idx + 1], y_vals[:idx + 1], z_vals[:idx + 1]))
                traj_poly.points = pts
                cells = np.full((idx, 3), 2, dtype=np.int64)
                cells[:, 1] = np.arange(idx)
                cells[:, 2] = np.arange(1, idx + 1)
                traj_poly.lines = cells.ravel()
            else:
                traj_poly.points = np.column_stack((x_vals[:1], y_vals[:1], z_vals[:1]))
                traj_poly.lines = np.zeros((0, 3), dtype=np.int64)

            # Update visible timer
            plotter.add_text(
                f"Time: {t_vals[idx]:.2f} / {t_vals[-1]:.2f} s",
                position="upper_left",
                font_size=18,
                color="black",
                name="timer",
            )

            plotter.update()
            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\n[INFO] Playback interrupted by user.")

    print("[INFO] Playback finished. Close the window to exit.")
    plotter.interactive()


if __name__ == "__main__":
    main()