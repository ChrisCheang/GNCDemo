from datetime import datetime
import glob
import os
import folium
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# ==========================================
# --- USER CONFIGURATION ---
#   True  -> Generate an interactive web map with background map tiles (Folium)
#   False -> Plot a clean 2D North-West meter deviation plot (Matplotlib)
USE_MAP_OVERLAY = False
# ==========================================


def select_csv_file():
    """Scans the directory for gngga_*.csv files and prompts the user to select one."""
    csv_files = glob.glob("gngga_*.csv")

    if not csv_files:
        print("[ERROR] No 'gngga_*.csv' files found in the current directory.")
        return None

    print("\n--- Available GNGGA Log Files ---")
    for idx, filename in enumerate(csv_files):
        file_size = os.path.getsize(filename)
        mod_time = datetime.fromtimestamp(
            os.path.getmtime(filename)
        ).strftime("%Y-%m-%d %H:%M:%S")
        print(f"[{idx}] {filename} ({file_size} bytes, modified: {mod_time})")

    while True:
        try:
            choice = input(
                f"\nEnter the index (0-{len(csv_files)-1}) of the file to parse: "
            ).strip()
            selected_idx = int(choice)
            if 0 <= selected_idx < len(csv_files):
                selected_file = csv_files[selected_idx]
                print(f"[INFO] Selected file: {selected_file}")
                return selected_file
            else:
                print("[ERROR] Invalid index range. Please try again.")
        except ValueError:
            print("[ERROR] Please enter a valid integer.")


def main():
    filename = select_csv_file()
    if not filename:
        return

    try:
        df = pd.read_csv(filename)
    except Exception as e:
        print(f"[ERROR] Failed to read CSV file: {e}")
        return

    # Clean data based on mode
    if USE_MAP_OVERLAY:
        df_filtered = df.dropna(
            subset=["Latitude", "Longitude", "System_Timestamp"]
        ).copy()
    else:
        df_filtered = df.dropna(
            subset=["North_Dev_m", "West_Dev_m", "System_Timestamp"]
        ).copy()

    if df_filtered.empty:
        print(
            "[WARNING] No valid position records found in this CSV for the selected mode."
        )
        return

    print(
        f"[INFO] Parsing {len(df_filtered)} records (Mode: {'Map Overlay' if USE_MAP_OVERLAY else '2D Meter Deviation'})..."
    )

    timestamps = pd.to_datetime(df_filtered["System_Timestamp"])
    time_seconds = (timestamps - timestamps.iloc[0]).dt.total_seconds().values

    # --- OPTION A: INTERACTIVE WEB MAP (FOLIUM) ---
    if USE_MAP_OVERLAY:
        lats = df_filtered["Latitude"].values
        lons = df_filtered["Longitude"].values

        map_center = [lats[0], lons[0]]

        # Initialize map using ESRI World Imagery (Satellite) tiles (No API key required)
        m = folium.Map(
            location=map_center,
            zoom_start=18,
            control_scale=True,
            tiles="https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
            attr="Esri &mdash; Source: Esri, i-cubed, USDA, USGS, AEX, GeoEye, Getmapping, Aerogrid, IGN, IGP, swisstopo, and the GIS User Community",
        )

        t_min, t_max = time_seconds.min(), time_seconds.max()
        t_range = (t_max - t_min) if (t_max - t_min) > 0 else 1.0

        for lat, lon, t_sec, ts in zip(
            lats, lons, time_seconds, df_filtered["System_Timestamp"]
        ):
            norm_t = (t_sec - t_min) / t_range
            red = int(255 * norm_t)
            blue = int(255 * (1 - norm_t))
            color_hex = f"#{red:02x}55{blue:02x}"

            folium.CircleMarker(
                location=[lat, lon],
                radius=5,
                color=color_hex,
                fill=True,
                fill_color=color_hex,
                fill_opacity=0.9,
                popup=f"Time: {ts}<br>Elapsed: {t_sec:.1f}s<br>Lat: {lat:.7f}<br>Lon: {lon:.7f}",
            ).add_to(m)

        folium.Marker(
            location=[lats[0], lons[0]],
            popup="Start Origin",
            icon=folium.Icon(color="green", icon="play"),
        ).add_to(m)

        folium.Marker(
            location=[lats[-1], lons[-1]],
            popup="End Point",
            icon=folium.Icon(color="red", icon="stop"),
        ).add_to(m)

        output_html = "gngga_map.html"
        m.save(output_html)
        print(f"[INFO] Map saved successfully to {output_html}")
        print("[INFO] Opening map in your default web browser...")
        os.startfile(output_html)

    # --- OPTION B: 2D NORTH-WEST METER DEVIATION PLOT (MATPLOTLIB) ---
    else:
        north = df_filtered["North_Dev_m"].values
        west = df_filtered["West_Dev_m"].values

        plt.figure(figsize=(10, 8))
        scatter = plt.scatter(
            west,
            north,
            c=time_seconds,
            cmap="viridis",
            s=15,
            edgecolor="none",
        )

        cbar = plt.colorbar(scatter)
        cbar.set_label("Elapsed Time (seconds)", fontsize=12)

        plt.axhline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.7)
        plt.axvline(0, color="gray", linestyle="--", linewidth=0.8, alpha=0.7)

        plt.title(
            f"UAV Trajectory Track (NWU Convention)\nFile: {filename}",
            fontsize=14,
            fontweight="bold",
        )
        plt.xlabel("West Deviation (meters) [W]", fontsize=12)
        plt.ylabel("North Deviation (meters) [N]", fontsize=12)
        plt.grid(True, linestyle=":", alpha=0.6)
        plt.axis("equal")

        plt.scatter(
            west[0],
            north[0],
            color="lime",
            s=100,
            marker="o",
            label="Start (Origin)",
            edgecolor="black",
        )
        plt.scatter(
            west[-1],
            north[-1],
            color="red",
            s=100,
            marker="X",
            label="End Point",
            edgecolor="black",
        )
        plt.legend(loc="upper right")

        print("[INFO] Rendering 2D deviation plot...")
        plt.tight_layout()
        plt.show()

        # Second plot: RTK altitude variation over time
        if "Altitude_m" in df_filtered.columns:
            alt_mask = df_filtered["Altitude_m"].notna().values
            if np.any(alt_mask):
                alt_t = time_seconds[alt_mask]
                alt_m = df_filtered["Altitude_m"].values[alt_mask]

                plt.figure(figsize=(10, 5))
                plt.plot(alt_t, alt_m, linewidth=1.5, color="tab:blue")
                plt.ylim(alt_m.min(), alt_m.max())
                plt.title(
                    f"RTK Altitude vs. Time\nFile: {filename}",
                    fontsize=14,
                    fontweight="bold",
                )
                plt.xlabel("Elapsed Time (seconds)", fontsize=12)
                plt.ylabel("Altitude (meters)", fontsize=12)
                plt.grid(True, linestyle=":", alpha=0.6)

                print("[INFO] Rendering RTK altitude vs. time plot...")
                plt.tight_layout()
                plt.show()
            else:
                print("[WARNING] No valid Altitude_m values found for altitude plot.")
        else:
            print("[WARNING] 'Altitude_m' column not found in CSV; skipping altitude plot.")


if __name__ == "__main__":
    main()