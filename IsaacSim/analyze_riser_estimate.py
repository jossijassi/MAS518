"""Evaluates the riser detection from a CSV log written by riser_estimate_logger.py.
Run with normal python after a simulation run:  python3 analyze_riser_estimate.py

Prints the error statistics and saves four figures for the report:
    riser_estimate_xy.pdf          true and estimated x(t) and y(t)
    riser_estimate_error.pdf       position error over time
    riser_error_vs_speed.pdf       error against riser speed, split along and across the motion
    riser_error_vs_distance.pdf    error against the distance between the lidar and the riser

Why the error is split along and across the motion:
    The lidar sweeps the riser over a short time, while the whole scan carries one timestamp. If the
    estimate effectively describes the riser at a slightly different time than its timestamp, the
    error points along the direction of motion and grows with the speed: error_along = speed * delay.
    Noise, on the other hand, has no preferred direction. A large along-component that grows linearly
    with speed therefore shows a timing effect, and the slope of the fitted line estimates the delay."""
import csv
import os
import numpy as np
import matplotlib.pyplot as plt

# ---------------------------------------------------------------------------- settings
SCRIPT_FOLDER = os.path.dirname(os.path.abspath(__file__))
CSV_PATH = os.path.join(SCRIPT_FOLDER, "logs", "riser_estimate.csv")
FIGURE_FOLDER = os.path.join(SCRIPT_FOLDER, "logs")
SKIP_FIRST_SECONDS = 2.0        # leave out the start of the run, before the sensor and the node are running
FIGURE_SIZE_INCHES = (6.5, 4.5) # fits the text width of an A4 report
LIDAR_POSITION_XY = (2.15, 2.85)  # [m] world position of the lidar, LIDAR_POS in sim_config.py
MINIMUM_SPEED_FOR_DIRECTION = 0.02  # [m/s] below this the direction of motion is too uncertain to split the error
SPEED_BIN_WIDTH = 0.1           # [m/s] width of the speed bins in the printed table


def load_log(csv_path):
    """Returns (number of scans published, dict of numpy arrays with one entry per estimate).
    The column scans_published counts the scans published so far, so its last value is the total."""
    with open(csv_path, newline="") as csv_file:
        rows = list(csv.reader(csv_file))
    column_names = rows[0]
    data_rows = [row for row in rows[1:] if len(row) == len(column_names)]   # skips a half-written last row
    columns = {}
    for column_index, name in enumerate(column_names):
        values = [row[column_index] for row in data_rows]
        columns[name] = np.array(values) if name == "frame_id" else np.array(values, dtype=float)
    scans_published = int(columns["scans_published"][-1]) if len(data_rows) else 0
    return scans_published, columns


def fit_line(x_values, y_values):
    """Least-squares line y = slope * x + intercept. Returns (slope, intercept, correlation coefficient)."""
    slope, intercept = np.polyfit(x_values, y_values, 1)
    correlation = np.corrcoef(x_values, y_values)[0, 1]
    return slope, intercept, correlation


def main():
    scans_published, log = load_log(CSV_PATH)
    if len(log["t"]) == 0:
        print("The log contains no estimates. Was riser_detector running on the controller PC?")
        return

    # drop the start-up phase
    keep = log["t"] >= log["t"][0] + SKIP_FIRST_SECONDS
    time = log["t"][keep]
    truth_x, truth_y = log["truth_x"][keep], log["truth_y"][keep]
    estimate_x, estimate_y = log["estimate_x"][keep], log["estimate_y"][keep]

    error_x = estimate_x - truth_x
    error_y = estimate_y - truth_y
    error_distance = np.hypot(error_x, error_y)

    # ------------------------------------------------------------------ velocity of the riser
    # The ground truth is smooth, so its numerical derivative gives the true velocity. np.gradient
    # handles uneven time steps, which occur when a scan gives no estimate.
    velocity_x = np.gradient(truth_x, time)
    velocity_y = np.gradient(truth_y, time)
    speed = np.hypot(velocity_x, velocity_y)

    # split the error into the part along the direction of motion and the part across it
    moving = speed > MINIMUM_SPEED_FOR_DIRECTION
    direction_x = np.where(moving, velocity_x / np.maximum(speed, 1e-9), 0.0)
    direction_y = np.where(moving, velocity_y / np.maximum(speed, 1e-9), 0.0)
    error_along_motion = error_x * direction_x + error_y * direction_y      # > 0: estimate ahead of the riser
    error_across_motion = -error_x * direction_y + error_y * direction_x

    # distance between the lidar and the riser center
    distance_to_lidar = np.hypot(truth_x - LIDAR_POSITION_XY[0], truth_y - LIDAR_POSITION_XY[1])

    # ------------------------------------------------------------------ overall statistics
    duration = time[-1] - time[0]
    detection_share = len(log["t"]) / scans_published if scans_published else float("nan")

    print("Overall")
    print(f"  Estimates analysed:      {len(time)} over {duration:.1f} s")
    print(f"  Scans published:         {scans_published}")
    print(f"  Scans with an estimate:  {detection_share * 100:.1f} %")
    print(f"  Mean error x / y:        {np.mean(error_x) * 1000:+.1f} mm / {np.mean(error_y) * 1000:+.1f} mm  (bias)")
    print(f"  RMS position error:      {np.sqrt(np.mean(error_distance ** 2)) * 1000:.1f} mm")
    print(f"  Mean position error:     {np.mean(error_distance) * 1000:.1f} mm")
    print(f"  95th percentile error:   {np.percentile(error_distance, 95) * 1000:.1f} mm")
    print(f"  Maximum position error:  {np.max(error_distance) * 1000:.1f} mm")
    print(f"  Frames in the log:       {', '.join(sorted(set(str(frame) for frame in log['frame_id'])))}")

    # ------------------------------------------------------------------ error against speed
    along_slope, along_intercept, along_correlation = fit_line(speed[moving], error_along_motion[moving])
    total_slope, total_intercept, total_correlation = fit_line(speed, error_distance)
    rms_along = np.sqrt(np.mean(error_along_motion[moving] ** 2))
    rms_across = np.sqrt(np.mean(error_across_motion[moving] ** 2))

    print("\nError against speed")
    print(f"  Speed range:             {np.min(speed):.2f} to {np.max(speed):.2f} m/s")
    print(f"  RMS error along motion:  {rms_along * 1000:.1f} mm")
    print(f"  RMS error across motion: {rms_across * 1000:.1f} mm")
    print(f"  Along-motion fit:        error = {along_slope * 1000:+.1f} mm per m/s * speed "
          f"{along_intercept * 1000:+.1f} mm   (r = {along_correlation:.2f})")
    print(f"  Effective delay:         {-along_slope * 1000:.1f} ms  "
          f"({'estimate lags behind the riser' if along_slope < 0 else 'estimate leads the riser'})")
    print(f"  Total error fit:         error = {total_slope * 1000:.1f} mm per m/s * speed "
          f"{total_intercept * 1000:+.1f} mm   (r = {total_correlation:.2f})")

    print(f"\n  {'Speed [m/s]':>14}  {'Estimates':>9}  {'RMS error [mm]':>14}  {'Max error [mm]':>14}")
    bin_edges = np.arange(0.0, np.max(speed) + SPEED_BIN_WIDTH, SPEED_BIN_WIDTH)
    for lower_edge, upper_edge in zip(bin_edges[:-1], bin_edges[1:]):
        in_bin = (speed >= lower_edge) & (speed < upper_edge)
        if np.any(in_bin):
            print(f"  {lower_edge:5.2f} - {upper_edge:4.2f}  {np.sum(in_bin):9d}  "
                  f"{np.sqrt(np.mean(error_distance[in_bin] ** 2)) * 1000:14.1f}  "
                  f"{np.max(error_distance[in_bin]) * 1000:14.1f}")

    # ------------------------------------------------------------------ error against distance
    distance_slope, distance_intercept, distance_correlation = fit_line(distance_to_lidar, error_distance)
    print("\nError against distance to the lidar")
    print(f"  Distance range:          {np.min(distance_to_lidar):.2f} to {np.max(distance_to_lidar):.2f} m")
    print(f"  Fit:                     error = {distance_slope * 1000:+.1f} mm per m * distance "
          f"{distance_intercept * 1000:+.1f} mm   (r = {distance_correlation:.2f})")

    relative_time = time - time[0]

    # ------------------------------------------------------------------ figure 1: x(t) and y(t)
    figure, (axis_x, axis_y) = plt.subplots(2, 1, sharex=True, figsize=FIGURE_SIZE_INCHES)
    axis_x.plot(relative_time, truth_x, color="black", linewidth=1.5, label="Ground truth")
    axis_x.plot(relative_time, estimate_x, color="tab:blue", linewidth=1.0, linestyle="--", label="Estimate")
    axis_x.set_ylabel("$x$ [m]")
    axis_x.legend(loc="upper right")
    axis_x.grid(True, alpha=0.3)
    axis_y.plot(relative_time, truth_y, color="black", linewidth=1.5)
    axis_y.plot(relative_time, estimate_y, color="tab:blue", linewidth=1.0, linestyle="--")
    axis_y.set_ylabel("$y$ [m]")
    axis_y.set_xlabel("Time [s]")
    axis_y.grid(True, alpha=0.3)
    figure.tight_layout()
    figure.savefig(os.path.join(FIGURE_FOLDER, "riser_estimate_xy.pdf"))

    # ------------------------------------------------------------------ figure 2: error over time
    figure, axis_error = plt.subplots(figsize=(FIGURE_SIZE_INCHES[0], FIGURE_SIZE_INCHES[1] * 0.6))
    axis_error.plot(relative_time, error_distance * 1000, color="tab:blue", linewidth=1.0, label="Position error")
    axis_speed = axis_error.twinx()                  # speed on a second axis, to show that they follow each other
    axis_speed.plot(relative_time, speed, color="gray", linewidth=1.0, alpha=0.6, label="Riser speed")
    axis_error.set_xlabel("Time [s]")
    axis_error.set_ylabel("Position error [mm]")
    axis_speed.set_ylabel("Speed [m/s]", color="gray")
    axis_error.grid(True, alpha=0.3)
    lines = axis_error.get_lines() + axis_speed.get_lines()
    axis_error.legend(lines, [line.get_label() for line in lines], loc="upper right")
    figure.tight_layout()
    figure.savefig(os.path.join(FIGURE_FOLDER, "riser_estimate_error.pdf"))

    # ------------------------------------------------------------------ figure 3: error against speed
    speed_for_line = np.linspace(0.0, np.max(speed), 50)
    figure, (axis_along, axis_across) = plt.subplots(1, 2, sharey=True, figsize=FIGURE_SIZE_INCHES)
    axis_along.scatter(speed[moving], error_along_motion[moving] * 1000, s=4, color="tab:blue", alpha=0.5)
    axis_along.plot(speed_for_line, (along_slope * speed_for_line + along_intercept) * 1000, color="black",
                    linewidth=1.2, label=f"Fit, delay {-along_slope * 1000:.0f} ms")
    axis_along.set_title("Along the motion")
    axis_along.set_xlabel("Riser speed [m/s]")
    axis_along.set_ylabel("Error [mm]")
    axis_along.legend(loc="best")
    axis_along.grid(True, alpha=0.3)
    axis_across.scatter(speed[moving], error_across_motion[moving] * 1000, s=4, color="tab:orange", alpha=0.5)
    axis_across.set_title("Across the motion")
    axis_across.set_xlabel("Riser speed [m/s]")
    axis_across.grid(True, alpha=0.3)
    figure.tight_layout()
    figure.savefig(os.path.join(FIGURE_FOLDER, "riser_error_vs_speed.pdf"))

    # ------------------------------------------------------------------ figure 4: error against distance
    figure, axis_distance = plt.subplots(figsize=(FIGURE_SIZE_INCHES[0], FIGURE_SIZE_INCHES[1] * 0.7))
    scatter = axis_distance.scatter(distance_to_lidar, error_distance * 1000, s=4, c=speed, cmap="viridis")
    figure.colorbar(scatter, ax=axis_distance, label="Riser speed [m/s]")
    axis_distance.set_xlabel("Distance from lidar to riser center [m]")
    axis_distance.set_ylabel("Position error [mm]")
    axis_distance.grid(True, alpha=0.3)
    figure.tight_layout()
    figure.savefig(os.path.join(FIGURE_FOLDER, "riser_error_vs_distance.pdf"))

    print(f"\nFigures saved to {FIGURE_FOLDER}")
    plt.show()


if __name__ == "__main__":
    main()
