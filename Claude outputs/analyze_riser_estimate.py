"""Evaluates the riser detection from a CSV log written by riser_estimate_logger.py.
Run with normal python after a simulation run:  python3 analyze_riser_estimate.py

Prints the error statistics and saves two figures for the report:
    riser_estimate_xy.pdf      true and estimated x(t) and y(t)
    riser_estimate_error.pdf   position error over time"""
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

    duration = time[-1] - time[0]
    detection_share = len(log["t"]) / scans_published if scans_published else float("nan")

    print(f"Estimates analysed:      {len(time)} over {duration:.1f} s")
    print(f"Scans published:         {scans_published}")
    print(f"Scans with an estimate:  {detection_share * 100:.1f} %")
    print(f"Mean error x / y:        {np.mean(error_x) * 1000:+.1f} mm / {np.mean(error_y) * 1000:+.1f} mm  (bias)")
    print(f"RMS position error:      {np.sqrt(np.mean(error_distance ** 2)) * 1000:.1f} mm")
    print(f"Mean position error:     {np.mean(error_distance) * 1000:.1f} mm")
    print(f"95th percentile error:   {np.percentile(error_distance, 95) * 1000:.1f} mm")
    print(f"Maximum position error:  {np.max(error_distance) * 1000:.1f} mm")
    print(f"Frames in the log:       {', '.join(sorted(set(str(frame) for frame in log['frame_id'])))}")

    relative_time = time - time[0]

    # figure 1: true and estimated position along each axis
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

    # figure 2: position error over time
    figure, axis = plt.subplots(figsize=(FIGURE_SIZE_INCHES[0], FIGURE_SIZE_INCHES[1] * 0.6))
    axis.plot(relative_time, error_distance * 1000, color="tab:blue", linewidth=1.0)
    axis.set_xlabel("Time [s]")
    axis.set_ylabel("Position error [mm]")
    axis.grid(True, alpha=0.3)
    figure.tight_layout()
    figure.savefig(os.path.join(FIGURE_FOLDER, "riser_estimate_error.pdf"))

    print(f"Figures saved to {FIGURE_FOLDER}")
    plt.show()


if __name__ == "__main__":
    main()
