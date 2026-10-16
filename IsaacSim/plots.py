"""Live plots in a window inside Isaac Sim, plus a CSV log of the same signals.

    plots = LivePlots([("pos_err [cm]", 0, 20), ...], csv_path="logs/run.csv")
    plots.update(t, {"pos_err [cm]": 3.2, ...})      # every frame
    plots.close()                                     # at the end, flushes the CSV

Each signal gets its own scrolling line plot showing the last `window_samples` values."""
import csv
import os
from collections import deque
import omni.ui as ui


class LivePlots:
    def __init__(self, signals, window_samples=600, csv_path=None):
        """signals: list of (name, y_min, y_max). 600 samples = 10 s at 60 Hz."""
        self.names = [name for name, _, _ in signals]
        self.history = {name: deque([0.0] * window_samples, maxlen=window_samples) for name in self.names}
        self.plot_widgets = {}
        self.label_widgets = {}

        self.window = ui.Window("Plots", width=420, height=120 * len(signals))
        # dock as a tab next to "Property" instead of a floating window
        self.window.deferred_dock_in("Property", ui.DockPolicy.DO_NOTHING)
        with self.window.frame:
            with ui.VStack(spacing=4):
                for name, y_min, y_max in signals:
                    self.label_widgets[name] = ui.Label(name, height=18)
                    self.plot_widgets[name] = ui.Plot(ui.Type.LINE, y_min, y_max, *self.history[name], height=90,
                                                      style={"color": 0xFF00C8FF, "background_color": 0xFF202020})

        self.csv_writer = None
        if csv_path:
            os.makedirs(os.path.dirname(csv_path), exist_ok=True)
            self.csv_file = open(csv_path, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(["t"] + self.names)

    def update(self, t, values):
        """values: dict name -> float. A missing name keeps its previous value."""
        row = [t]
        for name in self.names:
            value = values.get(name)
            if value is None:
                value = self.history[name][-1]
            self.history[name].append(float(value))
            self.plot_widgets[name].set_data(*self.history[name])
            self.label_widgets[name].text = f"{name}: {value:.3f}"
            row.append(float(value))
        if self.csv_writer:
            self.csv_writer.writerow(row)

    def close(self):
        if self.csv_writer:
            self.csv_file.close()
