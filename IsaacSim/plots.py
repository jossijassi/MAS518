"""Live plots in dockable windows inside Isaac Sim, plus a CSV log of the time signals.

    plots = LivePlots([("tool_err [cm]", 0, 50), ...], csv_path="logs/run.csv")
    plots.update(t, {"tool_err [cm]": 3.2, ...})      # every frame
    plots.close()                                     # at the end, flushes the CSV

    xy_plot = RiserXYPlot(riser_radius, range_m=2.0)
    xy_plot.update(estimate_xy, truth_xy)             # every frame; either may be None

LivePlots: one scrolling line per signal (value over time), window "Plots".
RiserXYPlot: top-down view of the riser position, window "Riser XY": ground truth trail (white),
tracker estimate trail (blue), the riser circle at the current estimate, and the lidar at the origin.
Both windows dock as tabs next to the Property panel."""
import csv
import os
import math
from collections import deque
import numpy as np
import omni.ui as ui
from omni.ui import scene as sc


DOCK_NEXT_TO = "Property"          # existing window whose tab group the plot windows join


class LivePlots:
    def __init__(self, signals, window_samples=600, csv_path=None):
        """signals: list of (name, y_min, y_max). 600 samples = 10 s at 60 Hz."""
        self.names = [name for name, _, _ in signals]
        self.history = {name: deque([0.0] * window_samples, maxlen=window_samples) for name in self.names}
        self.plot_widgets = {}
        self.label_widgets = {}

        self.window = ui.Window("Plots", width=420, height=120 * len(signals))
        with self.window.frame:
            with ui.VStack(spacing=4):
                for name, y_min, y_max in signals:
                    self.label_widgets[name] = ui.Label(name, height=18)
                    self.plot_widgets[name] = ui.Plot(ui.Type.LINE, y_min, y_max, *self.history[name], height=90,
                                                      style={"color": 0xFF00C8FF, "background_color": 0xFF202020})
        self.window.deferred_dock_in(DOCK_NEXT_TO, ui.DockPolicy.DO_NOTHING)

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


class RiserXYPlot:
    """Top-down x/y view of the riser, drawn with omni.ui.scene (a 2D orthographic scene view)."""

    TRUTH_COLOR = 0xFFFFFFFF          # white  (ABGR as omni.ui wants it)
    ESTIMATE_COLOR = 0xFFFF9933       # blue
    RISER_COLOR = 0x80FF9933          # blue, half transparent
    LIDAR_COLOR = 0xFF33CCFF          # yellow
    GRID_COLOR = 0xFF404040

    def __init__(self, riser_radius, range_m=2.0, trail_samples=600):
        """range_m: half-width of the view in meters (the view shows -range..+range in x and y)."""
        self.riser_radius = riser_radius
        self.range_m = range_m
        self.truth_trail = deque(maxlen=trail_samples)
        self.estimate_trail = deque(maxlen=trail_samples)

        self.window = ui.Window("Riser XY", width=420, height=440)
        with self.window.frame:
            with ui.VStack(spacing=4):
                self.label = ui.Label("riser x/y [m]", height=18)
                self.scene_view = sc.SceneView(aspect_ratio_policy=sc.AspectRatioPolicy.PRESERVE_ASPECT_FIT)
                # orthographic projection that maps -range..+range meters onto the view
                self.scene_view.model.set_floats("projection", self._orthographic_projection(range_m))
                self.scene_view.model.set_floats("view", [1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1])
                with self.scene_view.scene:
                    self._draw_grid()
                    sc.Points([(0.0, 0.0, 0.0)], colors=[self.LIDAR_COLOR], sizes=[8])        # lidar / world origin
                    self.riser_circle = sc.Curve(self._circle_points(0.0, 0.0), thicknesses=[2.0],
                                                 colors=[self.RISER_COLOR], curve_type=sc.Curve.CurveType.LINEAR)
                    self.truth_curve = sc.Curve([(0, 0, 0), (0, 0, 0)], thicknesses=[2.0], colors=[self.TRUTH_COLOR],
                                                curve_type=sc.Curve.CurveType.LINEAR)
                    self.estimate_curve = sc.Curve([(0, 0, 0), (0, 0, 0)], thicknesses=[2.0],
                                                   colors=[self.ESTIMATE_COLOR], curve_type=sc.Curve.CurveType.LINEAR)
        self.window.deferred_dock_in(DOCK_NEXT_TO, ui.DockPolicy.DO_NOTHING)

    @staticmethod
    def _orthographic_projection(range_m):
        """Column-major 4x4 that maps x,y in [-range, range] to clip space [-1, 1]."""
        scale = 1.0 / range_m
        return [scale, 0, 0, 0,  0, scale, 0, 0,  0, 0, -1, 0,  0, 0, 0, 1]

    def _draw_grid(self):
        """1 m grid lines and the axes, for scale."""
        extent = self.range_m
        meters = range(-int(extent), int(extent) + 1)
        for m in meters:
            color = self.GRID_COLOR if m != 0 else 0xFF808080
            sc.Line((m, -extent, 0), (m, extent, 0), color=color, thickness=1)
            sc.Line((-extent, m, 0), (extent, m, 0), color=color, thickness=1)

    def _circle_points(self, center_x, center_y, segments=48):
        return [(center_x + self.riser_radius * math.cos(2 * math.pi * k / segments),
                 center_y + self.riser_radius * math.sin(2 * math.pi * k / segments), 0.0)
                for k in range(segments + 1)]

    def update(self, estimate_xy, truth_xy):
        """estimate_xy / truth_xy: (x, y) in meters or None."""
        if truth_xy is not None:
            self.truth_trail.append((float(truth_xy[0]), float(truth_xy[1]), 0.0))
            if len(self.truth_trail) >= 2:
                self.truth_curve.positions = list(self.truth_trail)
        if estimate_xy is not None:
            self.estimate_trail.append((float(estimate_xy[0]), float(estimate_xy[1]), 0.0))
            if len(self.estimate_trail) >= 2:
                self.estimate_curve.positions = list(self.estimate_trail)
            self.riser_circle.positions = self._circle_points(float(estimate_xy[0]), float(estimate_xy[1]))
            if truth_xy is not None:
                error_cm = 100.0 * float(np.hypot(estimate_xy[0] - truth_xy[0], estimate_xy[1] - truth_xy[1]))
                self.label.text = (f"riser  est=({estimate_xy[0]:+.3f}, {estimate_xy[1]:+.3f})  "
                                   f"true=({truth_xy[0]:+.3f}, {truth_xy[1]:+.3f}) m   err={error_cm:.1f} cm")
            else:
                self.label.text = f"riser  est=({estimate_xy[0]:+.3f}, {estimate_xy[1]:+.3f}) m"
        else:
            self.label.text = "riser  no estimate yet"