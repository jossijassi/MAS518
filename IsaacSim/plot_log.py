"""Plots a CSV log written by plots.py. Run with normal python after a simulation run."""
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib
matplotlib.use("TkAgg")

LOG = "/home/pc/MAS518/IsaacSim/logs/run.csv"

d = pd.read_csv(LOG)
d.plot(x="t", y=["pos_err [cm]", "track_err [cm]"], grid=True)
plt.xlabel("t [s]")
plt.show()