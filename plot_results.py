import sys
sys.path.append('src')

from visualisation import mapper

# Plot the solutions saved by sensitivity.py
INSTANCE_FILE = "data/Paper_data/C30_0.5_R8.txt"
RUNS = ["reference_111", "single_f1", "baseline_equal", "ev_battery_30"]

for run in RUNS:
    mapper(INSTANCE_FILE, save_fig=True,
           output_file=f"data/output/images/{run}.png",
           sol_file=f"data/output/sensitivity/{run}.sol")