import os
import sys
sys.path.append('src')

# Draw the figures without opening a window for each of them
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from visualisation import mapper, read_data

# Plot every solution of the overnight sensitivity run (sensitivity.py) for appendix D
INSTANCE_FILE = "data/Paper_data/C30_0.5_R8.txt"
SOL_DIR = "data/output/sensitivity"
OUTPUT_DIR = "data/output/images/appendix"

# Run name -> text added to the title of the figure
# ev_battery_15 is left out: it found no solution, so there is no .sol file
TITLES = {
    "reference_111": "weights (1, 1, 1)",
    "single_f1": "energy only",
    "single_f2": "cost only",
    "single_f3": "completion time only",
    "baseline_equal": "equal weights",
    "weights_0.0_0.25_0.75": "weights (0, 0.25, 0.75)",
    "weights_0.0_0.5_0.5": "weights (0, 0.5, 0.5)",
    "weights_0.0_0.75_0.25": "weights (0, 0.75, 0.25)",
    "weights_0.25_0.0_0.75": "weights (0.25, 0, 0.75)",
    "weights_0.25_0.25_0.5": "weights (0.25, 0.25, 0.5)",
    "weights_0.25_0.5_0.25": "weights (0.25, 0.5, 0.25)",
    "weights_0.25_0.75_0.0": "weights (0.25, 0.75, 0)",
    "weights_0.5_0.0_0.5": "weights (0.5, 0, 0.5)",
    "weights_0.5_0.25_0.25": "weights (0.5, 0.25, 0.25)",
    "weights_0.5_0.5_0.0": "weights (0.5, 0.5, 0)",
    "weights_0.75_0.0_0.25": "weights (0.75, 0, 0.25)",
    "weights_0.75_0.25_0.0": "weights (0.75, 0.25, 0)",
    "drone_fixed_cost_200": "drone fixed cost 200",
    "drone_fixed_cost_100": "drone fixed cost 100",
    "drone_fixed_cost_50": "drone fixed cost 50",
    "drone_fixed_cost_0": "drone fixed cost 0",
    "wind_5": "wind 5 m/s",
    "wind_10": "wind 10 m/s",
    "traffic_0.25": "traffic scaled to 0.25",
    "traffic_0.75": "traffic scaled to 0.75",
    "drone_area_0.303": "drone area 0.303 m2",
    "ev_area_2.5": "EV area 2.5 m2",
    "ev_battery_30": "battery 30 kWh",
}

# Wind runs: the wind speed in the scenario is changed, so the drone range and the wind text match the run
WIND = {"wind_5": 5.0, "wind_10": 10.0}

os.makedirs(OUTPUT_DIR, exist_ok=True)

for run, label in TITLES.items():
    sol_file = os.path.join(SOL_DIR, f"{run}.sol")
    if not os.path.exists(sol_file):
        print(f"{run}: no solution file found, skipped")
        continue

    inst = read_data(INSTANCE_FILE)
    inst["name"] = f"{inst['name']}, {label}"
    if run in WIND:
        inst["scenario"]["wind_speed"] = WIND[run]

    mapper(inst, save_fig=True,
           output_file=os.path.join(OUTPUT_DIR, f"{run}.png"),
           sol_file=sol_file)
    plt.close("all")
    print(f"{run}: saved")

print(f"\nAll figures saved in {OUTPUT_DIR}")
