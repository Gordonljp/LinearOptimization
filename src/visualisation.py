import math
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.cm as cm
from data.parameter import DroneData, EnvParams
from data.solution_reform import sol_reform

## This file reads instance files into the dict format used by model.Model and maps them.
## read_data() parses an instance file (Paper_data or data_gen output) into an instance dict
## mapper() displays the bare map with the drone range around the depot
## Todo: a second function that displays the EV routes and the customers served by drones

# Column order of every instance file (header names differ between files, the order does not)
COLUMNS = ("label", "type", "x", "y", "demand", "temp", "humidity", "wind", "traffic", "wind_dir")


class Scenario(dict):
    """Scenario values as a dict whose keys can also be read as attributes.

    model.py reads the scenario both as I["scenario"]["traffic_level"] and as sc.wind_speed,
    so it has to support both ways of access.
    """

    def __getattr__(self, name):
        try:
            return self[name]
        except KeyError:
            raise AttributeError(name) from None


def lst_to_dict(lst, arg_names=COLUMNS):
    """Map one whitespace-split row of an instance file onto its column names.

    The label and node type stay strings, every other column is converted to float.
    """
    if len(lst) < len(arg_names):
        raise ValueError(f"expected {len(arg_names)} columns, got {len(lst)}: {lst}")
    row = dict(zip(arg_names, lst))
    for key in arg_names[2:]:
        row[key] = float(row[key])
    return row


def read_data(data: str, n_vehicles: int = 3, n_drones: int = 3) -> dict:
    """Read an instance file into the instance dict expected by model.Model.

    Node ids follow Section 3.2: depot 0, customers 1..n, stations n+1..n+e
    (the model adds the dummy return depot n+e+1 itself). The original labels
    (D0, C1, S1, ...) are kept under "label".
    The instance files hold no fleet size, so it is set by n_vehicles and n_drones.
    """
    with open(data, "r") as file:
        lines = file.readlines()

    # Skip header and blank lines
    rows = [lst_to_dict(line.split()) for line in lines[1:] if line.strip()]

    depots = [r for r in rows if r["type"] == "d"]
    customers = [r for r in rows if r["type"] == "c"]
    stations = [r for r in rows if r["type"] == "s"]
    if len(depots) != 1:
        raise ValueError(f"{data}: expected exactly one depot, found {len(depots)}")
    dep = depots[0]

    # Scenario values are equal on every row, so they are taken from the depot row.
    # Humidity is used as a fraction; Paper_data stores it in percent.
    humidity = dep["humidity"] / 100 if dep["humidity"] > 1 else dep["humidity"]
    scenario = Scenario(
        temperature=dep["temp"],          # deg C
        humidity=humidity,                # fraction
        wind_speed=dep["wind"],           # m/s
        wind_direction=dep["wind_dir"],   # degrees
        traffic_level=dep["traffic"],     # traffic indicator at the depot (0-1)
    )

    n = len(customers)
    return {
        "name": data.replace("\\", "/").split("/")[-1].replace(".txt", ""),
        "depot": {"id": 0, "label": dep["label"], "x": dep["x"], "y": dep["y"], "demand_kg": 0.0},
        "customers": [
            {"id": k, "label": r["label"], "x": r["x"], "y": r["y"],
             "demand_kg": r["demand"], "traffic": r["traffic"]}
            for k, r in enumerate(customers, start=1)
        ],
        "stations": [
            {"id": n + k, "label": r["label"], "x": r["x"], "y": r["y"], "traffic": r["traffic"]}
            for k, r in enumerate(stations, start=1)
        ],
        "fleet": {"n_vehicles": n_vehicles, "n_drones": n_drones},
        "scenario": scenario,
    }


def drone_range(scenario, dr: DroneData = DroneData(), env: EnvParams = EnvParams(), n_angles: int = 361):
    """Maximum flight distance [km] from the depot for every direction of travel.

    Uses the drone energy model of model.drone_energy (Eq. 7-9): outbound at full load
    capacity, back empty against the reversed relative wind, no altitude change.
    Returns the travel angles [deg] and the matching maximum distances [km].
    """
    s = dr.average_drone_speed / 3.6                                                  # km/h -> m/s
    w = scenario["wind_speed"]
    rho = env.rho0 * (1 - env.humidity_coef * (scenario["humidity"] - env.humidity_ref))   # Eq. 2
    eta = dr.eta * math.exp(
        -dr.alpha * (scenario["temperature"] - dr.T_opt) ** 2)  # Eq. 8

    def kwh_per_km(theta, load):
        s_rel2 = s**2 + w**2 - 2 * s * w * math.cos(theta - math.radians(scenario["wind_direction"]))
        drag = 0.5 * rho * dr.xi * dr.area * s_rel2 / eta * 1000 / 3.6e6
        return drag + dr.additional_energy_coefficient * (dr.drone_curb_mass + load)

    angles = np.linspace(0, 360, n_angles)
    ranges = np.array([
        dr.drone_battery_capacity / (kwh_per_km(math.radians(a), dr.drone_load_capacity)
                                     + kwh_per_km(math.radians(a) + math.pi, 0.0))
        for a in angles
    ])
    return angles, ranges


def mapper(data,
           save_fig: bool = False,
           output_file: str = "data/output/images/bare_map.png",
           sol_file: str = "model_solution.sol"
           ) -> None:
    """Plot depot, stations, customers and the drone range around the depot.

    data is either the path of an instance file or an instance dict from read_data().
    """
    inst = read_data(data) if isinstance(data, str) else data
    depot, stations, customers = inst["depot"], inst["stations"], inst["customers"]
    sc = inst["scenario"]

    # Initialize figure
    fig, ax = plt.subplots(figsize=(10, 8))

    # Plot depot
    ax.scatter(depot["x"], depot["y"], marker="*", s=250, color="red",
               edgecolors="black", label="Depot", zorder=3)

    # Plot charging stations
    if stations:
        ax.scatter([n["x"] for n in stations], [n["y"] for n in stations], marker="s", s=100,
                   color="green", edgecolors="black", label="Charging Stations", zorder=2)

    # Plot customers
    if customers:
        ax.scatter([n["x"] for n in customers], [n["y"] for n in customers], marker="o", s=60,
                   color="royalblue", edgecolors="black", label="Customers", zorder=2)

    # Add node labels
    for node in [depot] + stations + customers:
        ax.annotate(node["label"], (node["x"], node["y"]), xytext=(5, 5),
                    textcoords="offset points", fontsize=8)

    # Drone range around the depot, based on wind speed and direction
    angles, ranges = drone_range(sc)
    dx = ranges * np.cos(np.radians(angles)) + depot["x"]
    dy = ranges * np.sin(np.radians(angles)) + depot["y"]
    ax.fill(dx, dy, color="salmon", alpha=0.3, label="Drone range (full load)")
    ax.plot(dx, dy, color="red")

    ## Solution ploting (Only for the EVs currently)
    if sol_file:
        ev_trail, d_trail = sol_reform(sol_file)
        nodes = [depot] + customers + stations
        # Dynamic Color Coding for each vehicle
        n_vehicles = set(ev_trail[i][2] for i in range(len(ev_trail)))
        cmap = plt.colormaps['tab20'].resampled(len(n_vehicles))
        colors = {
            vehicle: cmap(i)
            for i, vehicle in enumerate(n_vehicles)
        }
        if ev_trail:
            labeled_vehicles = set()   
            for i,j,_ in ev_trail:
                
                if _ ==0:
                    x_coords = nodes[i]["x"],nodes[j]["x"]
                    y_coords = nodes[i]["y"],nodes[j]["y"]
                    label = None;
                    if _ not in labeled_vehicles:
                        label = f"Vehicle {_ + 1}"
                        labeled_vehicles.add(_)
                    ax.plot(x_coords, y_coords, color=colors[_], linewidth=2,label=label)
                if _ ==1:
                    x_coords = nodes[i]["x"],nodes[j]["x"]
                    y_coords = nodes[i]["y"],nodes[j]["y"]
                    label = None;
                    if _ not in labeled_vehicles:
                        label = f"Vehicle {_ + 1}"
                        labeled_vehicles.add(_)
                    ax.plot(x_coords, y_coords, color=colors[_], linewidth=2,label=label)
                if _ ==2:
                    x_coords = nodes[i]["x"],nodes[j]["x"]
                    y_coords = nodes[i]["y"],nodes[j]["y"]
                    label = None;
                    if _ not in labeled_vehicles:
                        label = f"Vehicle {_ + 1}"
                        labeled_vehicles.add(_)
                    ax.plot(x_coords, y_coords, color=colors[_], linewidth=2,label=label)
        if d_trail:
            for i in d_trail:
                x_coords = depot["x"],nodes[i+1]["x"]
                y_coords = depot["y"],nodes[i+1]["y"]
                ax.plot(x_coords, y_coords, color="darkorange", linewidth=2, linestyle="--", label="Drone route" if "Drone route" not in ax.get_legend_handles_labels()[1] else None)



    # Formatting
    ax.set_xlabel("X Coordinate [km]")
    ax.set_ylabel("Y Coordinate [km]")
    ax.set_title("EV-Drone Routing Problem - " + inst["name"])
    ax.text(0.02, 0.95,
            f"wind speed: {sc['wind_speed']} m/s, wind direction: {sc['wind_direction']} degrees",
            transform=ax.transAxes, fontsize=10, verticalalignment="top")
    ax.legend()
    ax.grid(True, linestyle="--", alpha=0.5)
    ax.set_aspect("equal", adjustable="box")

    plt.tight_layout()

    # Save figure
    if save_fig:
        plt.savefig(output_file, dpi=300, bbox_inches="tight")

    plt.show()
