import os
import sys
import csv
import copy
import dataclasses

from gurobipy import GRB

# model.py and visualisation.py are in the src folder, so add it to the places Python searches
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), "src"))

from model import Model
from visualisation import read_data
from data.parameter import EVData, DroneData, EnvParams

# Settings of the sensitivity analysis
INSTANCE_FILE = "data/Paper_data/C30_0.5_R8.txt"
TIME_LIMIT = 1200             # time limit per run [s], same as main.py
TIME_LIMIT_SCENARIOS = 1800   # time limit for each forced-drone multi-scenario run [s]
EPS = 1e-3                    # small weight kept on objectives that are switched off
WEIGHT_STEP = 0.25            # step of the weight grid, 0.25 gives 15 weight combinations
OUTPUT_DIR = "data/output/sensitivity"
RESULTS_FILE = os.path.join(OUTPUT_DIR, "sensitivity_results.csv")
DRONE_FILE = os.path.join(OUTPUT_DIR, "drone_breakeven.csv")

FIELDS = ["run", "w1", "w2", "w3", "status", "gap", "runtime", "f1", "f2", "f3",
          "evs", "n_drone_customers", "drone_customers", "station_visits"]
DRONE_FIELDS = ["run", "customer", "demand_kg", "delta_obj", "delta_obj_lower", "cost_reduction", "breakeven_fixed_cost"]


def load_instance():
    # Read the instance in the same way as main.py: dict with depot, customers, stations, fleet, scenario
    return read_data(INSTANCE_FILE)


def default_parameters():
    # Parameter objects with the baseline values from data/parameter.py
    return {"EV": EVData(), "DRONE": DroneData(), "ENV": EnvParams()}


def change_parameter(params, group, **changes):
    # Return a copy of the parameters with one or more values changed, e.g. change_parameter(p, "EV", area=2.5)
    new = dict(params)
    new[group] = dataclasses.replace(params[group], **changes)
    return new


def set_scenario(instance, name, value):
    # model.py reads the scenario both as sc.name and as sc["name"], so both are set when possible
    sc = instance["scenario"]
    try:
        setattr(sc, name, value)
    except AttributeError:
        pass
    try:
        sc[name] = value
    except TypeError:
        pass


def scale_traffic(instance, target_mean):
    # Scale the customer-specific traffic indicators so that their mean equals target_mean
    cust = instance["customers"]
    mean = sum(c.get("traffic", 0.0) for c in cust) / len(cust)
    if mean <= 0:
        raise ValueError("Customer traffic indicators are zero, cannot scale them")
    for c in cust:
        c["traffic"] = c.get("traffic", 0.0) * target_mean / mean


def weight_grid(step=WEIGHT_STEP):
    # All weight combinations (w1, w2, w3) on a grid with the given step that add up to 1
    n = round(1 / step)
    return [(i * step, j * step, (n - i - j) * step) for i in range(n + 1) for j in range(n + 1 - i)]


def raw_weights(weights, scale):
    # Convert normalised weights to the weights the model uses: w_k / f_k*, zero weights are replaced by EPS
    return tuple(max(w, EPS) / s for w, s in zip(weights, scale))


def summarise(m, run, weights):
    # Collect the objective values and the structure of the solution of one run
    g = m.model
    row = {"run": run, "w1": weights[0], "w2": weights[1], "w3": weights[2],
           "status": g.Status, "runtime": round(g.Runtime, 1)}
    if g.SolCount == 0:
        return row

    x, y, z = m.vars["x"].X, m.vars["y"].X, m.vars["z"].X
    ni = m.node_index

    # Drone customers by customer id (y is indexed by the position in the customer list, not by the node id)
    drones = [m.Nc[k] for k in range(y.shape[1]) if y[:, k].sum() > 0.5] if y.size else []

    row.update(gap=round(g.MIPGap, 4),
               f1=m.obj["f1"].getValue(), f2=m.obj["f2"].getValue(), f3=m.obj["f3"].X,
               evs=int(round(z.sum())),
               n_drone_customers=len(drones),
               drone_customers=" ".join(str(i) for i in drones),
               station_visits=int(round(sum(x[:, :, ni[j]].sum() for j in m.Ns))))
    return row


def save_row(row, filename=RESULTS_FILE, fields=FIELDS):
    # Append one row to a csv file, so results are kept even if a later run fails
    new = not os.path.exists(filename)
    with open(filename, "a", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore", restval="")
        if new:
            writer.writeheader()
        writer.writerow(row)


def solve_and_save(m, run, weights, starts):
    # Solve a model that has already been built, save its results and its solution file
    if starts:
        m.add_starts(starts)
    m.solve(time_limit=TIME_LIMIT)
    row = summarise(m, run, weights)
    save_row(row)
    if m.model.SolCount > 0:
        m.model.write(os.path.join(OUTPUT_DIR, f"{run}.sol"))
        starts.append(m.routing_solution())
    return row


def run_case(run, params, instance, weights, scale, starts):
    """
    Build and solve the model for one parameter setting.
    weights : normalised weights (w1, w2, w3), scale : values (f1*, f2*, f3*) used for normalisation
    starts  : list of earlier routing solutions, used as starting solutions for the solver
    """
    print(f"\n########## Run {run}: weights {weights} ##########")
    m = Model(params, raw_weights(weights, scale), copy.deepcopy(instance))
    row = solve_and_save(m, run, weights, starts)
    return m, row


def forced_drone_analysis(m, run, w2_raw):
    """
    Multi-scenario run, adapted from Gurobi's sensitivity.py example.
    For every drone-eligible customer that is served by an EV, one scenario forces drone 0 to serve it.
    The increase of the objective shows how much worse a drone delivery is, and how much the drone fixed cost
    must drop before the drone delivery breaks even.
    w2_raw : weight of f2 in the model objective (after normalisation)
    """
    g = m.model
    if g.SolCount == 0 or len(m.D) == 0:
        print(f"{run}: no solution or no drones in the fleet, forced-drone analysis skipped")
        return

    base_obj = g.ObjVal
    start = m.routing_solution()
    y_val = m.vars["y"].X
    cand = [i for i in m.C_elig if y_val[:, m.customer_index[i]].sum() < 0.5]
    if not cand:
        print(f"{run}: no drone-eligible customers served by an EV, forced-drone analysis skipped")
        return

    # One scenario per candidate customer: lower bound of y[0, i] set to 1 (drones are identical, so drone 0 is enough)
    y = m.vars["y"]
    g.NumScenarios = len(cand)
    for s, i in enumerate(cand):
        g.Params.ScenarioNumber = s
        y[0, m.customer_index[i]].item().ScenNLB = 1.0

    print(f"\n########## Run {run}: {len(cand)} forced-drone scenarios ##########")
    m.add_starts([start])
    g.Params.TimeLimit = TIME_LIMIT_SCENARIOS
    g.optimize()

    # The drone fixed cost appears in the objective with factor w2_raw, so lowering it by delta / w2_raw
    # makes the forced drone delivery as good as the original solution
    fixed_cost = m.DRONE.drone_fixed_cost
    for s, i in enumerate(cand):
        g.Params.ScenarioNumber = s
        val, bnd = g.ScenNObjVal, g.ScenNObjBound
        row = {"run": run, "customer": i, "demand_kg": m.q[i]}
        if val >= GRB.INFINITY:
            row["delta_obj"] = "infeasible" if bnd >= GRB.INFINITY else "no solution"
        else:
            delta = val - base_obj
            row.update(delta_obj=delta, delta_obj_lower=bnd - base_obj,
                       cost_reduction=delta / w2_raw,
                       breakeven_fixed_cost=fixed_cost - delta / w2_raw)
        save_row(row, DRONE_FILE, DRONE_FIELDS)

    g.NumScenarios = 0


def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    instance = load_instance()
    params = default_parameters()
    starts = []

    # Step 1: reference run with the original weights (1, 1, 1), used to estimate the size of each objective
    m_ref, ref = run_case("reference_111", params, instance, (1.0, 1.0, 1.0), (1.0, 1.0, 1.0), starts)
    if ref.get("f1") is None:
        raise RuntimeError("Reference run found no solution, increase TIME_LIMIT")
    size = (ref["f1"], ref["f2"], ref["f3"])

    # Step 2: single-objective runs, which give the normalisation values f_k*
    single = {}
    for k, name in enumerate(("f1", "f2", "f3")):
        w = [0.0, 0.0, 0.0]
        w[k] = 1.0
        single[name] = run_case(f"single_{name}", params, instance, tuple(w), size, starts)
    f_star = tuple(single[name][1][name] for name in ("f1", "f2", "f3"))
    print(f"\nNormalisation values f*: {f_star}")

    # Step 3: baseline with equal normalised weights, used for all parameter runs
    equal = (1 / 3, 1 / 3, 1 / 3)
    m_base, base = run_case("baseline_equal", params, instance, equal, f_star, starts)

    # Step 4: weight grid, one model with a new objective for every weight combination
    m_w = Model(params, raw_weights(equal, f_star), copy.deepcopy(instance))
    for w in weight_grid():
        if sorted(w) == [0.0, 0.0, 1.0]:
            continue  # single-objective runs are already done in step 2
        print(f"\n########## Run weights_{w[0]}_{w[1]}_{w[2]} ##########")
        m_w.set_weights(raw_weights(w, f_star))
        solve_and_save(m_w, f"weights_{w[0]}_{w[1]}_{w[2]}", w, starts)

    # Step 5: why is the drone not used? Forced drone deliveries for the cost-only and the equal-weight case
    forced_drone_analysis(single["f2"][0], "forced_drone_cost_only", raw_weights((EPS, 1.0, EPS), size)[1])
    forced_drone_analysis(m_base, "forced_drone_equal", raw_weights(equal, f_star)[1])

    # Drone fixed cost lowered step by step
    for cost in (200.0, 100.0, 50.0, 0.0):
        p = change_parameter(params, "DRONE", drone_fixed_cost=cost)
        run_case(f"drone_fixed_cost_{cost:g}", p, instance, equal, f_star, starts)

    # Step 6: model parameters, one at a time with equal weights
    for wind in (5.0, 10.0):
        inst = copy.deepcopy(instance)
        set_scenario(inst, "wind_speed", wind)
        run_case(f"wind_{wind:g}", params, inst, equal, f_star, starts)

    for traffic in (0.25, 0.75):
        inst = copy.deepcopy(instance)
        scale_traffic(inst, traffic)
        run_case(f"traffic_{traffic:g}", params, inst, equal, f_star, starts)

    run_case("drone_area_0.303", change_parameter(params, "DRONE", area=0.303), instance, equal, f_star, starts)
    run_case("ev_area_2.5", change_parameter(params, "EV", area=2.5), instance, equal, f_star, starts)

    for battery in (30.0, 15.0):
        run_case(f"ev_battery_{battery:g}", change_parameter(params, "EV", battery_kwh=battery),
                 instance, equal, f_star, starts)

    print(f"\nSensitivity analysis finished, results in {RESULTS_FILE} and {DRONE_FILE}")


if __name__ == "__main__":
    main()
