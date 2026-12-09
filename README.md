# LinearOptimization
todo:

Implement the MILP model
Ramdomize input data
Implement the Energy calculations
Implement Verfication
Implement Validation

If you are missing some packages:
pip install -r requirements.txt

Code tree
LinearOptimization/
├── main.py                                   entry point
│   ├── main()                                read_data → Model(params, [1,1,1], inst) → solve(1200)
│   └── data_visualization(input_file)        → mapper(..., sol_file="model_solution.sol")
│
├── data/
│   ├── data_gen.py
│   │   └── data_gen(num_customers, num_stations, depot_location, wind,
│   │                Temp, Humidity, Traffic, area_size, output_file) → writes instance .txt
│   ├── parameter.py                          fixed model parameters (dataclasses)
│   │   ├── class EVData                      speed, battery, load cap, drag, η, costs
│   │   ├── class DroneData                   speed, battery, load cap, mass, drag, costs
│   │   ├── class EnvParams                   ρ0, humidity coef, g
│   │   └── to_dict(*objs)
│   └── solution_reform.py                    parses Gurobi .sol for plotting
│       ├── sol_reform(solution)              → (ev_trail [(i, j, v)], d_trail [customer idx])
│       └── gen_solution(solution)            TODO stub (GA format), returns "1"
│
└── src/
    ├── model.py                              MILP (Gurobi)
    │   ├── ev_energy_coeffs(pos_i, pos_j, ev, env, sc, tr)   → (a_ij, b_ij)   Eq. 1–6
    │   ├── drone_energy(pos_i, pos_j, load, dr, env, sc, elev_i, elev_j)   Eq. 7–9
    │   └── class Model
    │       ├── __init__(parameters, weights, instance)        → _prepare(), _build()
    │       ├── _prepare()      sets, arcs A, distances, energy coeffs, C_elig, big-Ms
    │       ├── _build()        vars z,x,r,u,y,tv,td,B,T,f · objectives f1–f3 · constraints (13)–(28)
    │       └── solve(time_limit)                               → writes model_solution.sol
    ├── visualisation.py                      instance I/O and plotting
    │   ├── COLUMNS                           column order of instance files
    │   ├── class Scenario(dict)
    │   │   └── __getattr__(name)             dict keys readable as attributes
    │   ├── lst_to_dict(lst, arg_names)       one file row → dict
    │   ├── read_data(data, n_vehicles=3, n_drones=3)   → instance dict (fleet set here)
    │   ├── drone_range(scenario, dr, env, n_angles)
    │   │   └── kwh_per_km(theta, load)       (inner)
    │   └── mapper(data, save_fig, output_file, sol_file)
    │                                         → read_data, drone_range, sol_reform
    ├── validation.py                         empty
    └── verification.py                       empty