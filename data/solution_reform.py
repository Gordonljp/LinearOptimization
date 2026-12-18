import numpy as np
#from data.visualisation import read_data, mapper

def sol_reform(solution: str) -> list:
    #Pass the trails of the vehicles from the solution file to a list of tuples (depot, customer, vehicle)
    ev_trail = []
    d_trail = [];
    with open(solution, "r") as f:
        lines = f.readlines()
        for line in lines[1:]:
            parts = line.split()
            if len(parts) <2:
                continue
            variable = parts[0]
            value = float(parts[1])
            #EV portion
            if variable.startswith("x["):
                if value > 0.9:
                    # Extract the customer index from the variable name
                    customer_index_dep = int(variable.split(",")[1].rstrip("]"))
                    customer_index_ari = int(variable.split(",")[2].rstrip("]"))
                    customer_index_veh = int(variable.split(",")[0].lstrip("x["))
                    if customer_index_ari == 39:
                        customer_index_ari = 0
                    #test.append(customer_index_dep)
                    #test.append(customer_index_ari)
                    ev_trail.append((customer_index_dep, customer_index_ari,customer_index_veh))
            #Drone portion
            if variable.startswith("y["):
                if value > 0.9:
                    # Extract the customer index from the variable name
                    customer_index_point = int(variable.split(",")[1].rstrip("]"))
                    
                    d_trail.append((customer_index_point))
    return ev_trail,d_trail

def gen_solution (solution:str) -> str:
    #TODO: Impliment the function to generate the solution as a genetic algo solution.
    """
    Reformats the solution string to the genetic algorithm format. Specified in the paper on page seven section 4.2.1.

    Parameters:
    - solution: The original solution file location.

    Returns:
    - A new file location with the reformatted solution.
    """
    return "1"
