import numpy as np
#from data.visualisation import read_data, mapper

def sol_reform(solution: str) -> list:
    """
    Reformats the solution string to the genetic algorithm format. Specified in the paper on page seven section 4.2.1.

    Parameters:
    - solution: The original solution file location.

    Returns:
    - A new file location with the reformatted solution.
    """

    # For now pass out the trail of vehicle one
    trail = []
    test = []
    with open(solution, "r") as f:
        lines = f.readlines()
        for line in lines[1:]:
            parts = line.split()
            if len(parts) <2:
                continue
            variable = parts[0]
            value = float(parts[1])

            if variable.startswith("x["):
                if value == 1:
                    # Extract the customer index from the variable name
                    customer_index_dep = int(variable.split(",")[1].rstrip("]"))
                    customer_index_ari = int(variable.split(",")[2].rstrip("]"))
                    customer_index_veh = int(variable.split(",")[0].lstrip("x["))
                    if customer_index_ari == 39:
                        customer_index_ari = 0
                    #test.append(customer_index_dep)
                    #test.append(customer_index_ari)
                    trail.append((customer_index_dep, customer_index_ari,customer_index_veh))
    return trail




#solution_file = "model_solution.sol"
#reformatted_trail = sol_reform(solution_file)
#print(solution_file)
#print("Reformatted trail:", sorted(reformatted_trail))

#for i,j,_ in reformatted_trail:
    #print(i,j,_)