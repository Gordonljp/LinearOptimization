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
                if value == 1:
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
                if value == 1:
                    # Extract the customer index from the variable name
                    customer_index_point = int(variable.split(",")[1].rstrip("]"))
                    
                    d_trail.append((customer_index_point))
    return ev_trail,d_trail

def solution_reader(solution: str) -> dict:
    #Read the solution file and return a dictionary of the solution
    solution_dict = {}
    solution_dict["trails"] = {}
    solution_dict["drone"] =[]
    with open(solution, "r") as f:
        lines = f.readlines()
        vehicle_count = 0;
        vehicle_index = []
        for line in lines[1:]:
            #First break the line into parts
            parts = line.split()
            if len(parts) <2:
                continue
            variable = parts[0]
            value = float(parts[1])
            #solution_dict[variable] = value
            
            
            #Then begin the checks
            if variable.startswith("z["):
                vehicle_count += 1
                vehicle_index.append(variable.split("[")[1].rstrip("]"))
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
                    if "ev_"+str(customer_index_veh+1) not in solution_dict.trails:
                        solution_dict.trails["ev_"+str(customer_index_veh+1)] = []
                    solution_dict.trails["ev_"+str(customer_index_veh+1)].append((customer_index_dep, customer_index_ari))
            if variable.startswith("y["):
                if value == 1:
                    # Extract the customer index from the variable name
                    customer_index_point = int(variable.split(",")[1].rstrip("]"))
                    solution_dict["drone"].append((customer_index_point))
        solution_dict["vehicle_count"] = vehicle_count
        solution_dict["vehicle_index"] = vehicle_index
        solution_dict["drone_count"] = len(solution_dict["drone"])

    return solution_dict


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

if __name__ == "__main__":
    #Test the sol_reform function
    sol = solution_reader("model_solution.sol")
    print(sol)
