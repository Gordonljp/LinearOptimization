import numpy as np
#from data.visualisation import read_data, mapper
#import visualisation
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

def gen_solution (initial:str,solution:str) -> dict:
    #TODO: Impliment the function to generate the solution as a genetic algo solution.
    """
    Reformats the solution string to the genetic algorithm format. Specified in the paper on page seven section 4.2.1.

    Parameters:
    - solution: The original solution file location.

    Returns:
    - A new file location with the reformatted solution.
    """
    n_evs = 3;
    n_drones =3;
    #prob = visualisation.read_data(initial,n_evs,n_drones);

    ev_blank = []
    drone_blank = []
    recharge_blank = []
    gen_solution = {
        "part_one": [[]],
        "part_two": [[]],
        "part_three": [[]] 
        
    }
    #File Reading and parsing
    with open(solution, "r") as f:
    
        lines = f.readlines()
        for line in lines[1:]:
            parts = line.split()
            if len(parts) <2:
                continue
            variable = parts[0]
            value = float(parts[1])
            #EV portion Solutionpart one
            if variable.startswith("x["):
                variable = variable.lstrip("x[").rstrip("]")
                if value == 1:
                    ev_blank.append((int(variable.split(",")[0]), int(variable.split(",")[1]), int(variable.split(",")[2])))    
            #Drone portion Solution part two
            if variable.startswith("y["):
                variable = variable.lstrip("y[").rstrip("]")
                if value == 1:
                    drone_blank.append((int(variable.split(",")[0]), int(variable.split(",")[1])))
            # Recharge station portion Solution part three
            if variable.startswith("r["):
                variable = variable.lstrip("r[").rstrip("]")
                if value == 1:
                    recharge_blank.append((int(variable.split(",")[0]), int(variable.split(",")[1])))
        
    # Actualy reformating the solution to the genetic algorithm format.
    for i in range(n_evs): #Iterates throught the numbr of EVS
        origin = 0
        for k in range(ev_blank.count((i))): #Iterates through the number of solutions for vehicle one
            for j in ev_blank[:][:]: #Iterates through the list of tuples to find the next designated destination for the vehicle
                if j[1] == origin and j[0] == i:
                    destination = j[2]

                    origin = destination
                
            print(f"EV {i} travels from {origin} to {j[2]}")
            origin = j[2]
    return ev_blank,drone_blank,recharge_blank

if __name__ == "__main__":
    initial = "data/Paper_data/C30_0.5_R8.txt"
    solution = "model_solution.sol"
    reformatted_solution = gen_solution(initial,solution)
    print(reformatted_solution)