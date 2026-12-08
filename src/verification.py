from data.data_gen import data_gen
from data.parameter import EVData, DroneData, EnvParams
from model import Model


#List of items to check with Verification
#1. Constraints
#2. Objective Function
#3. Feasability
#4. Optimality
#5. Binary Variables 

def C1_check(): #Check Constraint #1 


    return True

def main(): # Actually perform the model running and solution finding
    # Generate synthetic data
    synth_data = data_gen(5, 1, depot_location=(0, 0), wind=True, Temp=25.0, Humidity=0.5, Traffic=0.0, area_size=(25, 25))
    
    # Create parameter instances
    parameters = {'EV': EVData(), 'DRONE': DroneData(), 'ENV': EnvParams()}
    print("Model created. Starting to solve...")
    model = Model(parameters, [1, 1, 1], synth_data)  # weights for (f1 energy, f2 cost, f3 time)
    # Print the generated synthetic data and parameters for verification
    print("Synthetic Data:", synth_data)
    print("Parameters:", parameters)
    print("Model:", model)


if __name__ == "__main__":
    main()
