import sys
sys.path.append('src')

from visualisation import mapper, read_data
from data.data_gen import data_gen
from model import Model
from data.parameter import EVData, DroneData, EnvParams
from data.solution_reform import sol_reform, gen_solution

# todo: change data_gen to take directly the data from the data class, instead of passing the parameters one by one. This will make it easier to manage and modify the parameters in the future.
# todo: add a class to manage whether to regenerate the data or use the existing data. This will make it easier to manage the data generation process and avoid unnecessary regeneration of data.
# todo: add seed to the data generation process. This will make it easier to reproduce the same data for testing and debugging purposes.
# todo: add visualization of the result of the model. This will make it easier to understand the results and identify any issues with the model.
# todo: make use of parameter.py


def main():
  #input = data_gen(20,5, depot_location=(0, 0), wind=True, Temp=25.0, Humidity=0.5, Traffic=0.0, area_size=(50, 50))
  input = "data/Paper_data/C30_0.5_R8.txt"
  instance = read_data(input)  # instance dict: depot, customers, stations, fleet, scenario
  parameters = {'EV': EVData(), 'DRONE': DroneData(), 'ENV': EnvParams()}
  model = Model(parameters, [1, 1, 1], instance)  # weights for (f1 energy, f2 cost, f3 time)
  model.solve(time_limit=1200)  # Set a time limit .

  return model

def data_visualization(input_file: str):
  mapper(input_file, save_fig=True, sol_file="model_solution.sol")
  return

if __name__ == '__main__':
  
  #synth_data = data_gen(20,5, depot_location=(0, 0), wind=True, Temp=25.0, Humidity=0.5, Traffic=0.0, area_size=(50, 50))
  #data_visualization("data/Paper_data/C30_0.5_R8.txt")
  print(gen_solution("data/Paper_data/C30_0.5_R8.txt", "model_solution.sol"))
  #main()

  #print("Current directory:", os.getcwd())
  #print("File exists:", os.path.exists("data.txt"))
