import argparse
import yaml
import json
import os
from Simulation.ATTF_oneshot import NeuralATTF
import RoothPath
from Simulation.tasks_and_delays_maker import *
from Simulation.simulation import Simulation
from statistics import *

if __name__ == '__main__':
    
    parser = argparse.ArgumentParser()
    parser.add_argument('-a_star_max_iter', help='Maximum number of states explored by the low-level algorithm',
                        default=3000, type=int)
    parser.add_argument('-slow_factor', help='Slow factor of visualization', default=1, type=int)

    args = parser.parse_args()        

    with open(os.path.join(RoothPath.get_root(), 'config.json'), 'r') as json_file:
        config = json.load(json_file)
    args.param = os.path.join(RoothPath.get_root(), os.path.join(config['input_path'], config['input_name']))
    args.output = os.path.join(RoothPath.get_root(), 'output.yaml')

    # Read from input file
    with open(args.param, 'r') as param_file:
        try:
            param = yaml.load(param_file, Loader=yaml.FullLoader)
        except yaml.YAMLError as exc:
            print(exc)

    dimensions = param['map']['dimensions']
    obstacles = param['map']['obstacles']
    non_task_endpoints = param['map']['non_task_endpoints']
    agents = param['agents']
    goals = param['map']['goal_locations']

    with open(args.param + config['visual_postfix'], 'w') as param_file:
        yaml.safe_dump(param, param_file)

    delays = {}
    for i in range(len(agents)):
        delays[agents[i]['name']] = []
    # Simulate
    simulation = Simulation([], agents, delay_probability=0.0)
    tp = NeuralATTF(agents, dimensions, obstacles, non_task_endpoints, simulation,
                            a_star_max_iter=args.a_star_max_iter, encoder=None, goals=goals)

    flag = False
    cutoff = 5000
    while tp.get_completed_tasks() <= 500000:
        simulation.time_forward(tp)
        print(simulation.get_algo_time())
        if simulation.get_time() > cutoff:
            flag = True
            break

    print("Makespan:", simulation.get_time())
    print("Runtime per timestep:", simulation.get_algo_time()/ simulation.get_time())
    print("Throughput:", tp.get_completed_tasks()/(simulation.get_time()-1))
