import argparse
import yaml
import json
import os
import re
import torch
from Simulation.ATTF import NeuralATTF
from Simulation.encoder import Unet
import RoothPath
from Simulation.tasks_and_delays_maker import *
from Simulation.simulation import Simulation
from examples.tasks_gen import parse_map_file, generate_yaml
from statistics import *

if __name__ == '__main__':
    random.seed(1234)
    parser = argparse.ArgumentParser()
    parser.add_argument('-model_path', help='Path to the model checkpoint file', default='model/epoch=49-step=3200.ckpt')
    args = parser.parse_args()

    if args.model_path == "None":
        encoder = None
    else:
        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        encoder = Unet(2)
        ckpt_file = args.model_path
        state_dict = torch.load(ckpt_file)["state_dict"]
        state_dict_extracted = dict()
        for key in state_dict:
            if "planner" in key:
                state_dict_extracted[re.split("planner.", key)[-1]] = state_dict[key]
        
        encoder.load_state_dict({k[8:]: v for k, v in state_dict_extracted.items() if k.startswith("encoder.")})
        encoder.eval()
        encoder.to(device)
        print('Encoder loaded')
    
    result = {}
    
    for n_agents in [500, 400, 300, 200, 100, 50, 40, 30, 20, 10]:
        result[n_agents] = {}
        if n_agents >= 100:
            map_data = parse_map_file(f'examples/kiva-agent-maps/kiva-{n_agents}-1000-50.map')
            generate_yaml(map_data, 'Environments/test.yaml')
            f = [50]
            n_goals = 1000
            max_iter = 10000
        else:
            map_data = parse_map_file(f'examples/kiva-agent-maps/kiva-{n_agents}-500-5.map')
            generate_yaml(map_data, 'Environments/test.yaml')
            f = [10, 5, 2, 1, 0.5, 0.2]
            n_goals = 500
            max_iter = 2000
        for freq in f:
            costs = []
            service_times = []
            algo_times = []
            make_spans = []
            iters =[]
            max_iters = []
            throughput = []
            run_num = 1

            args.param = os.path.join(RoothPath.get_root(), os.path.join("Environments/test.yaml"))
            args.output = os.path.join(RoothPath.get_root(), 'results.yaml')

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
            while len(costs) != 25:
                
                # Generate random tasks and delays
                tasks = gen_tasks_and_delays(param['map']['start_locations'], param['map']['goal_locations'], n_goals, freq)
                
                # Logging the tasks and delays to a file, uncomment to see the tasks and the run number
                # with open(os.path.join(RoothPath.get_root(), 'tasks_test.yaml'), 'w') as f:
                #     yaml.safe_dump({'agents': n_agents, 'freq': freq, 'run': run_num, 'valid': len(costs), 'tasks':tasks[:10]}, f)
                
                run_num += 1
                
                param['tasks'] = tasks

                # Simulate
                simulation = Simulation(tasks, agents, delay_probability=0.0)
                tp = NeuralATTF(agents, dimensions, obstacles, non_task_endpoints, simulation,
                                        a_star_max_iter=max_iter, encoder=encoder)

                flag = False
                cutoff = 4000
                while tp.get_completed_tasks() < n_goals:
                    simulation.time_forward(tp)
                    print(simulation.get_algo_time())
                    if simulation.get_time() > cutoff:
                        flag = True
                        break
                
                print("A* iterations: ", tp.total_astar_iter)   
                
                cost = 0
                for path in simulation.actual_paths.values():
                    cost = cost + len(path)
                

                if not flag:
                    
                    costs.append(cost)
                    make_spans.append(simulation.get_time()-1)
                    print("Makespan:", make_spans[-1])
                    
                    algo_times.append(simulation.get_algo_time()/(simulation.get_time()-1))
                    print("Runtime per timestep:", algo_times[-1])

                    serv_time = 0
                    for task, end_time in tp.get_token()['completed_tasks_times'].items():
                        serv_time += (end_time - tp.get_token()['start_tasks_times'][task])
                    serv_time /= len(tp.get_token()['completed_tasks_times'])
                    service_times.append(serv_time)
                    print("Service Time:", service_times[-1])

                    iters.append(tp.total_astar_iter)
                    max_iters.append(tp.max_iters)

                    throughput.append(1000/(simulation.get_time()-1))
                    
                    # Uncomment the following lines to see a visualization of the simulation:
                    # !!! Caution: This will take a long time to run for large number of agents or large map !!!

                    # import subprocess
                    # import sys
                    # output = {'schedule': simulation.actual_paths, 'cost': cost,
                    #         'completed_tasks_times': tp.get_completed_tasks_times(),
                    #         'n_replans': tp.get_n_replans()}
                    # with open(args.output, 'w') as output_yaml:
                    #     yaml.safe_dump(output, output_yaml)

                    # create = [sys.executable, '-m', 'Utils.Visualization.visualize', '-slow_factor', '3']
                    # subprocess.call(create)


            result[n_agents][freq] = {'Cost': mean(costs), 'Makespan': mean(make_spans), 'Service Time': mean(service_times),
                                      'Algorithm Runtime per timestep': mean(algo_times) * 1000, 'A* iterations': mean(iters), 'Max A* iterations': max_iters, 'Throughput': mean(throughput)}
                                      
            with open(args.output, 'w') as output_yaml:
                yaml.safe_dump(result, output_yaml)
        
