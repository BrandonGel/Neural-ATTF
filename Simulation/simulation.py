import argparse
import yaml
import json
import os
import time
from collections import defaultdict
from Simulation.ATTF import NeuralATTF
import RoothPath
from Simulation.tasks_and_delays_maker import *


class Simulation(object):
    def __init__(self, tasks, agents, n_delays=0, delay_probability=0.01):
        self.tasks = tasks
        self.agents = agents
        self.n_delays = n_delays
        # self.delays = delays
        # if self.delays is not None:
        #     self.n_delays = len(self.delays)

        self.time = 0
        self.start_times = []
        self.delay_times = []
        self.delay_probability = delay_probability
        self.delayed_agents = set()
        self.agents_pos_now = set()
        self.agents_moved = set()
        self.actual_paths = {}
        self.times_agent_delayed = defaultdict(lambda: 0)
        self.algo_time = 0
        self.initialize_simulation()

    def initialize_simulation(self):
        for t in self.tasks:
            self.start_times.append(t['start_time'])
        for agent in self.agents:
            self.actual_paths[agent['name']] = [{'t': 0, 'x': agent['start'][0], 'y': agent['start'][1]}]

    def increase_delay_counter(self, agent, k):
        self.times_agent_delayed[agent['name']] += 1
        if self.times_agent_delayed[agent['name']] == k:
            self.times_agent_delayed[agent['name']] = 0
            self.delayed_agents.add(agent['name'])

    def time_forward(self, algorithm):
        self.time = self.time + 1
        print('Time:', self.time)
        start_time = time.time()
        algorithm.time_forward()
        self.algo_time += time.time() - start_time
        self.delayed_agents = set()
        self.agents_pos_now = {}
        self.agent_pos_next = {}
        self.agents_moved = set()
        agents_to_move = self.agents
        random.shuffle(agents_to_move)

        delayed_agents = set()
        for agent in agents_to_move:
            current_agent_pos = self.actual_paths[agent['name']][-1]
            self.agents_pos_now[agent['name']] = tuple([current_agent_pos['x'], current_agent_pos['y']])
            if len(algorithm.get_token()['agents'][agent['name']]) == 1:
                self.agents_moved.add(agent['name'])
                self.actual_paths[agent['name']].append(
                    {'t': self.time, 'x': current_agent_pos['x'], 'y': current_agent_pos['y']})
                self.agent_pos_next[agent['name']] = tuple([current_agent_pos['x'], current_agent_pos['y']])
            else:
                if random.random() < self.delay_probability:
                    print('Delaying', agent['name'])
                    self.agents_moved.add(agent['name'])
                    self.actual_paths[agent['name']].append(
                        {'t': self.time, 'x': current_agent_pos['x'], 'y': current_agent_pos['y']})
                    self.agent_pos_next[agent['name']] = tuple([current_agent_pos['x'], current_agent_pos['y']])
                    delayed_agents.add(agent['name'])
                else:
                    next_agent_pos = algorithm.get_token()['agents'][agent['name']][1]
                    self.agent_pos_next[agent['name']] = tuple([next_agent_pos[0], next_agent_pos[1]])

        collision = True
        
        while collision:
            collision = False
            collision_set = set()
            for i in range(len(agents_to_move)):
                for j in range(i+1, len(agents_to_move)):
                    if self.agent_pos_next[agents_to_move[i]['name']] == self.agent_pos_next[agents_to_move[j]['name']]:
                        collision = True
                        collision_set.add(agents_to_move[i]['name'])
                        collision_set.add(agents_to_move[j]['name'])
                    elif self.agents_pos_now[agents_to_move[i]['name']] == self.agent_pos_next[agents_to_move[j]['name']] and \
                        self.agents_pos_now[agents_to_move[j]['name']] == self.agent_pos_next[agents_to_move[i]['name']]:
                        collision = True
                        collision_set.add(agents_to_move[i]['name'])
                        collision_set.add(agents_to_move[j]['name'])
            
            for agent in collision_set:
                delayed_agents.add(agent)
                self.agent_pos_next[agent] = self.agents_pos_now[agent]
        
        for agent in agents_to_move:
            if agent['name'] in delayed_agents:
                self.delayed_agents.add(agent['name'])
            elif len(algorithm.get_token()['agents'][agent['name']]) > 1:
                algorithm.get_token()['agents'][agent['name']] = algorithm.get_token()['agents'][agent['name']][1:]
            self.actual_paths[agent['name']].append(
                {'t': self.time, 'x': self.agent_pos_next[agent['name']][0], 'y': self.agent_pos_next[agent['name']][1]})

    def get_time(self):
        return self.time

    def get_algo_time(self):
        return self.algo_time

    def get_actual_paths(self):
        return self.actual_paths

    def get_new_tasks(self):
        new = []
        for t in self.tasks: # 2025-07-15 bho: check to process new tasks to the environment based on the time
            if t['start_time'] == self.time:
                new.append(t)
        return new

    def get_delayed_agents(self):
        return self.delayed_agents


if __name__ == '__main__':
    random.seed(1234)
    parser = argparse.ArgumentParser()
    parser.add_argument('-param', help='Input file containing map and obstacles')
    parser.add_argument('-output', help='Output file with the schedule')
    args = parser.parse_args()

    if args.param is None:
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
    # Old fixed tasks and delays
    #tasks = param['tasks']
    #delays = param['delays']
    # Generate random tasks and delays
    tasks, delays = gen_tasks_and_delays(agents, param['map']['start_locations'], param['map']['goal_locations'], param['n_tasks'], param['task_freq'], param['n_delays_per_agent'])
    param['tasks'] = tasks
    param['delays'] = delays
    with open(args.param + config['visual_postfix'], 'w') as param_file:
        yaml.safe_dump(param, param_file)

    # Simulate
    simulation = Simulation(tasks, agents, delays=delays)
    tp = NeuralATTF(agents, dimensions, obstacles, non_task_endpoints, simulation, a_star_max_iter=4000, k=1,
                              replan_every_k_delays=False, pd=0.2, p_max=1, p_iter=1, new_recovery=True)
    while tp.get_completed_tasks() != len(tasks):
        simulation.time_forward(tp)

    cost = 0
    for path in simulation.actual_paths.values():
        cost = cost + len(path)
    output = {'schedule': simulation.actual_paths, 'cost': cost, 'completed_tasks_times': tp.get_completed_tasks_times(),
              'n_replans': tp.get_n_replans()}
    with open(args.output, 'w') as output_yaml:
        yaml.safe_dump(output, output_yaml)