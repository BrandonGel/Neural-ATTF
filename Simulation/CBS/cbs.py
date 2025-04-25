import sys
sys.path.insert(0, '../')
import argparse
import yaml
from math import fabs
import numpy as np

from Simulation.CBS.a_star import AStar

class Location(object):
    def __init__(self, x=-1, y=-1):
        self.x = x
        self.y = y
    def __eq__(self, other):
        return self.x == other.x and self.y == other.y
    def __str__(self):
        return str((self.x, self.y))

class State(object):
    def __init__(self, time, location):
        self.time = time
        self.location = location
    def __eq__(self, other):
        return self.time == other.time and self.location == other.location
    def __hash__(self):
        return hash(str(self.time)+str(self.location.x) + str(self.location.y))
    def is_equal_except_time(self, state):
        return self.location == state.location
    def __str__(self):
        return str((self.time, self.location.x, self.location.y))

class Environment(object):
    def __init__(self, dimension, agent, obstacles, moving_obstacles=None, a_star_max_iter=-1, cost_map=None):
        if moving_obstacles is None:
            moving_obstacles = []
        self.dimension = dimension
        self.obstacles = obstacles
        self.moving_obstacles = moving_obstacles
        self.a_star_max_iter = a_star_max_iter
        self.cost_map = cost_map
        self.agent = agent
        self.start_state = State(0, Location(self.agent['start'][0], self.agent['start'][1]))
        self.goal_state = State(0, Location(self.agent['goal'][0], self.agent['goal'][1]))
        self.a_star = AStar(self)

    def get_neighbors(self, state):
        neighbors = []

        # Wait action
        n = State(state.time + 1, state.location)
        if self.state_valid(n):
            neighbors.append(n)
        # Up action
        n = State(state.time + 1, Location(state.location.x, state.location.y+1))
        if self.state_valid(n) and self.transition_valid(state, n):
            neighbors.append(n)
        # Down action
        n = State(state.time + 1, Location(state.location.x, state.location.y-1))
        if self.state_valid(n) and self.transition_valid(state, n):
            neighbors.append(n)
        # Left action
        n = State(state.time + 1, Location(state.location.x-1, state.location.y))
        if self.state_valid(n) and self.transition_valid(state, n):
            neighbors.append(n)
        # Right action
        n = State(state.time + 1, Location(state.location.x+1, state.location.y))
        if self.state_valid(n) and self.transition_valid(state, n):
            neighbors.append(n)
        return neighbors

    def get_state(self, agent_name, solution, t):
        if t < len(solution[agent_name]):
            return solution[agent_name][t]
        else:
            return solution[agent_name][-1]

    def state_valid(self, state):
        return state.location.x >= 0 and state.location.x < self.dimension[0] \
            and state.location.y >= 0 and state.location.y < self.dimension[1] \
            and (state.location.x, state.location.y) not in self.obstacles \
            and (state.location.x, state.location.y, state.time) not in self.moving_obstacles

    def transition_valid(self, state_1, state_2):
        tup_1 = (state_1.location.x, state_1.location.y, state_2.time)
        tup_2 = (state_2.location.x, state_2.location.y, state_1.time)
        if tup_1 in self.moving_obstacles and tup_2 in self.moving_obstacles and \
                self.moving_obstacles[tup_1] == self.moving_obstacles[tup_2]:
            return False
        return True

    def admissible_heuristic(self, state, agent_name):
        manhattan_distance = fabs(state.location.x - self.goal_state.location.x) + fabs(state.location.y - self.goal_state.location.y)
        euclidean_distance = np.sqrt((state.location.x - self.goal_state.location.x)**2 + (state.location.y - self.goal_state.location.y)**2)

        return manhattan_distance + 0.001*euclidean_distance

    def is_at_goal(self, state, agent_name):
        return state.is_equal_except_time(self.goal_state)

    def search(self):
        solution = {}
        local_solution = self.a_star.search(self.agent)
        if not local_solution:
            return False, self.a_star.iter
        solution.update({self.agent['name']:local_solution})
        return self.generate_plan(solution), self.a_star.iter
    
    def generate_plan(self, solution):
        plan = {}
        for agent, path in solution.items():
            path_dict_list = [{'t':state.time, 'x':state.location.x, 'y':state.location.y} for state in path]
            plan[agent] = path_dict_list
        return plan


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("-param", help="input file containing map and obstacles")
    parser.add_argument("-output", help="output file with the schedule")
    args = parser.parse_args()

    if args.param is None:
        args.param = 'input.yaml'
        args.output = 'output.yaml'


    # Read from input file
    with open(args.param, 'r') as param_file:
        try:
            param = yaml.load(param_file, Loader=yaml.FullLoader)
        except yaml.YAMLError as exc:
            print(exc)

    dimension = param["map"]["dimensions"]
    obstacles = param["map"]["obstacles"]
    agents = param['agents']

    env = Environment(dimension, agents, obstacles, a_star_max_iter=1000)

    # Searching
    solution = env.search()
    if not solution:
        print("Solution not found")
        exit(0)

    # Write to output file
    with open(args.output, 'r') as output_yaml:
        try:
            output = yaml.load(output_yaml, Loader=yaml.FullLoader)
        except yaml.YAMLError as exc:
            print(exc)

    output["schedule"] = solution
    output["cost"] = env.compute_solution_cost(solution)
    with open(args.output, 'w') as output_yaml:
        yaml.safe_dump(output, output_yaml)
