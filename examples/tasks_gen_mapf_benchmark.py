# To generate a YAML file from an MAPF Benchmark map file.

import yaml
import random 

# Read the map file and parse it
def parse_map_file(filename):
    with open(filename, 'r') as file:
        lines = file.readlines()
    
    # Parse the first four lines as metadata
    dimensions = int(lines[1].split(" ")[1].strip()), int(lines[2].split(" ")[1].strip())
    # num_agents = int(lines[2].strip())
    num_agents = 300

    # Parse the map structure
    map_lines = [line.strip() for line in lines[4:] if line.strip()]

    obstacles = []
    agents = []
    non_task_endpoints = []
    start_locations = set()
    goal_locations = set()
    
    for y, row in enumerate(map_lines):
        for x, cell in enumerate(row):
            if cell == '@' or cell == 'T':
                obstacles.append((y, x))

            else:
                if random.random() < 0.25 and len(agents) < num_agents:
                    agents.append({'start': (y, x), 'name': f"agent{len(agents)}"})
                    non_task_endpoints.append((y, x))
                goal_locations.add((y, x))
                start_locations.add((y, x))

    return {
        'dimensions': dimensions,
        'num_agents': num_agents,
        'obstacles': obstacles,
        'agents': agents,
        'non_task_endpoints': non_task_endpoints,
        'start_locations': list(start_locations),
        'goal_locations': list(goal_locations)
    }

# Write the parsed data to a YAML file
def generate_yaml(data, output_filename):
    yaml_data = {
        'agents': data['agents'],
        'map': {
            'dimensions': list(data['dimensions']),
            'obstacles': [(y,x) for y, x in data['obstacles']],
            'non_task_endpoints': [(y,x) for y, x in data['non_task_endpoints']],
            'start_locations': data['start_locations'],
            'goal_locations': data['goal_locations']
        },
        'n_tasks': 500,
        'task_freq': -1,
        'n_delays_per_agent': 0
    }

    with open(output_filename, 'w') as file:
        yaml.dump(yaml_data, file, default_flow_style=False)

# Usage
if __name__ == '__main__':
    map_data = parse_map_file('examples/mapf_benchmarks/random-32-32-10.map')
    generate_yaml(map_data, 'Environments/random-32-32-10.yaml')
