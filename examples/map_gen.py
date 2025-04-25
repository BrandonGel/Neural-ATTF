# To generate a map from a YAML file.

import yaml
import random

# Read the YAML file and generate the map
def generate_map_from_yaml(yaml_filename, output_filename):
    with open(yaml_filename, 'r') as file:
        data = yaml.load(file, Loader=yaml.FullLoader)
    
    dimensions = data['map']['dimensions']
    obstacles = set(tuple(obstacle) for obstacle in data['map']['obstacles'])
    agents = {tuple(agent['start']): agent['name'] for agent in data['agents']}
    non_task_endpoints = set(tuple(endpoint) for endpoint in data['map']['non_task_endpoints'])
    start_locations = set(tuple(loc) for loc in data['map']['start_locations'])
    goal_locations = set(tuple(loc) for loc in data['map']['goal_locations'])
    
    map_lines = [['.' for _ in range(dimensions[1])] for _ in range(dimensions[0])]
    
    for y, x in obstacles:
        map_lines[y][x] = '@'
    
    for y, x in start_locations:
        map_lines[y][x] = 'e'
        
    for (y, x), name in agents.items():
        map_lines[y][x] = 'r'
    
    with open(output_filename, 'w') as file:
        file.write(f"{dimensions[0]},{dimensions[1]}\n")
        file.write("\n")
        file.write(f"{len(agents)}\n")
        file.write("\n")
        for row in map_lines:
            file.write(''.join(row) + '\n')

# Usage
if __name__ == '__main__':
    generate_map_from_yaml('Environments/test.yaml', 'examples/sample.map')
