# To generate a YAML file from a KIVA map file.

import yaml

# Read the map file and parse it
def parse_map_file(filename):
    with open(filename, 'r') as file:
        lines = file.readlines()
    
    # Parse the first four lines as metadata
    dimensions = tuple(map(int, lines[0].strip().split(',')))
    num_agents = int(lines[2].strip())

    # Parse the map structure
    map_lines = [line.strip() for line in lines[4:] if line.strip()]

    obstacles = []
    agents = []
    non_task_endpoints = []
    start_locations = set()
    goal_locations = set()
    
    for y, row in enumerate(map_lines):
        for x, cell in enumerate(row):
            if cell == '@':
                obstacles.append((y, x))
            elif cell == 'r':
                agents.append({'start': (y, x), 'name': f"agent{len(agents)}"})
                non_task_endpoints.append((y, x))
            elif cell == 'e':
                goal_locations.add((y, x))
                start_locations.add((y, x))
            # elif x in [0, 3, len(row) - 4, len(row) - 1] or y in [0, len(map_lines) - 1]:
            #     non_task_endpoints.append((y, x))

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
        'n_tasks': 1000,
        'task_freq': 0.5,
        'n_delays_per_agent': 10
    }

    with open(output_filename, 'w') as file:
        yaml.dump(yaml_data, file, default_flow_style=False)

if __name__ == '__main__':
    # Usage
    map_data = parse_map_file('examples/kiva-agent-maps/kiva-10-500-5.map')
    generate_yaml(map_data, 'Environments/kiva-10-500-5.yaml')
