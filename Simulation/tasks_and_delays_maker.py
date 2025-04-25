import random

def gen_tasks_and_delays(starts, goals, n_tasks, task_freq):
    arrival_time = 1
    tasks = []

    for i in range(n_tasks * 3):
        p = random.random()
        inter_arrival_time = 1/task_freq

        # If you want to use a Poisson distribution for inter-arrival times, uncomment the following line:
        # inter_arrival_time = -math.log(1.0 - p) / task_freq

        arrival_time = arrival_time + inter_arrival_time
        tasks.append({'start_time': int(arrival_time), 'start': random.choice(starts), 'goal': random.choice(goals),
                      'task_name': 'task' + str(i)})
        # If you want all tasks to be released at t = 0, uncomment the following line:
        # tasks.append({'start_time': 0, 'start': random.choice(starts), 'goal': random.choice(goals),
        #               'task_name': 'task' + str(i)})

    return tasks
