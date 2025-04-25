import heapq
from itertools import count

class AStar:
    def __init__(self, env):
        self.admissible_heuristic = env.admissible_heuristic
        self.is_at_goal = env.is_at_goal
        self.get_neighbors = env.get_neighbors
        self.max_iter = env.a_star_max_iter
        self.iter = 0
        self.env = env
        self.start_state = env.start_state
        self.cost_map = env.cost_map

    def reconstruct_path(self, came_from, current):
        total_path = [current]
        while current in came_from.keys():
            current = came_from[current]
            total_path.append(current)
        return total_path[::-1]

    def search(self, agent_name):

        initial_state = self.start_state
        closed_set = set()
        open_set = {initial_state}
        came_from = {}
        g_score = {}
        g_score[initial_state] = 0
        f_score = {}
        h_score = self.admissible_heuristic(initial_state, agent_name)
        f_score[initial_state] = h_score/2
        heap = []
        index = count(0)
        heapq.heappush(heap, (f_score[initial_state], h_score, next(index), initial_state))

        while heap and (self.max_iter == -1 or self.iter < self.max_iter):
            
            self.iter = self.iter + 1
            if self.iter == self.max_iter:
                print('Low level A* - Maximum iteration reached')
            current = heapq.heappop(heap)[3]
            if self.is_at_goal(current, agent_name):
                return self.reconstruct_path(came_from, current)

            open_set -= {(current.location.x, current.location.y)}

            closed_set |= {(current.location.x, current.location.y)}
            neighbor_list = self.get_neighbors(current)
            for neighbor in neighbor_list:
                step_cost = 1
                tentative_g_score = g_score.setdefault(current, float("inf")) + step_cost
            
                if (neighbor.location.x, neighbor.location.y) in closed_set and (neighbor.location.x, neighbor.location.y) != (current.location.x, current.location.y):
                    if tentative_g_score >= g_score.get(neighbor, float('inf')):
                        continue
                
                if tentative_g_score < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    h_score = self.admissible_heuristic(neighbor, agent_name)
                    if self.cost_map is not None:
                        if neighbor.is_equal_except_time(current):
                            guidance_cost = 1
                        else:
                            guidance_cost = self.cost_map[neighbor.location.x][neighbor.location.y]
                    else:
                        guidance_cost = 0
                    f_score[neighbor] = g_score[neighbor] + h_score + guidance_cost
                    heapq.heappush(heap, (f_score[neighbor], h_score, next(index), neighbor))
                    if (neighbor.location.x, neighbor.location.y) not in open_set:
                        open_set |= {(neighbor.location.x, neighbor.location.y)} 

        return False