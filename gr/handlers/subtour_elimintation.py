from typing import List, Tuple, Set


class SubtourHandler:
    def __init__(self, num_customers: int):
        self.num_customers = num_customers


    def extract_valid_tours(self, active_edges: List[Tuple[int, int]]) -> List[List[Tuple[int, int]]]:
        """
        Extracts complete depot-to-depot tours from the active edges
        """
        next_node = {i: j for i, j in active_edges}
        paths = []
        for i, _ in active_edges:
            if i == 0:
                current_path = []
                curr = 0
                while curr in next_node:
                    nxt = next_node[curr]
                    current_path.append((curr, nxt))
                    curr = nxt
                    if curr == 0:
                        break
                paths.append(current_path)
        return paths


    def find_non_depot_cycles(self, active_edges: List[Tuple[int, int]]) -> List[Set[int]]:
        """
        Finds any isolated loops (subtours) that do not connect to the depot
        """
        next_node = {i: j for i, j in active_edges}
        visited = set()
        subtours = []
        for start_node in range(1, self.num_customers + 1):
            if start_node in visited or start_node not in next_node:
                continue
            path = []
            curr = start_node
            while curr not in path and curr in next_node and curr != 0:
                path.append(curr)
                curr = next_node[curr]
            if curr in path: 
                cycle_start = path.index(curr)
                cycle = path[cycle_start:]
                subtours.append(set(cycle))
                visited.update(cycle)
            else:
                visited.update(path)
        return subtours
