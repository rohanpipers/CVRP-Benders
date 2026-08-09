import gurobipy as gp
from gurobipy import GRB
import math
import random
import copy

class ALNSWarmStarter:
    def __init__(self, data, m_hat: float, am_min_pct: float = 40.0, alns_iterations: int = 100):
        """
        Initializes the ALNS Warm Starter using the centralized Data object.
        """
        self.data = data
        self.m = m_hat
        self.am_min_pct = am_min_pct
        self.iterations = alns_iterations
        
        # Unpack commonly used data attributes for clean access
        self.n = data.num_customers
        self.L = data.shift_time
        self.dist_mat = data.distance_matrix
        self.time_mat = data.estimated_travel_times
        self.service_times = data.estimated_service_times


    def generate(self):
        """
        Executes the full matheuristic pipeline to generate a warm start
        """

        print("   -> 1. Calculating Deterministic Activity Measures (AM)...")
        AM = self._calculate_am()
        
        avg_AM = sum(AM.values()) / self.m
        min_workload = (self.am_min_pct / 100.0) * avg_AM
        
        print("   -> 2. Running Stage 1.1: Districting...")
        districts = self._stage_1_1_districting(AM, min_workload)
        
        print("   -> 3. Running Stage 1.2: Initial Routing (TSP)...")
        initial_routes = [self._stage_1_2_routing(district) for district in districts]
        
        print("   -> 4. Running Stage 1.3: ALNS Improvement...")
        best_routes = self._stage_1_3_alns(initial_routes, q=3)
        
        return best_routes


    def _calculate_am(self):
        """Calculates deterministic AM based on travel TIMES (not distance)[cite: 1]."""
        AM = {}
        b_i = math.ceil(self.n / self.m)
        weight_denominator = (b_i * (b_i + 1)) / 2.0
        
        for i in range(1, self.n + 1):
            # Rank neighbors based on travel time
            times = [{'node': j, 'time': self.time_mat[i][j]} for j in range(1, self.n + 1) if i != j]
            times.sort(key=lambda x: x['time'])
            closest_neighbors = times[:b_i]
            
            e_i = 0.0
            for rank_zero_indexed, neighbor in enumerate(closest_neighbors):
                R = rank_zero_indexed + 1
                p_ij = (b_i - R + 1) / weight_denominator
                e_i += p_ij * neighbor['time']
                
            # Safely fetch service time (default to 0 if depot or missing)
            s_i = self.service_times[i]
            AM[i] = s_i + e_i
            
        return AM


    def _stage_1_1_districting(self, AM, min_workload):
        """Forms compact districts constrained by shift time[cite: 1]."""
        model = gp.Model("Districting")
        model.setParam('OutputFlag', 0)
        
        customers = list(range(1, self.n + 1))
        y = model.addVars(customers, customers, vtype=GRB.BINARY, name="y")
        
        # Minimize squared distance for compact visual clusters[cite: 1]
        obj = gp.quicksum(AM[i] * (self.dist_mat[i][j] ** 2) * y[i, j] for i in customers for j in customers)
        model.setObjective(obj, GRB.MINIMIZE)
        
        for i in customers:
            model.addConstr(gp.quicksum(y[i, j] for j in customers) == 1)
            for j in customers:
                if i != j:
                    model.addConstr(y[i, j] <= y[j, j])
                    
        model.addConstr(gp.quicksum(y[j, j] for j in customers) == self.m)
        
        for j in customers:
            district_load = gp.quicksum(AM[i] * y[i, j] for i in customers)
            model.addConstr(district_load >= min_workload * y[j, j])
            
            # Workload bound uses travel TIMES to match your master model's shift_time
            model.addConstr(district_load + 2 * self.time_mat[0][j] * y[j, j] <= self.L)

        model.optimize()
        if model.status != GRB.OPTIMAL:
            raise Exception("Districting model infeasible. L is too tight or AM_min_pct is too high.")
            
        districts = {j: [] for j in customers if y[j, j].X > 0.5}
        for i in customers:
            for j in districts.keys():
                if y[i, j].X > 0.5:
                    districts[j].append(i)
        return list(districts.values())


    def _stage_1_2_routing(self, district_nodes):
        """Solves TSP for a single district to create an initial route minimizing routing cost[cite: 1]."""
        model = gp.Model("TSP")
        model.setParam('OutputFlag', 0)
        
        nodes = [0] + district_nodes
        x = model.addVars(nodes, nodes, vtype=GRB.BINARY, name="x")
        u = model.addVars(nodes, vtype=GRB.CONTINUOUS, name="u")
        
        # Optimize based on distance to align with Master problem objective
        model.setObjective(gp.quicksum(self.dist_mat[i][j] * x[i, j] for i in nodes for j in nodes if i != j), GRB.MINIMIZE)
        
        for i in nodes:
            model.addConstr(gp.quicksum(x[i, j] for j in nodes if i != j) == 1)
            model.addConstr(gp.quicksum(x[j, i] for j in nodes if i != j) == 1)
            
        for i in district_nodes:
            for j in district_nodes:
                if i != j:
                    model.addConstr(u[i] - u[j] + len(district_nodes) * x[i, j] <= len(district_nodes) - 1)
                    
        model.optimize()
        
        route, current_node = [], 0
        while True:
            for j in nodes:
                if current_node != j and x[current_node, j].X > 0.5:
                    if j != 0: route.append(j)
                    current_node = j
                    break
            if current_node == 0: break
        return route


    def _route_cost(self, route):
        """Calculates distance-based cost of a route."""
        if not route: return 0
        cost = self.dist_mat[0][route[0]]
        for i in range(len(route) - 1):
            cost += self.dist_mat[route[i]][route[i+1]]
        cost += self.dist_mat[route[-1]][0]
        return cost


    def _stage_1_3_alns(self, initial_routes, q=3):
        """Applies destroy and repair logic to improve the routes[cite: 1]."""
        current_routes = copy.deepcopy(initial_routes)
        best_routes = copy.deepcopy(initial_routes)
        
        current_cost = sum(self._route_cost(r) for r in current_routes)
        best_cost = current_cost
        
        for _ in range(self.iterations):
            # Destroy[cite: 1]
            destroyed = copy.deepcopy(current_routes)
            all_customers = [(r_idx, c) for r_idx, r in enumerate(destroyed) for c in r]
            to_remove = random.sample(all_customers, min(q, len(all_customers)))
            
            pool = []
            for r_idx, customer in to_remove:
                destroyed[r_idx].remove(customer)
                pool.append(customer)
            destroyed = [r for r in destroyed if r]
            
            # Repair[cite: 1]
            candidate = copy.deepcopy(destroyed)
            for customer in pool:
                best_inc, best_pos = float('inf'), None
                for r_idx, route in enumerate(candidate):
                    for i in range(len(route) + 1):
                        c_before = self._route_cost(route)
                        temp_route = route[:i] + [customer] + route[i:]
                        inc = self._route_cost(temp_route) - c_before
                        if inc < best_inc:
                            best_inc, best_pos = inc, (r_idx, i)
                if best_pos is None:
                    candidate.append([customer])
                else:
                    r_idx, i = best_pos
                    candidate[r_idx].insert(i, customer)
            
            candidate_cost = sum(self._route_cost(r) for r in candidate)
            
            if candidate_cost < current_cost:
                current_routes, current_cost = candidate, candidate_cost
                if candidate_cost < best_cost:
                    best_routes, best_cost = candidate, candidate_cost
                    
        return best_routes


# # ==========================================
# # USAGE EXAMPLE (For testing independently)
# # ==========================================
# if __name__ == "__main__":
#     from src.dataloader import Dataloader
#     from src.point_estimators import calculate_expected_times
#     from .fleet_size_estimator import FleetSizeEstimator

#     # 1. Load your Data
#     data = Dataloader.load_data(
#         num_customers=20,
#         num_samples=10,
#         customer_id=9,
#         estimator_func=calculate_expected_times
#     )
    
#     # 2. Estimate Fleet Size
#     fleet_size = FleetSizeEstimator(data=data)
#     lb, ub = fleet_size.calculate_bounds()
#     m_hat = fleet_size.evaluate_best_m(l_l=lb, l_u=ub)

#     # 3. Initialize and run the OOP ALNS
#     alns = ALNSWarmStarter(data=data, m_hat=m_hat)
#     warm_start_routes = alns.generate()

#     print("\nFINAL WARM START ROUTES:")
#     for v, route in enumerate(warm_start_routes):
#         cost = alns._route_cost(route)
#         print(f"Vehicle {v+1}: Depot -> {' -> '.join(map(str, route))} -> Depot (Cost: {cost:.2f})")