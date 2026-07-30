from typing import Any, Dict, List, Tuple
import cplex
from cplex.callbacks import LazyConstraintCallback
import numpy as np
from scipy.spatial import distance_matrix
import json
import matplotlib.pyplot as plt

from point_estimators import calculate_expected_times

base_dir = "data/input"

# ==========================================
# Data Loading & Preprocessing
# ==========================================
def init_data(num_customers: int=10, num_samples: int=20, customer_id: int=0):
    with open(f"{base_dir}/cus{num_customers}{customer_id}/loc.txt", 'r') as f:
        coords = np.array([list(map(float, line.strip().split())) for line in f.readlines()])
    with open(f"{base_dir}/cus{num_customers}{customer_id}/scenarios_{num_samples}.json", 'r') as f:
        scenarios = json.load(f)
    dist_matrix = np.round(distance_matrix(coords, coords), 2)
    return coords, scenarios, dist_matrix

# ============================================
# 1st - stage Model Initialization
# ============================================
def build_first_stage_model(num_customers: int, distance_matrix: np.ndarray, scenarios: List[Dict[Any, Any]], hiring_cost: float = 100):
    cpx = cplex.Cplex()
    cpx.objective.set_sense(cpx.objective.sense.minimize)
    cpx.objective.set_name("Total_Cost")

    nodes_customer = list(range(1, num_customers + 1))
    nodes_out = list(range(0, num_customers + 1))  
    nodes_in = list(range(1, num_customers + 2))  

    x_names, x_obj = [], []
    x_types = ""
    x_map = {}

    for i in nodes_out:
        for j in nodes_in:
            if i != j and (i != 0 or j != num_customers + 1):  
                name = f"x_{i}_{j}"
                x_names.append(name)
                cost = float(distance_matrix[i][j])
                if j == num_customers + 1 and i in nodes_customer:
                    cost += float(hiring_cost)
                x_obj.append(cost)
                x_types += cpx.variables.type.binary
                x_map[(i, j)] = name

    theta_names = [f"theta_{s['scenario_id']}" for s in scenarios]
    theta_lb = [0.0] * len(scenarios)
    theta_obj = [s['probability'] for s in scenarios]
    theta_types = cpx.variables.type.continuous * len(scenarios)
    theta_map = {s['scenario_id']: name for s, name in zip(scenarios, theta_names)}

    cpx.variables.add(names=x_names, obj=x_obj, types=x_types)
    cpx.variables.add(names=theta_names, obj=theta_obj, lb=theta_lb, types=theta_types)

    ind_max_vehicles = [x_map[(0, i)] for i in nodes_customer if (0, i) in x_map]
    val_max_vehicles = [1.0] * len(ind_max_vehicles)
    cpx.linear_constraints.add(
        lin_expr=[cplex.SparsePair(ind=ind_max_vehicles, val=val_max_vehicles)],
        senses=["L"],
        rhs=[float(num_customers)],  
        names=["max_vehicles"]
    )

    for j in nodes_customer:
        ind_visit = [x_map[(i, j)] for i in nodes_out if i != j and (i, j) in x_map]
        val_visit = [1.0] * len(ind_visit)
        cpx.linear_constraints.add(
            lin_expr=[cplex.SparsePair(ind=ind_visit, val=val_visit)],
            senses=["E"],
            rhs=[1.0],
            names=[f"visit_{j}"]
        )

    for j in nodes_customer:
        ind_in = [x_map[(i, j)] for i in nodes_out if i != j and (i, j) in x_map]
        ind_out = [x_map[(j, k)] for k in nodes_in if j != k and (j, k) in x_map]
        ind_flow = ind_in + ind_out
        val_flow = [1.0] * len(ind_in) + [-1.0] * len(ind_out)
        cpx.linear_constraints.add(
            lin_expr=[cplex.SparsePair(ind=ind_flow, val=val_flow)],
            senses=["E"],
            rhs=[0.0],
            names=[f"flow_{j}"]
        )

    ind_out_0 = [x_map[(0, i)] for i in nodes_customer if (0, i) in x_map]
    ind_in_n1 = [x_map[(i, num_customers + 1)] for i in nodes_customer if (i, num_customers + 1) in x_map]
    ind_1e = ind_out_0 + ind_in_n1
    val_1e = [1.0] * len(ind_out_0) + [-1.0] * len(ind_in_n1)
    
    cpx.linear_constraints.add(
        lin_expr=[cplex.SparsePair(ind=ind_1e, val=val_1e)],
        senses=["E"],
        rhs=[0.0],
        names=["depot_balance"]
    )

    return cpx, x_map, theta_map

# ==========================================
# Helpers 
# ==========================================
def find_customer_subtours(active_routes, num_customers):
    next_node = {i: j for i, j in active_routes}
    visited = set()
    subtours = []
    for start_node in range(1, num_customers + 1):
        if start_node in visited or start_node not in next_node:
            continue
        path = []
        curr = start_node
        while curr not in path and curr in next_node and curr not in [0, num_customers + 1]:
            path.append(curr)
            curr = next_node[curr]
        if curr in path:
            cycle_start_index = path.index(curr)
            cycle = path[cycle_start_index:]
            subtours.append(set(cycle))
            visited.update(cycle) 
        else:
            visited.update(path)
    return subtours

def extract_vehicle_paths(active_routes, num_customers):
    next_node = {i: j for i, j in active_routes}
    paths = []
    for i, j in active_routes:
        if i == 0:
            current_path = []
            curr = 0
            while curr in next_node:
                nxt = next_node[curr]
                current_path.append((curr, nxt))
                curr = nxt
                if curr == num_customers + 1: 
                    break
            paths.append(current_path)
    return paths

def compute_scheduled_times(paths, mean_service, mean_travel, num_customers):
    t_scheduled = {}
    for path in paths:
        current_time = 0.0
        for (i, j) in path:
            current_time += mean_travel[i, j]
            if j != num_customers + 1:
                t_scheduled[j] = current_time
                current_time += mean_service[j]
    return t_scheduled

def evaluate_scenario(paths, t_scheduled, scenario, num_customers, c_idle, c_over, c_wait):
    W = 15.0
    L = 480.0
    max_theta = 120.0
    tau = scenario['travel_times']
    s = scenario['service_times']
    violated_paths = []
    total_cost = 0.0
    h_dict, w_dict, g_dict = {}, {}, {}
    
    for path in paths:
        a = {}
        path_cost = 0.0
        first_edge = path[0]
        i = first_edge[1]
        
        a[i] = tau[0][i]
        h_dict[i] = max(0, t_scheduled[i] - W - a[i])
        w_dict[i] = max(0, a[i] - t_scheduled[i] + W)
        g_dict[i] = 0  
        
        path_cost += (h_dict[i] * c_idle) + (w_dict[i] * c_wait)
        is_feasible = True
        
        for (u, v) in path[1:]:
            if v == num_customers + 1:
                g_dict[u] = max(0, a[u] + s[u] + tau[u][v] - L)  
                if g_dict[u] > max_theta:
                    violated_paths.append(path)
                    is_feasible = False
                    break 
                else:
                    path_cost += (g_dict[u] * c_over)
            else:
                a[v] = a[u] + h_dict[u] + s[u] + tau[u][v]
                h_dict[v] = max(0, t_scheduled[v] - W - a[v])
                w_dict[v] = max(0, a[v] - t_scheduled[v] + W)
                path_cost += (h_dict[v] * c_idle) + (w_dict[v] * c_wait)
                
        if is_feasible:
            total_cost += path_cost
            
    return violated_paths, total_cost, h_dict, w_dict, g_dict

def calculate_exact_duals(paths, h, w, g, c_idle, c_over, c_wait):
    lam = {}   
    mu = {}
    rho = {}
    sigma = {}
    
    for path in paths:
        customer_nodes = [u for (u, v) in path if u != 0]
        if not customer_nodes: continue
        m = customer_nodes[-1]
        
        if g.get(m, 0) > 0: mu[m] = c_over
        else: mu[m] = 0
            
        if w.get(m, 0) > 0:
            sigma[m] = c_wait; rho[m] = 0; lam[m] = mu[m] + c_wait
        elif h.get(m, 0) > 0:
            sigma[m] = 0; rho[m] = mu[m] + c_idle; lam[m] = -c_idle
        else:
            sigma[m] = 0; rho[m] = 0; lam[m] = mu[m]
            
        for idx in range(len(customer_nodes) - 2, -1, -1):
            i = customer_nodes[idx]          
            nxt = customer_nodes[idx + 1]    
            
            if w.get(i, 0) > 0:
                sigma[i] = c_wait; rho[i] = 0; lam[i] = lam[nxt] + c_wait
            elif h.get(i, 0) > 0:
                sigma[i] = 0; rho[i] = lam[nxt] + c_idle; lam[i] = -c_idle
            else:
                sigma[i] = 0; rho[i] = 0; lam[i] = lam[nxt]
                
    return lam, mu, rho, sigma

def generate_exact_optimality_cut(x_map, eta_var_name, paths, t_scheduled, scenario, lam, mu, rho, sigma, num_customers):
    W = 15.0; L = 480.0; max_theta = 120.0  
    M = L + max_theta       
    tau = scenario['travel_times']
    s = scenario['service_times']
    
    # Use a dictionary to guarantee unique variable indices
    coef_dict = {eta_var_name: 1.0}
    rhs_value = 0.0
    
    for path in paths:
        customer_nodes = [u for (u, v) in path if u != 0]
        if not customer_nodes: continue
        m = customer_nodes[-1] 
        
        for (i, j) in path:
            if j == num_customers + 1: continue 
            s_i = s[i] if i != 0 else 0.0 
            tau_ij = tau[i][j]
            lambda_j = lam.get(j, 0.0)
            
            if (i, j) in x_map:
                var_name = x_map[(i, j)]
                # Aggregate coefficients safely
                coef_dict[var_name] = coef_dict.get(var_name, 0.0) - (M * abs(lambda_j))
            rhs_value += (lambda_j * (s_i + tau_ij)) - (M * abs(lambda_j))
            
        mu_m = mu.get(m, 0.0)
        s_m = s[m]
        tau_m_end = tau[m][num_customers + 1]
        
        if (m, num_customers + 1) in x_map:
            var_name = x_map[(m, num_customers + 1)]
            coef_dict[var_name] = coef_dict.get(var_name, 0.0) - (max_theta * mu_m)
        rhs_value += mu_m * (s_m + tau_m_end - L) - (max_theta * mu_m)
        
        for i in customer_nodes:
            rho_i = rho.get(i, 0.0)
            sigma_i = sigma.get(i, 0.0)
            t_i = t_scheduled.get(i, 0.0)
            rhs_value += ((rho_i - sigma_i) * t_i) - (W * (rho_i + sigma_i))
            
    # Convert uniquely aggregated dict back to lists for CPLEX
    ind = list(coef_dict.keys())
    val = list(coef_dict.values())
    return cplex.SparsePair(ind=ind, val=val), "G", rhs_value


# ==========================================
# Branch-and-Cut Callback
# ==========================================
class BendersCallback(LazyConstraintCallback):
    def __call__(self):
        x_names = list(self.x_map.values())
        x_vals = self.get_values(x_names)
        
        active_routes = []
        for ((i, j), name), val in zip(self.x_map.items(), x_vals):
            if val > 0.5:
                active_routes.append((i, j))

        # ------------------------------------------
        # PHASE 1: Topological Check (Subtours)
        # ------------------------------------------
        subtours = find_customer_subtours(active_routes, self.num_customers)
        if subtours:
            for S in subtours:
                coef_dict = {}
                for i in S:
                    for j in S:
                        if i != j and (i, j) in self.x_map:
                            var_name = self.x_map[(i, j)]
                            coef_dict[var_name] = coef_dict.get(var_name, 0.0) + 1.0
                            
                ind = list(coef_dict.keys())
                val = list(coef_dict.values())
                self.add(constraint=cplex.SparsePair(ind=ind, val=val), sense="L", rhs=float(len(S) - 1))
            return  

        # ------------------------------------------
        # PHASE 2: Scenario Evaluation
        # ------------------------------------------
        paths = extract_vehicle_paths(active_routes, self.num_customers)
        t_scheduled = compute_scheduled_times(paths, self.mean_service, self.mean_travel, self.num_customers)
        
        for scenario in self.scenarios:
            s_id = scenario['scenario_id']
            
            violated_paths, recourse_cost, h_dict, w_dict, g_dict = evaluate_scenario(
                paths, t_scheduled, scenario, self.num_customers, self.c_idle, self.c_over, self.c_wait
            )
            
            # --- 2A: Feasibility Check ---
            if violated_paths:
                for bad_path in violated_paths:
                    coef_dict = {}
                    for (u, v) in bad_path:
                        if (u, v) in self.x_map:
                            var_name = self.x_map[(u, v)]
                            coef_dict[var_name] = coef_dict.get(var_name, 0.0) + 1.0
                            
                    ind = list(coef_dict.keys())
                    val = list(coef_dict.values())
                    self.add(constraint=cplex.SparsePair(ind=ind, val=val), sense="L", rhs=float(len(bad_path) - 1))
                continue  
                
            # --- 2B: Optimality Check ---
            eta_var_name = self.theta_map[s_id]
            current_eta = self.get_values(eta_var_name)
            
            if current_eta <= recourse_cost - self.epsilon:
                lam, mu, rho, sigma = calculate_exact_duals(
                    paths, h_dict, w_dict, g_dict, self.c_idle, self.c_over, self.c_wait
                )
                
                lin_expr, sense, rhs = generate_exact_optimality_cut(
                    self.x_map, eta_var_name, paths, t_scheduled, 
                    scenario, lam, mu, rho, sigma, self.num_customers
                )
                
                self.add(constraint=lin_expr, sense=sense, rhs=rhs)

# ==========================================
# Main Execution
# ==========================================
def run():
    num_customers = 10   
    num_samples = 20   
    customer_id = 0    
    
    # Initialize Data
    coords, scenarios, dist_matrix = init_data(num_customers, num_samples, customer_id)
    mean_service, mean_travel = calculate_expected_times(scenarios)

    hiring_cost = 100   
    c_idle = 2.5        
    c_over = 5          
    c_wait = 4          
    epsilon = 1e-4      

    # Build Model[cite: 2]
    mdl, x_map, theta_map = build_first_stage_model(num_customers, dist_matrix, scenarios, hiring_cost)
    
    # Enable callbacks by turning off conflicting CPLEX presolve features
    mdl.parameters.mip.strategy.search.set(1) 
    mdl.parameters.preprocessing.presolve.set(0) 

    # Register the Benders Callback[cite: 2]
    benders_cb = mdl.register_callback(BendersCallback)
    
    # Inject variables and parameters into the callback context[cite: 2]
    benders_cb.x_map = x_map
    benders_cb.theta_map = theta_map
    benders_cb.num_customers = num_customers
    benders_cb.scenarios = scenarios
    benders_cb.mean_service = mean_service
    benders_cb.mean_travel = mean_travel
    benders_cb.c_idle = c_idle
    benders_cb.c_over = c_over
    benders_cb.c_wait = c_wait
    benders_cb.epsilon = epsilon

    print("Starting CPLEX Branch-and-Cut...")
    mdl.solve()

    status = mdl.solution.get_status_string()
    print(f"Solver stopped with status: {status}")
    print(f"Final Objective Value: {mdl.solution.get_objective_value():.2f}")

if __name__ == "__main__":
    run()