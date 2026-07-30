from typing import Any, Dict, List, Tuple

import cplex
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
    """
    Load customer locations from loc.txt and return the coordinates and number of customers.
    returns:
    - coords: A numpy array of shape (num_customers + 2, 2) containing the coordinates of the depot and customers.
    - scenarios: A list of scenario dictionaries, each containing the service and travel times for a specific scenario.
    - dist_matrix: A numpy array of shape (num_customers + 2, num_customers + 2) containing the distances between all locations.
    """
    
    # Load customer locations from loc.txt
    with open(f"{base_dir}/cus{num_customers}{customer_id}/loc.txt", 'r') as f:
        coords = np.array([list(map(float, line.strip().split())) for line in f.readlines()])

    with open(f"{base_dir}/cus{num_customers}{customer_id}/scenarios_{num_samples}.json", 'r') as f:
        scenarios = json.load(f)

    # Compute the distance matrix
    dist_matrix = np.round(distance_matrix(coords, coords), 2)

    return coords, scenarios, dist_matrix
# =========================================

# ============================================
# 1st - stage Model Initialization
# ============================================
def build_first_stage_model(num_customers: int, distance_matrix: np.ndarray, scenarios: List[Dict[Any, Any]], hiring_cost: float = 100):
    """
    Build the first stage model for the two-stage stochastic programming problem.

    Parameters:
    - num_customers: Number of customers (excluding depot).
    - distance_matrix: A numpy array of shape (num_customers + 2, num_customers + 2) containing the distances between all locations.
    - scenarios: A list of scenario dictionaries, each containing the service and travel times for a specific scenario.
    - hiring_cost: Cost of hiring a team.

    Returns:
    - cpx: The CPLEX model object.
    - x_map: A dictionary mapping (i, j) pairs to variable names for the first stage decision variables.
    - theta_map: A dictionary mapping scenario IDs to variable names for the second stage decision variables
    """

    # CPLEX model initialization
    cpx = cplex.Cplex()
    cpx.objective.set_sense(cpx.objective.sense.minimize)
    cpx.objective.set_name("Total_Cost")

    # Node Set: 0 is depot, 1 to num_customers are customers, num_customers + 1 is depot again
    nodes_customer = list(range(1, num_customers + 1))
    nodes_out = list(range(0, num_customers + 1))  # Including depot at start
    nodes_in = list(range(1, num_customers + 2))  # Including depot at end

    # Variables setup
    # x[i][j] = 1 if route goes from node i to node j, 0 otherwise
    x_names, x_obj = [], []
    x_types = ""
    x_map = {}

    for i in nodes_out:
        for j in nodes_in:
            if i != j and (i != 0 or j != num_customers + 1):  # Exclude depot to depot direct route
                name = f"x_{i}_{j}"
                x_names.append(name)
                
                # Equation (1a): d_{i,j} + f_m (if arriving at end depot n+1)
                cost = float(distance_matrix[i][j])
                if j == num_customers + 1 and i in nodes_customer:
                    cost += float(hiring_cost)
                    
                x_obj.append(cost)
                x_types += cpx.variables.type.binary
                x_map[(i, j)] = name

    # E[Q(x,ξ)] = sum(p(ξ) * eta(ξ) for all scenarios ξ)
    theta_names = [f"theta_{s['scenario_id']}" for s in scenarios]
    theta_lb = [0.0] * len(scenarios)
    theta_obj = [s['probability'] for s in scenarios]
    theta_types = cpx.variables.type.continuous * len(scenarios)
    theta_map = {s['scenario_id']: name for s, name in zip(scenarios, theta_names)}

    # Bulk add variables to the model
    cpx.variables.add(names=x_names, obj=x_obj, types=x_types)
    cpx.variables.add(names=theta_names, obj=theta_obj, lb=theta_lb, types=theta_types)


    # Constraints setup
    # sum(x_0_i for i in nodes_customer) <= m
    ind_max_vehicles = [x_map[(0, i)] for i in nodes_customer if (0, i) in x_map]
    val_max_vehicles = [1.0] * len(ind_max_vehicles)
    cpx.linear_constraints.add(
        lin_expr=[cplex.SparsePair(ind=ind_max_vehicles, val=val_max_vehicles)],
        senses=["L"],
        rhs=[float(num_customers)],  # Assuming max vehicles = num_customers for now
        names=["max_vehicles"]
    )

    # sum(x_{i,j}) = 1 for j in [1,n], i in [0,n], i != j
    for j in nodes_customer:
        ind_visit = [x_map[(i, j)] for i in nodes_out if i != j and (i, j) in x_map]
        val_visit = [1.0] * len(ind_visit)
        cpx.linear_constraints.add(
            lin_expr=[cplex.SparsePair(ind=ind_visit, val=val_visit)],
            senses=["E"],
            rhs=[1.0],
            names=[f"visit_{j}"]
        )

    # Flow conservation sum(x_{i,j}) = sum(x_{j,i}) 
    # Rearranged for CPLEX: sum(x_{i,j}) - sum(x_{j,k}) = 0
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

    # sum(x_{0,i}) = sum(x_{i,n+1})
    # Rearranged for CPLEX: sum(x_{0,i}) - sum(x_{i,n+1}) = 0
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
# =============================================


# ==========================================
# Visualization Logic
# ==========================================
def plot_extracted_routes(routes, n_customers, coords):
    """
    Plots the routes. Generates dummy coordinates if you don't have loc.txt loaded yet.
    """
    # Create dummy coordinates for visualization if real ones aren't provided
    # np.random.seed(42) # Seeded so it looks the same every time you run it
    # coords = np.random.uniform(-25, 25, size=(n_customers + 2, 2))
    # coords[0] = [-20, 0]          # Start depot on the left
    # coords[n_customers + 1] = [20, 0] # End depot on the right
    
    plt.figure(figsize=(12, 8))
    
    # Plot Customers
    plt.scatter(coords[1:n_customers+1, 0], coords[1:n_customers+1, 1], 
                c='dodgerblue', label='Customers', s=120, edgecolors='black', zorder=2)
    
    # Plot Start Depot
    plt.scatter(coords[0, 0], coords[0, 1], 
                c='mediumseagreen', marker='s', label='Start Depot (0)', s=200, edgecolors='black', zorder=3)
    
    # Plot End Depot
    plt.scatter(coords[n_customers+1, 0], coords[n_customers+1, 1], 
                c='crimson', marker='s', label=f'End Depot ({n_customers+1})', s=200, edgecolors='black', zorder=3)
    
    # Add Node Labels
    for idx, (x, y) in enumerate(coords):
        plt.text(x + 0.7, y + 0.7, str(idx), fontsize=11, weight='bold', 
                 bbox=dict(facecolor='white', alpha=0.6, edgecolor='none', pad=1))

    # Draw the Arrows for the Routes
    for i, j in routes:
        x_start, y_start = coords[i]
        x_end, y_end = coords[j]
        
        # Calculate offset so arrow doesn't hide under the dots
        dx = x_end - x_start
        dy = y_end - y_start
        
        plt.arrow(x_start, y_start, dx, dy, 
                  color='dimgray', 
                  linewidth=2, 
                  head_width=1.0, 
                  length_includes_head=True,
                  alpha=0.8,
                  zorder=1)

    plt.title(f"CPLEX Routing Solution - {len(routes)} Active Edges", fontsize=14, weight='bold')
    plt.xlabel("X Coordinate")
    plt.ylabel("Y Coordinate")
    plt.legend(loc='upper center', bbox_to_anchor=(0.5, -0.05), ncol=3)
    plt.grid(True, linestyle='--', alpha=0.5)
    plt.tight_layout()
    plt.show()
# ==========================================


def find_customer_subtours(active_routes, num_customers):
    """
    Traces active routes to find disconnected subtours of customers.
    Returns a list of sets, where each set contains the nodes in a subtour.
    """
    # Create a dictionary pointing from node i to node j
    next_node = {i: j for i, j in active_routes}
    
    visited = set()
    subtours = []
    
    # Check only customer nodes (1 to num_customers)
    for start_node in range(1, num_customers + 1):
        if start_node in visited or start_node not in next_node:
            continue
            
        path = []
        curr = start_node
        
        # Trace the path until it ends, hits a depot, or loops back on itself
        while curr not in path and curr in next_node and curr not in [0, num_customers + 1]:
            path.append(curr)
            curr = next_node[curr]
            
        # If it looped back into our current path, it's a subtour
        if curr in path:
            cycle_start_index = path.index(curr)
            cycle = path[cycle_start_index:]
            subtours.append(set(cycle))
            visited.update(cycle) # Mark as visited so we don't count it twice
        else:
            visited.update(path)
            
    return subtours


def add_cutset_constraints(cpx, x_map, subtours, num_customers):
    """
    Adds cutset inequalities for the given subtours to the CPLEX model.
    """
    if not subtours:
        return 0
        
    expressions = []
    senses = []
    rhs_values = []
    names = []
    
    current_cut_count = cpx.linear_constraints.get_num()

    for idx, S in enumerate(subtours):
        ind = []
        val = []
        
        # 1. Loop through all possible internal connections within the subtour
        for i in S:
            for j in S:
                if i != j and (i, j) in x_map:
                    ind.append(x_map[(i, j)])
                    val.append(1.0)
                    
        # 2. Build the constraint: sum(x_ij) <= |S| - 1
        expressions.append(cplex.SparsePair(ind=ind, val=val))
        senses.append("L") # "L" means Less than or equal to
        rhs_values.append(float(len(S) - 1)) # RHS is the number of nodes in S minus 1
        names.append(f"dfj_subtour_{current_cut_count + idx}")
        
    # Bulk add the constraints to the model
    cpx.linear_constraints.add(
        lin_expr=expressions,
        senses=senses,
        rhs=rhs_values,
        names=names
    )
    
    print(f"-> Added {len(subtours)} DFJ internal edge constraints.")
    return len(subtours)


def extract_vehicle_paths(active_routes, num_customers):
    """Converts a list of active edges into a list of full vehicle paths X[k]."""
    next_node = {i: j for i, j in active_routes}
    paths = []
    
    # Trace routes starting from the depot (Node 0)
    for i, j in active_routes:
        if i == 0:
            current_path = []
            curr = 0
            while curr in next_node:
                nxt = next_node[curr]
                current_path.append((curr, nxt))
                curr = nxt
                if curr == num_customers + 1: # Reached end depot
                    break
            paths.append(current_path)
    return paths

def compute_scheduled_times(paths, mean_service, mean_travel, num_customers):
    """Calculates t_i based on expected (mean) conditions with zero delay."""
    t_scheduled = {}
    for path in paths:
        current_time = 0.0
        for (i, j) in path:
            current_time += mean_travel[i, j]
            if j != num_customers + 1:
                t_scheduled[j] = current_time
                current_time += mean_service[j]
    return t_scheduled


def get_feasibility_cuts(paths, t_scheduled, mean_service, mean_travel, num_customers):
    """
    Implements Algorithm 1: Closed-form check for 2nd stage feasibility.
    Returns a list of paths (X[k]) that violate the overtime limit.
    """
    W = 15.0       # 15 minutes time window tolerance
    L = 480.0      # 8 hours shift length (in minutes)
    theta = 120.0  # 2 hours max allowed overtime (in minutes)
    
    violated_paths = []
    
    for path in paths:
        a, h, w = {}, {}, {}
        
        # Initialization (Lines 3-6): First customer in the route
        first_edge = path[0]
        i = first_edge[1]
        
        a[i] = mean_travel[0, i]
        h[i] = max(0, t_scheduled[i] - W - a[i])
        w[i] = max(0, a[i] - t_scheduled[i] + W)
        
        # Traversal (Lines 7-16): Skip the first edge (0, i)
        is_feasible = True
        for (u, v) in path[1:]:
            if v == num_customers + 1:
                # End Depot Check (Lines 9-12)
                g_u = max(0, a[u] + mean_service[u] + mean_travel[u, v] - L)
                
                if g_u > theta:
                    violated_paths.append(path)
                    is_feasible = False
                    break # Cut the whole route, no need to check further
            else:
                # Next Customer Check (Lines 13-16)
                a[v] = a[u] + h[u] + mean_service[u] + mean_travel[u, v]
                h[v] = max(0, t_scheduled[v] - W - a[v])
                w[v] = max(0, a[v] - t_scheduled[v] + W)
                
    return violated_paths



def evaluate_scenario(paths, t_scheduled, scenario, num_customers, c_idle, c_over, c_wait):
    """
    Evaluates a single scenario for both feasibility and financial recourse cost.
    
    Returns:
    - violated_paths: List of paths that exceed the max allowed overtime.
    - total_cost: The exact Q_s(x) financial recourse cost (only valid if violated_paths is empty).
    """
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
        
        # Initialization (First edge)
        first_edge = path[0]
        i = first_edge[1]
        
        a[i] = tau[0][i]
        h_dict[i] = max(0, t_scheduled[i] - W - a[i])
        w_dict[i] = max(0, a[i] - t_scheduled[i] + W)
        g_dict[i] = 0  # Initialize g_dict for each node
        
        path_cost += (h_dict[i] * c_idle) + (w_dict[i] * c_wait)
        is_feasible = True
        
        # Traversal (Rest of the route)
        for (u, v) in path[1:]:
            if v == num_customers + 1:
                # End Depot Check
                # g_u = max(0, a[u] + s[u] + tau[u][v] - L)
                g_dict[u] = max(0, a[u] + s[u] + tau[u][v] - L)  # Store the calculated g_u value

                if g_dict[u] > max_theta:
                    violated_paths.append(path)
                    is_feasible = False
                    break # Cut the route, stop evaluating this specific path
                else:
                    path_cost += (g_dict[u] * c_over)
            else:
                # Next Customer Check
                a[v] = a[u] + h_dict[u] + s[u] + tau[u][v]
                h_dict[v] = max(0, t_scheduled[v] - W - a[v])
                w_dict[v] = max(0, a[v] - t_scheduled[v] + W)
                
                path_cost += (h_dict[v] * c_idle) + (w_dict[v] * c_wait)
                
        # Only add to the total network cost if the path didn't fail
        if is_feasible:
            total_cost += path_cost
            
    return violated_paths, total_cost, h_dict, w_dict, g_dict


def calculate_exact_duals(paths, h, w, g, c_idle, c_over, c_wait):
    """
    Implements the backward-sweep algorithm to calculate exact dual multipliers
    for a given scenario without solving an LP.
    
    Parameters:
    - paths: List of active routes (e.g., [[(0, 3), (3, 5), (5, 11)], ...])
    - h, w, g: Dictionaries of primal values (idle, wait, overtime) calculated via Alg 1
    - c_idle, c_over, c_wait: Unit penalty costs
    
    Returns:
    - lam, mu, rho, sigma: Dictionaries containing the dual values for each node
    """
    # 1. Initialize dual vectors
    lam = {}   # lambda
    mu = {}
    rho = {}
    sigma = {}
    
    # 2. Loop through each active route
    for path in paths:
        # 3. Extract the ordered sequence of customer nodes (ignoring start/end depots)
        # If path is [(0, 3), (3, 5), (5, 11)], customers are [3, 5]
        customer_nodes = [u for (u, v) in path if u != 0]
        
        if not customer_nodes:
            continue
            
        # 4. Let m be the final customer node in the sequence
        m = customer_nodes[-1]
        
        # --- Step A: Evaluate the return to the depot ---
        if g.get(m, 0) > 0:
            mu[m] = c_over
        else:
            mu[m] = 0
            
        # --- Step B: Evaluate the final customer node ---
        if w.get(m, 0) > 0:
            sigma[m] = c_wait
            rho[m] = 0
            lam[m] = mu[m] + c_wait
            
        elif h.get(m, 0) > 0:
            sigma[m] = 0
            rho[m] = mu[m] + c_idle
            lam[m] = -c_idle
            
        else:
            # Perfectly on time
            sigma[m] = 0
            rho[m] = 0
            lam[m] = mu[m]
            
        # --- Step C: Backward sweep for all preceding intermediate nodes ---
        # Loop backwards from the second-to-last customer down to the first
        for idx in range(len(customer_nodes) - 2, -1, -1):
            i = customer_nodes[idx]          # Current node
            nxt = customer_nodes[idx + 1]    # Next node in the sequence
            
            if w.get(i, 0) > 0:
                sigma[i] = c_wait
                rho[i] = 0
                lam[i] = lam[nxt] + c_wait
                
            elif h.get(i, 0) > 0:
                sigma[i] = 0
                rho[i] = lam[nxt] + c_idle
                lam[i] = -c_idle
                
            else:
                sigma[i] = 0
                rho[i] = 0
                lam[i] = lam[nxt]
                
    return lam, mu, rho, sigma


def add_feasibility_cuts(mdl, x_map, violated_paths):
    """
    Adds a Dantzig-Fulkerson-Johnson style path elimination cut 
    for each violated path to the CPLEX model.
    """
    if not violated_paths:
        return
        
    expressions = []
    senses = []
    rhs_values = []
    names = []
    
    current_cut_count = mdl.linear_constraints.get_num()
    
    for idx, bad_path in enumerate(violated_paths):
        # Build cut: sum(x_sr) <= |X[k]| - 1
        ind = []
        val = []
        
        # Extract only the edges that exist in our variable map
        for (u, v) in bad_path:
            if (u, v) in x_map:
                ind.append(x_map[(u, v)])
                val.append(1.0)
                
        expressions.append(cplex.SparsePair(ind=ind, val=val))
        senses.append("L") # Less than or equal to (<=)
        rhs_values.append(float(len(bad_path) - 1))
        names.append(f"feasibility_cut_{current_cut_count + idx}")
        
    # Bulk add the constraints to CPLEX
    mdl.linear_constraints.add(
        lin_expr=expressions, 
        senses=senses, 
        rhs=rhs_values, 
        names=names
    )


def generate_exact_optimality_cut(x_map, eta_var_name, paths, t_scheduled, scenario, lam, mu, rho, sigma, num_customers, cut_index):
    """
    Builds the exact analytical Benders optimality cut using the calculated dual multipliers,
    returning the cut components to be added in bulk later.
    """
    W = 15.0
    L = 480.0
    max_theta = 120.0  
    M = L + max_theta       
    
    tau = scenario['travel_times']
    s = scenario['service_times']
    
    # LHS Initialization
    ind = [eta_var_name]
    val = [1.0]
    rhs_value = 0.0
    
    for path in paths:
        customer_nodes = [u for (u, v) in path if u != 0]
        if not customer_nodes:
            continue
            
        m = customer_nodes[-1] 
        
        # Sum 1: Edges (i, j) inside the route 
        for (i, j) in path:
            if j == num_customers + 1:
                continue 
            
            s_i = s[i] if i != 0 else 0.0 
            tau_ij = tau[i][j]
            lambda_j = lam.get(j, 0.0)
            
            if (i, j) in x_map:
                ind.append(x_map[(i, j)])
                val.append(-M * abs(lambda_j))
                
            rhs_value += (lambda_j * (s_i + tau_ij)) - (M * abs(lambda_j))
            
        # Sum 2: Return to Depot (m, n+1)
        mu_m = mu.get(m, 0.0)
        s_m = s[m]
        tau_m_end = tau[m][num_customers + 1]
        
        if (m, num_customers + 1) in x_map:
            ind.append(x_map[(m, num_customers + 1)])
            val.append(-max_theta * mu_m)
            
        rhs_value += mu_m * (s_m + tau_m_end - L) - (max_theta * mu_m)
        
        # Sum 3: All Customer Nodes (Time Windows)
        for i in customer_nodes:
            rho_i = rho.get(i, 0.0)
            sigma_i = sigma.get(i, 0.0)
            t_i = t_scheduled.get(i, 0.0)
            
            rhs_value += ((rho_i - sigma_i) * t_i) - (W * (rho_i + sigma_i))
            
    cut_name = f"analytical_opt_cut_{cut_index}"
    
    return {
        "lin_expr": cplex.SparsePair(ind=ind, val=val),
        "sense": "G", 
        "rhs": rhs_value,
        "name": cut_name
    }


def run():
    # ==========================================
    # DATA LOADING & INITIALIZATION
    # ==========================================
    num_customers = 10   
    num_samples   = 20   
    customer_id   = 6    
    coords, scenarios, dist_matrix = init_data(num_customers, num_samples, customer_id)
    mean_service, mean_travel = calculate_expected_times(scenarios)

    # PARAMETERS
    hiring_cost = 100   # /team
    c_idle = 2.5        # /hour
    c_over = 5          # /hour
    c_wait = 4          # /hour
    epsilon = 1e-4      # Tolerance for floating-point comparisons

    # ==========================================
    # STAGE 1: MODEL GENERATION
    # ==========================================
    mdl, x_map, theta_map = build_first_stage_model(num_customers, dist_matrix, scenarios, hiring_cost)
    print(f"Model generated successfully with {mdl.variables.get_num()} variables and {mdl.linear_constraints.get_num()} constraints.")
    
    # Save the initial model to a file for inspection
    mdl.write("model.lp")  

    mdl.set_results_stream(None)
    mdl.set_warning_stream(None)
    mdl.set_error_stream(None)
    mdl.set_log_stream(None)
    mdl.parameters.timelimit.set(120.0)

    # ==========================================
    # BENDERS DECOMPOSITION LOOP
    # ==========================================
    iteration = 1
    best_UB = float('inf')
    while True:
        print(f"\n{'='*15} Iteration {iteration} {'='*15}")
        mdl.solve()

        current_LB = mdl.solution.get_objective_value()
        print(f"Current Lower Bound (LB): {current_LB:.2f}")

        status = mdl.solution.get_status_string()
        print("Solver status:", status)
        
        if "time limit" in status.lower():
            print(f"WARNING: CPLEX hit the time limit at iteration {iteration}!")
        # if status != "optimal":
        #     print(f"Solver stopped with status: {status}")
        #     break
            
        # Extract Active Routes
        active_routes = []
        for (i, j), var_name in x_map.items():
            if mdl.solution.get_values(var_name) > 0.5:
                active_routes.append((i, j))
                
        # ------------------------------------------
        # PHASE 1: Topological Check (Subtours)
        # ------------------------------------------
        subtours = find_customer_subtours(active_routes, num_customers)
        
        # if active_routes:
        #     plot_extracted_routes(active_routes, n_customers=num_customers, coords=coords)

        if subtours:
            print(f"Phase 1 Failed: Found {len(subtours)} subtours. Adding cutset inequalities...")
            add_cutset_constraints(mdl, x_map, subtours, num_customers)
            iteration += 1
            continue  # Re-solve master immediately to fix routing geometry
            
        print("Phase 1 Passed: Optimal, mathematically valid route found! No subtours.")
        
        # Optional: Plot the valid route before running scenario checks
        # plot_extracted_routes(active_routes, n_customers=num_customers, coords=coords)
        
        # ------------------------------------------
        # PHASE 2: Scenario Evaluation
        # ------------------------------------------
        paths = extract_vehicle_paths(active_routes, num_customers)
        t_scheduled = compute_scheduled_times(paths, mean_service, mean_travel, num_customers)
        
        cuts_added_this_iteration = 0
        feasibility_cuts = []
        optimality_cuts = []
        first_stage_cost = current_LB - sum(mdl.solution.get_values(theta_map[s['scenario_id']]) * s['probability'] for s in scenarios)
        true_expected_recourse = 0.0
        is_fully_feasible = True
        # Evaluate each scenario independently
        for scenario in scenarios:
            s_id = scenario['scenario_id']
            print(f"Evaluating Scenario {s_id} (Probability: {scenario['probability']:.2f})...")
            
            # --- 2A: Feasibility Check ---
            # Check if this specific scenario violates the max overtime (theta) limit
            violated_paths, recourse_cost, h_dict, w_dict, g_dict = evaluate_scenario(paths, t_scheduled, scenario, num_customers, c_idle, c_over, c_wait)
            # print("Checked feasibility for scenario", s_id, "-> Violated paths:", len(violated_paths))
            if violated_paths:
                print(f"  -> Scenario {s_id}: INFEASIBLE. Adding feasibility cuts.")
                # print("i am here")
                feasibility_cuts += violated_paths
                # add_feasibility_cuts(mdl, x_map, violated_paths)
                # print("i failed?")
                cuts_added_this_iteration += len(violated_paths)
                
                # If infeasible, skip optimality check for this scenario
                # print(cuts_added_this_iteration)
                continue 
                
            # --- 2B: Optimality Check ---
            # Fetch the current approximation of the 2nd stage cost (eta/theta)
            eta_var_name = theta_map[s_id]
            current_eta = mdl.solution.get_values(eta_var_name)
            true_expected_recourse += (recourse_cost * scenario['probability'])
            
            # # Calculate the actual recourse cost Q(x, w) for this scenario
            # actual_recourse_cost = calculate_recourse_cost(
            #     paths, t_scheduled, scenario, c_idle, c_over, c_wait
            # )
            
            # Check if the solver's estimation is lower than the actual cost
            if current_eta <= recourse_cost - epsilon:
                print(f"  -> Scenario {s_id}: SUBOPTIMAL (Eta: {current_eta:.2f}, Actual: {recourse_cost:.2f}). Queuing Exact Cut.")
                
                # 1. Calculate the analytical duals backward sweep
                lam, mu, rho, sigma = calculate_exact_duals(
                    paths, h_dict, w_dict, g_dict, c_idle, c_over, c_wait
                )
                
                # 2. Generate the cut data and append it to our list
                # We calculate the current offset for naming purposes
                cut_offset_idx = mdl.linear_constraints.get_num() + len(optimality_cuts)
                cut_data = generate_exact_optimality_cut(
                    x_map, eta_var_name, paths, t_scheduled, 
                    scenario, lam, mu, rho, sigma, num_customers, cut_offset_idx
                )
                
                optimality_cuts.append(cut_data)
                cuts_added_this_iteration += 1
            else:
                pass # Scenario is both feasible and optimal!

        if is_fully_feasible:
            current_UB = first_stage_cost + true_expected_recourse
            if current_UB < best_UB:
                best_UB = current_UB
            print(f"Current Upper Bound (UB): {current_UB:.2f} | Best UB: {best_UB:.2f}")
            
            # Absolute Gap Check
            gap = (best_UB - current_LB) / current_LB
            if gap <= epsilon and cuts_added == 0:
                print(f"\nSUCCESS: Converged optimally! Gap: {gap:.4%}")
                plot_extracted_routes(active_routes, n_customers=num_customers, coords=coords)
                break
        # ------------------------------------------
        # TERMINATION CHECK
        # ------------------------------------------
        if cuts_added_this_iteration == 0:
            print("\nSUCCESS: No feasibility or optimality cuts generated!")
            print(f"Final Objective Value: {mdl.solution.get_objective_value():.2f}")
            # Final plot of the optimal, fully feasible route
            plot_extracted_routes(active_routes, n_customers=num_customers, coords=coords)
            break

        add_feasibility_cuts(mdl, x_map, feasibility_cuts)
        
        if optimality_cuts:
            expressions = [cut["lin_expr"] for cut in optimality_cuts]
            senses = [cut["sense"] for cut in optimality_cuts]
            rhs_values = [cut["rhs"] for cut in optimality_cuts]
            names = [cut["name"] for cut in optimality_cuts]
            
            mdl.linear_constraints.add(
                lin_expr=expressions,
                senses=senses,
                rhs=rhs_values,
                names=names
            )
            print(f"-> Bulk added {len(optimality_cuts)} optimality cuts to the model.")

        iteration += 1



if __name__ == "__main__":
    run()