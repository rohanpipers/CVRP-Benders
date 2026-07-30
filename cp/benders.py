from typing import Any, Dict, List, Tuple

import cplex
import numpy as np
from scipy.spatial import distance_matrix
import json
import matplotlib.pyplot as plt

from point_estimators import calculate_expected_times

from cplex.model import build_first_stage_model, init_data


def solve():
    # load data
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
    

    master, x_map, theta_map = build_first_stage_model(num_customers, dist_matrix, scenarios, hiring_cost)
    print(f"Model generated successfully with {master.variables.get_num()} variables and {master.linear_constraints.get_num()} constraints.")

    # CPLEX Parameters for a harder solve
    master.parameters.mip.strategy.search = 1 
    master.parameters.preprocessing.presolve = 0 
    master.parameters.timelimit = 300 # 5 minute cutoff so you aren't waiting forever
    
    cb = master.register_callback(HSARABendersCallback)
    
    cb.x_names = [x[e].name for e in edges]
    cb.t_names = [t[i].name for i in nodes]
    cb.theta_names = [theta[s].name for s in range(S)]
    cb.x_map = {e: x[e].name for e in edges}
    
    cb.nodes = nodes 
    cb.num_nodes = N
    cb.num_scenarios = S
    cb.edges = edges
    cb.scenario_tau = scenario_tau
    cb.scenario_s = scenario_s
    
    cb.L = L
    cb.theta_limit = theta_limit
    cb.W = W
    cb.c_idle = c_idle
    cb.c_wait = c_wait
    cb.c_over = c_over

    print(f"Solving Hard Mode Branch-and-Cut (Max 5 mins)...")
    sol = master.solve(log_output=True)
    
    if sol:
        print("\n=== Optimal Solution Found ===")
        print(f"Total Expected Cost: {sol.objective_value:.2f}")
        for s in range(min(5, S)): # Just print first 5 to keep terminal clean
            print(f"Scenario {s} expected recourse cost (Theta): {sol.get_value(theta[s]):.2f}")
        print("...(additional scenarios omitted)...")
    else:
        print("Time limit reached. No proven optimal solution found.")

if __name__ == "__main__":
    solve()

