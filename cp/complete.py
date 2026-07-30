import sys
import os
import json
import math
import numpy as np
import cplex
import matplotlib.pyplot as plt
from docplex.mp.model import Model
from cplex.callbacks import LazyConstraintCallback
from scipy.spatial import distance_matrix
from dataclasses import dataclass
from typing import Any, Dict, List, Callable, Tuple, Set

from cplex.src.data import Data
from cplex.src.dataloader import Dataloader

from cplex.src.point_estimators import  (
    calculate_expected_times,
    calculate_best_case_times, 
    calculate_worst_case_times, 
    calculate_percentile_times )

from cplex.handlers import SECHandler, OvertimeHandler, DualSPHandler



# ==============================================================================
# 3. Callbacks
# ==============================================================================
class RootNodeSECCallback(LazyConstraintCallback):
    def __call__(self):
        x_vals = self.get_values(self.x_names)
        active_edges = [e for e, val in zip(self.edges, x_vals) if val > 0.5]
        next_node = {i: j for i, j in active_edges}
        visited = set()
        subtours = []
        for start_node in self.nodes_customer:
            if start_node in visited or start_node not in next_node:
                continue
            path = []
            curr = start_node
            while curr not in path and curr in next_node and curr not in [0, self.num_customers + 1]:
                path.append(curr)
                curr = next_node[curr]
            if curr in path:
                cycle_start = path.index(curr)
                cycle = path[cycle_start:]
                subtours.append(set(cycle))
                visited.update(cycle)
            else:
                visited.update(path)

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

# class FlowchartMasterCallback(LazyConstraintCallback):
#     def __call__(self):
#         x_vals = self.get_values(self.x_names)
#         t_vals = self.get_values(self.t_names)
#         theta_vals = self.get_values(self.theta_names)
        
#         active_edges = [e for e, val in zip(self.edges, x_vals) if val > 0.5]
#         t_dict = {node: val for node, val in zip(self.nodes_customer, t_vals)}
#         t_map = {node: name for node, name in zip(self.nodes_customer, self.t_names)}
        
#         subtours = self.sec_handler.find_subtours(active_edges)
#         if subtours:
#             for S in subtours:
#                 ind, val = self.sec_handler.build_cut_arrays(S)
#                 self.add(constraint=cplex.SparsePair(ind=ind, val=val), sense="L", rhs=float(len(S) - 1))
#             return 
            
#         tours = self.sec_handler.extract_tours(active_edges)
#         for s_idx, scenario in enumerate(self.data.scenarios):
            
#             # 1. Single forward pass to get feasibility AND primal values
#             overtime_tours, primal_vals = self.overtime_handler.check_overtime(tours, t_dict, scenario)

#             # 2. Feasibility Cuts (if any tour violates max overtime)
#             if overtime_tours:
#                 # # Process the first violating tour
#                 # overtime_tour = overtime_tours[0]
#                 # mis_edges = self.overtime_handler.find_mis(overtime_tour, t_dict, scenario)
                
#                 # ind, val = self._build_edge_cut(mis_edges)
#                 # self.add(constraint=cplex.SparsePair(ind=ind, val=val), sense="L", rhs=float(len(mis_edges) - 1))
                
#                 # mfs_cut = self.overtime_handler.generate_mfs_cut(mis_edges, s_idx)
#                 # self.add(constraint=mfs_cut["lin_expr"], sense=mfs_cut["sense"], rhs=mfs_cut["rhs"])
#                 # continue 

#                 for overtime_tour in overtime_tours:
#                     # Simply pass the raw overtime tour to build the structural cut
#                     ind, val = self._build_edge_cut(overtime_tour)
                    
#                     # Add constraint: sum(x_ij for edges in tour) <= |tour| - 1
#                     self.add(
#                         constraint=cplex.SparsePair(ind=ind, val=val), 
#                         sense="L", 
#                         rhs=float(len(overtime_tour) - 1)
#                     )
                
#                 # Skip optimality cuts for this scenario since it is structurally infeasible
#                 continue
                
#             # 3. Optimality Cuts (if feasible, check the surrogate bound)
#             else:
#                 actual_cost = primal_vals['total_cost']
                
#                 if actual_cost > theta_vals[s_idx] + 1e-4:
#                 # if theta_vals[s_idx] <= actual_cost + 1e-4:    
#                     # Pass the pre-calculated primal values directly to the dual handler
#                     # duals = self.dual_sp_handler.calculate_duals(tours, primal_vals)
                    
#                     # opt_cut = self.dual_sp_handler.generate_optimality_cut(
#                     #     self.x_map, self.theta_names[s_idx], tours, t_dict, scenario, duals
#                     # )
                    
#                     # # (Use self.add(cut=...) if using UserCutCallback, or constraint=... for LazyConstraintCallback)
#                     # self.add(cut=opt_cut["lin_expr"], sense=opt_cut["sense"], rhs=opt_cut["rhs"])

#                     duals = self.dual_sp_handler.calculate_duals(tours, primal_vals)
#                     # opt_cut = self.dual_sp_handler.generate_optimality_cut(
#                     #     self.x_map, self.theta_names[s_idx], tours, t_dict, scenario, duals
#                     # )
#                     opt_cut = self.dual_sp_handler.generate_optimality_cut(
#                         self.x_map, t_map, self.theta_names[s_idx], tours, scenario, duals
#                     )
                    
#                     self.add(constraint=opt_cut["lin_expr"], sense=opt_cut["sense"], rhs=opt_cut["rhs"])

#     def _build_edge_cut(self, edges: List[Tuple[int, int]]) -> Tuple[List[str], List[float]]:
#         coef_dict = {}
#         for e in edges:
#             if e in self.x_map:
#                 var_name = self.x_map[e]
#                 coef_dict[var_name] = coef_dict.get(var_name, 0.0) + 1.0
#         return list(coef_dict.keys()), list(coef_dict.values()) 


class FlowchartMasterCallback(LazyConstraintCallback):
    def __call__(self):
        x_vals = self.get_values(self.x_names)
        t_vals = self.get_values(self.t_names)
        theta_vals = self.get_values(self.theta_names)
        
        active_edges = [e for e, val in zip(self.edges, x_vals) if val > 0.5]
        t_dict = {node: val for node, val in zip(self.nodes_customer, t_vals)}
        t_map = {node: name for node, name in zip(self.nodes_customer, self.t_names)}
        
        subtours = self.sec_handler.find_subtours(active_edges)
        if subtours:
            for S in subtours:
                ind, val = self.sec_handler.build_cut_arrays(S)
                self.add(constraint=cplex.SparsePair(ind=ind, val=val), sense="L", rhs=float(len(S) - 1))
            return 
            
        tours = self.sec_handler.extract_tours(active_edges)
        for s_idx, scenario in enumerate(self.data.scenarios):
            
            # 1. Single forward pass to get feasibility AND primal values
            overtime_tours, primal_vals = self.overtime_handler.check_overtime(tours, t_dict, scenario)

            # 2. Feasibility Cuts
            if overtime_tours:
                for overtime_tour in overtime_tours:
                    ind, val = self._build_edge_cut(overtime_tour)
                    self.add(
                        constraint=cplex.SparsePair(ind=ind, val=val), 
                        sense="L", 
                        rhs=float(len(overtime_tour) - 1)
                    )
                continue
                
            # 3. Optimality Cuts
            else:
                actual_cost = primal_vals['total_cost']
                
                # CRITICAL FIX: Must be strictly greater than. 
                # If we use <=, CPLEX rejects valid optimal solutions and traps the upper bound!
                if actual_cost > theta_vals[s_idx] + 1e-4:
                    
                    duals = self.dual_sp_handler.calculate_duals(tours, primal_vals)
                    
                    opt_cut = self.dual_sp_handler.generate_optimality_cut(
                        self.x_map, t_map, self.theta_names[s_idx], tours, scenario, duals
                    )
                    
                    self.add(constraint=opt_cut["lin_expr"], sense=opt_cut["sense"], rhs=opt_cut["rhs"])

    def _build_edge_cut(self, edges: List[Tuple[int, int]]) -> Tuple[List[str], List[float]]:
        coef_dict = {}
        for e in edges:
            if e in self.x_map:
                var_name = self.x_map[e]
                coef_dict[var_name] = coef_dict.get(var_name, 0.0) + 1.0
        return list(coef_dict.keys()), list(coef_dict.values())

# ==============================================================================
# 4. Fleet Size Estimator
# ==============================================================================
class FleetSizeEstimator:
    def __init__(self, data: Data):
        self.data = data
        self.max_capacity = data.shift_time + data.max_overtime

    def calculate_bounds(self) -> tuple[int, int]:
        total_service = np.sum(self.data.estimated_service_times[1:-1])
        sum_max_travel = 0.0
        sum_min_travel = 0.0
        num_nodes = self.data.num_customers + 2
        for i in range(num_nodes):
            travel_from_i = [self.data.estimated_travel_times[i, j] for j in range(num_nodes) if i != j]
            travel_to_i = [self.data.estimated_travel_times[j, i] for j in range(num_nodes) if i != j]
            sum_max_travel += (max(travel_from_i) + max(travel_to_i))
            sum_min_travel += (min(travel_from_i) + min(travel_to_i))
            
        lu_workload = total_service + (0.5 * sum_max_travel)
        l_u = math.ceil(lu_workload / self.max_capacity)
        
        ll_workload = total_service + (0.5 * sum_min_travel)
        l_l = math.ceil(ll_workload / self.max_capacity)
        
        l_u = min(l_u, self.data.num_customers)
        l_l = max(1, l_l)
        print(f"Fleet Size Bounds: l_l = {l_l}, l_u = {l_u}")
        return l_l, l_u

    def evaluate_root_nodes(self, l_l: int, l_u: int) -> int:
        best_m = l_l
        best_cost = float('inf')
        for m in range(l_l, l_u + 1):
            temp_model = self._build_temp_master(m)
            sol = temp_model.solve(log_output=False)
            if sol:
                cost = sol.objective_value
                if cost < best_cost:
                    best_cost = cost
                    best_m = m
        print(f"Optimal estimated fleet size (m_hat): {best_m}")
        return best_m

    def _build_temp_master(self, m: int) -> Model:
        mdl = Model(name=f"RootNode_Eval_{m}")
        nodes_customer = list(range(1, self.data.num_customers + 1))
        nodes_out = list(range(0, self.data.num_customers + 1))
        nodes_in = list(range(1, self.data.num_customers + 2))
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != self.data.num_customers + 1)]
        
        x = mdl.binary_var_dict(edges, name="x")
        t = mdl.continuous_var_dict(nodes_customer, name="t", lb=0)
        
        mdl.minimize(
            self.data.hiring_cost * mdl.sum(x[(i, self.data.num_customers+1)] for i in nodes_customer) + 
            mdl.sum(self.data.distance_matrix[e[0]][e[1]] * x[e] for e in edges)
        )
        mdl.add_constraint(mdl.sum(x[(0, i)] for i in nodes_customer) <= m)
        for j in nodes_customer:
            mdl.add_constraint(mdl.sum(x[(i, j)] for i in nodes_out if i != j) == 1)
            mdl.add_constraint(
                mdl.sum(x[(i, j)] for i in nodes_out if i != j) == 
                mdl.sum(x[(j, k)] for k in nodes_in if j != k)
            )
        mdl.add_constraint(
            mdl.sum(x[(0, i)] for i in nodes_customer) == 
            mdl.sum(x[(i, self.data.num_customers+1)] for i in nodes_customer)
        )
        
        L_shift = self.data.shift_time
        for i in nodes_customer:
            s_i = self.data.estimated_service_times[i]
            tau_0_i = self.data.estimated_travel_times[0][i]
            tau_i_end = self.data.estimated_travel_times[i][self.data.num_customers + 1]
            mdl.add_constraint(t[i] >= tau_0_i)
            mdl.add_constraint(t[i] + s_i + tau_i_end <= L_shift)
            for j in nodes_customer:
                if i != j:
                    tau_ij = self.data.estimated_travel_times[i][j]
                    mdl.add_constraint(s_i + tau_ij <= L_shift * (1 - x[(i, j)]) + t[j] - t[i])
                    
        # mdl.parameters.mip.strategy.search = 1 
        # mdl.parameters.preprocessing.presolve = 0 
        mdl.parameters.mip.limits.nodes = 0
        mdl.parameters.mip.limits.solutions = 1 
        
        # cb = mdl.register_callback(RootNodeSECCallback)
        # cb.x_names = [x[e].name for e in edges]
        # cb.x_map = {e: x[e].name for e in edges}
        # cb.edges = edges
        # cb.nodes_customer = nodes_customer
        # cb.num_customers = self.data.num_customers
        return mdl

# ==============================================================================
# 5. Visualizer
# ==============================================================================
def plot_solution(active_edges, data: Data):
    plt.figure(figsize=(10, 8))
    customers_x = data.coords[1:data.num_customers+1, 0]
    customers_y = data.coords[1:data.num_customers+1, 1]
    plt.scatter(customers_x, customers_y, c='dodgerblue', label='Customers', s=120, edgecolors='black', zorder=2)
    plt.scatter(data.coords[0, 0], data.coords[0, 1], c='mediumseagreen', marker='s', label='Start Depot (0)', s=200, edgecolors='black', zorder=3)
    plt.scatter(data.coords[-1, 0], data.coords[-1, 1], c='crimson', marker='s', label=f'End Depot ({data.num_customers+1})', s=200, edgecolors='black', zorder=3)
    
    for idx, (x, y) in enumerate(data.coords):
        plt.text(x + 0.6, y + 0.6, str(idx), fontsize=10, weight='bold', bbox=dict(facecolor='white', alpha=0.6, edgecolor='none', pad=1), zorder=4)

    for i, j in active_edges:
        x_start, y_start = data.coords[i]
        x_end, y_end = data.coords[j]
        plt.arrow(x_start, y_start, x_end - x_start, y_end - y_start, color='dimgray', linewidth=1.5, head_width=1.0, length_includes_head=True, alpha=0.8, zorder=1)

    plt.title(f"Optimal Routing Solution - {len(active_edges)} Active Edges", fontsize=14, weight='bold')
    plt.grid(True, linestyle='--', alpha=0.5)
    plt.tight_layout()
    plt.show()

# ==============================================================================
# 6. Main Orchestrator
# ==============================================================================
class BaseBenders:
    def solve(self, data: Data):
        # Step 1: Fleet Size Estimation (Warm Start bounds)
        estimator = FleetSizeEstimator(data)
        l_l, l_u = estimator.calculate_bounds()
        m_hat = estimator.evaluate_root_nodes(l_l, l_u)
        # m_hat = 2
        
        # Step 2: Build Master Problem
        nodes_customer = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))  
        nodes_in = list(range(1, data.num_customers + 2)) 
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]

        master = Model(name="Base_Benders_Master")
        x = master.binary_var_dict(edges, name="x")
        t = master.continuous_var_dict(nodes_customer, name="t", lb=0)
        theta = master.continuous_var_dict(list(range(1,data.num_samples+1)), name="theta", lb=0)
        
        master.minimize(
            data.hiring_cost * master.sum(x[(i, data.num_customers+1)] for i in nodes_customer) + 
            master.sum(data.distance_matrix[e[0]][e[1]] * x[e] for e in edges) + 
            master.sum(s['probability'] * theta[s['scenario_id']] for s in data.scenarios)
        )
        
        master.add_constraint(master.sum(x[(0, i)] for i in nodes_customer) <= m_hat)
        
        for j in nodes_customer:
            master.add_constraint(master.sum(x[(i, j)] for i in nodes_out if i != j) == 1)
            master.add_constraint(
                master.sum(x[(i, j)] for i in nodes_out if i != j) == 
                master.sum(x[(j, k)] for k in nodes_in if j != k)
            )

        master.add_constraint(
            master.sum(x[(0, i)] for i in nodes_customer) == 
            master.sum(x[(i, data.num_customers+1)] for i in nodes_customer)
        )
        
        L_shift = data.shift_time
        for i in nodes_customer:
            s_i = data.estimated_service_times[i]
            # tau_0_i = data.estimated_travel_times[0][i]
            tau_i_end = data.estimated_travel_times[i][data.num_customers + 1]
            # master.add_constraint(t[i] >= tau_0_i)
            master.add_constraint(t[i] + s_i + tau_i_end <= L_shift)
            for j in nodes_customer:
                if i != j:
                    tau_ij = data.estimated_travel_times[i][j]
                    master.add_constraint(s_i + tau_ij <= L_shift * (1 - x[(i, j)]) + t[j] - t[i])
        
        # Stronger Valid Inequalities

        for i in nodes_customer:
            # min_tau_0_i = min(data.tau[w, 0, i] for w in range(data.num_samples))
            min_tau_0_i = min(s["travel_times"][0][i] for s in data.scenarios)
            master.add_constraint(t[i] >= min_tau_0_i, ctname=f"VI_min_arrival_{i}")
        
            for j in nodes_customer:
                if i != j:
                    # Calculate the deterministic minimum bound across all scenarios for this specific pair
                    min_val = min(
                        min(s["travel_times"][i][j], s["travel_times"][j][i]) + min(s["service_times"][i], s["service_times"][j])
                        for s in data.scenarios
                    )
                    
                    # If x[i,j] == 1, then t_j - t_i >= min_val
                    # data.L (shift length) serves as a sufficiently large Big-M constant
                    master.add_constraint(
                        t[j] - t[i] >= min_val - (data.shift_time + data.max_overtime) * (1 - x[i, j]), 
                        ctname=f"VI_3b_{i}_{j}"
                    )

        master.parameters.mip.strategy.search = 1 
        master.parameters.preprocessing.presolve = 1 
        master.parameters.timelimit = 600 
        
        # Step 3: Register Handlers & Callback
        x_map = {e: x[e].name for e in edges}
        theta_names = [theta[s].name for s in range(1, data.num_samples+1)]
        
        cb = master.register_callback(FlowchartMasterCallback)
        cb.x_names = [x[e].name for e in edges]
        cb.t_names = [t[i].name for i in nodes_customer]
        cb.theta_names = theta_names
        cb.edges = edges
        cb.nodes_customer = nodes_customer
        cb.data = data

        cb.x_map = x_map
        
        cb.sec_handler = SECHandler(data.num_customers, x_map)
        cb.overtime_handler = OvertimeHandler(data, x_map, theta_names)
        cb.dual_sp_handler = DualSPHandler(data)

        print("\nStarting CPLEX Branch-and-Cut...")
        sol = master.solve(log_output=True)
        
        if sol:
            print("\n=== Optimal Solution Found ===")
            print(f"Total Expected Cost: {sol.objective_value:.2f}")
            
            # 1. Extract Metrics from DOcplex Solve Details
            solve_details = master.solve_details
            runtime = solve_details.time
            lower_bound = solve_details.best_bound
            upper_bound = sol.objective_value  # For minimization, UB is the best integer solution found
            gap = solve_details.mip_relative_gap
            
            # 2. Extract Routing Solution
            active_edges = [e for e in edges if sol.get_value(x[e]) > 0.5]
            
            # 3. Print Formatted Results Table
            print("\n" + "="*55)
            print(f"{'OPTIMIZATION RESULTS':^55}")
            print("="*55)
            print(f"{'Metric':<30} | {'Value'}")
            print("-" * 55)
            print(f"{'Runtime (Seconds)':<30} | {runtime:.2f}")
            print(f"{'Upper Bound (Best Solution)':<30} | {upper_bound:.2f}")
            print(f"{'Lower Bound (Best Bound)':<30} | {lower_bound:.2f}")
            print(f"{'MIP Relative Gap':<30} | {gap:.2%}")
            print(f"{'Active Edges Found':<30} | {len(active_edges)}")
            print("="*55 + "\n")
            
            # 4. Generate Plot
            plot_solution(active_edges, data)
            
            # 5. Return the payload for programmatic reporting
            return {
                "runtime": runtime,
                "upper_bound": upper_bound,
                "lower_bound": lower_bound,
                "gap": gap,
                "active_edges": active_edges
            }
        else:
            print("No solution found within time limit.")



def run_batch_experiments():
    customer_sizes = [10]
    # customer_sizes = [10, 20, 30, 40]
    sample_sizes = [20]
    # sample_sizes = [20, 40, 60, 80, 100]
    num_instances = 10
    
    # Store aggregated results
    results_log = []
    
    for c in customer_sizes:
        for s in sample_sizes:
            print(f"\n--- Running Configuration: |C|={c}, |S|={s} ---")
            
            metrics = {"ub": [], "lb": [], "gap": [], "time": []}
            
            for i in range(num_instances):
                print(f"  -> Solving Instance {i+1}/{num_instances}...")
                
                # Load data for this specific instance
                # Ensure Dataloader uses 'i' to fetch the correct customer_id files
                data_payload = Dataloader.load_data(num_customers=c, num_samples=s, customer_id=i, estimator_func=calculate_expected_times,)
                
                benders = BaseBenders()
                
                # Tip: You may want to pass a flag like `plot=False` to solve() 
                # so it doesn't open matplotlib windows during batch runs.
                res = benders.solve(data_payload)
                
                if res:
                    metrics["ub"].append(res["upper_bound"])
                    metrics["lb"].append(res["lower_bound"])
                    metrics["gap"].append(res["gap"])
                    metrics["time"].append(res["runtime"])
            
            # Aggregate metrics for the table (Mean values)
            if metrics["ub"]:
                results_log.append({
                    "C": c,
                    "S": s,
                    "UB": sum(metrics["ub"]) / len(metrics["ub"]),
                    "LB": sum(metrics["lb"]) / len(metrics["lb"]),
                    "Gap": sum(metrics["gap"]) / len(metrics["gap"]),
                    "Time": sum(metrics["time"]) / len(metrics["time"])
                })

    # Generate and print the LaTeX Table
    print_latex_table(results_log, filename="benders_results.txt")

def print_latex_table(results, filename):
    """Generates a LaTeX tabular string from the results dictionary."""
    latex_str = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\begin{tabular}{cccccc}",
        "\\hline",
        "\\textbf{|C|} & \\textbf{|S|} & \\textbf{UB} & \\textbf{LB} & \\textbf{Gap (\\%)} & \\textbf{Time (s)} \\\\",
        "\\hline"
    ]
    
    for row in results:
        # Multiply gap by 100 for percentage formatting
        c, s = row['C'], row['S']
        ub, lb = row['UB'], row['LB']
        gap = row['Gap'] * 100
        time = row['Time']
        
        row_str = f"{c} & {s} & {ub:.2f} & {lb:.2f} & {gap:.2f}\\% & {time:.2f} \\\\"
        latex_str.append(row_str)
        
    latex_str.extend([
        "\\hline",
        "\\end{tabular}",
        "\\caption{Average computational results for Benders Decomposition over 10 instances per configuration.}",
        "\\label{tab:benders_results}",
        "\\end{table}"
    ])
    
    # print("\n\n" + "="*50)
    # print(" LATEX TABLE OUTPUT ")
    # print("="*50 + "\n")
    # print("\n".join(latex_str))
    # print("\n" + "="*50)

    filepath = os.path.join(os.getcwd(), filename)
    with open(filepath, 'w') as file:
        file.write("\n".join(latex_str))
        
    print(f"\n" + "="*50)
    print(f" SUCCESS: LaTeX table saved to {filepath}")
    print("="*50 + "\n")

if __name__ == "__main__":
    # Run the batch process instead of a single instance
    run_batch_experiments()
# ```