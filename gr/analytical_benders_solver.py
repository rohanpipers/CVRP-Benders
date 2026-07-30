import math
import numpy as np
import gurobipy as gp
from gurobipy import GRB
from typing import Dict, Tuple, List, Set, Any
import datetime

from src.data import Data

# ==============================================================================
# 1. Closed-Form Analytical Recourse
# ==============================================================================
class SubtourHandler:
    def __init__(self, num_customers: int):
        self.num_customers = num_customers

    def extract_tours(self, active_edges: List[Tuple[int, int]]) -> List[List[Tuple[int, int]]]:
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
                    if curr == self.num_customers + 1:
                        break
                paths.append(current_path)
        return paths

    def find_subtours(self, active_edges: List[Tuple[int, int]]) -> List[Set[int]]:
        next_node = {i: j for i, j in active_edges}
        visited = set()
        subtours = []
        for start_node in range(1, self.num_customers + 1):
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
        return subtours


class ClosedFormRecourse:
    """Calculates primal feasibility, objective, and EXACT dual subgradients in O(N)."""
    def __init__(self, data: Data):
        self.data = data

    def evaluate_scenario(self, tours: List[List[Tuple[int, int]]], t_dict: Dict[int, float], scenario: Dict[str, Any]) -> Tuple[bool, float, List[Tuple[int, int]], Dict[str, Any]]:
        tau, s = scenario['travel_times'], scenario['service_times']
        W, L, max_over = self.data.time_windows, self.data.shift_time, self.data.max_overtime
        total_cost = 0.0
        primal_vals = {'a': {}, 'h': {}, 'w': {}, 'g': {}}
        
        for tour in tours:
            if not tour: continue
            
            a, h, w, g = {}, {}, {}, {}
            first_edge = tour[0]
            v = first_edge[1]
            a[v] = tau[0][v]
            
            if v != self.data.num_customers + 1:
                h[v] = max(0, t_dict.get(v, 0.0) - W - a[v])
                w[v] = max(0, a[v] - t_dict.get(v, 0.0) - W)
                g[v] = 0
                total_cost += h[v] * self.data.c_idle + w[v] * self.data.c_wait
            
            for idx in range(1, len(tour)):
                u, v = tour[idx]
                if v == self.data.num_customers + 1:
                    end_a = a[u] + h.get(u, 0) + s[u] + tau[u][v]
                    g[u] = max(0, end_a - L)
                    if g[u] > max_over:
                        return False, 0.0, tour, {} # Infeasible route
                    total_cost += g[u] * self.data.c_over
                else:
                    a[v] = a[u] + h.get(u, 0) + s[u] + tau[u][v]
                    h[v] = max(0, t_dict.get(v, 0.0) - W - a[v])
                    w[v] = max(0, a[v] - t_dict.get(v, 0.0) - W)
                    g[v] = 0
                    total_cost += h[v] * self.data.c_idle + w[v] * self.data.c_wait
                    
            primal_vals['a'].update(a); primal_vals['h'].update(h)
            primal_vals['w'].update(w); primal_vals['g'].update(g)
                    
        return True, total_cost, [], primal_vals

    def calculate_duals(self, tours: List[List[Tuple[int, int]]], primal_vals: Dict[str, Any]) -> Dict[str, Dict[int, float]]:
        h_dict, w_dict, g_dict = primal_vals['h'], primal_vals['w'], primal_vals['g']
        lam, mu, rho, sigma = {}, {}, {}, {}
        tolerance = 1e-4
        
        for path in tours:
            customer_nodes = [u for (u, v) in path if u != 0]
            if not customer_nodes: continue
            
            # Step 1: Initialize at the final customer node
            m = customer_nodes[-1]
            mu[m] = self.data.c_over if g_dict.get(m, 0) > tolerance else 0
                
            if w_dict.get(m, 0) > tolerance:
                sigma[m] = self.data.c_wait; rho[m] = 0; lam[m] = mu[m] + self.data.c_wait
            elif h_dict.get(m, 0) > tolerance:
                sigma[m] = 0; rho[m] = mu[m] + self.data.c_idle; lam[m] = -self.data.c_idle
            else:
                # DEGENERACY INJECTOR: Pick steepest subgradient to avoid flatline trap
                if mu[m] > tolerance:
                    sigma[m] = self.data.c_wait; rho[m] = 0; lam[m] = mu[m] + self.data.c_wait
                else:
                    sigma[m] = 0; rho[m] = mu[m] + self.data.c_idle; lam[m] = -self.data.c_idle
                
            # Step 2: Propagate exact duals backwards in O(N)
            for idx in range(len(customer_nodes) - 2, -1, -1):
                i, nxt = customer_nodes[idx], customer_nodes[idx + 1]
                
                if w_dict.get(i, 0) > tolerance:
                    sigma[i] = self.data.c_wait; rho[i] = 0; lam[i] = lam[nxt] + self.data.c_wait
                elif h_dict.get(i, 0) > tolerance:
                    sigma[i] = 0; rho[i] = lam[nxt] + self.data.c_idle; lam[i] = -self.data.c_idle
                else:
                    # DEGENERACY INJECTOR: Force gradient slope if downstream is stressed
                    if lam[nxt] > tolerance:
                        sigma[i] = self.data.c_wait; rho[i] = 0; lam[i] = lam[nxt] + self.data.c_wait
                    else:
                        sigma[i] = 0; rho[i] = lam[nxt] + self.data.c_idle; lam[i] = -self.data.c_idle
                        
        return {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma}

    def generate_optimality_cut(self, x: gp.tupledict, t_vars: gp.tupledict, theta_var: gp.Var, tours: List[List[Tuple[int, int]]], scenario: Dict[str, Any], duals: Dict[str, Dict[int, float]]):
        """Builds the dynamic Benders hyper-plane using the exact LP formula."""
        tau, s = scenario['travel_times'], scenario['service_times']
        lam, mu, rho, sigma = duals["lam"], duals["mu"], duals["rho"], duals["sigma"]
        M = self.data.shift_time + self.data.max_overtime
        
        rhs_expr = gp.LinExpr(0.0)
        
        for path in tours:
            customer_nodes = [u for (u, v) in path if u != 0]
            if not customer_nodes: continue
            
            m = customer_nodes[-1] 
            
            for (i, j) in path:
                if j == self.data.num_customers + 1: continue 
                s_i = s[i] if i != 0 else 0.0 
                tau_ij = tau[i][j]
                lambda_j = lam.get(j, 0.0)
                
                rhs_expr += (lambda_j * (s_i + tau_ij)) 
                
                # MATHEMATICAL FIX: Safely scale the drop-out using the exact dual magnitude
                if (i, j) in x:
                    rhs_expr -= M * abs(lambda_j) * (1 - x[i, j])
                else:
                    rhs_expr -= M * abs(lambda_j)
                
            mu_m = mu.get(m, 0.0)
            s_m = s[m]
            tau_m_end = tau[m][self.data.num_customers + 1]
            
            rhs_expr += mu_m * (s_m + tau_m_end - self.data.shift_time)
            
            if (m, self.data.num_customers + 1) in x:
                rhs_expr -= self.data.max_overtime * mu_m * (1 - x[m, self.data.num_customers + 1])
            else:
                rhs_expr -= self.data.max_overtime * mu_m
            
            for i in customer_nodes:
                rho_i = rho.get(i, 0.0)
                sigma_i = sigma.get(i, 0.0)
                
                # CRITICAL FIX: Bind the cut dynamically to the Master problem's 't' variables!
                rhs_expr += rho_i * (t_vars[i] - self.data.time_windows)
                rhs_expr -= sigma_i * (t_vars[i] + self.data.time_windows)
                
        return theta_var >= rhs_expr

# ==============================================================================
# 2. Gurobi Callback
# ==============================================================================
def benders_callback(model, where):
    if where == GRB.Callback.MIPSOL:
        x_vals = model.cbGetSolution(model._x)
        t_vals = model.cbGetSolution(model._t)
        theta_vals = model.cbGetSolution(model._theta)
        
        active_edges = [e for e, val in x_vals.items() if val > 0.5]
        t_dict = {i: t_vals[i] for i in model._nodes_customer}
        
        # 1. Eliminate Subtours
        subtours = model._sec_handler.find_subtours(active_edges)
        if subtours:
            for S in subtours:
                lhs = gp.quicksum(model._x[i, j] for i in S for j in S if i != j and (i, j) in model._x)
                model.cbLazy(lhs <= len(S) - 1)
            return 
            
        tours = model._sec_handler.extract_tours(active_edges)
        total_scenario_recourse = 0.0
        is_structurally_feasible = True
        
        for scenario in model._data.scenarios:
            s_idx = scenario['scenario_id']
            
            # 2. Evaluate physical actuals
            is_feasible, cost, violating_tour, primal_vals = model._recourse_evaluator.evaluate_scenario(tours, t_dict, scenario)
            
            if not is_feasible:
                is_structurally_feasible = False
                lhs = gp.quicksum(model._x[e] for e in violating_tour if e in model._x)
                model.cbLazy(lhs <= len(violating_tour) - 1)
                continue
                
            else:
                prob = scenario.get('probability', 1.0 / len(model._data.scenarios))
                total_scenario_recourse += (cost * prob)
                
                # 3. Add Dynamic O(N) Dual Optimality Cut
                if cost > theta_vals[s_idx] + 1e-4:
                    duals = model._recourse_evaluator.calculate_duals(tours, primal_vals)
                    opt_cut_expr = model._recourse_evaluator.generate_optimality_cut(
                        model._x, model._t, model._theta[s_idx], tours, scenario, duals
                    )
                    model.cbLazy(opt_cut_expr)

        # 4. Global Incumbent Tracker
        if is_structurally_feasible:
            fs_cost = sum(model._data.distance_matrix[e[0]][e[1]] for e in active_edges)
            fs_cost += model._data.hiring_cost * sum(1 for e in active_edges if e[1] == model._data.num_customers + 1)
            true_obj = fs_cost + total_scenario_recourse
            
            if true_obj < model._best_ub - 1e-4:
                model._best_ub = true_obj
                timestamp = datetime.datetime.now().strftime("%H:%M:%S")
                print(f"[{timestamp}] [Analytical Tracker] Valid Route Verified! Expected Cost: {true_obj:.2f} | Schedule: {[round(t_dict[i], 1) for i in model._nodes_customer]}")

# ==============================================================================
# 3. Main Orchestrator
# ==============================================================================
class AnalyticalBendersSolver:
    def solve(self, data: Data):
        print("\n" + "="*60)
        print(" INITIALIZING EXACT O(N) ANALYTICAL BENDERS DECOMPOSITION ")
        print("="*60)
        
        nodes_customer = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))  
        nodes_in = list(range(1, data.num_customers + 2)) 
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]

        master = gp.Model("Analytical_Benders_Master")
        
        master.Params.LazyConstraints = 1  
        master.Params.TimeLimit = 1800
        master.Params.OutputFlag = 1
        
        # Phase 1 Variables
        x = master.addVars(edges, vtype=GRB.BINARY, name="x")
        t = master.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="t")
        theta = master.addVars([s['scenario_id'] for s in data.scenarios], vtype=GRB.CONTINUOUS, lb=0, name="theta")
        
        master.setObjective(
            data.hiring_cost * gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer) + 
            gp.quicksum(data.distance_matrix[e[0]][e[1]] * x[e] for e in edges) + 
            gp.quicksum(s.get('probability', 1.0/len(data.scenarios)) * theta[s['scenario_id']] for s in data.scenarios),
            GRB.MINIMIZE
        )
        
        # Vehicle & Flow constraints
        master.addConstr(gp.quicksum(x[0, i] for i in nodes_customer) <= data.num_customers)
        for j in nodes_customer:
            master.addConstr(gp.quicksum(x[i, j] for i in nodes_out if i != j) == 1)
            master.addConstr(
                gp.quicksum(x[i, j] for i in nodes_out if i != j) == 
                gp.quicksum(x[j, k] for k in nodes_in if j != k)
            )
        master.addConstr(
            gp.quicksum(x[0, i] for i in nodes_customer) == 
            gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer)
        )
        
        # Master Valid Inequalities (Relaxed for absolute boundaries)
        L_shift = data.shift_time
        M_bound = L_shift + data.max_overtime
        for i in nodes_customer:
            s_i = data.estimated_service_times[i]
            
            # Minimum physics start bounds
            min_tau_0_i = min(s["travel_times"][0][i] for s in data.scenarios)
            master.addConstr(t[i] >= min_tau_0_i)
            
            # Safe maximum physics end bounds (must allow full max_overtime)
            min_tau_i_end = min(s["travel_times"][i][data.num_customers + 1] for s in data.scenarios)
            master.addConstr(t[i] + s_i + min_tau_i_end <= M_bound)
            
            for j in nodes_customer:
                if i != j:
                    min_val = min(
                        min(s["travel_times"][i][j], s["travel_times"][j][i]) + min(s["service_times"][i], s["service_times"][j])
                        for s in data.scenarios
                    )
                    master.addConstr(
                        t[j] - t[i] >= min_val - M_bound * (1 - x[i, j])
                    )
        
        # Payload binding
        master._x = x
        master._t = t
        master._theta = theta
        master._data = data
        master._nodes_customer = nodes_customer
        master._best_ub = float('inf')
        
        master._sec_handler = SubtourHandler(data.num_customers)
        master._recourse_evaluator = ClosedFormRecourse(data)

        master.optimize(benders_callback)
        
        if master.SolCount > 0:
            print("\n=== OPTIMAL SOLUTION FOUND ===")
            print(f"Total Expected Cost: {master.ObjVal:.2f}")
            
            active_edges = [e for e in edges if x[e].X > 0.5]
            final_schedule = [round(t[i].X, 1) for i in nodes_customer]
            print(f"Optimal 't' Schedule: {final_schedule}")
            
            return {
                "upper_bound": master.ObjVal,
                "lower_bound": master.ObjBound,
                "gap": master.MIPGap,
                "active_edges": active_edges,
                "runtime": master.Runtime,
                "nodes": master.NodeCount
            }
        return None