import math
import numpy as np
import gurobipy as gp
from gurobipy import GRB
from typing import Dict, Tuple, List, Set, Any
import datetime

from src.data import Data

# ==============================================================================
# 1. Closed-Form Combinatorial Handlers
# ==============================================================================
class SubtourHandler:
    def __init__(self, num_customers: int):
        self.num_customers = num_customers

    def extract_tours(self, active_edges: List[Tuple[int, int]]) -> List[List[Tuple[int, int]]]:
        """Extracts complete depot-to-depot tours from the active edges."""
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
        """Finds any isolated loops (subtours) that do not connect to the depot."""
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

class ScheduleBuilder:
    def __init__(self, data: Data):
        self.data = data

    def build_estimated_schedule(self, tour: List[Tuple[int, int]]) -> Tuple[Dict[int, float], bool, List[Tuple[int, int]]]:
        """
        Phase 1: Deterministically calculate t_i based on estimated times.
        Returns: (t_dict, is_overtime_feasible, violating_tour)
        """
        t_dict = {}
        curr_time = 0.0
        
        if not tour:
            return {}, True, []

        tau_est = self.data.estimated_travel_times
        s_est = self.data.estimated_service_times
        
        # Build deterministic schedule along the route
        for u, v in tour:
            if u == 0:
                curr_time = tau_est[0][v]
                if v != self.data.num_customers + 1:
                    t_dict[v] = curr_time
            else:
                curr_time += s_est[u]
                curr_time += tau_est[u][v]
                if v != self.data.num_customers + 1:
                    t_dict[v] = curr_time
                    
        # Check if the expected end time violates maximum overtime bounds
        if curr_time > self.data.shift_time + self.data.max_overtime:
            return t_dict, False, tour
            
        return t_dict, True, []

class ClosedFormRecourse:
    def __init__(self, data: Data):
        self.data = data
        
    def evaluate_scenario(self, tours: List[List[Tuple[int, int]]], t_dict: Dict[int, float], scenario: Dict[str, Any]) -> Tuple[bool, float, List[Tuple[int, int]], Dict[str, Any]]:
        """
        Phase 2: Closed-form forward pass to evaluate the fixed route + fixed schedule.
        Returns: (is_feasible, total_recourse_cost, violating_tour_if_any, primal_vals)
        """
        tau, s = scenario['travel_times'], scenario['service_times']
        W, L, max_over = self.data.time_windows, self.data.shift_time, self.data.max_overtime
        total_cost = 0.0
        primal_vals = {'a': {}, 'h': {}, 'w': {}, 'g': {}}
        
        for tour in tours:
            if not tour: continue
            
            a = {}
            h, w, g = {}, {}, {}
            
            first_edge = tour[0]
            v = first_edge[1]
            
            a[v] = tau[0][v]
            
            if v != self.data.num_customers + 1:
                h[v] = max(0, t_dict[v] - W - a[v])
                w[v] = max(0, a[v] - t_dict[v] - W)
                g[v] = 0
                total_cost += h[v] * self.data.c_idle + w[v] * self.data.c_wait
            
            for idx in range(1, len(tour)):
                u, v = tour[idx]
                
                if v == self.data.num_customers + 1:
                    # Arrival at end depot
                    end_a = a[u] + h.get(u, 0) + s[u] + tau[u][v]
                    g[u] = max(0, end_a - L)
                    
                    if g[u] > max_over:
                        return False, 0.0, tour, {} # Infeasible route for this scenario
                        
                    total_cost += g[u] * self.data.c_over
                else:
                    # Arrival at next customer
                    a[v] = a[u] + h.get(u, 0) + s[u] + tau[u][v]
                    h[v] = max(0, t_dict[v] - W - a[v])
                    w[v] = max(0, a[v] - t_dict[v] - W)
                    g[v] = 0
                    total_cost += h[v] * self.data.c_idle + w[v] * self.data.c_wait
                    
            primal_vals['a'].update(a); primal_vals['h'].update(h)
            primal_vals['w'].update(w); primal_vals['g'].update(g)
                    
        return True, total_cost, [], primal_vals

    def calculate_duals(self, tours: List[List[Tuple[int, int]]], primal_vals: Dict[str, Any]) -> Dict[str, Dict[int, float]]:
        h_dict, w_dict, g_dict = primal_vals['h'], primal_vals['w'], primal_vals['g']
        lam, mu, rho, sigma = {}, {}, {}, {}
        
        for path in tours:
            customer_nodes = [u for (u, v) in path if u != 0]
            if not customer_nodes: continue
            
            m = customer_nodes[-1]
            mu[m] = self.data.c_over if g_dict.get(m, 0) > 0 else 0
                
            if w_dict.get(m, 0) > 0:
                sigma[m] = self.data.c_wait; rho[m] = 0; lam[m] = mu[m] + self.data.c_wait
            elif h_dict.get(m, 0) > 0:
                sigma[m] = 0; rho[m] = mu[m] + self.data.c_idle; lam[m] = -self.data.c_idle
            else:
                sigma[m] = 0; rho[m] = 0; lam[m] = mu[m]
                
            for idx in range(len(customer_nodes) - 2, -1, -1):
                i, nxt = customer_nodes[idx], customer_nodes[idx + 1]
                if w_dict.get(i, 0) > 0:
                    sigma[i] = self.data.c_wait; rho[i] = 0; lam[i] = lam[nxt] + self.data.c_wait
                elif h_dict.get(i, 0) > 0:
                    sigma[i] = 0; rho[i] = lam[nxt] + self.data.c_idle; lam[i] = -self.data.c_idle
                else:
                    sigma[i] = 0; rho[i] = 0; lam[i] = lam[nxt]
                    
        return {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma}

    def generate_optimality_cut(self, x: gp.tupledict, theta_var: gp.Var, tours: List[List[Tuple[int, int]]], t_dict: Dict[int, float], scenario: Dict[str, Any], duals: Dict[str, Dict[int, float]]):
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
                
                # Because t is NOT in the Master Problem, we use its numerical deterministic value!
                t_val = t_dict.get(i, 0.0)
                rhs_expr += rho_i * (t_val - self.data.time_windows)
                rhs_expr -= sigma_i * (t_val + self.data.time_windows)
                
        return theta_var >= rhs_expr

# ==============================================================================
# 2. Gurobi Combinatorial Callback
# ==============================================================================
def benders_callback(model, where):
    # In a pure integer master problem, we only need to intercept Integer Solutions (MIPSOL)
    if where == GRB.Callback.MIPSOL:
        x_vals = model.cbGetSolution(model._x)
        theta_vals = model.cbGetSolution(model._theta)
        
        active_edges = [e for e, val in x_vals.items() if val > 0.5]
        timestamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        
        # ---------------------------------------------------------
        # STEP 1: Eliminate Subtours
        # ---------------------------------------------------------
        subtours = model._sec_handler.find_subtours(active_edges)
        if subtours:
            for S in subtours:
                lhs = gp.quicksum(model._x[i, j] for i in S for j in S if i != j and (i, j) in model._x)
                # print(f"[{timestamp}] [STEP 1] SEC Added for Subtour: {S}")
                model.cbLazy(lhs <= len(S) - 1)
            return 
            
        tours = model._sec_handler.extract_tours(active_edges)
        
        # ---------------------------------------------------------
        # STEP 2: Estimate 't' and verify expected overtime feasibility
        # ---------------------------------------------------------
        t_dict = {}
        for tour in tours:
            tour_t, is_feasible, violating_tour = model._schedule_builder.build_estimated_schedule(tour)
            if not is_feasible:
                lhs = gp.quicksum(model._x[e] for e in violating_tour if e in model._x)
                # print(f"[{timestamp}] [STEP 2] Heuristic Feasibility Cut (Expected Overtime Exceeded)")
                model.cbLazy(lhs <= len(violating_tour) - 1)
                return # Stop processing this node, route is structurally invalid
            t_dict.update(tour_t)
            
        # ---------------------------------------------------------
        # STEP 3: Scenario Evaluation (Closed-Form)
        # ---------------------------------------------------------
        total_scenario_recourse = 0.0
        
        for s_idx, scenario in enumerate(model._data.scenarios):
            
            is_feasible, cost, violating_tour, primal_vals = model._recourse_evaluator.evaluate_scenario(tours, t_dict, scenario)
            
            if not is_feasible:
                # Closed-Form Feasibility Cut
                lhs = gp.quicksum(model._x[e] for e in violating_tour if e in model._x)
                # print(f"[{timestamp}] [STEP 3] Exact Feasibility Cut added for Scenario {s_idx}")
                model.cbLazy(lhs <= len(violating_tour) - 1)
                return # Stop processing, route fails in at least one scenario
                
            else:
                # Accumulate expected cost for logging
                prob = scenario.get('probability', 1.0 / len(model._data.scenarios))
                total_scenario_recourse += (cost * prob)
                
                if cost > theta_vals[s_idx] + 1e-4:
                    # CLOSED FORM DUAL OPTIMALITY CUT (Replacing the Combinatorial 'Q' Cut)
                    duals = model._recourse_evaluator.calculate_duals(tours, primal_vals)
                    opt_cut_expr = model._recourse_evaluator.generate_optimality_cut(
                        model._x, model._theta[s_idx], tours, t_dict, scenario, duals
                    )
                    
                    # print(f"[{timestamp}] [STEP 3] Closed-Form Dual Cut Added for S{s_idx}")
                    print(f"    -> Route locked. Deterministic 't': {[round(t_dict[i], 1) for i in range(1, model._data.num_customers + 1)]}")
                    print(f"    -> Master Theta: {theta_vals[s_idx]:.2f} | Actual Recourse: {cost:.2f}")
                    
                    model.cbLazy(opt_cut_expr)

        # ---------------------------------------------------------
        # INCUMBENT TRACKING
        # ---------------------------------------------------------
        fs_cost = sum(model._data.distance_matrix[e[0]][e[1]] for e in active_edges)
        fs_cost += model._data.hiring_cost * sum(1 for e in active_edges if e[1] == model._data.num_customers + 1)
        true_obj = fs_cost + total_scenario_recourse
        
        if true_obj < model._best_ub - 1e-4:
            model._best_ub = true_obj
            print(f"[{timestamp}] [INCUMBENT] New Valid Route Found! Expected Total Cost: {true_obj:.2f}")

# ==============================================================================
# 3. Main Orchestrator
# ==============================================================================
class CombinatorialBendersSolver:
    def solve(self, data: Data):
        print("\n" + "="*60)
        print(" INITIALIZING PURE COMBINATORIAL BENDERS (L-SHAPED METHOD) ")
        print("="*60)
        
        m_hat = 1 # We can default to 1 for the paradox, or expand if needed
        
        nodes_customer = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))  
        nodes_in = list(range(1, data.num_customers + 2)) 
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]

        master = gp.Model("Combinatorial_Benders_Master")
        
        # Explicit Logging Parameters
        master.Params.OutputFlag = 1
        master.Params.LogToConsole = 1
        master.Params.LazyConstraints = 1 # Essential for combinatorial callbacks
        master.Params.TimeLimit = 600
        
        # PHASE 1: PURE ROUTING MASTER PROBLEM (Notice `t` is entirely gone!)
        x = master.addVars(edges, vtype=GRB.BINARY, name="x")
        theta = master.addVars([s['scenario_id'] for s in data.scenarios], vtype=GRB.CONTINUOUS, lb=0, name="theta")
        
        master.setObjective(
            data.hiring_cost * gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer) + 
            gp.quicksum(data.distance_matrix[e[0]][e[1]] * x[e] for e in edges) + 
            gp.quicksum(s.get('probability', 1.0/len(data.scenarios)) * theta[s['scenario_id']] for s in data.scenarios),
            GRB.MINIMIZE
        )
        
        # Basic VRP Flow Constraints
        master.addConstr(gp.quicksum(x[0, i] for i in nodes_customer) <= m_hat)
        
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
        
        # Attach required objects to the model for the callback
        master._x = x
        master._theta = theta
        master._data = data
        master._best_ub = float('inf')
        
        master._sec_handler = SubtourHandler(data.num_customers)
        master._schedule_builder = ScheduleBuilder(data)
        master._recourse_evaluator = ClosedFormRecourse(data)

        print("\nStarting Gurobi Branch-and-Cut...")
        master.optimize(benders_callback)
        
        if master.SolCount > 0:
            print("\n=== Optimal Solution Found ===")
            print(f"Total Expected Cost: {master.ObjVal:.2f}")
            
            runtime = master.Runtime
            active_edges = [e for e in edges if x[e].X > 0.5]
            
            # Reconstruct the schedule one final time for output
            tours = master._sec_handler.extract_tours(active_edges)
            final_t_dict = {}
            for tour in tours:
                t_out, _, _ = master._schedule_builder.build_estimated_schedule(tour)
                final_t_dict.update(t_out)
                
            print(f"Deterministically Generated Schedule (t): {[round(final_t_dict[i], 1) for i in nodes_customer]}")
            
            return {
                "runtime": runtime,
                "upper_bound": master.ObjVal,
                "active_edges": active_edges,
                "schedule": final_t_dict
            }
        else:
            print("No solution found within time limit.")
            return None