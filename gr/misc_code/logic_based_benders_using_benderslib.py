import math
import numpy as np
import gurobipy as gp
from gurobipy import GRB
import datetime
import concurrent.futures
from typing import Dict, Tuple, List, Any, Set

from src.data import Data
from gr.handlers.subtour_elimintation import SubtourHandler

# Abstract imports from benders.dev (BendersLib)
from benderslib import LogicBasedBenders, LogicBasedSubProblem, CutGenerator
from benderslib.solvers import Gurobi

class ClosedFormRecourse:
    def __init__(self, data: Data):
        self.data = data
        
    def evaluate_scenario(self, tours: List[List[Tuple[int, int]]], t_dict: Dict[int, float], scenario: Dict[str, Any]) -> Tuple[bool, float, List[Tuple[int, int]], Dict[str, Any]]:
        """
        Closed-form forward pass to evaluate the fixed route + fixed master schedule.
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
                    end_a = a[u] + h.get(u, 0) + s[u] + tau[u][v]
                    g[u] = max(0, end_a - L)
                    
                    if g[u] > max_over:
                        return False, 0.0, tour, {} # Infeasible route for this scenario
                        
                    total_cost += g[u] * self.data.c_over
                else:
                    a[v] = a[u] + h.get(u, 0) + s[u] + tau[u][v]
                    h[v] = max(0, t_dict[v] - W - a[v])
                    w[v] = max(0, a[v] - t_dict[v] - W)
                    g[v] = 0
                    total_cost += h[v] * self.data.c_idle + w[v] * self.data.c_wait
                    
            primal_vals['a'].update(a); primal_vals['h'].update(h)
            primal_vals['w'].update(w); primal_vals['g'].update(g)
                    
        return True, total_cost, [], primal_vals

    def calculate_duals(self, tours: List[List[Tuple[int, int]]], primal_vals: Dict[str, Any]) -> Dict[str, Dict[int, float]]:
        """
        Backwards pass to calculate the dual multipliers for the closed-form optimality cuts.
        """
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

    def generate_optimality_cut(self, x: gp.tupledict, t: gp.tupledict, theta_var: gp.Var, tours: List[List[Tuple[int, int]]], scenario: Dict[str, Any], duals: Dict[str, Dict[int, float]]):
        """
        Creates the linear optimality cut expression utilizing the `t` variables from the Master problem.
        """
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
                
                # 't' is dynamically sourced from the Master Gurobi variables, lifting the cut!
                rhs_expr += rho_i * (t[i] - self.data.time_windows)
                rhs_expr -= sigma_i * (t[i] + self.data.time_windows)
                
        return theta_var >= rhs_expr



class StagedDecompositionSubProblem(LogicBasedSubProblem):
    def __init__(self, data: Data, sec_handler: SubtourHandler, 
                 recourse_eval: ClosedFormRecourse, x_vars: gp.tupledict, 
                 t_vars: gp.tupledict, theta_vars: gp.tupledict):
        # super().__init__()
        self.data = data
        self.sec_handler = sec_handler
        self.recourse_eval = recourse_eval
        self.x_vars = x_vars
        self.t_vars = t_vars
        self.theta_vars = theta_vars

    def solve(self, master_solution: Dict[Any, float]) -> Dict[str, Any]:
        """
        Stage 1: Fast Validations (Direct Branching).
        Stage 2: Decomposed Parallel Evaluation of Recourse Scenarios.
        """
        active_edges = [e for e, var in self.x_vars.items() if master_solution.get(var, 0) > 0.5]
        
        # --- STAGE 1: ROUTING CHECK (FAST FAIL & DIRECT BRANCHING) ---
        subtours = self.sec_handler.find_non_depot_cycles(active_edges)
        if subtours:
            return {"type": "subtour", "subtours": subtours}
            
        tours = self.sec_handler.extract_valid_tours(active_edges)
        
        # Extract deterministic 't' schedule assigned by the Master Problem
        t_dict = {i: master_solution.get(self.t_vars[i], 0.0) for i in range(1, self.data.num_customers + 1)}
            
        # --- STAGE 2: DECOMPOSED SCENARIO EVALUATION ---
        # Only evaluated if the master routing structure is fully valid (no subtours)
        scenario_results = []
        
        def evaluate_single_scenario(s_idx, scenario):
            is_feasible, cost, violating_tour, primal_vals = self.recourse_eval.evaluate_scenario(tours, t_dict, scenario)
            theta_val = master_solution.get(self.theta_vars[s_idx], 0.0)
            
            if not is_feasible:
                return {"type": "exact_infeasible", "violating_tour": violating_tour, "scenario_idx": s_idx}
                
            if cost > theta_val + 1e-4:
                duals = self.recourse_eval.calculate_duals(tours, primal_vals)
                return {
                    "type": "optimality", "scenario_idx": s_idx, "cost": cost,
                    "theta_val": theta_val, "duals": duals, "scenario": scenario,
                    "tours": tours, "t_dict": t_dict
                }
            return {"type": "optimal"}

        # Evaluate scenarios in parallel to maintain decomposition benefits
        with concurrent.futures.ThreadPoolExecutor() as executor:
            futures = [executor.submit(evaluate_single_scenario, i, s) for i, s in enumerate(self.data.scenarios)]
            for future in futures:
                scenario_results.append(future.result())
                
        return {"type": "scenario_batch", "results": scenario_results}

class VRPCutGenerator(CutGenerator):
    def __init__(self, data: Data, recourse_eval: ClosedFormRecourse, x_vars: gp.tupledict, t_vars: gp.tupledict, theta_vars: gp.tupledict):
        # super().__init__()
        self.data = data
        self.recourse_eval = recourse_eval
        self.x_vars = x_vars
        self.t_vars = t_vars
        self.theta_vars = theta_vars
    
    def generate(self, subproblem_result: Dict[str, Any]) -> List[Any]:
        """
        Translates structural state results into concrete Gurobi lazy constraints.
        """
        cuts = []
        cut_type = subproblem_result.get("type")
        timestamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        
        if cut_type == "optimal":
            return cuts
            
        # Cut Generation Stage 1: SEC
        if cut_type == "subtour":
            for S in subproblem_result["subtours"]:
                lhs = gp.quicksum(self.x_vars[i, j] for i in S for j in S if i != j and (i, j) in self.x_vars)
                cuts.append(lhs <= len(S) - 1)
                
        # Cut Generation Stage 2: Scenario Violations
        elif cut_type == "scenario_batch":
            for res in subproblem_result["results"]:
                res_type = res.get("type")
                
                if res_type == "exact_infeasible":
                    violating_tour = res["violating_tour"]
                    lhs = gp.quicksum(self.x_vars[e] for e in violating_tour if e in self.x_vars)
                    cuts.append(lhs <= len(violating_tour) - 1)
                    
                elif res_type == "optimality":
                    opt_cut_expr = self.recourse_eval.generate_optimality_cut(
                        self.x_vars, self.t_vars, self.theta_vars[res["scenario_idx"]], 
                        res["tours"], res["scenario"], res["duals"]
                    )
                    cuts.append(opt_cut_expr)
                    
                    prob = res["scenario"].get('probability', 1.0 / len(self.data.scenarios))
                    print(f"[{timestamp}] Logic-Based Optimality Cut Added for Scenario {res['scenario_idx']} (Prob: {prob:.3f})")
                    print(f"    -> Master Theta (Unweighted): {res['theta_val']:.2f} | Actual Recourse (Unweighted): {res['cost']:.2f}")
                    
        return cuts

class CombinatorialBendersSolver:
    def solve(self, data: Data):
        print("\n" + "="*60)
        print(" INITIALIZING LOGIC-BASED BENDERS (L-SHAPED METHOD) ")
        print("="*60)
        
        m_hat = 1 # Number of maximum vehicles, adjust if needed
        
        nodes_customer = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))  
        nodes_in = list(range(1, data.num_customers + 2)) 
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]

        master = gp.Model("BendersLib_Master")
        master.Params.TimeLimit = 600
        
        x = master.addVars(edges, vtype=GRB.BINARY, name="x")
        
        # 't' is now retained in the Master to enforce scheduling limits implicitly
        t = master.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0.0, name="t")
        
        # Key theta strictly by the enumerated index to avoid scenario_id mismatches
        theta = master.addVars(len(data.scenarios), vtype=GRB.CONTINUOUS, lb=0, name="theta")
        
        # PROBABILITY WEIGHTING IN THE OBJECTIVE
        master.setObjective(
            data.hiring_cost * gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer) + 
            gp.quicksum(data.distance_matrix[e[0]][e[1]] * x[e] for e in edges) + 
            gp.quicksum(s.get('probability', 1.0/len(data.scenarios)) * theta[i] for i, s in enumerate(data.scenarios)),
            GRB.MINIMIZE
        )
        
        # Flow Constraints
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
        
        # ---------------------------------------------------------
        # MASTER STAGE 1 CONSTRAINTS FOR EXPECTED TIMES
        # ---------------------------------------------------------
        M_time = data.shift_time + data.max_overtime
        
        for i in nodes_out:
            for j in nodes_customer:
                if i != j and (i, j) in edges:
                    s_i = data.estimated_service_times[i] if i != 0 else 0.0
                    tau_ij = data.estimated_travel_times[i][j]
                    if i == 0:
                        master.addConstr(t[j] >= tau_ij - M_time * (1 - x[i, j]), name=f"link_depot_{j}")
                    else:
                        master.addConstr(t[j] >= t[i] + s_i + tau_ij - M_time * (1 - x[i, j]), name=f"link_{i}_{j}")

        for i in nodes_customer:
            s_i = data.estimated_service_times[i]
            tau_i_end = data.estimated_travel_times[i][data.num_customers + 1]
            master.addConstr(t[i] + s_i + tau_i_end <= M_time + M_time * (1 - x[i, data.num_customers + 1]), name=f"max_time_{i}")

        # Valid Inequalities
        for i in nodes_customer:
            min_tau_0i = min([s['travel_times'][0][i] for s in data.scenarios])
            master.addConstr(t[i] >= min_tau_0i, name=f"VI_3a_{i}")
            
            for j in nodes_customer:
                if i != j and (i, j) in edges:
                    min_tau_ij = min([s['travel_times'][i][j] for s in data.scenarios])
                    min_tau_ji = min([s['travel_times'][j][i] for s in data.scenarios])
                    min_s_i = min([s['service_times'][i] for s in data.scenarios])
                    min_s_j = min([s['service_times'][j] for s in data.scenarios])
                    
                    val = min(min_tau_ij, min_tau_ji) + min(min_s_i, min_s_j)
                    master.addConstr(t[j] - t[i] >= val - M_time * (1 - x[i, j]), name=f"VI_3b_{i}_{j}")

        sec_handler = SubtourHandler(data.num_customers)
        recourse_eval = ClosedFormRecourse(data)
        
        # Map logic via a single Staged Subproblem to prevent leaking and allow early branching
        staged_subproblem = StagedDecompositionSubProblem(
            data, sec_handler, recourse_eval, x, t, theta
        )
            
        cut_generator = VRPCutGenerator(data, recourse_eval, x, t, theta)
        
        # Initialize BendersLib
        benders = LogicBasedBenders(
            master_problem=master, 
            # solver=Gurobi,
            sub_problem=[staged_subproblem],
            optimality_cut=[cut_generator],
            complicating_vars=[x, t]
            # use_bnc=True # Single-search-tree branch-and-check mode
        )
        
        print("\nStarting Logic-Based Branch-and-Check via BendersLib...")
        benders.solve()
        benders.params.use_bnc = 1
        
        if master.SolCount > 0:
            print("\n=== Optimal Solution Found ===")
            print(f"Total Expected Cost: {master.ObjVal:.2f}")
            
            runtime = master.Runtime
            active_edges = [e for e in edges if x[e].X > 0.5]
            
            final_t_dict = {i: t[i].X for i in nodes_customer}
            print(f"Master Decided Schedule (t): {[round(final_t_dict[i], 1) for i in nodes_customer]}")
            
            return {
                "runtime": runtime,
                "upper_bound": master.ObjVal,
                "active_edges": active_edges,
                "schedule": final_t_dict
            }
        else:
            print("No solution found within time limit.")
            return None