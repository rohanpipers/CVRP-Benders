import math
import numpy as np
import gurobipy as gp
from gurobipy import GRB
import matplotlib.pyplot as plt
from typing import Dict, Tuple, List, Set, Any
import datetime

# Ensure you import your Data object and dataloader correctly for your project
from src.data import Data
from src.dataloader import Dataloader
from src.point_estimators import calculate_expected_times

# ==============================================================================
# 1. Modular Handlers (Gurobi Native)
# ==============================================================================
class SECHandler:
    def __init__(self, num_customers: int, x_vars: gp.tupledict):
        self.num_customers = num_customers
        self.x = x_vars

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

class OvertimeHandler:
    def __init__(self, data: Data):
        self.data = data

    def check_overtime(self, tours: List[List[Tuple[int, int]]], t_dict: Dict[int, float], scenario: Dict[str, Any]) -> Tuple[List[List[Tuple[int, int]]], Dict[str, Any]]:
        tau, s = scenario['travel_times'], scenario['service_times']
        W, L, max_overtime = self.data.time_windows, self.data.shift_time, self.data.max_overtime
        overtime_tours = []
        primal_vals = {'h': {}, 'w': {}, 'g': {}, 'a': {}}
        total_cost = 0.0

        for path in tours:
            a, h_dict, w_dict, g_dict = {}, {}, {}, {}
            path_cost = 0.0
            
            i = path[0][1]
            a[i] = tau[0][i]
            
            h_dict[i] = max(0, t_dict.get(i, 0.0) - W - a[i])
            w_dict[i] = max(0, a[i] - t_dict.get(i, 0.0) - W) 
            g_dict[i] = 0  
            path_cost += (h_dict[i] * self.data.c_idle) + (w_dict[i] * self.data.c_wait)
            
            for (u, v) in path[1:]:
                if v == self.data.num_customers + 1:
                    g_dict[u] = max(0, a[u] + h_dict[u] + s[u] + tau[u][v] - L)  
                    path_cost += (g_dict[u] * self.data.c_over)
                    if g_dict[u] > max_overtime:
                        overtime_tours.append(path)
                else:
                    a[v] = a[u] + h_dict[u] + s[u] + tau[u][v]
                    h_dict[v] = max(0, t_dict.get(v, 0.0) - W - a[v])
                    w_dict[v] = max(0, a[v] - t_dict.get(v, 0.0) - W)
                    g_dict[v] = 0
                    path_cost += (h_dict[v] * self.data.c_idle) + (w_dict[v] * self.data.c_wait)
                    
            total_cost += path_cost
            primal_vals['a'].update(a); primal_vals['h'].update(h_dict)
            primal_vals['w'].update(w_dict); primal_vals['g'].update(g_dict)
            
        primal_vals['total_cost'] = total_cost
        return overtime_tours, primal_vals

class DualSPHandler:
    def __init__(self, data: Data):
        self.data = data

    def calculate_duals(self, tours: List[List[Tuple[int, int]]], primal_vals: Dict[str, Any]) -> Dict[str, Dict[int, float]]:
        h_dict, w_dict, g_dict = primal_vals['h'], primal_vals['w'], primal_vals['g']
        lam, mu, rho, sigma = {}, {}, {}, {}
        
        for path in tours:
            customer_nodes = [u for (u, v) in path if u != 0]
            if not customer_nodes: continue
            
            m = customer_nodes[-1]
            if g_dict.get(m, 0) > 0: mu[m] = self.data.c_over
            else: mu[m] = 0
                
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

    def generate_optimality_cut(self, x: gp.tupledict, t: gp.tupledict, theta_var: gp.Var, tours: List, scenario: Dict, duals: Dict):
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
                
                if i in t:
                    rhs_expr += rho_i * (t[i] - self.data.time_windows)
                    rhs_expr -= sigma_i * (t[i] + self.data.time_windows)
                else:
                    rhs_expr += rho_i * (-self.data.time_windows)
                    rhs_expr -= sigma_i * (self.data.time_windows)
                
        return theta_var >= rhs_expr


# ==============================================================================
# 2. Gurobi Unified Callback with Logging
# ==============================================================================
def benders_callback(model, where):
    # Differentiate between integer locked solutions and fractional relaxation solutions
    if where == GRB.Callback.MIPSOL:
        x_vals = model.cbGetSolution(model._x)
        t_vals = model.cbGetSolution(model._t)
        theta_vals = model.cbGetSolution(model._theta)
        is_mipsol = True
        node_type = "MIPSOL (Integer)"
    elif where == GRB.Callback.MIPNODE and model.cbGet(GRB.Callback.MIPNODE_STATUS) == GRB.OPTIMAL:
        x_vals = model.cbGetNodeRel(model._x)
        t_vals = model.cbGetNodeRel(model._t)
        theta_vals = model.cbGetNodeRel(model._theta)
        is_mipsol = False
        node_type = "MIPNODE (Fractional)"
    else:
        return

    active_edges = [e for e, val in x_vals.items() if val > 0.5]
    t_dict = {i: t_vals[i] for i in model._nodes_customer}
    
    timestamp = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
    
    # 1. Subtour Elimination (SECs)
    subtours = model._sec_handler.find_subtours(active_edges)
    if subtours:
        for S in subtours:
            lhs = gp.quicksum(model._x[i, j] for i in S for j in S if i != j and (i, j) in model._x)
            print(f"[{timestamp}] [BENDERS LOG] {node_type} - SEC Added for Subtour: {S}")
            if is_mipsol:
                model.cbLazy(lhs <= len(S) - 1)
            else:
                model.cbCut(lhs <= len(S) - 1)
        return 
        
    # 2. Benders Cuts 
    tours = model._sec_handler.extract_tours(active_edges)
    for scenario in model._data.scenarios:
        s_idx = scenario['scenario_id']
        
        overtime_tours, primal_vals = model._overtime_handler.check_overtime(tours, t_dict, scenario)

        if overtime_tours:
            for overtime_tour in overtime_tours:
                lhs = gp.quicksum(model._x[e] for e in overtime_tour if e in model._x)
                print(f"[{timestamp}] [BENDERS LOG] {node_type} - Feasibility Cut Added (Max Overtime Violation) for S{s_idx}")
                if is_mipsol:
                    model.cbLazy(lhs <= len(overtime_tour) - 1)
                else:
                    model.cbCut(lhs <= len(overtime_tour) - 1)
            continue
            
        else:
            actual_cost = primal_vals['total_cost']
            
            # Check if Benders optimality cut is violated
            if actual_cost > theta_vals[s_idx] + 1e-4:
                duals = model._dual_sp_handler.calculate_duals(tours, primal_vals)
                opt_cut_expr = model._dual_sp_handler.generate_optimality_cut(
                    model._x, model._t, model._theta[s_idx], tours, scenario, duals
                )
                
                # Extended Debug Logging
                print(f"[{timestamp}] [BENDERS LOG] {node_type} - Optimality Cut Added for S{s_idx}")
                print(f"    -> Current schedule (t): {[round(t_dict[i], 2) for i in model._nodes_customer]}")
                print(f"    -> Master Theta: {theta_vals[s_idx]:.2f} | Actual Recourse Cost: {actual_cost:.2f}")

                if is_mipsol:
                    model.cbLazy(opt_cut_expr)
                else:
                    model.cbCut(opt_cut_expr)


# ==============================================================================
# 3. Fleet Size Estimator (Gurobi Port)
# ==============================================================================
class FleetSizeEstimator:
    def __init__(self, data: Data):
        self.data = data
        self.max_capacity = data.shift_time + data.max_overtime

    def calculate_bounds(self) -> Tuple[int, int]:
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
        print(f"[SYSTEM LOG] Fleet Size Bounds: l_l = {l_l}, l_u = {l_u}")
        return l_l, l_u

    def evaluate_root_nodes(self, l_l: int, l_u: int) -> int:
        best_m = l_l
        best_cost = float('inf')
        for m in range(l_l, l_u + 1):
            temp_model = self._build_temp_master(m)
            temp_model.optimize()
            
            if temp_model.SolCount > 0:
                cost = temp_model.ObjVal
                if cost < best_cost:
                    best_cost = cost
                    best_m = m
        print(f"[SYSTEM LOG] Optimal estimated fleet size (m_hat): {best_m}")
        return best_m

    def _build_temp_master(self, m: int) -> gp.Model:
        mdl = gp.Model(f"RootNode_Eval_{m}")
        mdl.Params.OutputFlag = 0        
        mdl.Params.NodeLimit = 0         
        mdl.Params.SolutionLimit = 1     
        
        nodes_customer = list(range(1, self.data.num_customers + 1))
        nodes_out = list(range(0, self.data.num_customers + 1))
        nodes_in = list(range(1, self.data.num_customers + 2))
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != self.data.num_customers + 1)]
        
        x = mdl.addVars(edges, vtype=GRB.BINARY, name="x")
        t = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="t")
        
        mdl.setObjective(
            self.data.hiring_cost * gp.quicksum(x[i, self.data.num_customers+1] for i in nodes_customer) + 
            gp.quicksum(self.data.distance_matrix[e[0]][e[1]] * x[e] for e in edges),
            GRB.MINIMIZE
        )
        
        mdl.addConstr(gp.quicksum(x[0, i] for i in nodes_customer) <= m)
        
        for j in nodes_customer:
            mdl.addConstr(gp.quicksum(x[i, j] for i in nodes_out if i != j) == 1)
            mdl.addConstr(
                gp.quicksum(x[i, j] for i in nodes_out if i != j) == 
                gp.quicksum(x[j, k] for k in nodes_in if j != k)
            )
            
        mdl.addConstr(
            gp.quicksum(x[0, i] for i in nodes_customer) == 
            gp.quicksum(x[i, self.data.num_customers+1] for i in nodes_customer)
        )
        
        L = self.data.shift_time
        for i in nodes_customer:
            s_i = self.data.estimated_service_times[i]
            tau_0_i = self.data.estimated_travel_times[0][i]
            tau_i_end = self.data.estimated_travel_times[i][self.data.num_customers + 1]
            
            mdl.addConstr(t[i] >= tau_0_i)
            mdl.addConstr(t[i] + s_i + tau_i_end <= L)
            
            for j in nodes_customer:
                if i != j:
                    tau_ij = self.data.estimated_travel_times[i][j]
                    mdl.addConstr(s_i + tau_ij <= L * (1 - x[i, j]) + t[j] - t[i])
        
        return mdl

# ==============================================================================
# 4. Main Orchestrator (Gurobi)
# ==============================================================================
class BaseBenders:
    def solve(self, data: Data):
        estimator = FleetSizeEstimator(data)
        l_l, l_u = estimator.calculate_bounds()
        m_hat = estimator.evaluate_root_nodes(l_l, l_u)
        
        nodes_customer = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))  
        nodes_in = list(range(1, data.num_customers + 2)) 
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]

        master = gp.Model("Base_Benders_Master")
        
        # Explicit Logging Parameters
        master.Params.OutputFlag = 1                   # Ensure console output is ON
        master.Params.LogToConsole = 1                 # Explicitly route Gurobi logs to console
        master.Params.LogFile = "gurobi_benders.log"   # Write solver path to a local log file
        
        # Benders Search Parameters
        master.Params.LazyConstraints = 1              # Essential for Benders MIPSOL cuts
        master.Params.PreCrush = 1                     # Essential for Benders MIPNODE cuts
        master.Params.Presolve = 0                     # Stop Gurobi from deleting continuous variables
        master.Params.TimeLimit = 600
        
        x = master.addVars(edges, vtype=GRB.BINARY, name="x")
        t = master.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="t")
        theta = master.addVars([s['scenario_id'] for s in data.scenarios], vtype=GRB.CONTINUOUS, lb=0, name="theta")
        
        master.setObjective(
            data.hiring_cost * gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer) + 
            gp.quicksum(data.distance_matrix[e[0]][e[1]] * x[e] for e in edges) + 
            gp.quicksum(s['probability'] * theta[s['scenario_id']] for s in data.scenarios),
            GRB.MINIMIZE
        )
        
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
        
        L_shift = data.shift_time
        for i in nodes_customer:
            s_i = data.estimated_service_times[i]
            tau_i_end = data.estimated_travel_times[i][data.num_customers + 1]
            master.addConstr(t[i] + s_i + tau_i_end <= L_shift)
            for j in nodes_customer:
                if i != j:
                    tau_ij = data.estimated_travel_times[i][j]
                    master.addConstr(s_i + tau_ij <= L_shift * (1 - x[i, j]) + t[j] - t[i])
        
        # Valid Inequalities
        for i in nodes_customer:
            min_tau_0_i = min(s["travel_times"][0][i] for s in data.scenarios)
            master.addConstr(t[i] >= min_tau_0_i)
        
            for j in nodes_customer:
                if i != j:
                    min_val = min(
                        min(s["travel_times"][i][j], s["travel_times"][j][i]) + min(s["service_times"][i], s["service_times"][j])
                        for s in data.scenarios
                    )
                    master.addConstr(
                        t[j] - t[i] >= min_val - (data.shift_time + data.max_overtime) * (1 - x[i, j])
                    )

        master._x = x
        master._t = t
        master._theta = theta
        master._data = data
        master._nodes_customer = nodes_customer
        
        master._sec_handler = SECHandler(data.num_customers, x)
        master._overtime_handler = OvertimeHandler(data)
        master._dual_sp_handler = DualSPHandler(data)

        print("\n" + "="*50)
        print(" Starting Gurobi Branch-and-Cut...")
        print(" Logs will be saved to 'gurobi_benders.log'")
        print("="*50 + "\n")
        
        # master = master.relax()
        master.optimize(benders_callback)
        
        if master.SolCount > 0:
            print("\n=== Optimal Solution Found ===")
            print(f"Total Expected Cost: {master.ObjVal:.2f}")
            
            runtime = master.Runtime
            lower_bound = master.ObjBound
            upper_bound = master.ObjVal
            gap = master.MIPGap
            
            active_edges = [e for e in edges if x[e].X > 0.5]
            
            print("\n" + "="*55)
            print(f"{'OPTIMIZATION RESULTS':^55}")
            print("="*55)
            print(f"{'Runtime (Seconds)':<30} | {runtime:.2f}")
            print(f"{'Upper Bound (Best Solution)':<30} | {upper_bound:.2f}")
            print(f"{'Lower Bound (Best Bound)':<30} | {lower_bound:.2f}")
            print(f"{'MIP Relative Gap':<30} | {gap:.2%}")
            print(f"{'Active Edges Found':<30} | {len(active_edges)}")
            print("="*55 + "\n")
            
            return {
                "runtime": runtime,
                "upper_bound": upper_bound,
                "lower_bound": lower_bound,
                "gap": gap,
                "active_edges": active_edges
            }
        else:
            print("[SYSTEM LOG] No solution found within time limit.")
            return None