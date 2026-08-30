# import gurobipy as gp
# from gurobipy import GRB, Model
# from typing import Dict, List, Tuple, Any
# from collections import defaultdict
# import time

# from src import data
# from src.data import Data
# from gr.handlers.fleet_size_estimator import FleetSizeEstimator
# from gr.handlers.warm_start import ALNSWarmStarter
# from gr.callbacks.subtour_elimination_callback import SubtourEliminationCallback
# from gr.callbacks.history_tracker import HistoryTracker

# from benderslib import (BendersContext, 
#                         CallbackBase, 
#                         LogicBasedBenders, 
#                         MasterProblem, 
#                         LogicBasedSubProblem, 
#                         CutGenerator, 
#                         SubProblems, 
#                         CST, 
#                         FeasibilityCut, 
#                         OptimalityCut,
#                         BendersParams )
# from benderslib.solvers import Gurobi
# from benderslib.utils import draw_curve


# class ClosedFormRecourse(LogicBasedSubProblem):
#     def __init__(self, 
#                  scenario_id: int,  
#                  scenario_data: Dict[str, Any], 
#                  complicating_vars: List[str],
#                  x_vars: Dict[Tuple[int, int], str],
#                  t_vars: Dict[int, str],
#                  sp_constants: Dict[str, Any]):
#         super().__init__(complicating_vars=complicating_vars)
#         self.scenario_id = scenario_id      
#         self.scenario_data = scenario_data  
#         self.depot = 0
#         self.x_vars = x_vars
#         self.t_vars = t_vars
#         self.sp_constants = sp_constants    

#         self.infeasible_routes = []
#         self.duals = {}
#         self.node_costs = {}   # node_id -> local recourse cost Q_i (idle + wait + terminal overtime)

#     def solve(self):
#         edges = self._active_edges()

#         import networkx as nx
#         G = nx.DiGraph(edges)
#         subtours = [cycle for cycle in nx.simple_cycles(G) if self.depot not in cycle]
        
#         if subtours:
#             self.status = CST.INFEASIBLE
#             self.obj = None
#             self.var_values = {}
#             self.infeasible_routes = []
#             self.infeasible_subtours = subtours
#             return

#         routes = self._extract_routes(edges)
#         t_dict = {i: self.complicating_var_values[name] for i, name in self.t_vars.items()}
#         total_cost, primal_vals, infeasible_routes = self._evaluate_primal_scenario(routes, t_dict)

#         if infeasible_routes:
#             self.status = CST.INFEASIBLE
#             self.obj = None
#             self.var_values = {}
#             self.infeasible_routes = infeasible_routes
#         else:
#             self.status = CST.OPTIMAL
#             self.obj = total_cost
#             self.var_values = {}
#             self.duals = self._compute_duals(routes, primal_vals)
#             self.node_costs = self._per_node_costs(routes, primal_vals)

#     def _extract_mis(self, route, t_dict):
#         customer_nodes = [v for u, v in route if v != self.depot]
#         tour = customer_nodes.copy()
#         i = 1
#         while True:
#             mis_tour = tour.copy()
#             candidate_gains = []
#             for node in tour:
#                 aux_nodes = [n for n in tour if n != node]
#                 if not aux_nodes:
#                     continue
                    
#                 aux_route = self._nodes_to_route(aux_nodes)
#                 _, aux_primal, aux_inf = self._evaluate_primal_scenario([aux_route], t_dict)
                
#                 if aux_inf:
#                     _, orig_primal, _ = self._evaluate_primal_scenario([self._nodes_to_route(tour)], t_dict)
#                     gain = sum(orig_primal["g"].values()) - sum(aux_primal["g"].values())
#                     candidate_gains.append((node, gain))
                    
#             if not candidate_gains:
#                 break 
                
#             best_node = max(candidate_gains, key=lambda x: x[1])[0]
#             tour.remove(best_node)
#             i = i + 1
            
#         return self._nodes_to_route(mis_tour)

#     def _nodes_to_route(self, nodes):
#         if not nodes: return []
#         edges = [(self.depot, nodes[0])]
#         for i in range(len(nodes)-1):
#             edges.append((nodes[i], nodes[i+1]))
#         edges.append((nodes[-1], self.depot))
#         return edges

#     def _active_edges(self, tol=0.5):
#         edges = []
#         for (i, j), var_name in self.x_vars.items():
#             val = self.complicating_var_values[var_name]
#             if val is not None and val > tol:
#                 edges.append((i, j))
#         return edges

#     def _extract_routes(self, edges):
#         out_edge = {i: j for i, j in edges}
#         routes = []
#         for j0 in [j for (i, j) in edges if i == self.depot]:
#             route, i = [], self.depot
#             j = j0
#             while True:
#                 route.append((i, j))
#                 if j == self.depot:
#                     break
#                 i, j = j, out_edge[j]
#             routes.append(route)
#         return routes

#     def _evaluate_primal_scenario(self, routes: List[List[Tuple[int, int]]], t_dict: Dict[int, float]):
#         tau = self.scenario_data["travel_times"]    
#         s = self.scenario_data["service_times"]     

#         c_idle = self.sp_constants["c_idle"]
#         c_wait = self.sp_constants["c_wait"]
#         c_over = self.sp_constants["c_over"]
#         W = self.sp_constants["time_windows"]
#         L = self.sp_constants["shift_time"]
#         max_overtime = self.sp_constants["max_overtime"]

#         total_cost = 0.0
#         primal_vals = {"a": {}, "h": {}, "w": {}, "g": {}}
#         infeasible_routes = []

#         for route in routes:
#             flag_infeasible = False
#             if not route:
#                 continue
#             a, h, w, g = {}, {}, {}, {}
            
#             first_i, first_v = route[0]     
#             a[first_v] = tau[first_i][first_v]
#             h[first_v] = max(0.0, t_dict[first_v] - W - a[first_v])
#             w[first_v] = max(0.0, a[first_v] - t_dict[first_v] - W)
#             g[first_v] = 0.0
#             total_cost += h[first_v] * c_idle + w[first_v] * c_wait
            
#             for u, v in route[1:]:
#                 if v == self.depot:
#                     end_a = a[u] + h.get(u, 0.0) + s[u] + tau[u][v]
#                     g[u] = max(0.0, end_a - L)
#                     if g[u] >= max_overtime:
#                         infeasible_routes.append(route)
#                         flag_infeasible = True
#                         break
#                     total_cost += g[u] * c_over
#                 else:
#                     a[v] = a[u] + h.get(u, 0.0) + s[u] + tau[u][v]
#                     h[v] = max(0.0, t_dict[v] - W - a[v])
#                     w[v] = max(0.0, a[v] - t_dict[v] - W)
#                     g[v] = 0.0
#                     total_cost += h[v] * c_idle + w[v] * c_wait

#             if not flag_infeasible:
#                 primal_vals["a"].update(a)
#                 primal_vals["h"].update(h)
#                 primal_vals["w"].update(w)
#                 primal_vals["g"].update(g)

#         return total_cost, primal_vals, infeasible_routes

#     def _per_node_costs(self, routes: List[List[Tuple[int, int]]],
#                         primal_vals: Dict[str, Dict[int, float]]) -> Dict[int, float]:
#         """Calculates isolated operational recourse cost per customer node."""
#         c_idle = self.sp_constants["c_idle"]
#         c_wait = self.sp_constants["c_wait"]
#         c_over = self.sp_constants["c_over"]
#         h_dict, w_dict, g_dict = primal_vals["h"], primal_vals["w"], primal_vals["g"]

#         node_costs = {}
#         for route in routes:
#             customer_nodes = [v for (_, v) in route if v != self.depot]
#             for i in customer_nodes:
#                 node_costs[i] = (h_dict.get(i, 0.0) * c_idle + 
#                                  w_dict.get(i, 0.0) * c_wait + 
#                                  g_dict.get(i, 0.0) * c_over)
#         return node_costs

#     def _compute_duals(self, routes: List[List[Tuple[int, int]]], primal_vals: Dict[str, Dict[int, float]]):
#         h_dict, w_dict, g_dict = primal_vals["h"], primal_vals["w"], primal_vals["g"]
#         lam, mu, rho, sigma = {}, {}, {}, {}
        
#         for path in routes:
#             customer_nodes = [u for (u, v) in path if u != self.depot]
#             if not customer_nodes:
#                 continue
        
#             m = customer_nodes[-1]
#             mu[m] = self.sp_constants["c_over"] if g_dict.get(m, 0.0) > 0 else 0.0
#             m_prev = 0 if len(customer_nodes) == 1 else customer_nodes[-2]
#             if w_dict.get(m, 0.0) > 0:
#                 sigma[m], rho[m], lam[(m_prev, m)] = self.sp_constants["c_wait"], 0.0, mu[m] + self.sp_constants["c_wait"]
#             elif h_dict.get(m, 0.0) > 0:
#                 sigma[m], rho[m], lam[(m_prev, m)] = 0.0, mu[m] + self.sp_constants["c_idle"], -self.sp_constants["c_idle"]
#             else:
#                 sigma[m], rho[m], lam[(m_prev, m)] = 0.0, 0.0, mu[m]
        
#             for idx in range(len(customer_nodes) - 2, -1, -1):
#                 i, nxt = customer_nodes[idx], customer_nodes[idx + 1]
#                 prev = 0 if idx == 0 else customer_nodes[idx - 1]
#                 if w_dict.get(i, 0.0) > 0:
#                     sigma[i], rho[i], lam[(prev, i)] = self.sp_constants["c_wait"], 0.0, lam[(i, nxt)] + self.sp_constants["c_wait"]
#                 elif h_dict.get(i, 0.0) > 0:
#                     sigma[i], rho[i], lam[(prev, i)] = 0.0, lam[(i, nxt)] + self.sp_constants["c_idle"], -self.sp_constants["c_idle"]
#                 else:
#                     sigma[i], rho[i], lam[(prev, i)] = 0.0, 0.0, lam[(i, nxt)]
        
#         return {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma}
    

# class RecourseFeasibilityCutGenerator(CutGenerator):
#     def generate(self):
#         cuts = []
#         for sp in self.sub_problem.sub_problems:
#             if sp.status != CST.INFEASIBLE:
#                 continue

#             if hasattr(sp, 'infeasible_subtours') and sp.infeasible_subtours:
#                 for cycle_nodes in sp.infeasible_subtours:
#                     var_names = [
#                         sp.x_vars[(i, j)]
#                         for i in cycle_nodes
#                         for j in cycle_nodes
#                         if i != j and (i, j) in sp.x_vars
#                     ]
#                     if var_names:
#                         cuts.append(
#                             FeasibilityCut(
#                                 vars=var_names, 
#                                 coefs=[1.0] * len(var_names),
#                                 rhs=len(cycle_nodes) - 1, 
#                                 sense=CST.LE,
#                                 name=f"SubtourFC_s{sp.scenario_id}",
#                             )
#                         )

#             if hasattr(sp, 'infeasible_routes') and sp.infeasible_routes:
#                 var_names = [
#                     sp.x_vars[(i, j)]
#                     for route in sp.infeasible_routes
#                     for (i, j) in route
#                     if (i, j) in sp.x_vars
#                 ]
#                 if var_names:
#                     cuts.append(
#                         FeasibilityCut(
#                             vars=var_names, 
#                             coefs=[1.0] * len(var_names),
#                             rhs=len(var_names) - 1, 
#                             sense=CST.LE,
#                             name=f"RecourseFC_s{sp.scenario_id}",
#                         )
#                     )
#         return cuts


# class RecourseOptimalityCutGenerator(CutGenerator):
#     def generate(self):
#         cuts = []
#         theta_values = self.master_problem.get_estimator_values()
        
#         for sp in self.sub_problem.sub_problems:
#             if sp.status != CST.OPTIMAL:
#                 continue

#             edges = sp._active_edges()
#             routes = sp._extract_routes(edges)
#             duals = sp.duals

#             # Generate surgical node-disaggregated cuts per customer
#             for route in routes:
#                 customer_nodes = tuple(v for (_, v) in route if v != sp.depot)
#                 if not customer_nodes:
#                     continue

#                 for i in customer_nodes:
#                     theta_var = f"theta_{sp.scenario_id}_{i}"
#                     theta_val = theta_values.get(theta_var, 0.0)
#                     Q_i = sp.node_costs.get(i, 0.0)

#                     # Only emit the cut if it is active/violated at the current node level
#                     if Q_i >= theta_val + 1e-4:
#                         cuts.append(self._build_node_cut(sp, theta_var, i, route, customer_nodes, duals))
#         return cuts
        
#     def _build_node_cut(self, sp: ClosedFormRecourse, theta_var: str, target_node: int, 
#                         route: List[Tuple[int, int]], customer_nodes: Tuple[int, ...], duals: Dict[str, Any]) -> OptimalityCut:
#         """
#         Node-Disaggregated Combinatorial Gradient Benders Cut.
#         Anchors hyperplanes to stable node identities (Customer IDs) ensuring 
#         absolute mathematical validity across iteration graph shuffles.
#         """
#         sp_constants = sp.sp_constants
#         rho = duals["rho"]     
#         sigma = duals["sigma"] 

#         T_LO = 0.0
#         T_HI = sp_constants["shift_time"]
#         L_omega = 0.0  

#         coef: Dict[str, float] = defaultdict(float)
        
#         # Isolate baseline cost to the specific target customer node
#         Q_i = sp.node_costs.get(target_node, 0.0)
        
#         # Isolate gradient component to the target node
#         t_var_name = sp.t_vars[target_node]
#         t_bar_i = sp.complicating_var_values[t_var_name]
#         G_i = rho.get(target_node, 0.0) - sigma.get(target_node, 0.0)
        
#         grad_const = 0.0
#         delta_max_i = 0.0
#         if G_i != 0.0:
#             coef[t_var_name] += G_i
#             grad_const -= G_i * t_bar_i
#             delta_max_i += G_i * (T_HI - t_bar_i) if G_i > 0 else G_i * (T_LO - t_bar_i)

#         const = Q_i + grad_const

#         # Apply logic-based combinatorial Big-M mapped precisely to the route containing this node
#         M_i = Q_i - L_omega + delta_max_i
#         for (u, v) in route:
#             var_name = sp.x_vars.get((u, v))
#             if var_name is None:
#                 continue
#             coef[var_name] += M_i
#             const -= M_i

#         vars_ = [theta_var] + list(coef.keys())
#         coefs_ = [1.0] + [-coef[v] for v in coef]

#         return OptimalityCut(
#             vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
#             name=f"NodeGradientOC_s{sp.scenario_id}_n{target_node}",
#         )


# class OptimizedBenders:

#     @staticmethod
#     def solve(data: Data):
#         print("\n" + "="*60)
#         print(" INITIALIZING OPTIMIZED BENDERS ")
#         print("="*60)

#         master_model, x_vars, t_vars, m_hat = OptimizedBenders._create_master_model(data)

#         complicating_vars =   [x_vars[i,j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i!=j] \
#                             + [t_vars[i].VarName for i in range(1, data.num_customers+1)]

#         mp = MasterProblem(Gurobi(master_model))

#         # CONVERTED TO NODE-DISAGGREGATED ESTIMATORS
#         theta_vars = []
#         probs = []
#         for s in data.scenarios:
#             for i in range(1, data.num_customers + 1):
#                 theta_vars.append(f"theta_{s['scenario_id']}_{i}")
#                 probs.append(s["probability"])
                
#         mp.add_estimators(estimators=theta_vars, prob=probs, lb=0) 

#         sp_constants = {
#             "c_idle": data.c_idle,
#             "c_wait": data.c_wait,
#             "c_over": data.c_over,
#             "shift_time": data.shift_time,
#             "max_overtime": data.max_overtime,
#             "time_windows": data.time_windows,
#         }

#         sp = [
#             ClosedFormRecourse(
#                 scenario_id=s['scenario_id'], 
#                 scenario_data=s, 
#                 complicating_vars=complicating_vars,
#                 sp_constants=sp_constants,
#                 x_vars={(i, j): x_vars[i,j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i!=j},
#                 t_vars={i: t_vars[i].VarName for i in range(1, data.num_customers+1)}
#                 )
#                 for s in data.scenarios
#         ]

#         params = BendersParams(tol_abs=1.0, 
#                                tol_rel=1e-4, 
#                                use_bnc=True,
#                                parallel_sub=True,
#                                multi_feas_cut=True,
#                                multi_opti_cut=True,
#                                log_level="DEBUG"
#                                )

#         BendersLibSolver = LogicBasedBenders(master_problem=mp, 
#                                              sub_problem=SubProblems(sub_problems=sp, prob=probs), 
#                                              optimality_cut=RecourseOptimalityCutGenerator, 
#                                              feasibility_cut=RecourseFeasibilityCutGenerator,
#                                              complicating_vars=complicating_vars,
#                                              params=params)
        
#         edge_vars = {(i, j): x_vars[i, j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i != j}

#         start_time = time.time()
#         history_tracker = HistoryTracker(start_time=start_time)
#         BendersLibSolver.register(history_tracker)
#         BendersLibSolver.solve()
#         runtime = time.time() - start_time

#         history_data = history_tracker.history
        
#         if not history_data:
#             result_obj = getattr(BendersLibSolver, 'result', None)
#             lb_list = getattr(result_obj, 'lb_list', []) if result_obj else []
#             ub_list = getattr(result_obj, 'ub_list', []) if result_obj else []
#             if lb_list and ub_list and len(lb_list) == len(ub_list):
#                 n = len(lb_list)
#                 for idx, (lb, ub) in enumerate(zip(lb_list, ub_list)):
#                     gap = abs(ub - lb) / abs(ub) if ub not in (0, float('inf')) else 1.0
#                     history_data.append({
#                         "time": runtime * (idx + 1) / n,  
#                         "lb": lb,
#                         "ub": ub,
#                         "gap": gap,
#                     })

#         res = {
#             "upper_bound": float("inf"),
#             "lower_bound": 0.0,
#             "gap": 1.0,
#             "runtime": getattr(master_model, "Runtime", 0.0), 
#             "nodes": getattr(master_model, "NodeCount", 0),
#             "history": history_data
#         }

#         if master_model.Status in [GRB.OPTIMAL, GRB.TIME_LIMIT]:
#             res["upper_bound"] = master_model.ObjVal
#             res["lower_bound"] = master_model.ObjBound
#             if master_model.ObjVal > 0:
#                 res["gap"] = max(0.0, (master_model.ObjVal - master_model.ObjBound) / master_model.ObjVal)

#             print("\n" + "=" * 60)
#             print(" BENDERS OPTIMAL SOLUTION FOUND ")
#             print("=" * 60)
#             print(f"Total Expected Cost: {master_model.ObjVal:.2f}\n")
    
#             print("--- Active Routes ---")
#             active_edges = [(i, j) for (i, j), var in x_vars.items() if var.X > 0.5]
#             for i, j in active_edges:
#                 print(f"Route Edge: ({i} -> {j})")
    
#             print("\n--- Appointment Times ---")
#             for i, var in t_vars.items():
#                 print(f"Customer {i} Scheduled Time: {var.X:.2f}")
    
#             print("\n--- Expected Recourse Costs (Theta) ---")
#             for s in data.scenarios:
#                 for i in range(1, data.num_customers + 1):
#                     theta_var = master_model.getVarByName(f"theta_{s['scenario_id']}_{i}")
#                     if theta_var is not None and theta_var.X > 0.01:
#                         print(f"Scenario {s['scenario_id']} Customer {i} Local Recourse: {theta_var.X:.2f}")
    
#         elif master_model.Status == GRB.INFEASIBLE:
#             print("\nMaster model is INFEASIBLE. No solution found.")
#         return res
        
        
#     @staticmethod
#     def _create_master_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict, float]:
#         fleet_estimator = FleetSizeEstimator(data=data)
#         lb, lu = fleet_estimator.calculate_bounds()
#         m_hat  = fleet_estimator.evaluate_best_m(l_l=lb, l_u=lu)
        
#         mp = Model("MasterModel")
#         mp.Params.TimeLimit = 1800
#         mp.Params.LazyConstraints = 1

#         I: List[int] = list(range(1, data.num_customers+1))                           
#         V: List[int] = [0] + I                                                        
#         E: List[Tuple[int, int]] = [(i,j) for i in V for j in V if i!=j]              

#         x_vars = mp.addVars(E, lb=0, ub=1, vtype=GRB.BINARY, name="x")                                 
#         t_vars = mp.addVars(I, lb=0, ub=data.shift_time, vtype=GRB.CONTINUOUS, name="t")               
        
#         mp.setObjective(
#               gp.quicksum(data.hiring_cost * x_vars[i, 0] for i in I) 
#             + gp.quicksum(data.distance_matrix[i][j] * x_vars[i,j] for (i,j) in E),
#             sense=GRB.MINIMIZE
#             )

#         mp.addConstr(gp.quicksum(x_vars[0,i] for i in I) <= m_hat)                                      
#         mp.addConstrs(gp.quicksum(x_vars[i,j] for i in V if i != j ) == 1 for j in I)                   
#         mp.addConstrs(gp.quicksum(x_vars[i,j] - x_vars[j, i] for i in V if i != j ) == 0 for j in I)    
#         mp.addConstr(gp.quicksum(x_vars[0,i] - x_vars[i,0] for i in I) == 0)                            

#         y_vars = mp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="y")            

#         lo = min(data.estimated_travel_times[0][i] for i in I )                 
#         up = {i: data.shift_time - data.estimated_service_times[i] for i in I}  

#         mp.addConstrs(y_vars[i, j] == x_vars[i, j] * (data.estimated_service_times[i] + data.estimated_travel_times[i][j]) for (i, j) in E if i!=0 and j!=0)
#         mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * (lo - up[i]) for (i,j) in E if i!= 0 and j!= 0)
#         mp.addConstrs(y_vars[i, j] <= x_vars[i, j] * (up[j] - lo) for (i,j) in E if i!= 0 and j!= 0)
#         mp.addConstrs(y_vars[i, j] <= t_vars[j] - t_vars[i] - (lo - up[i]) + x_vars[i, j] * (lo - up[i]) for (i, j) in E if i!=0 and j!=0)
#         mp.addConstrs(y_vars[i, j] >= t_vars[j] - t_vars[i] - (up[j] - lo) + x_vars[i, j] * (up[j] - lo) for (i, j) in E if i!=0 and j!=0)

#         mp.addConstrs(t_vars[i] + data.estimated_service_times[i] + gp.quicksum(data.estimated_travel_times[i][j] * x_vars[i, j] for j in V if j!=i) <= data.shift_time for i in I)

#         mp.update() 
#         return mp, x_vars, t_vars, m_hat


import gurobipy as gp
from gurobipy import GRB, Model
from typing import Dict, List, Tuple, Any
from collections import defaultdict
import time

from src import data
from src.data import Data
from gr.handlers.fleet_size_estimator import FleetSizeEstimator
from gr.handlers.warm_start import ALNSWarmStarter
from gr.callbacks.subtour_elimination_callback import SubtourEliminationCallback
from gr.callbacks.history_tracker import HistoryTracker

from benderslib import (BendersContext, 
                        CallbackBase, 
                        LogicBasedBenders, 
                        MasterProblem, 
                        LogicBasedSubProblem, 
                        CutGenerator, 
                        SubProblems, 
                        CST, 
                        FeasibilityCut, 
                        OptimalityCut,
                        BendersParams )
from benderslib.solvers import Gurobi
from benderslib.utils import draw_curve


class ClosedFormRecourse(LogicBasedSubProblem):
    def __init__(self, 
                 scenario_id: int,  
                 scenario_data: Dict[str, Any], 
                 complicating_vars: List[str],
                 x_vars: Dict[Tuple[int, int], str],
                 t_vars: Dict[int, str],
                 sp_constants: Dict[str, Any]):
        super().__init__(complicating_vars=complicating_vars)
        self.scenario_id = scenario_id      
        self.scenario_data = scenario_data  
        self.depot = 0
        self.x_vars = x_vars
        self.t_vars = t_vars
        self.sp_constants = sp_constants    

        self.infeasible_routes = []
        self.duals = {}
        self.node_costs = {}   # node_id -> local recourse cost Q_i (idle + wait + terminal overtime)

    def solve(self):
        edges = self._active_edges()

        import networkx as nx
        G = nx.DiGraph(edges)
        subtours = [cycle for cycle in nx.simple_cycles(G) if self.depot not in cycle]
        
        if subtours:
            self.status = CST.INFEASIBLE
            self.obj = None
            self.var_values = {}
            self.infeasible_routes = []
            self.infeasible_subtours = subtours
            return

        routes = self._extract_routes(edges)
        t_dict = {i: self.complicating_var_values[name] for i, name in self.t_vars.items()}
        total_cost, primal_vals, infeasible_routes = self._evaluate_primal_scenario(routes, t_dict)

        if infeasible_routes:
            self.status = CST.INFEASIBLE
            self.obj = None
            self.var_values = {}
            self.infeasible_routes = infeasible_routes
        else:
            self.status = CST.OPTIMAL
            self.obj = total_cost
            self.var_values = {}
            self.duals = self._compute_duals(routes, primal_vals)
            self.node_costs = self._per_node_costs(routes, primal_vals)

    def _extract_mis(self, route, t_dict):
        customer_nodes = [v for u, v in route if v != self.depot]
        tour = customer_nodes.copy()
        i = 1
        while True:
            mis_tour = tour.copy()
            candidate_gains = []
            for node in tour:
                aux_nodes = [n for n in tour if n != node]
                if not aux_nodes:
                    continue
                    
                aux_route = self._nodes_to_route(aux_nodes)
                _, aux_primal, aux_inf = self._evaluate_primal_scenario([aux_route], t_dict)
                
                if aux_inf:
                    _, orig_primal, _ = self._evaluate_primal_scenario([self._nodes_to_route(tour)], t_dict)
                    gain = sum(orig_primal["g"].values()) - sum(aux_primal["g"].values())
                    candidate_gains.append((node, gain))
                    
            if not candidate_gains:
                break 
                
            best_node = max(candidate_gains, key=lambda x: x[1])[0]
            tour.remove(best_node)
            i = i + 1
            
        return self._nodes_to_route(mis_tour)

    def _nodes_to_route(self, nodes):
        if not nodes: return []
        edges = [(self.depot, nodes[0])]
        for i in range(len(nodes)-1):
            edges.append((nodes[i], nodes[i+1]))
        edges.append((nodes[-1], self.depot))
        return edges

    def _active_edges(self, tol=0.5):
        edges = []
        for (i, j), var_name in self.x_vars.items():
            val = self.complicating_var_values[var_name]
            if val is not None and val > tol:
                edges.append((i, j))
        return edges

    def _extract_routes(self, edges):
        out_edge = {i: j for i, j in edges}
        routes = []
        for j0 in [j for (i, j) in edges if i == self.depot]:
            route, i = [], self.depot
            j = j0
            while True:
                route.append((i, j))
                if j == self.depot:
                    break
                i, j = j, out_edge[j]
            routes.append(route)
        return routes

    def _evaluate_primal_scenario(self, routes: List[List[Tuple[int, int]]], t_dict: Dict[int, float]):
        tau = self.scenario_data["travel_times"]    
        s = self.scenario_data["service_times"]     

        c_idle = self.sp_constants["c_idle"]
        c_wait = self.sp_constants["c_wait"]
        c_over = self.sp_constants["c_over"]
        W = self.sp_constants["time_windows"]
        L = self.sp_constants["shift_time"]
        max_overtime = self.sp_constants["max_overtime"]

        total_cost = 0.0
        primal_vals = {"a": {}, "h": {}, "w": {}, "g": {}}
        infeasible_routes = []

        for route in routes:
            flag_infeasible = False
            if not route:
                continue
            a, h, w, g = {}, {}, {}, {}
            
            first_i, first_v = route[0]     
            a[first_v] = tau[first_i][first_v]
            h[first_v] = max(0.0, t_dict[first_v] - W - a[first_v])
            w[first_v] = max(0.0, a[first_v] - t_dict[first_v] - W)
            g[first_v] = 0.0
            total_cost += h[first_v] * c_idle + w[first_v] * c_wait
            
            for u, v in route[1:]:
                if v == self.depot:
                    end_a = a[u] + h.get(u, 0.0) + s[u] + tau[u][v]
                    g[u] = max(0.0, end_a - L)
                    if g[u] >= max_overtime:
                        infeasible_routes.append(route)
                        flag_infeasible = True
                        break
                    total_cost += g[u] * c_over
                else:
                    a[v] = a[u] + h.get(u, 0.0) + s[u] + tau[u][v]
                    h[v] = max(0.0, t_dict[v] - W - a[v])
                    w[v] = max(0.0, a[v] - t_dict[v] - W)
                    g[v] = 0.0
                    total_cost += h[v] * c_idle + w[v] * c_wait

            if not flag_infeasible:
                primal_vals["a"].update(a)
                primal_vals["h"].update(h)
                primal_vals["w"].update(w)
                primal_vals["g"].update(g)

        return total_cost, primal_vals, infeasible_routes

    def _per_node_costs(self, routes: List[List[Tuple[int, int]]],
                        primal_vals: Dict[str, Dict[int, float]]) -> Dict[int, float]:
        """Calculates isolated operational recourse cost per customer node."""
        c_idle = self.sp_constants["c_idle"]
        c_wait = self.sp_constants["c_wait"]
        c_over = self.sp_constants["c_over"]
        h_dict, w_dict, g_dict = primal_vals["h"], primal_vals["w"], primal_vals["g"]

        node_costs = {}
        for route in routes:
            customer_nodes = [v for (_, v) in route if v != self.depot]
            for i in customer_nodes:
                node_costs[i] = (h_dict.get(i, 0.0) * c_idle + 
                                 w_dict.get(i, 0.0) * c_wait + 
                                 g_dict.get(i, 0.0) * c_over)
        return node_costs

    def _compute_duals(self, routes: List[List[Tuple[int, int]]], primal_vals: Dict[str, Dict[int, float]]):
        h_dict, w_dict, g_dict = primal_vals["h"], primal_vals["w"], primal_vals["g"]
        lam, mu, rho, sigma = {}, {}, {}, {}
        
        for path in routes:
            customer_nodes = [u for (u, v) in path if u != self.depot]
            if not customer_nodes:
                continue
        
            m = customer_nodes[-1]
            mu[m] = self.sp_constants["c_over"] if g_dict.get(m, 0.0) > 0 else 0.0
            m_prev = 0 if len(customer_nodes) == 1 else customer_nodes[-2]
            if w_dict.get(m, 0.0) > 0:
                sigma[m], rho[m], lam[(m_prev, m)] = self.sp_constants["c_wait"], 0.0, mu[m] + self.sp_constants["c_wait"]
            elif h_dict.get(m, 0.0) > 0:
                sigma[m], rho[m], lam[(m_prev, m)] = 0.0, mu[m] + self.sp_constants["c_idle"], -self.sp_constants["c_idle"]
            else:
                sigma[m], rho[m], lam[(m_prev, m)] = 0.0, 0.0, mu[m]
        
            for idx in range(len(customer_nodes) - 2, -1, -1):
                i, nxt = customer_nodes[idx], customer_nodes[idx + 1]
                prev = 0 if idx == 0 else customer_nodes[idx - 1]
                if w_dict.get(i, 0.0) > 0:
                    sigma[i], rho[i], lam[(prev, i)] = self.sp_constants["c_wait"], 0.0, lam[(i, nxt)] + self.sp_constants["c_wait"]
                elif h_dict.get(i, 0.0) > 0:
                    sigma[i], rho[i], lam[(prev, i)] = 0.0, lam[(i, nxt)] + self.sp_constants["c_idle"], -self.sp_constants["c_idle"]
                else:
                    sigma[i], rho[i], lam[(prev, i)] = 0.0, 0.0, lam[(i, nxt)]
        
        return {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma}
    

class RecourseFeasibilityCutGenerator(CutGenerator):
    def generate(self):
        cuts = []
        for sp in self.sub_problem.sub_problems:
            if sp.status != CST.INFEASIBLE:
                continue

            if hasattr(sp, 'infeasible_subtours') and sp.infeasible_subtours:
                for cycle_nodes in sp.infeasible_subtours:
                    var_names = [
                        sp.x_vars[(i, j)]
                        for i in cycle_nodes
                        for j in cycle_nodes
                        if i != j and (i, j) in sp.x_vars
                    ]
                    if var_names:
                        cuts.append(
                            FeasibilityCut(
                                vars=var_names, 
                                coefs=[1.0] * len(var_names),
                                rhs=len(cycle_nodes) - 1, 
                                sense=CST.LE,
                                name=f"SubtourFC_s{sp.scenario_id}",
                            )
                        )

            if hasattr(sp, 'infeasible_routes') and sp.infeasible_routes:
                var_names = [
                    sp.x_vars[(i, j)]
                    for route in sp.infeasible_routes
                    for (i, j) in route
                    if (i, j) in sp.x_vars
                ]
                if var_names:
                    cuts.append(
                        FeasibilityCut(
                            vars=var_names, 
                            coefs=[1.0] * len(var_names),
                            rhs=len(var_names) - 1, 
                            sense=CST.LE,
                            name=f"RecourseFC_s{sp.scenario_id}",
                        )
                    )
        return cuts


class RecourseOptimalityCutGenerator(CutGenerator):
    def generate(self):
        cuts = []
        theta_values = self.master_problem.get_estimator_values()
        
        for sp in self.sub_problem.sub_problems:
            if sp.status != CST.OPTIMAL:
                continue

            edges = sp._active_edges()
            routes = sp._extract_routes(edges)
            duals = sp.duals

            # Generate surgical node-disaggregated cuts per customer
            for route in routes:
                customer_nodes = tuple(v for (_, v) in route if v != sp.depot)
                if not customer_nodes:
                    continue

                for i in customer_nodes:
                    theta_var = f"theta_{sp.scenario_id}_{i}"
                    theta_val = theta_values.get(theta_var, 0.0)
                    Q_i = sp.node_costs.get(i, 0.0)

                    # Only emit the cut if it is active/violated at the current node level
                    if Q_i >= theta_val + 1e-4:
                        cuts.append(self._build_node_cut(sp, theta_var, i, route, customer_nodes, duals))
        return cuts
        
    # def _build_node_cut(self, sp: ClosedFormRecourse, theta_var: str, target_node: int, 
    #                     route: List[Tuple[int, int]], customer_nodes: Tuple[int, ...], duals: Dict[str, Any]) -> OptimalityCut:
    #     """
    #     Node-Disaggregated Analytical Benders Cut.

    #     Builds the exact linear supporting hyperplane of Q_i(x, t) at the current
    #     solution using the closed-form dual multipliers: lam_i weights EVERY possible
    #     incoming edge (k, target_node), not just the one active on the current route,
    #     and mu_i weights the depot-return edge. This is what makes the cut valid for
    #     ANY x (by weak duality against the node-i dual block), not just a repeat of
    #     the current route -- unlike a whole-route Big-M cut, which only forbids exact
    #     route repetition and gives up locality entirely.

    #     The cut is calibrated to be exactly tight at the current (x_bar, t_bar) by
    #     construction (Theta_i >= Q_i + sum coef_v * (v - v_bar)), so no separate
    #     additive Big-M slack term is needed.

    #     NOTE: this assumes lam[(pred, i)], mu[i], and G_i = rho[i] - sigma[i] are a
    #     dual-feasible point for node i's local dual block (see _compute_duals). That
    #     block-diagonal feasibility is what the earlier closed-form derivation relies
    #     on -- if the w/lateness extension in _compute_duals doesn't preserve it, this
    #     cut can still be invalid despite being tight at x_bar, so it's worth
    #     double-checking _compute_duals against the extended (h, w, g) primal model.
    #     """
    #     sp_constants = sp.sp_constants
    #     lam, mu, rho, sigma = duals["lam"], duals["mu"], duals["rho"], duals["sigma"]

    #     tau = sp.scenario_data["travel_times"]
    #     s = sp.scenario_data["service_times"]
    #     L = sp_constants["shift_time"]

    #     Q_i = sp.node_costs.get(target_node, 0.0)

    #     # lam is a single scalar per node, keyed by whichever edge currently realizes
    #     # it -- look up target_node's active predecessor on this route to fetch it.
    #     pred = next((u for (u, v) in route if v == target_node), sp.depot)
    #     lam_i = lam.get((pred, target_node), 0.0)
    #     mu_i = mu.get(target_node, 0.0)

    #     coef: Dict[str, float] = defaultdict(float)
    #     rhs_at_xbar = 0.0

    #     # --- Routing term: lam_i * sum_k (s_k + tau_{k,i}) x_{k,i}, over ALL k ---
    #     # Every candidate predecessor gets a coefficient, not just the active one --
    #     # this is the piece that makes the cut generalize beyond the current route.
    #     for (k, v), edge_var in sp.x_vars.items():
    #         if v != target_node:
    #             continue
    #         xk_i_bar = sp.complicating_var_values.get(edge_var, 0.0) or 0.0
    #         s_k = s[k] if k != sp.depot else 0.0
    #         edge_coef = lam_i * (s_k + tau[k][target_node])
    #         coef[edge_var] += edge_coef
    #         rhs_at_xbar += edge_coef * xk_i_bar

    #     # --- Depot-return term: mu_i * (s_i + tau_{i,0} - L) x_{i,0} ---
    #     depot_var = sp.x_vars.get((target_node, sp.depot))
    #     if depot_var is not None:
    #         xi0_bar = sp.complicating_var_values.get(depot_var, 0.0) or 0.0
    #         depot_coef = mu_i * (s[target_node] + tau[target_node][sp.depot] - L)
    #         coef[depot_var] += depot_coef
    #         rhs_at_xbar += depot_coef * xi0_bar

    #     # --- t_i sensitivity term ---
    #     t_var_name = sp.t_vars[target_node]
    #     t_bar_i = sp.complicating_var_values[t_var_name]
    #     G_i = rho.get(target_node, 0.0) - sigma.get(target_node, 0.0)
    #     if G_i != 0.0:
    #         coef[t_var_name] += G_i
    #         rhs_at_xbar += G_i * t_bar_i

    #     # Calibrate the constant so the cut is exactly tight at the current point.
    #     const = Q_i - rhs_at_xbar

    #     vars_ = [theta_var] + list(coef.keys())
    #     coefs_ = [1.0] + [-coef[v] for v in coef]

    #     return OptimalityCut(
    #         vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
    #         name=f"NodeGradientOC_s{sp.scenario_id}_n{target_node}",
    #     )
    def _build_node_cut(self, sp: ClosedFormRecourse, theta_var: str, target_node: int, 
                        route: List[Tuple[int, int]], customer_nodes: Tuple[int, ...], duals: Dict[str, Any]) -> OptimalityCut:
        """
        Corrected Node-Disaggregated Combinatorial Gradient Cut.
        Restores the Logic-Based Big-M to ensure the continuous gradient on t_i 
        safely deactivates if the upstream routing topology is altered.
        """
        sp_constants = sp.sp_constants
        rho = duals["rho"]     
        sigma = duals["sigma"] 

        T_LO = 0.0
        T_HI = sp_constants["shift_time"]
        L_omega = 0.0  

        coef: Dict[str, float] = defaultdict(float)
        
        # 1. Isolate the base cost to the specific target customer node
        Q_i = sp.node_costs.get(target_node, 0.0)
        
        # 2. Continuous Gradient for Schedule (t_i)
        t_var_name = sp.t_vars[target_node]
        t_bar_i = sp.complicating_var_values[t_var_name]
        
        # G_i is the exact continuous subgradient for the appointment time
        G_i = rho.get(target_node, 0.0) - sigma.get(target_node, 0.0)
        
        grad_const = 0.0
        delta_max_i = 0.0
        if G_i != 0.0:
            coef[t_var_name] += G_i
            grad_const -= G_i * t_bar_i
            # Calculate max possible upward swing to calibrate the Big-M safely
            delta_max_i += G_i * (T_HI - t_bar_i) if G_i > 0 else G_i * (T_LO - t_bar_i)

        const = Q_i + grad_const

        # 3. Logic-Based Route Big-M
        # If ANY edge in the current route breaks, the cumulative arrival time a_i changes,
        # which invalidates the local continuous gradient. 
        # We subtract M_i for every broken edge to safely push the cut <= 0 (deactivating it).
        M_i = Q_i - L_omega + delta_max_i
        
        for (u, v) in route:
            var_name = sp.x_vars.get((u, v))
            if var_name is None:
                continue
            coef[var_name] += M_i
            const -= M_i

        # Format for BendersLib: sum(coefs * vars) >= const
        vars_ = [theta_var] + list(coef.keys())
        coefs_ = [1.0] + [-coef[v] for v in coef]

        return OptimalityCut(
            vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
            name=f"NodeGradientOC_s{sp.scenario_id}_n{target_node}",
        )

class OptimizedBenders:

    @staticmethod
    def solve(data: Data):
        print("\n" + "="*60)
        print(" INITIALIZING OPTIMIZED BENDERS ")
        print("="*60)

        master_model, x_vars, t_vars, m_hat = OptimizedBenders._create_master_model(data)

        complicating_vars =   [x_vars[i,j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i!=j] \
                            + [t_vars[i].VarName for i in range(1, data.num_customers+1)]

        mp = MasterProblem(Gurobi(master_model))

        # CONVERTED TO NODE-DISAGGREGATED ESTIMATORS
        theta_vars = []
        probs = []
        for s in data.scenarios:
            for i in range(1, data.num_customers + 1):
                theta_vars.append(f"theta_{s['scenario_id']}_{i}")
                probs.append(s["probability"])
                
        mp.add_estimators(estimators=theta_vars, prob=probs, lb=0) 

        sp_constants = {
            "c_idle": data.c_idle,
            "c_wait": data.c_wait,
            "c_over": data.c_over,
            "shift_time": data.shift_time,
            "max_overtime": data.max_overtime,
            "time_windows": data.time_windows,
        }

        sp = [
            ClosedFormRecourse(
                scenario_id=s['scenario_id'], 
                scenario_data=s, 
                complicating_vars=complicating_vars,
                sp_constants=sp_constants,
                x_vars={(i, j): x_vars[i,j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i!=j},
                t_vars={i: t_vars[i].VarName for i in range(1, data.num_customers+1)}
                )
                for s in data.scenarios
        ]

        params = BendersParams(tol_abs=1.0, 
                               tol_rel=1e-4, 
                               use_bnc=True,
                               parallel_sub=True,
                               multi_feas_cut=True,
                               multi_opti_cut=True,
                               log_level="DEBUG"
                               )

        BendersLibSolver = LogicBasedBenders(master_problem=mp, 
                                             sub_problem=SubProblems(sub_problems=sp, prob=probs), 
                                             optimality_cut=RecourseOptimalityCutGenerator, 
                                             feasibility_cut=RecourseFeasibilityCutGenerator,
                                             complicating_vars=complicating_vars,
                                             params=params)
        
        edge_vars = {(i, j): x_vars[i, j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i != j}

        start_time = time.time()
        history_tracker = HistoryTracker(start_time=start_time)
        BendersLibSolver.register(history_tracker)
        BendersLibSolver.solve()
        runtime = time.time() - start_time

        history_data = history_tracker.history
        
        if not history_data:
            result_obj = getattr(BendersLibSolver, 'result', None)
            lb_list = getattr(result_obj, 'lb_list', []) if result_obj else []
            ub_list = getattr(result_obj, 'ub_list', []) if result_obj else []
            if lb_list and ub_list and len(lb_list) == len(ub_list):
                n = len(lb_list)
                for idx, (lb, ub) in enumerate(zip(lb_list, ub_list)):
                    gap = abs(ub - lb) / abs(ub) if ub not in (0, float('inf')) else 1.0
                    history_data.append({
                        "time": runtime * (idx + 1) / n,  
                        "lb": lb,
                        "ub": ub,
                        "gap": gap,
                    })

        res = {
            "upper_bound": float("inf"),
            "lower_bound": 0.0,
            "gap": 1.0,
            "runtime": getattr(master_model, "Runtime", 0.0), 
            "nodes": getattr(master_model, "NodeCount", 0),
            "history": history_data
        }

        if master_model.Status in [GRB.OPTIMAL, GRB.TIME_LIMIT]:
            res["upper_bound"] = master_model.ObjVal
            res["lower_bound"] = master_model.ObjBound
            if master_model.ObjVal > 0:
                res["gap"] = max(0.0, (master_model.ObjVal - master_model.ObjBound) / master_model.ObjVal)

            print("\n" + "=" * 60)
            print(" BENDERS OPTIMAL SOLUTION FOUND ")
            print("=" * 60)
            print(f"Total Expected Cost: {master_model.ObjVal:.2f}\n")
    
            print("--- Active Routes ---")
            active_edges = [(i, j) for (i, j), var in x_vars.items() if var.X > 0.5]
            for i, j in active_edges:
                print(f"Route Edge: ({i} -> {j})")
    
            print("\n--- Appointment Times ---")
            for i, var in t_vars.items():
                print(f"Customer {i} Scheduled Time: {var.X:.2f}")
    
            # print("\n--- Expected Recourse Costs (Theta) ---")
            # for s in data.scenarios:
            #     for i in range(1, data.num_customers + 1):
            #         theta_var = master_model.getVarByName(f"theta_{s['scenario_id']}_{i}")
            #         if theta_var is not None and theta_var.X > 0.01:
            #             print(f"Scenario {s['scenario_id']} Customer {i} Local Recourse: {theta_var.X:.2f}")
    
        elif master_model.Status == GRB.INFEASIBLE:
            print("\nMaster model is INFEASIBLE. No solution found.")
        return res
        
        
    @staticmethod
    def _create_master_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict, float]:
        fleet_estimator = FleetSizeEstimator(data=data)
        lb, lu = fleet_estimator.calculate_bounds()
        m_hat  = fleet_estimator.evaluate_best_m(l_l=lb, l_u=lu)
        
        mp = Model("MasterModel")
        mp.Params.TimeLimit = 1800
        mp.Params.LazyConstraints = 1

        I: List[int] = list(range(1, data.num_customers+1))                           
        V: List[int] = [0] + I                                                        
        E: List[Tuple[int, int]] = [(i,j) for i in V for j in V if i!=j]              

        x_vars = mp.addVars(E, lb=0, ub=1, vtype=GRB.BINARY, name="x")                                 
        t_vars = mp.addVars(I, lb=0, ub=data.shift_time, vtype=GRB.CONTINUOUS, name="t")               
        
        mp.setObjective(
              gp.quicksum(data.hiring_cost * x_vars[i, 0] for i in I) 
            + gp.quicksum(data.distance_matrix[i][j] * x_vars[i,j] for (i,j) in E),
            sense=GRB.MINIMIZE
            )

        mp.addConstr(gp.quicksum(x_vars[0,i] for i in I) <= m_hat)                                      
        mp.addConstrs(gp.quicksum(x_vars[i,j] for i in V if i != j ) == 1 for j in I)                   
        mp.addConstrs(gp.quicksum(x_vars[i,j] - x_vars[j, i] for i in V if i != j ) == 0 for j in I)    
        mp.addConstr(gp.quicksum(x_vars[0,i] - x_vars[i,0] for i in I) == 0)                            

        y_vars = mp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="y")            

        lo = min(data.estimated_travel_times[0][i] for i in I )                 
        up = {i: data.shift_time - data.estimated_service_times[i] for i in I}  

        mp.addConstrs(y_vars[i, j] == x_vars[i, j] * (data.estimated_service_times[i] + data.estimated_travel_times[i][j]) for (i, j) in E if i!=0 and j!=0)
        mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * (lo - up[i]) for (i,j) in E if i!= 0 and j!= 0)
        mp.addConstrs(y_vars[i, j] <= x_vars[i, j] * (up[j] - lo) for (i,j) in E if i!= 0 and j!= 0)
        mp.addConstrs(y_vars[i, j] <= t_vars[j] - t_vars[i] - (lo - up[i]) + x_vars[i, j] * (lo - up[i]) for (i, j) in E if i!=0 and j!=0)
        mp.addConstrs(y_vars[i, j] >= t_vars[j] - t_vars[i] - (up[j] - lo) + x_vars[i, j] * (up[j] - lo) for (i, j) in E if i!=0 and j!=0)

        mp.addConstrs(t_vars[i] + data.estimated_service_times[i] + gp.quicksum(data.estimated_travel_times[i][j] * x_vars[i, j] for j in V if j!=i) <= data.shift_time for i in I)

        mp.update() 
        return mp, x_vars, t_vars, m_hat

