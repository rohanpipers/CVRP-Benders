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
        self.scenario_id = scenario_id      # scenario number: ID
        self.scenario_data = scenario_data  # scenario specific data: probability, service_times, travel_times
        self.depot = 0
        self.x_vars = x_vars
        self.t_vars = t_vars
        self.sp_constants = sp_constants    # parameters of subproblem: c_idle, c_wait, c_over, shift_time, max_overtime, time_windows

        # Constructors initialization returned in solve()
        self.infeasible_routes = []
        self.duals = {}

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
            # # Format nodes [1, 2, 3] into edges [(1, 2), (2, 3), (3, 1)]
            # for cycle in subtours:
            #     cycle_edges = [(cycle[k], cycle[(k + 1) % len(cycle)]) for k in range(len(cycle))]
            #     self.infeasible_routes.append(cycle_edges)
                
            # Short-circuit: Return immediately so RecourseFeasibilityCutGenerator can make the cut
            return

        routes = self._extract_routes(edges)

        t_dict = {i: self.complicating_var_values[name] for i, name in self.t_vars.items()}

        total_cost, primal_vals, infeasible_routes = self._evaluate_primal_scenario(routes, t_dict)

        if infeasible_routes:
            self.status = CST.INFEASIBLE
            self.obj = None
            self.var_values = {}
            self.infeasible_routes = infeasible_routes
            # self.infeasible_routes = [self._extract_mis(r, t_dict) for r in infeasible_routes]
        else:
            self.status = CST.OPTIMAL
            self.obj = total_cost
            self.var_values = {}
            self.duals = self._compute_duals(routes, primal_vals)


    # ---- MIS Extraction (Algorithm 2) -----------------------------------------------------
    def _extract_mis(self, route, t_dict):
        """Finds the Minimum Infeasible Subsystem (MIS) based on Algorithm 2[cite: 1]."""
        customer_nodes = [v for u, v in route if v != self.depot]
        tour = customer_nodes.copy()
        i = 1
        while True:
            mis_tour = tour.copy()
            candidate_gains = []
            print(f"MIS Iteration {i}")
            for node in tour:
                aux_nodes = [n for n in tour if n != node]
                if not aux_nodes:
                    continue
                    
                aux_route = self._nodes_to_route(aux_nodes)
                _, aux_primal, aux_inf = self._evaluate_primal_scenario([aux_route], t_dict)
                
                if aux_inf:
                    # Gain is calculated by the amount of overtime reduced[cite: 1]
                    _, orig_primal, _ = self._evaluate_primal_scenario([self._nodes_to_route(tour)], t_dict)
                    gain = sum(orig_primal["g"].values()) - sum(aux_primal["g"].values())
                    candidate_gains.append((node, gain))
                    
            if not candidate_gains:
                break # Current tour is the true MIS[cite: 1]
                
            best_node = max(candidate_gains, key=lambda x: x[1])[0]
            tour.remove(best_node)
            i = i + 1
            
        return self._nodes_to_route(mis_tour)


    def _nodes_to_route(self, nodes):
        """Rebuilds depot-connected edges from a list of nodes."""
        if not nodes: return []
        edges = [(self.depot, nodes[0])]
        for i in range(len(nodes)-1):
            edges.append((nodes[i], nodes[i+1]))
        edges.append((nodes[-1], self.depot))
        return edges


    # ---- helpers -----------------------------------------------------
    def _active_edges(self, tol=0.5):
        edges = []
        for (i, j), var_name in self.x_vars.items():
            val = self.complicating_var_values[var_name]
            if val is not None and val > tol:
                edges.append((i, j))

        return edges

        
    def _extract_routes(self, edges):
        """Trace each cycle starting from a depot out-edge back to the depot."""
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


    # ---- primal recourse calculation -----------------------------------------------------
    def _evaluate_primal_scenario(self, routes: List[List[Tuple[int, int]]], t_dict: Dict[int, float]):
        tau = self.scenario_data["travel_times"]    # travel times for each edge in this scenario
        s = self.scenario_data["service_times"]     # service times for each customer in this scenario

        # PARAMETERS OF THE SUBPROBLEM
        c_idle = self.sp_constants["c_idle"]
        c_wait = self.sp_constants["c_wait"]
        c_over = self.sp_constants["c_over"]
        W = self.sp_constants["time_windows"]
        L = self.sp_constants["shift_time"]
        max_overtime = self.sp_constants["max_overtime"]

        # VARIABLES
        total_cost = 0.0
        primal_vals = {"a": {}, "h": {}, "w": {}, "g": {}}
        infeasible_routes = []

        for route in routes:
            flag_infeasible = False
            if not route:
                continue
            a, h, w, g = {}, {}, {}, {}
            
            first_i, first_v = route[0]     # first_i is always the depot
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
    

    # # ---- dual recourse calculation -----------------------------------------------------
    # def _compute_duals(self, routes: List[List[Tuple[int, int]]], primal_vals: Dict[str, Dict[int, float]]):
    #     h_dict, w_dict, g_dict = primal_vals["h"], primal_vals["w"], primal_vals["g"]
    #     lam, mu, rho, sigma = {}, {}, {}, {}
        
    #     for path in routes:
    #         customer_nodes = [u for (u, v) in path if u != self.depot]
    #         if not customer_nodes:
    #             continue
        
    #         m = customer_nodes[-1]
    #         mu[m] = self.sp_constants["c_over"] if g_dict.get(m, 0.0) > 0 else 0.0
    #         m_prev = 0 if len(customer_nodes) == 1 else customer_nodes[-2]
    #         if w_dict.get(m, 0.0) > 0:
    #             sigma[m], rho[m], lam[(m_prev, m)] = self.sp_constants["c_wait"], 0.0, mu[m] + self.sp_constants["c_wait"]
    #         elif h_dict.get(m, 0.0) > 0:
    #             sigma[m], rho[m], lam[(m_prev, m)] = 0.0, mu[m] + self.sp_constants["c_idle"], -self.sp_constants["c_idle"]
    #         else:
    #             sigma[m], rho[m], lam[(m_prev, m)] = 0.0, 0.0, mu[m]
        
    #         for idx in range(len(customer_nodes) - 2, -1, -1):
    #             i, nxt = customer_nodes[idx], customer_nodes[idx + 1]
    #             prev = 0 if idx == 0 else customer_nodes[idx - 1]
    #             if w_dict.get(i, 0.0) > 0:
    #                 sigma[i], rho[i], lam[(prev, i)] = self.sp_constants["c_wait"], 0.0, lam[(i, nxt)] + self.sp_constants["c_wait"]
    #             elif h_dict.get(i, 0.0) > 0:
    #                 sigma[i], rho[i], lam[(prev, i)] = 0.0, lam[(i, nxt)] + self.sp_constants["c_idle"], -self.sp_constants["c_idle"]
    #             else:
    #                 sigma[i], rho[i], lam[(prev, i)] = 0.0, 0.0, lam[(i, nxt)]
        
    #     return {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma}
    
    # ---- dual recourse calculation -----------------------------------------------------
    def _compute_duals(self, routes: List[List[Tuple[int, int]]], primal_vals: Dict[str, Dict[int, float]]):
        h_dict, w_dict, g_dict = primal_vals["h"], primal_vals["w"], primal_vals["g"]
        lam, mu, rho, sigma, beta = {}, {}, {}, {}, {}
        
        for path in routes:
            customer_nodes = [u for (u, v) in path if u != self.depot]
            if not customer_nodes:
                continue
            
            # Initialize all dual variables to 0 for this route's nodes
            for node in customer_nodes:
                lam[node] = 0.0
                mu[node] = 0.0
                rho[node] = 0.0
                sigma[node] = 0.0
                beta[node] = 0.0
        
            # 1. Last node initialization (calculating mu, rho, and initial MC)
            last_node = customer_nodes[-1]
            if g_dict.get(last_node, 0.0) > 0:
                mu[last_node] = self.sp_constants["c_over"]
                rho[last_node] = 0.0
                MC = self.sp_constants["c_over"]
            else: # Matches g_{i_n} == 0
                mu[last_node] = 0.0
                rho[last_node] = 0.0
                MC = 0.0
        
            # 2. Backward loop for ALL nodes (m = n down to 1)
            for idx in range(len(customer_nodes) - 1, -1, -1):
                i = customer_nodes[idx]
                
                if h_dict.get(i, 0.0) > 0:
                    sigma[i] = MC
                    beta[i] = 0.0
                    lam[i] = 0.0
                    MC = 0.0  # Vehicle is early. Idle time constraint is tight.
                
                elif w_dict.get(i, 0.0) > 0:
                    sigma[i] = 0.0
                    beta[i] = 0.0
                    lam[i] = MC
                    # Note: Kept identical to 'else' as per your active pseudo-code. 
                    # If you ever uncomment the c_wait logic, you would update beta[i] and lam[i] here.
                    MC = lam[i]  # Vehicle is late. Wait time constraint is tight.
                
                else:
                    sigma[i] = 0.0
                    beta[i] = 0.0
                    lam[i] = MC
                    MC = lam[i]  # Vehicle is exactly on time.
        
        return {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma, "beta": beta}
    

class RecourseFeasibilityCutGenerator(CutGenerator):
    def generate(self):
        cuts = []
        for sp in self.sub_problem.sub_problems:
            if sp.status != CST.INFEASIBLE:
                continue

            if hasattr(sp, 'infeasible_subtours') and sp.infeasible_subtours:
                for cycle_nodes in sp.infeasible_subtours:
                    
                    # Generate all possible directed edges between these nodes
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
                                rhs=len(cycle_nodes) - 1, # DFJ RHS is |S| - 1
                                sense=CST.LE,
                                name=f"SubtourFC_s{sp.scenario_id}",
                            )
                        )

            # -----------------------------------------------------------
            # TYPE 2: SHIFT LIMIT / OVERTIME CUTS (Specific path)
            # -----------------------------------------------------------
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
            # var_names = [
            #     sp.x_vars[(i, j)]
            #     for route in sp.infeasible_routes
            #     for (i, j) in route
            #     if (i, j) in sp.x_vars
            # ]

            # if not var_names:
            #     continue

            # cuts.append(
            #     FeasibilityCut(
            #         vars=var_names, 
            #         coefs=[1.0] * len(var_names),
            #         rhs=len(var_names) - 1, 
            #         sense=CST.LE,
            #         name=f"RecourseFC_s{sp.scenario_id}",
            #     )
            # )
        return cuts



class RecourseOptimalityCutGenerator(CutGenerator):
    def generate(self):
        cuts = []
        theta_values = self.master_problem.get_estimator_values()
        # print(f"Current theta values: {theta_values}")
        for sp in self.sub_problem.sub_problems:
            if sp.status != CST.OPTIMAL:
                continue

            theta_var = f"theta_{sp.scenario_id}"
            theta_val = theta_values.get(theta_var, 0.0)
            duals = sp.duals

            # print(f"Scenario {sp.scenario_id}: theta_var = {theta_var}, theta_val = {theta_val}, duals = {duals}")

            obj = sp.obj

            if obj >= theta_val + 1e-4:
                cuts.append(self._build_cut(sp, theta_var, duals))

        # print(cuts)
        return cuts
        


    # def _build_cut(self, sp: ClosedFormRecourse, theta_var: str, duals: Dict[str, Any]) -> OptimalityCut:
    #     sp_constants = sp.sp_constants
    #     tau = sp.scenario_data["travel_times"]
    #     s = sp.scenario_data["service_times"]
    #     lam, mu, rho, sigma = (duals["lam"], duals["mu"], duals["rho"], duals["sigma"])
    #     depot_end_idx = len(sp.t_vars) + 1
    #     M = sp_constants["shift_time"] + sp_constants["max_overtime"]
    #     W = sp_constants["time_windows"]
        
    #     coef: Dict[str, float] = defaultdict(float)
    #     const = 0.0
        
    #     # Term 1: lifted over the FULL arc set A -- every possible (i,j) into
    #     # every customer j -- not just the arcs of the realized tour. lambda_j
    #     # is a property of node j, valid regardless of which predecessor the
    #     # master eventually selects.
    #     for (i, j), var_name in sp.x_vars.items():
    #         if j == sp.depot:
    #             continue  # return legs priced separately by term 2
    #         s_i = s[i] if i != sp.depot else 0.0
    #         lam_j = lam.get(j, 0.0)
    #         const += lam_j * (s_i + tau[i][j]) - M * abs(lam_j)
    #         coef[var_name] += M * abs(lam_j)
        
    #     # Term 2: overtime/return-leg lift over ALL customers i. gamma_i (mu
    #     # here) is zero for every non-terminal customer by construction, so
    #     # iterating mu's entries directly is exact and equivalent to iterating
    #     # every tour's terminal node.
    #     for i, mu_i in mu.items():
    #         const += mu_i * (s[i] + tau[i][sp.depot] - sp_constants["shift_time"])
    #         const -= sp_constants["max_overtime"] * mu_i
    #         return_arc = (i, sp.depot)
    #         if return_arc in sp.x_vars:
    #             coef[sp.x_vars[return_arc]] += sp_constants["max_overtime"] * mu_i
        
    #     # Term 3: appointment-time terms, over every customer with a rho/sigma.
    #     for i in set(rho) | set(sigma):
    #         rho_i, sigma_i = rho.get(i, 0.0), sigma.get(i, 0.0)
    #         const -= rho_i * W + sigma_i * W
    #         if i in sp.t_vars:
    #             coef[sp.t_vars[i]] += rho_i - sigma_i
        
    #     vars_ = [theta_var] + list(coef.keys())
    #     coefs_ = [1.0] + [-coef[v] for v in coef]
        
    #     return OptimalityCut(
    #         vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
    #         name=f"RecourseOC_s{sp.scenario_id}",
    #     )
    
    # def _build_cut(self, sp: ClosedFormRecourse, theta_var: str, duals: Dict[str, Any]) -> OptimalityCut:
    #     sp_constants = sp.sp_constants
    #     tau = sp.scenario_data["travel_times"]
    #     s = sp.scenario_data["service_times"]
    #     lam, mu, rho, sigma = duals["lam"], duals["mu"], duals["rho"], duals["sigma"]
    #     W = sp_constants["time_windows"]
        
    #     coef: Dict[str, float] = defaultdict(float)
    #     const = 0.0
        
    #     # Term 1: Arrival times (Exact Linearization via x_{ij})
    #     # Directly attaching the dual cost to the routing variable eliminates the need for Big-M.
    #     for (i, j), var_name in sp.x_vars.items():
    #         if j == sp.depot:
    #             continue
    #         s_i = s[i] if i != sp.depot else 0.0
    #         lam_ij = lam.get((i,j), 0.0)
    #         if lam_ij != 0:
    #             coef[var_name] += lam_ij * (s_i + tau[i][j])
        
    #     # Term 2: Overtime (Exact Linearization via return arcs)
    #     # Overtime is strictly bound to the final leg returning to the depot.
    #     for i, mu_i in mu.items():
    #         if mu_i != 0:
    #             return_arc = (i, sp.depot)
    #             if return_arc in sp.x_vars:
    #                 coef[sp.x_vars[return_arc]] += mu_i * (s[i] + tau[i][sp.depot] - sp_constants["shift_time"])
        
    #     # Term 3: Appointment times (t_i) and time windows (W)
    #     for i in set(rho) | set(sigma):
    #         rho_i, sigma_i = rho.get(i, 0.0), sigma.get(i, 0.0)
    #         if rho_i != 0 or sigma_i != 0:
    #             const -= (rho_i + sigma_i) * W
    #             if i in sp.t_vars:
    #                 coef[sp.t_vars[i]] += rho_i - sigma_i
        
    #     vars_ = [theta_var] + list(coef.keys())
    #     coefs_ = [1.0] + [-coef[v] for v in coef]
        
    #     return OptimalityCut(
    #         vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
    #         name=f"RecourseOC_s{sp.scenario_id}",
    #     )


    # def _build_cut(self, sp: ClosedFormRecourse, theta_var: str, duals: Dict[str, Any]) -> OptimalityCut:
    #     """
    #     Builds a Combinatorial Gradient Benders Cut.
    #     Combines the continuous subgradient for schedule t_i with a 
    #     logic-based Big-M penalty for route changes.
    #     """
    #     sp_constants = sp.sp_constants
    #     tau = sp.scenario_data["travel_times"]
    #     s = sp.scenario_data["service_times"]
        
    #     # Duals from the O(n) sweep (Danskin's Theorem)
    #     rho = duals["rho"]     # Dual for idle time (gradient goes up)
    #     sigma = duals["sigma"] # Dual for wait time (gradient goes down)
        
    #     Q_val = sp.obj # Q(x_bar, t_bar; omega)
        
    #     coef: Dict[str, float] = defaultdict(float)
    #     const = Q_val
        
    #     # ---------------------------------------------------------
    #     # 1. Continuous Gradient Calculation for t_i
    #     # ---------------------------------------------------------
    #     delta_max = 0.0
        
    #     for i, t_var_name in sp.t_vars.items():
    #         t_bar_i = sp.complicating_var_values[t_var_name]
            
    #         rho_i = rho.get(i, 0.0)
    #         sigma_i = sigma.get(i, 0.0)
            
    #         # Gradient G_i = rho_i - sigma_i
    #         G_i = rho_i - sigma_i
            
    #         if G_i != 0:
    #             coef[t_var_name] += G_i
    #             const -= G_i * t_bar_i
                
    #             # Calculate maximum possible deviation for Delta_max
    #             # T_min = shortest possible travel time from depot (FIXED: Iterating over range)
    #             T_min = min([tau[0][j] for j in range(len(tau[0])) if j != 0])
                
    #             # T_max = maximum shift time minus service time at node i
    #             # (FIXED: safely accessing s by index assuming it might be a list)
    #             s_i = s[i] if isinstance(s, dict) or i < len(s) else 0.0
    #             T_max = sp_constants["shift_time"] - s_i
                
    #             if G_i > 0:
    #                 delta_max += G_i * (T_max - t_bar_i)
    #             else:
    #                 delta_max += G_i * (T_min - t_bar_i)
                    
    #     # ---------------------------------------------------------
    #     # 2. Logic-Based Combinatorial Penalty for x_ij
    #     # ---------------------------------------------------------
    #     # We use L_omega = 0.0 as a safe global floor. For further optimization, 
    #     # this can be tightened using the OVP heuristic.
    #     L_omega = 0.0 
        
    #     # Calculate the tightest possible Big-M
    #     M_omega = Q_val - L_omega + delta_max
        
    #     active_edges = sp._active_edges()
    #     for (i, j) in active_edges:
    #         var_name = sp.x_vars[(i, j)]
    #         # We subtract M_omega * (1 - x_ij) in the inequality.
    #         # This expands to: const -= M_omega and LHS += M_omega * x_ij
    #         coef[var_name] += M_omega
    #         const -= M_omega
            
    #     # Format for BendersLib: sum(coefs * vars) >= const
    #     vars_ = [theta_var] + list(coef.keys())
    #     coefs_ = [1.0] + [-coef[v] for v in coef]
        
    #     return OptimalityCut(
    #         vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
    #         name=f"CombGradientOC_s{sp.scenario_id}",
    #     )

    def _build_cut(self, sp: ClosedFormRecourse, theta_var: str, duals: Dict[str, Any]) -> OptimalityCut:
        """
        Builds an exact Benders Optimality Cut based on the derived duals.
        """
        sp_constants = sp.sp_constants
        tau = sp.scenario_data["travel_times"]
        s = sp.scenario_data["service_times"]
        
        # Duals from the O(n) sweep calculation
        lam = duals["lam"]
        mu = duals["mu"]
        sigma = duals["sigma"]
        
        # Extract constants matching your formulation 
        # (Update the string keys below if your sp_constants dict uses different names)
        L = sp_constants.get("L", sp_constants.get("shift_time", 0.0))
        W = sp_constants.get("W", 0.0) 
        
        coef: Dict[str, float] = defaultdict(float)
        const = 0.0
        
        # 1. Edge Variables (x_{i,j}) 
        # Iterate over all defined master problem edges, not just active ones
        for (i, j), var_name in sp.x_vars.items():
            s_i = s.get(i, 0.0) if isinstance(s, dict) else (s[i] if i < len(s) else 0.0)
            
            if j != 0: 
                # Edges into a customer node j in I
                lam_j = lam.get(j, 0.0)
                if lam_j != 0:
                    coef[var_name] += lam_j * (s_i + tau[i][j])
            else: 
                # Edges returning to depot (j == 0)
                mu_i = mu.get(i, 0.0)
                if mu_i != 0:
                    coef[var_name] += mu_i * (s_i + tau[i][0] - L)

        # 2. Continuous Time Variables (t_i)
        for i, t_var_name in sp.t_vars.items():
            sigma_i = sigma.get(i, 0.0)
            if sigma_i != 0:
                coef[t_var_name] += sigma_i
                # The formula expands \sigma_i(t_i - W) into \sigma_i*t_i - \sigma_i*W
                const -= sigma_i * W  
                
        # Format for BendersLib: sum(coefs * vars) >= const
        # Formula: Theta >= sum(coef * var) + const
        # Arranged: Theta - sum(coef * var) >= const
        vars_ = [theta_var] + list(coef.keys())
        coefs_ = [1.0] + [-coef[v] for v in coef]
        
        return OptimalityCut(
            vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
            name=f"ExactBendersOC_s{sp.scenario_id}",
        )


    

class OptimizedBenders:

    @staticmethod
    def solve(data: Data):
        print("\n" + "="*60)
        print(" INITIALIZING OPTIMIZED BENDERS ")
        print("="*60)

        # MASTER MODEL INITIALIZATION
        master_model, x_vars, t_vars, m_hat = OptimizedBenders._create_master_model(data)


        # # ========================================================
        # # ALNS WARM START
        # # ========================================================
        # print("\n--- Generating ALNS Warm Start ---")
        # try:
        #     # Instantiate the new class
        #     alns_solver = ALNSWarmStarter(data=data, m_hat=m_hat)
        #     alns_routes = alns_solver.generate()
            
        #     for route in alns_routes:
        #         full_route = [0] + route + [0]
        #         current_time = 0.0
                
        #         for i in range(len(full_route) - 1):
        #             u = full_route[i]
        #             v = full_route[i+1]
                    
        #             x_vars[u, v].Start = 1.0 # Set routing variables
                    
        #             if v != 0:
        #                 current_time += data.estimated_travel_times[u][v]
        #                 t_vars[v].Start = current_time # Set schedule variables
        #                 current_time += data.estimated_service_times[v]
                        
        #     print("--- Warm Start Successfully Injected ---\n")
        # except Exception as e:
        #     print(f"--- Warm Start Bypassed (Reason: {e}) ---\n")
        # # ========================================================


        # List of 1st stage decision variable names that are used in the subproblems
        complicating_vars =   [x_vars[i,j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i!=j] \
                            + [t_vars[i].VarName for i in range(1, data.num_customers+1)]

        # BENDERSLIB INITIALIZATION
        mp = MasterProblem(Gurobi(master_model))

        # Recourse variables (theta) for each scenario
        theta_vars = [f"theta_{s['scenario_id']}" for s in data.scenarios]
        probs = [s["probability"] for s in data.scenarios]
        mp.add_estimators(estimators=theta_vars, prob=probs, lb=0) # add estimators for expected recourse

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

        # BENDERS PARAMETERS
        params = BendersParams(tol_abs=1.0, 
                               tol_rel=1e-4, 
                            #    iter_limit=5,
                               use_bnc=True,
                               parallel_sub=True,
                               multi_feas_cut=True,
                               multi_opti_cut=True,
                            #    time_limit=10,
                               log_level="DEBUG"
                               )

        BendersLibSolver = LogicBasedBenders(master_problem=mp, 
                                             sub_problem=SubProblems(sub_problems=sp, prob=probs), 
                                             optimality_cut=RecourseOptimalityCutGenerator, 
                                             feasibility_cut=RecourseFeasibilityCutGenerator,
                                             complicating_vars=complicating_vars,
                                             params=params)
        # print(mp.get_estimator_values())
        # BendersLibSolver.params.use_bnc = True  # Enable single-search-tree branch-and-check mode
        edge_vars = {(i, j): x_vars[i, j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i != j}

        # BendersLibSolver.register(SubtourEliminationCallback(edge_vars=edge_vars, depot=0))

        start_time = time.time()
        history_tracker = HistoryTracker(start_time=start_time)
        BendersLibSolver.register(history_tracker)
        BendersLibSolver.solve()
        runtime = time.time() - start_time

        history_data = history_tracker.history

        if not history_data:
            # Fallback: BendersResult always exposes lb_list/ub_list/obj_list
            # (indexed by iteration, no timestamps) even if the callback
            # somehow recorded nothing -- better than an empty history.
            result_obj = getattr(BendersLibSolver, 'result', None)
            lb_list = getattr(result_obj, 'lb_list', []) if result_obj else []
            ub_list = getattr(result_obj, 'ub_list', []) if result_obj else []
            if lb_list and ub_list and len(lb_list) == len(ub_list):
                print("[history] WARNING: on_iteration_end callback recorded "
                      "nothing; falling back to result.lb_list/ub_list "
                      "(iteration-indexed, no real timestamps -- x-axis will "
                      "be evenly spaced, not actual wall-clock time).")
                n = len(lb_list)
                for idx, (lb, ub) in enumerate(zip(lb_list, ub_list)):
                    gap = abs(ub - lb) / abs(ub) if ub not in (0, float('inf')) else 1.0
                    history_data.append({
                        "time": runtime * (idx + 1) / n,  # rough placeholder spacing
                        "lb": lb,
                        "ub": ub,
                        "gap": gap,
                    })
            else:
                print("[history] WARNING: no history recorded via callback, "
                      "and result has no usable lb_list/ub_list either.")
        else:
            print(f"[history] Recorded {len(history_data)} entries "
                  f"(sample: {history_data[0]})")


        res = {
            "upper_bound": float("inf"),
            "lower_bound": 0.0,
            "gap": 1.0,
            "runtime": getattr(master_model, "Runtime", 0.0), # Automatically grabs exact Gurobi solve time
            "nodes": getattr(master_model, "NodeCount", 0),
            "history": history_data
        }

        # Populate bounds if the model found a solution or hit the time limit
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
    
            print("\n--- Expected Recourse Costs (Theta) ---")
            # for key, item in mp.get_estimator_values().items():
            #     print(f"Scenario {key} Theta: {item}")
            for s in data.scenarios:
                s_id = s['scenario_id']
                theta_var = master_model.getVarByName(f"theta_{s_id}")
                if theta_var is not None:
                    print(f"Scenario {s_id} Theta: {theta_var.X:.2f}")

            # Extract distinct routes (subtours)
            routes = []
            starts = [edge for edge in active_edges if edge[0] == 0]
            for start_edge in starts:
                route = [0, start_edge[1]]
                current = start_edge[1]
                while current != 0:
                    next_edge = next((edge for edge in active_edges if edge[0] == current), None)
                    if next_edge:
                        current = next_edge[1]
                        route.append(current)
                    else:
                        break
                routes.append(route)
                print(f"Route: {' -> '.join(map(str, route))}")

            # CALCULATE SERVICE RELIABILITY
            # Because second-stage variables (like wait times) aren't in the Benders master model,
            # we calculate them by passing the final optimal routes and schedule back into the primal evaluator.
            
            # 1. Format inputs for the primal evaluator
            t_dict = {i: t_vars[i].X for i in range(1,data.num_customers+1)}
            # The evaluator expects a list of edge tuples, which we can get using the subproblem's helper
            edge_routes = sp[0]._extract_routes(active_edges)
            
            # 2. Calculate Expected Service Reliability
            total_expected_reliability = 0.0
            total_customers = data.num_customers

            for i, s in enumerate(data.scenarios):
                prob = s["probability"]
                
                # Re-evaluate the final routes for this specific scenario
                _, primal_vals, _ = sp[i]._evaluate_primal_scenario(edge_routes, t_dict)
                w_dict = primal_vals.get("w", {})
                
                # Count on-time customers for this scenario
                scenario_reliable_visits = 0
                for customer in range(1, total_customers + 1):
                    if w_dict.get(customer, 0.0) <= 1e-5:
                        scenario_reliable_visits += 1
                        
                # Add weighted reliability based on the scenario probability
                total_expected_reliability += prob * (scenario_reliable_visits / total_customers)

            res["service_reliability"] = total_expected_reliability
            print(f"\n--- System Metrics ---")
            print(f"System Service Reliability: {res['service_reliability'] * 100:.2f}%")
    
            # for s in data.scenarios:
            #     print(f"\n--- Scenario {s['scenario_id']} Recourse Details ---: Objective = {sp[s['scenario_id']].obj:.2f}")
    
            # for s in sp:
            #     print(f"\n--- Scenario {s.scenario_id} objective = {s.obj:.2f}, status = {s.status}, infeasible_routes = {s.infeasible_routes}")
            # print(mp.get_estimator_values())
            # for s_id, var in theta_vars.items():
            #     print(f"Scenario {s_id} Theta: {var.X:.2f}")
    
        elif master_model.Status == GRB.INFEASIBLE:
            print("\nMaster model is INFEASIBLE. No solution found.")
        return res
    
        
    @staticmethod
    def _create_master_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict, float]:
        """
        Creates the master model for the Benders decomposition
        without expected recourse in the objective function.
        The estimates will be added using the BendersLib framework.
        """

        # ESTIMATE FLEET SIZE
        fleet_estimator = FleetSizeEstimator(data=data)
        lb, lu = fleet_estimator.calculate_bounds()
        m_hat  = fleet_estimator.evaluate_best_m(l_l=lb, l_u=lu)
        
        # INITIALIZE MODEL
        mp = Model("MasterModel")
        mp.Params.TimeLimit = 1800
        mp.Params.LazyConstraints = 1

        # INDEX SETS
        I: List[int] = list(range(1, data.num_customers+1))                           # Index set for customers
        V: List[int] = [0] + I                                                        # Index set for Nodes
        E: List[Tuple[int, int]] = [(i,j) for i in V for j in V if i!=j]              # Index set for Edges

        # 1st STAGE DECISION VARIABLES
        x_vars = mp.addVars(E, lb=0, ub=1, vtype=GRB.BINARY, name="x")                                 # Routing variables x_ij forall (i,j) in E
        t_vars = mp.addVars(I, lb=0, ub=data.shift_time, vtype=GRB.CONTINUOUS, name="t")               # Appointment times variables t_i forall i in I
        

        # ADD MASTER OBJECTIVE FUNCTION
        mp.setObjective(
              gp.quicksum(data.hiring_cost * x_vars[i, 0] for i in I) 
            + gp.quicksum(data.distance_matrix[i][j] * x_vars[i,j] for (i,j) in E),
            sense=GRB.MINIMIZE
            )

        # ADD MASTER CONSTRAINTS
        mp.addConstr(gp.quicksum(x_vars[0,i] for i in I) <= m_hat)                                      # max fleet
        mp.addConstrs(gp.quicksum(x_vars[i,j] for i in V if i != j ) == 1 for j in I)                   # incoming routes
        mp.addConstrs(gp.quicksum(x_vars[i,j] - x_vars[j, i] for i in V if i != j ) == 0 for j in I)    # incoming routes = outgoing routes
        mp.addConstr(gp.quicksum(x_vars[0,i] - x_vars[i,0] for i in I) == 0)                            # outgoing fleet = incoming fleet

        # mp.addConstrs(t_vars[j] >= t_vars[i] + data.estimated_service_times[i] + data.estimated_travel_times[i][j] - data.shift_time*(1 - x_vars[i,j]) for i in I for j in I if i != j) # MTZ - 1
        # mp.addConstrs(t_vars[i] + data.estimated_travel_times[i][0] + data.estimated_service_times[i] <= data.shift_time for i in I) # MTZ - 2

        # for i in I:
        #     min_tau_0i = min([s["travel_times"][0][i] for s in data.scenarios])
        #     mp.addConstr(t_vars[i] >= min_tau_0i, name=f"valid_t_min_{i}")


        # McCORMICK ENVELOPES
        y_vars = mp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="y")             # y_ij = x_ij * (t_j - t_i)

        lo = min(data.estimated_travel_times[0][i] for i in I)                   # lower bound for customer i in I
        up = {i: data.shift_time - data.estimated_service_times[i] for i in I }  # upper bounds for customers i in I

        mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * min(s["service_times"][i] + s["travel_times"][i][j] for s in data.scenarios) for (i, j) in E  if i!=0 and j!=0)

        mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * (lo - up[i]) for (i,j) in E if i!= 0 and j!= 0)
        mp.addConstrs(y_vars[i, j] <= x_vars[i, j] * (up[j] - lo) for (i,j) in E if i!= 0 and j!= 0)
        mp.addConstrs(y_vars[i, j] <= t_vars[j] - t_vars[i] - (lo - up[i]) + x_vars[i, j] * (lo - up[i]) for (i, j) in E if i!=0 and j!=0)
        mp.addConstrs(y_vars[i, j] >= t_vars[j] - t_vars[i] - (up[j] - lo) + x_vars[i, j] * (up[j] - lo) for (i, j) in E if i!=0 and j!=0)

        mp.addConstrs(t_vars[i] + data.estimated_service_times[i] + gp.quicksum(data.estimated_travel_times[i][j] * x_vars[i, j] for j in V if j!=i) <= data.shift_time for i in I)

        mp.update() # Update the master problem Model instance to reflect the new variables and constraints

        return mp, x_vars, t_vars, m_hat
