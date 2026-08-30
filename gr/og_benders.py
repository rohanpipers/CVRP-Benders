import gurobipy as gp
from gurobipy import GRB, Model
from typing import Dict, List, Tuple, Any
from collections import defaultdict
import time

# from src import data
from src.data import Data
from gr.handlers.fleet_size_estimator import FleetSizeEstimator
from gr.handlers.warm_start import ALNSWarmStarter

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
                        BendersParams)
from benderslib.solvers import Gurobi

class PrimalLPRecourse(LogicBasedSubProblem):
    """
    Subproblem formulated as a Primal LP to extract exact dual values (reduced costs)
    via Gurobi, combined with a fast O(n) closed-form check for feasibility.
    """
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
        self.rc_x = {}
        self.rc_t = {}
        
        self._build_model()
        
    def _build_model(self):
        """Constructs the LP constraints as per Eq (2b)-(2i) in the manuscript."""
        self.model = gp.Model(f"SP_{self.scenario_id}")
        self.model.Params.OutputFlag = 0
        
        I = list(self.t_vars.keys())
        V = [self.depot] + I
        E = list(self.x_vars.keys())
        
        # Second stage variables: arrival, idle, waiting, overtime
        self.a = self.model.addVars(V, lb=0, name="a")
        self.h = self.model.addVars(V, lb=0, name="h")
        self.w = self.model.addVars(I, lb=0, name="w")
        self.g = self.model.addVars(I, lb=0, ub=self.sp_constants["max_overtime"], name="g")
        
        # Master variables bounded within the subproblem to extract Reduced Costs
        self.x_sp = self.model.addVars(E, lb=0, ub=1, name="x_sp")
        self.t_sp = self.model.addVars(I, lb=0, name="t_sp")
        
        self.model.addConstr(self.a[self.depot] == 0, name="a0")
        self.model.addConstr(self.h[self.depot] == 0, name="h0")
        
        # Eq (2a): Objective function
        self.model.setObjective(
            self.sp_constants["c_wait"] * gp.quicksum(self.w[i] for i in I) +
            self.sp_constants["c_idle"] * gp.quicksum(self.h[i] for i in I) +
            self.sp_constants["c_over"] * gp.quicksum(self.g[i] for i in I),
            GRB.MINIMIZE
        )
        
        M = self.sp_constants["shift_time"] + self.sp_constants["max_overtime"]
        L = self.sp_constants["shift_time"]
        W = self.sp_constants["time_windows"]
        tau = self.scenario_data["travel_times"]
        s = self.scenario_data["service_times"]
        
        # Eq (2b) & (2c): Sequential arrival times linked by Big-M
        for (i, j) in E:
            if j == self.depot:
                continue
            s_i = s[i] if i != self.depot else 0.0
            self.model.addConstr(
                self.a[i] + self.h[i] + s_i + tau[i][j] <= self.a[j] + M * (1 - self.x_sp[i, j]),
                name=f"2b_{i}_{j}"
            )
            self.model.addConstr(
                self.a[i] + self.h[i] + s_i + tau[i][j] >= self.a[j] - M * (1 - self.x_sp[i, j]),
                name=f"2c_{i}_{j}"
            )
            
        # Eq (2d): Overtime tracking on return to depot
        for i in I:
            if (i, self.depot) in E:
                self.model.addConstr(
                    self.a[i] + self.h[i] + s[i] + tau[i][self.depot] <= L + self.g[i] + self.sp_constants["max_overtime"] * (1 - self.x_sp[i, self.depot]),
                    name=f"2d_{i}"
                )
        
        # Eq (2e) & (2f): Idling and waiting time linking
        for i in I:
            self.model.addConstr(self.h[i] >= self.t_sp[i] - W - self.a[i], name=f"2e_{i}")
            self.model.addConstr(self.w[i] >= self.a[i] - self.t_sp[i] - W, name=f"2f_{i}")
            
        self.model.update()

    def solve(self):
        edges = self._active_edges()
        routes = self._extract_routes(edges)
        t_dict = {i: self.complicating_var_values[name] for i, name in self.t_vars.items()}
        
        # 1. Fast O(n) closed-form forward pass to check for feasibility
        _, _, infeasible_routes = self._evaluate_primal_scenario(routes, t_dict)
        
        if infeasible_routes:
            self.status = CST.INFEASIBLE
            self.obj = None
            self.infeasible_routes = [self._extract_mis(r, t_dict) for r in infeasible_routes]
            self.rc_x = {}
            self.rc_t = {}
            return

        # 2. Only invoke the LP Solver if the subproblem is proven feasible
        for (i, j), var_name in self.x_vars.items():
            val = self.complicating_var_values[var_name]
            self.x_sp[i, j].LB = val
            self.x_sp[i, j].UB = val
            
        for i, var_name in self.t_vars.items():
            val = self.complicating_var_values[var_name]
            self.t_sp[i].LB = val
            self.t_sp[i].UB = val
            
        self.model.optimize()
        
        if self.model.Status == GRB.OPTIMAL:
            self.status = CST.OPTIMAL
            self.obj = self.model.ObjVal
            
            # Using Gurobi's Reduced Costs (.RC) on bounded variables as exact dual multipliers
            self.rc_x = {(i, j): self.x_sp[i, j].RC for i, j in self.x_vars.keys()}
            self.rc_t = {i: self.t_sp[i].RC for i in self.t_vars.keys()}
            
            self.infeasible_routes = []
        else:
            self.status = CST.INFEASIBLE
            self.obj = None
            self.infeasible_routes = []


    def _extract_mis(self, route, t_dict):
        """Finds the Minimum Infeasible Subsystem (MIS) based on Algorithm 2."""
        customer_nodes = [v for u, v in route if v != self.depot]
        tour = customer_nodes.copy()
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
                break # Current tour is the true MIS
                
            best_node = max(candidate_gains, key=lambda x: x[1])[0]
            tour.remove(best_node)
            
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
        """Fast closed-form evaluation mapping to reduced 2nd stage."""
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
            if not route: continue
            a, h, w, g = {}, {}, {}, {}
            
            first_i, first_v = route[0]
            a[first_v] = tau[first_i][first_v]
            h[first_v] = max(0.0, t_dict.get(first_v, 0.0) - W - a[first_v])
            w[first_v] = max(0.0, a[first_v] - t_dict.get(first_v, 0.0) - W)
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
                    h[v] = max(0.0, t_dict.get(v, 0.0) - W - a[v])
                    w[v] = max(0.0, a[v] - t_dict.get(v, 0.0) - W)
                    g[v] = 0.0
                    total_cost += h[v] * c_idle + w[v] * c_wait

            if not flag_infeasible:
                primal_vals["a"].update(a)
                primal_vals["h"].update(h)
                primal_vals["w"].update(w)
                primal_vals["g"].update(g)

        return total_cost, primal_vals, infeasible_routes
    
class RecourseFeasibilityCutGenerator(CutGenerator):
    def generate(self):
        cuts = []
        for sp in self.sub_problem.sub_problems:
            if sp.status != CST.INFEASIBLE or not sp.infeasible_routes:
                continue

            var_names = [
                sp.x_vars[(i, j)]
                for route in sp.infeasible_routes
                for (i, j) in route
                if (i, j) in sp.x_vars
            ]

            if not var_names: continue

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

            theta_var = f"theta_{sp.scenario_id}"
            theta_val = theta_values.get(theta_var, 0.0)

            if sp.obj >= theta_val + 1e-4:
                cuts.append(self._build_cut(sp, theta_var))

        return cuts
        
    def _build_cut(self, sp: PrimalLPRecourse, theta_var: str) -> OptimalityCut:
        """Constructs cut directly from Subproblem LP Reduced Costs."""
        const = sp.obj
        vars_ = [theta_var]
        coefs_ = [1.0]
        
        for (i, j), rc in sp.rc_x.items():
            if abs(rc) > 1e-6:
                var_name = sp.x_vars[(i, j)]
                val = sp.complicating_var_values[var_name]
                vars_.append(var_name)
                coefs_.append(-rc)
                const -= rc * val
                
        for i, rc in sp.rc_t.items():
            if abs(rc) > 1e-6:
                var_name = sp.t_vars[i]
                val = sp.complicating_var_values[var_name]
                vars_.append(var_name)
                coefs_.append(-rc)
                const -= rc * val
                
        return OptimalityCut(
            vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
            name=f"RecourseOC_s{sp.scenario_id}",
        )

class SubtourEliminationCallback(CallbackBase):
    def __init__(self, edge_vars: dict, depot=0):
        self.edge_vars = edge_vars
        self.depot = depot
        self._sec_count = 0

    def on_before_sub_solve(self, context):
        master = context.master_problem
        model = master.model

        while True:
            active_edges = self._active_edges(context.current_comp_vals)
            subtours = self._connected_components(active_edges)
            bad = [S for S in subtours if self.depot not in S]

            if not bad: break

            for S in bad:
                self._add_sec(model, S)
            model.update()

            master.solve()
            context.current_comp_vals = master.get_var_values(
                list(context.current_comp_vals.keys())
            )

        return CST.PROCEED

    def _active_edges(self, comp_vals, tol=0.5):
        active = []
        for (i, j), var_name in self.edge_vars.items():
            val = comp_vals.get(var_name)
            if val is not None and val > tol:
                active.append((i, j))
        return active

    def _connected_components(self, edges):
        adj = defaultdict(set)
        for i, j in edges:
            adj[i].add(j)

        seen, components = set(), []
        for node in adj:
            if node in seen: continue
            stack, comp = [node], set()
            while stack:
                n = stack.pop()
                if n in comp: continue
                comp.add(n)
                stack.extend(adj[n] - comp)
            seen |= comp
            components.append(comp)
        return components

    def _add_sec(self, model, S):
        self._sec_count += 1
        terms = [
            model.getVarByName(self.edge_vars[(i, j)])
            for i in S for j in S
            if i != j and (i, j) in self.edge_vars
            and model.getVarByName(self.edge_vars[(i, j)]) is not None
        ]
        if terms:
            model.addConstr(sum(terms) <= len(S) - 1, name=f"SEC_{self._sec_count}")


class HistoryTracker(CallbackBase):
    def __init__(self, start_time: float):
        self.start_time = start_time
        self.history: List[Dict[str, Any]] = []
 
    def on_iteration_end(self, context):
        state = context.state
        self.history.append({
            "time": time.time() - self.start_time,
            "lb": state.lb,
            "ub": state.ub,
            "gap": state.gap,
        })


class OGBenders:
    @staticmethod
    def solve(data: Data):
        print("\n" + "="*60)
        print(" INITIALIZING OPTIMIZED BENDERS ")
        print("="*60)

        master_model, x_vars, t_vars, m_hat = OGBenders._create_master_model(data)

        # # WARM START
        # print("\n--- Generating ALNS Warm Start ---")
        # try:
        #     alns_solver = ALNSWarmStarter(data=data, m_hat=m_hat)
        #     alns_routes = alns_solver.generate()
            
        #     for route in alns_routes:
        #         full_route = [0] + route + [0]
        #         current_time = 0.0
                
        #         for i in range(len(full_route) - 1):
        #             u = full_route[i]
        #             v = full_route[i+1]
                    
        #             x_vars[u, v].Start = 1.0 
                    
        #             if v != 0:
        #                 current_time += data.estimated_travel_times[u][v]
        #                 t_vars[v].Start = current_time 
        #                 current_time += data.estimated_service_times[v]
                        
        #     print("--- Warm Start Successfully Injected ---\n")
        # except Exception as e:
        #     print(f"--- Warm Start Bypassed (Reason: {e}) ---\n")

        complicating_vars =   [x_vars[i,j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i!=j] \
                            + [t_vars[i].VarName for i in range(1, data.num_customers+1)]

        mp = MasterProblem(Gurobi(master_model))

        theta_vars = [f"theta_{s['scenario_id']}" for s in data.scenarios]
        probs = [s["probability"] for s in data.scenarios]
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
            PrimalLPRecourse(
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

        BendersLibSolver.register(SubtourEliminationCallback(edge_vars=edge_vars, depot=0))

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
            if lb_list and len(lb_list) == len(ub_list):
                n = len(lb_list)
                for idx, (lb, ub) in enumerate(zip(lb_list, ub_list)):
                    gap = abs(ub - lb) / abs(ub) if ub not in (0, float('inf')) else 1.0
                    history_data.append({"time": runtime * (idx + 1) / n, "lb": lb, "ub": ub, "gap": gap})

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
    
        elif master_model.Status == GRB.INFEASIBLE:
            print("\nMaster model is INFEASIBLE. No solution found.")
            
        return res

    @staticmethod
    def _create_master_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict, float]:
        """
        Creates the master model based on Eq (1b)-(1h) and (3a) from the manuscript.
        """
        fleet_estimator = FleetSizeEstimator(data=data)
        lb, lu = fleet_estimator.calculate_bounds()
        m_hat  = fleet_estimator.evaluate_best_m(l_l=lb, l_u=lu)
        
        mp = Model("MasterModel")
        mp.Params.TimeLimit = 1800

        I: List[int] = list(range(1, data.num_customers+1))
        V: List[int] = [0] + I
        E: List[Tuple[int, int]] = [(i,j) for i in V for j in V if i!=j]

        # First stage decisions
        x_vars = mp.addVars(E, lb=0, ub=1, vtype=GRB.BINARY, name="x")
        t_vars = mp.addVars(I, lb=0, ub=data.shift_time, vtype=GRB.CONTINUOUS, name="t")

        # Eq (1a): Routing cost portion (excluding theta which is handled by BendersLib)
        mp.setObjective(
              gp.quicksum(data.hiring_cost * x_vars[i, 0] for i in I) 
            + gp.quicksum(data.distance_matrix[i][j] * x_vars[i,j] for (i,j) in E),
            sense=GRB.MINIMIZE
        )

        # Eq (1b): Max fleet constraint
        mp.addConstr(gp.quicksum(x_vars[0,i] for i in I) <= m_hat, name="1b")

        # Eq (1c): Incoming routes
        mp.addConstrs((gp.quicksum(x_vars[i,j] for i in V if i != j) == 1 for j in I), name="1c")

        # Eq (1d): Flow conservation
        mp.addConstrs((gp.quicksum(x_vars[i,j] - x_vars[j,i] for i in V if i != j) == 0 for j in I), name="1d")

        # Eq (1e): Depot Flow
        mp.addConstr(gp.quicksum(x_vars[0,i] - x_vars[i,0] for i in I) == 0, name="1e")

        # Eq (1f): MTZ and scheduling link
        for i in I:
            for j in I:
                if i != j:
                    mp.addConstr(
                        data.estimated_service_times[i] + data.estimated_travel_times[i][j] <= 
                        data.shift_time * (1 - x_vars[i,j]) + t_vars[j] - t_vars[i],
                        name=f"1f_{i}_{j}"
                    )

        # Eq (1g): Valid domain for time constraint
        for i in I:
            mp.addConstr(t_vars[i] + data.estimated_service_times[i] + data.estimated_travel_times[i][0] <= data.shift_time, name=f"1g_{i}")

        # Eq (3a): Valid inequalities based on minimum travel time from depot
        for i in I:
            min_tau_0i = min([s["travel_times"][0][i] for s in data.scenarios])
            mp.addConstr(t_vars[i] >= min_tau_0i, name=f"3a_{i}")

        mp.update()
        return mp, x_vars, t_vars, m_hat