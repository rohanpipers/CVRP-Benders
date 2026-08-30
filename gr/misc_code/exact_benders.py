import gurobipy as gp
from gurobipy import GRB, Model
from typing import Dict, List, Tuple, Any
from collections import defaultdict

from src import data
from src.data import Data
from gr.handlers.fleet_size_estimator import FleetSizeEstimator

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

class HybridRecourseSubProblem(LogicBasedSubProblem):
    """
    Implements a hybrid second-stage subproblem. It explicitly calculates
    the primal solution to quickly identify combinatorial infeasibilities (overtime routes),
    and solves the LP formulation to extract exact dual multipliers for optimality cuts.
    """
    def __init__(self, 
                 scenario_id: int,  
                 scenario_data: Dict[str, Any], 
                 complicating_vars: List[str],
                 x_vars: Dict[Tuple[int, int], str],
                 t_vars: Dict[int, str],
                 sp_constants: Dict[str, Any],
                 num_customers: int):
        super().__init__(complicating_vars=complicating_vars)
        self.scenario_id = scenario_id
        self.scenario_data = scenario_data
        self.depot = 0
        self.x_vars = x_vars
        self.t_vars = t_vars
        self.sp_constants = sp_constants
        self.num_customers = num_customers

        # Populated after solve()
        self.infeasible_routes = []
        self.duals = {}
        
        # Build LP model for dual extraction
        self.model = gp.Model(f"SP_Scenario_{self.scenario_id}")
        self.model.setParam('OutputFlag', 0)
        self._build_lp_model()

    def _build_lp_model(self):
        tau = self.scenario_data["travel_times"]
        s = self.scenario_data["service_times"]
        W = self.sp_constants["time_windows"]
        L = self.sp_constants["shift_time"]
        max_overtime = self.sp_constants["max_overtime"]
        c_idle = self.sp_constants["c_idle"]
        c_wait = self.sp_constants["c_wait"]
        c_over = self.sp_constants["c_over"]
        M = L + max_overtime

        V = [0] + list(range(1, self.num_customers + 1))
        I = list(range(1, self.num_customers + 1))

        self.a = self.model.addVars(V, lb=0, vtype=GRB.CONTINUOUS, name="a")
        self.h = self.model.addVars(V, lb=0, vtype=GRB.CONTINUOUS, name="h")
        self.w = self.model.addVars(I, lb=0, vtype=GRB.CONTINUOUS, name="w")
        self.g = self.model.addVars(I, lb=0, ub=max_overtime, vtype=GRB.CONTINUOUS, name="g")

        self.x_local = self.model.addVars(self.x_vars.keys(), lb=0, ub=1, vtype=GRB.CONTINUOUS, name="x_local")
        self.t_local = self.model.addVars(self.t_vars.keys(), lb=0, vtype=GRB.CONTINUOUS, name="t_local")

        # Constraints fixing local vars to master values to extract exact cut duals via their Pi attribute
        self.fix_x = self.model.addConstrs((self.x_local[i, j] == 0 for i, j in self.x_vars.keys()), name="fix_x")
        self.fix_t = self.model.addConstrs((self.t_local[i] == 0 for i in self.t_vars.keys()), name="fix_t")

        self.model.setObjective(
            gp.quicksum(c_wait * self.w[i] for i in I) +
            gp.quicksum(c_idle * self.h[i] for i in I) +
            gp.quicksum(c_over * self.g[i] for i in I),
            GRB.MINIMIZE
        )

        for i, j in self.x_vars.keys():
            if j != 0:
                s_i = s[i] if i != 0 else 0.0
                self.model.addConstr(self.a[i] + self.h[i] + s_i + tau[i][j] <= self.a[j] + M * (1 - self.x_local[i, j]), name=f"arr_le_{i}_{j}")
                self.model.addConstr(self.a[i] + self.h[i] + s_i + tau[i][j] >= self.a[j] - M * (1 - self.x_local[i, j]), name=f"arr_ge_{i}_{j}")

        for i in I:
            if (i, 0) in self.x_vars:
                self.model.addConstr(self.a[i] + self.h[i] + s[i] + tau[i][0] <= L + self.g[i] + max_overtime * (1 - self.x_local[i, 0]), name=f"overtime_{i}")

        for i in I:
            self.model.addConstr(self.h[i] >= self.t_local[i] - W - self.a[i], name=f"idle_{i}")
            self.model.addConstr(self.w[i] >= self.a[i] - self.t_local[i] - W, name=f"wait_{i}")

        self.model.addConstr(self.a[0] == 0, name="depot_a")
        self.model.addConstr(self.h[0] == 0, name="depot_h")

        self.model.update()

    def solve(self):
        edges = self._active_edges()
        routes = self._extract_routes(edges)
        t_dict = {i: self.complicating_var_values.get(name, 0.0) for i, name in self.t_vars.items()}

        total_cost, primal_vals, infeasible_routes = self._evaluate_primal_scenario(routes, t_dict)

        if infeasible_routes:
            self.status = CST.INFEASIBLE
            self.obj = None
            self.var_values = {}
            self.infeasible_routes = infeasible_routes
            return
        
        # Subproblem is feasible. Solve the LP to get precise exact duals
        for (i, j), var_name in self.x_vars.items():
            self.fix_x[i, j].RHS = self.complicating_var_values.get(var_name, 0.0)
            
        for i, var_name in self.t_vars.items():
            self.fix_t[i].RHS = self.complicating_var_values.get(var_name, 0.0)
            
        self.model.optimize()

        if self.model.Status == GRB.OPTIMAL:
            self.status = CST.OPTIMAL
            self.obj = self.model.ObjVal
            self.var_values = {}
            self.duals = {
                "x": {(i, j): self.fix_x[i, j].Pi for i, j in self.x_vars.keys()},
                "t": {i: self.fix_t[i].Pi for i in self.t_vars.keys()}
            }
        else:
            self.status = CST.INFEASIBLE
            self.obj = None
            self.infeasible_routes = routes

    def _active_edges(self, tol=0.5):
        edges = []
        for (i, j), var_name in self.x_vars.items():
            val = self.complicating_var_values.get(var_name)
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
                if j not in out_edge:
                    break
                i, j = j, out_edge[j]
            routes.append(route)
        return routes

    def _evaluate_primal_scenario(self, routes: List[List[Tuple[int, int]]], t_dict: Dict[int, float]):
        tau = self.scenario_data["travel_times"]
        s = self.scenario_data["service_times"]
        W = self.sp_constants["time_windows"]
        L = self.sp_constants["shift_time"]
        max_overtime = self.sp_constants["max_overtime"]
        c_idle = self.sp_constants["c_idle"]
        c_wait = self.sp_constants["c_wait"]
        c_over = self.sp_constants["c_over"]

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
    """
    Implements the strengthened Feasibility Cuts outlined in Eq (12) of the preprint.
    Removes the arcs leaving and returning to the depot to strictly isolate the 
    overtime customer sequence chain S_bar.
    """
    def generate(self):
        cuts = []
        for sp in self.sub_problem.sub_problems:
            if sp.status != CST.INFEASIBLE or not sp.infeasible_routes:
                continue

            for route in sp.infeasible_routes:
                # S_bar: Construct overloaded customer chain (excluding depot)
                s_bar = set()
                for (i, j) in route:
                    if i != sp.depot: s_bar.add(i)
                    if j != sp.depot: s_bar.add(j)

                # Fallback to standard Subtour Elimination (Eq 11) for edge cases
                if len(s_bar) < 2:
                    s_prime = set([i for (i, j) in route] + [j for (i, j) in route])
                    var_names = [sp.x_vars[(i, j)] for (i, j) in route if (i, j) in sp.x_vars]
                    if var_names:
                        cuts.append(
                            FeasibilityCut(
                                vars=var_names, 
                                coefs=[1.0] * len(var_names),
                                rhs=len(s_prime) - 1, 
                                sense=CST.LE,
                                name=f"RecourseFC_s{sp.scenario_id}_basic",
                            )
                        )
                    continue

                # Eq (12): Generate constraint bounding connections between the overloaded set S_bar
                var_names = []
                for i in s_bar:
                    for j in s_bar:
                        if i != j and (i, j) in sp.x_vars:
                            var_names.append(sp.x_vars[(i, j)])

                if not var_names:
                    continue

                cuts.append(
                    FeasibilityCut(
                        vars=var_names, 
                        coefs=[1.0] * len(var_names),
                        rhs=len(s_bar) - 1, 
                        sense=CST.LE,
                        name=f"RecourseFC_s{sp.scenario_id}_strengthened",
                    )
                )
        return cuts


class RecourseOptimalityCutGenerator(CutGenerator):
    """
    Builds Optimality cuts by directly leveraging the LP dual multipliers extracted
    from solving the second stage subproblem using Gurobi.
    """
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
        
    def _build_cut(self, sp: LogicBasedSubProblem, theta_var: str) -> OptimalityCut:
        duals_x = sp.duals["x"]
        duals_t = sp.duals["t"]
        
        coef = defaultdict(float)
        rhs = sp.obj
        
        # The exact LP duals provide the subgradient: 
        # Theta >= LP_Obj + sum(Pi_x * (x - x_val)) + sum(Pi_t * (t - t_val))
        for (i, j), var_name in sp.x_vars.items():
            pi = duals_x[i, j]
            x_val = sp.complicating_var_values.get(var_name, 0.0)
            if abs(pi) > 1e-5:
                coef[var_name] += pi
                rhs -= pi * x_val
                
        for i, var_name in sp.t_vars.items():
            pi = duals_t[i]
            t_val = sp.complicating_var_values.get(var_name, 0.0)
            if abs(pi) > 1e-5:
                coef[var_name] += pi
                rhs -= pi * t_val
                
        vars_ = [theta_var] + list(coef.keys())
        coefs_ = [1.0] + [-coef[v] for v in coef]
        
        return OptimalityCut(
            vars=vars_, coefs=coefs_, rhs=rhs, sense=CST.GE,
            name=f"RecourseOC_s{sp.scenario_id}",
        )

class SubtourEliminationCallback(CallbackBase):
    """
    Fires before each subproblem solve. Interrogates the master's connected components
    for cycle formations without a depot, injecting valid SEC constraints.
    """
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

            if not bad:
                break 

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
            if node in seen:
                continue
            stack, comp = [node], set()
            while stack:
                n = stack.pop()
                if n in comp:
                    continue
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


class ExactBenders:
    
    @staticmethod
    def solve(data: Data):
        print("\n" + "="*60)
        print(" INITIALIZING EXACT BENDERS ")
        print("="*60)

        master_model, x_vars, t_vars = ExactBenders._create_master_model(data)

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
            HybridRecourseSubProblem(
                scenario_id=s['scenario_id'], 
                scenario_data=s, 
                complicating_vars=complicating_vars,
                sp_constants=sp_constants,
                x_vars={(i, j): x_vars[i,j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i!=j},
                t_vars={i: t_vars[i].VarName for i in range(1, data.num_customers+1)},
                num_customers=data.num_customers
                )
                for s in data.scenarios
        ]

        params = BendersParams(tol_abs=1.0, 
                               tol_rel=1e-4, 
                               use_bnc=True,
                               parallel_sub=True,
                               multi_opti_cut=True,
                               time_limit=900)

        BendersLibSolver = LogicBasedBenders(master_problem=mp, 
                                             sub_problem=SubProblems(sub_problems=sp, prob=probs), 
                                             optimality_cut=RecourseOptimalityCutGenerator, 
                                             feasibility_cut=RecourseFeasibilityCutGenerator,
                                             complicating_vars=complicating_vars,
                                             params=params)

        edge_vars = {(i, j): x_vars[i, j].VarName for i in range(data.num_customers+1) for j in range(data.num_customers+1) if i != j}
        BendersLibSolver.register(SubtourEliminationCallback(edge_vars=edge_vars, depot=0))

        BendersLibSolver.solve()

        if master_model.Status == GRB.OPTIMAL:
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
            for key, item in mp.get_estimator_values().items():
                print(f"Scenario {key} Theta: {item}")
        
        elif master_model.Status == GRB.INFEASIBLE:
            print("\nMaster model is INFEASIBLE. No solution found.")
        else:
            print(f"\nSolver terminated with Gurobi status code: {master_model.Status}")
        
        
    @staticmethod
    def _create_master_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict]:
        fleet_estimator = FleetSizeEstimator(data=data)
        lb, lu = fleet_estimator.calculate_bounds()
        m_hat = fleet_estimator.evaluate_best_m(l_l=lb, l_u=lu)
        
        mp = Model("MasterModel")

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

        # Basic MTZ Formulation
        mp.addConstrs(t_vars[j] >= t_vars[i] + data.estimated_service_times[i] + data.estimated_travel_times[i][j] - data.shift_time*(1 - x_vars[i,j]) for i in I for j in I if i != j)
        mp.addConstrs(t_vars[i] + data.estimated_travel_times[i][0] + data.estimated_service_times[i] <= data.shift_time for i in I)

        # Eq (3a) Valid inequalities introduced in the preprint
        for i in I:
            min_tau_0i = min([s["travel_times"][0][i] for s in data.scenarios])
            mp.addConstr(t_vars[i] >= min_tau_0i, name=f"valid_t_min_{i}")

        mp.update()
        return mp, x_vars, t_vars