import gurobipy as gp
from gurobipy import GRB, Model
from typing import Dict, List, Tuple, Any, Optional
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
                        OptimalityCut)
from benderslib.solvers import Gurobi


class ClosedFormRecourse(LogicBasedSubProblem):
    """
    One scenario's second-stage recourse for the appointment-scheduling +
    routing master, evaluated via closed-form forward propagation instead
    of an LP solve. Consumes the master's fixed routes (x) and fixed
    appointment times (t) through `complicating_var_values`, computes
    idle/wait/overtime cost, and -- if feasible -- the closed-form dual
    multipliers needed to build the optimality cut analytically.
    """

    def __init__(self, scenario_id: int, scenario_data: Dict[str, Any], data: Data,
                 edge_vars: Dict[Tuple[int, int], str], t_names: Dict[int, str],
                 theta_name: str, complicating_vars: List[str], depot: int = 0):
        super().__init__(complicating_vars=complicating_vars)
        self.scenario_id = scenario_id
        self.scenario_data = scenario_data     # {'travel_times', 'service_times', 'probability', ...}
        self.data = data                       # full problem Data (costs, shift_time, etc.)
        self.edge_vars = edge_vars             # {(i, j): var_name}, i != j
        self.t_names = t_names                 # {i: var_name}
        self.theta_name = theta_name
        self.depot = depot

        # populated by solve(), consumed by the cut generators below
        self.tours: List[List[Tuple[int, int]]] = []
        self.primal_vals: Dict[str, Dict[int, float]] = {}
        self.duals: Dict[str, Dict[int, float]] = {}
        self.violating_tour: Optional[List[Tuple[int, int]]] = None

    def solve(self):
        self.tours = self._extract_tours()
        t_dict = {i: self.complicating_var_values[name] for i, name in self.t_names.items()}

        feasible, cost, violating_tour, primal_vals = self._evaluate_scenario(self.tours, t_dict)

        if not feasible:
            self.status = CST.INFEASIBLE
            self.obj = None
            self.var_values = {}
            self.violating_tour = violating_tour
            self.duals = {}
            return

        self.status = CST.OPTIMAL
        self.obj = cost
        self.var_values = {}
        self.primal_vals = primal_vals
        self.duals = self._calculate_duals(self.tours, primal_vals)
        self.violating_tour = None

    # ---- route reconstruction -----------------------------------------

    def _extract_tours(self, tol: float = 0.5) -> List[List[Tuple[int, int]]]:
        arcs, out_arc = [], {}
        for (i, j), name in self.edge_vars.items():
            if self.complicating_var_values.get(name, 0.0) > tol:
                arcs.append((i, j))
                if i != self.depot:
                    out_arc[i] = j  # each customer has exactly one successor

        tours = []
        for j0 in [j for (i, j) in arcs if i == self.depot]:
            tour, i, j = [], self.depot, j0
            while True:
                tour.append((i, j))
                if j == self.depot:
                    break
                i, j = j, out_arc[j]
            tours.append(tour)
        return tours

    # ---- closed-form forward pass --------------------------------------

    def _evaluate_scenario(self, tours, t_dict):
        tau = self.scenario_data["travel_times"]
        s = self.scenario_data["service_times"]
        W, L, max_over = self.data.time_windows, self.data.shift_time, self.data.max_overtime
        depot_end_idx = self.data.num_customers + 1   # matrix index for the "return leg", per MTZ-2
        total_cost = 0.0
        primal_vals = {"a": {}, "h": {}, "w": {}, "g": {}}

        for tour in tours:
            if not tour:
                continue
            a, h, w, g = {}, {}, {}, {}

            first_i, first_v = tour[0]     # first_i is always the depot
            a[first_v] = tau[first_i][first_v]
            h[first_v] = max(0.0, t_dict[first_v] - W - a[first_v])
            w[first_v] = max(0.0, a[first_v] - t_dict[first_v] - W)
            g[first_v] = 0.0
            total_cost += h[first_v] * self.data.c_idle + w[first_v] * self.data.c_wait

            for u, v in tour[1:]:
                if v == self.depot:
                    end_a = a[u] + h.get(u, 0.0) + s[u] + tau[u][depot_end_idx]
                    g[u] = max(0.0, end_a - L)
                    if g[u] > max_over:
                        return False, 0.0, tour, {}
                    total_cost += g[u] * self.data.c_over
                else:
                    a[v] = a[u] + h.get(u, 0.0) + s[u] + tau[u][v]
                    h[v] = max(0.0, t_dict[v] - W - a[v])
                    w[v] = max(0.0, a[v] - t_dict[v] - W)
                    g[v] = 0.0
                    total_cost += h[v] * self.data.c_idle + w[v] * self.data.c_wait

            primal_vals["a"].update(a)
            primal_vals["h"].update(h)
            primal_vals["w"].update(w)
            primal_vals["g"].update(g)

        return True, total_cost, None, primal_vals

    # ---- closed-form backward pass (dual multipliers) --------------------

    def _calculate_duals(self, tours, primal_vals):
        h_dict, w_dict, g_dict = primal_vals["h"], primal_vals["w"], primal_vals["g"]
        lam, mu, rho, sigma = {}, {}, {}, {}

        for path in tours:
            customer_nodes = [u for (u, v) in path if u != self.depot]
            if not customer_nodes:
                continue

            m = customer_nodes[-1]
            mu[m] = self.data.c_over if g_dict.get(m, 0.0) > 0 else 0.0

            if w_dict.get(m, 0.0) > 0:
                sigma[m], rho[m], lam[m] = self.data.c_wait, 0.0, mu[m] + self.data.c_wait
            elif h_dict.get(m, 0.0) > 0:
                sigma[m], rho[m], lam[m] = 0.0, mu[m] + self.data.c_idle, -self.data.c_idle
            else:
                sigma[m], rho[m], lam[m] = 0.0, 0.0, mu[m]

            for idx in range(len(customer_nodes) - 2, -1, -1):
                i, nxt = customer_nodes[idx], customer_nodes[idx + 1]
                if w_dict.get(i, 0.0) > 0:
                    sigma[i], rho[i], lam[i] = self.data.c_wait, 0.0, lam[nxt] + self.data.c_wait
                elif h_dict.get(i, 0.0) > 0:
                    sigma[i], rho[i], lam[i] = 0.0, lam[nxt] + self.data.c_idle, -self.data.c_idle
                else:
                    sigma[i], rho[i], lam[i] = 0.0, 0.0, lam[nxt]

        return {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma}


class RecourseFeasibilityCutGenerator(CutGenerator):
    """No-good cut per scenario whose recourse is infeasible (overtime
    exceeds max_overtime) under the master's current routes/appointments."""

    def generate(self) -> List[FeasibilityCut]:
        cuts = []
        for sp in self.sub_problem.sub_problems:
            if sp.status != CST.INFEASIBLE or not sp.violating_tour:
                continue
            var_names = [sp.edge_vars[a] for a in sp.violating_tour if a in sp.edge_vars]
            if not var_names:
                continue
            cuts.append(FeasibilityCut(
                vars=var_names, coefs=[1.0] * len(var_names),
                rhs=len(var_names) - 1, sense=CST.LE,
                name=f"RecourseFC_s{sp.scenario_id}",
            ))
        return cuts


class RecourseOptimalityCutGenerator(CutGenerator):
    """One optimality cut per feasible scenario: theta_s >= closed-form
    linear underestimator of the recourse cost, built from the analytical
    dual multipliers instead of an LP solve."""

    def generate(self) -> List[OptimalityCut]:
        cuts = []
        # theta_values = self.master_problem.get_estimator_values()
        for sp in self.sub_problem.sub_problems:
            if sp.status != CST.OPTIMAL:
                continue
            # current_theta = theta_values.get(sp.theta_name, 0.0)
            # if current_theta < sp.obj - 1e-5:
            #     cuts.append(self._build_cut(sp))

            # # 1. Build the prospective cut
            cut = self._build_cut(sp)
            
            # # 2. Evaluate the LHS of the cut at the Master's current solution
            lhs_value = 0.0
            for var_name, coef in zip(cut.vars, cut.coefs):
                # if var_name == sp.theta_name:
                #     lhs_value += coef * theta_values.get(sp.theta_name, 0.0)
                # else:
                lhs_value += coef * sp.complicating_var_values.get(var_name, 0.0)
            
            # # 3. STOPPING CONDITION: Only yield the cut if it is ACTUALLY violated 
            # # by the current Master solution (i.e., the cut provides new information).
            if lhs_value < cut.rhs - 1e-5:
                cuts.append(cut)
        return cuts

    # def _build_cut(self, sp: ClosedFormRecourse) -> OptimalityCut:
    #     data = sp.data
    #     tau = sp.scenario_data["travel_times"]
    #     s = sp.scenario_data["service_times"]
    #     lam, mu, rho, sigma = (sp.duals["lam"], sp.duals["mu"],
    #                             sp.duals["rho"], sp.duals["sigma"])
    #     depot_end_idx = data.num_customers + 1
    #     M = data.shift_time + data.max_overtime
    #     W = data.time_windows

    #     coef: Dict[str, float] = defaultdict(float)
    #     const = 0.0

    #     for path in sp.tours:
    #         customer_nodes = [u for (u, v) in path if u != sp.depot]
    #         if not customer_nodes:
    #             continue
    #         m = customer_nodes[-1]

    #         for (i, j) in path:
    #             if j == sp.depot:
    #                 continue  # return leg handled separately below
    #             s_i = s[i] if i != sp.depot else 0.0
    #             lam_j = lam.get(j, 0.0)
    #             const += lam_j * (s_i + tau[i][j]) - M * abs(lam_j)
    #             if (i, j) in sp.edge_vars:
    #                 coef[sp.edge_vars[(i, j)]] += M * abs(lam_j)

    #         mu_m = mu.get(m, 0.0)
    #         const += mu_m * (s[m] + tau[m][depot_end_idx] - data.shift_time)
    #         const -= data.max_overtime * mu_m
    #         return_arc = (m, sp.depot)
    #         if return_arc in sp.edge_vars:
    #             coef[sp.edge_vars[return_arc]] += data.max_overtime * mu_m

    #         for i in customer_nodes:
    #             rho_i, sigma_i = rho.get(i, 0.0), sigma.get(i, 0.0)
    #             const += -rho_i * W - sigma_i * W
    #             if i in sp.t_names:
    #                 coef[sp.t_names[i]] += rho_i - sigma_i

    #     # theta_s - sum(coef * var) >= const
    #     vars_ = [sp.theta_name] + list(coef.keys())
    #     coefs_ = [1.0] + [-coef[v] for v in coef]

    #     return OptimalityCut(
    #         vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
    #         name=f"RecourseOC_s{sp.scenario_id}",
    #     )

    def _build_cut(self, sp: ClosedFormRecourse) -> OptimalityCut:
        data = sp.data
        tau = sp.scenario_data["travel_times"]
        s = sp.scenario_data["service_times"]
        lam, mu, rho, sigma = (sp.duals["lam"], sp.duals["mu"], sp.duals["rho"], sp.duals["sigma"])
        depot_end_idx = data.num_customers + 1
        M = data.shift_time + data.max_overtime
        W = data.time_windows

        coef: Dict[str, float] = defaultdict(float)
        const = 0.0

        # Term 1: lifted over the FULL arc set A -- every possible (i,j) into
        # every customer j -- not just the arcs of the realized tour. lambda_j
        # is a property of node j, valid regardless of which predecessor the
        # master eventually selects.
        for (i, j), var_name in sp.edge_vars.items():
            if j == sp.depot:
                continue  # return legs priced separately by term 2
            s_i = s[i] if i != sp.depot else 0.0
            lam_j = lam.get(j, 0.0)
            const += lam_j * (s_i + tau[i][j]) - M * abs(lam_j)
            coef[var_name] += M * abs(lam_j)

        # Term 2: overtime/return-leg lift over ALL customers i. gamma_i (mu
        # here) is zero for every non-terminal customer by construction, so
        # iterating mu's entries directly is exact and equivalent to iterating
        # every tour's terminal node.
        for i, mu_i in mu.items():
            const += mu_i * (s[i] + tau[i][depot_end_idx] - data.shift_time)
            const -= data.max_overtime * mu_i
            return_arc = (i, sp.depot)
            if return_arc in sp.edge_vars:
                coef[sp.edge_vars[return_arc]] += data.max_overtime * mu_i

        # Term 3: appointment-time terms, over every customer with a rho/sigma.
        for i in set(rho) | set(sigma):
            rho_i, sigma_i = rho.get(i, 0.0), sigma.get(i, 0.0)
            const += -rho_i * W - sigma_i * W
            if i in sp.t_names:
                coef[sp.t_names[i]] += rho_i - sigma_i

        vars_ = [sp.theta_name] + list(coef.keys())
        coefs_ = [1.0] + [-coef[v] for v in coef]

        return OptimalityCut(
            vars=vars_, coefs=coefs_, rhs=const, sense=CST.GE,
            name=f"RecourseOC_s{sp.scenario_id}",
        )


class SubtourEliminationCallback(CallbackBase):
    """
    Fires before each subproblem solve. Repeatedly inspects the master's
    current edge solution, adds a subtour elimination constraint (SEC) for
    every component that does NOT contain the depot, and re-solves the
    master -- looping until the master is optimal AND no depot-less
    subtour remains -- before letting BendersLib proceed to the
    subproblems.
    """

    def __init__(self, edge_vars: Dict[Any, Any], depot=0):
        self.edge_vars = edge_vars          # {(i, j): var_name}
        self.depot = depot
        self._sec_count = 0

    def on_before_sub_solve(self, context: BendersContext):
        master = context.master_problem
        model = master.model

        while True:
            # if master.status != CST.OPTIMAL:
            #     raise RuntimeError(
            #         f"Master problem is not optimal (status={master.status}) "
            #         "-- cannot check for subtours on a non-optimal solution."
            #     )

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


class OptimizedBenders:
    def __init__(self) -> None:
        pass

    @staticmethod
    def solve(data: Data):
        print("\n" + "=" * 60)
        print(" INITIALIZING PREPRINT BENDERS ")
        print("=" * 60)

        master_model, x_vars, t_vars, theta_vars = OptimizedBenders._create_master_model(data)
        
        complicating_vars = (
            [x_vars[i, j].VarName for i in range(data.num_customers + 1) for j in range(data.num_customers + 1) if i != j]
            + [t_vars[i].VarName for i in range(1, data.num_customers + 1)]
            + [theta_vars[s["scenario_id"]].VarName for s in data.scenarios]
        )

        edge_vars = {
            (i, j): x_vars[i, j].VarName
            for i in range(data.num_customers + 1)
            for j in range(data.num_customers + 1) if i != j
        }
        t_names = {i: t_vars[i].VarName for i in range(1, data.num_customers + 1)}
        theta_names = {s["scenario_id"]: theta_vars[s["scenario_id"]].VarName for s in data.scenarios}

        mp = MasterProblem(Gurobi(master_model))
        # theta_var_names = [f"theta_{s['scenario_id']}" for s in data.scenarios]
        # probs = [s["probability"] for s in data.scenarios]
        # mp.add_estimators(theta_var_names, prob=probs, lb=0)
        # theta_names = {
        #     s["scenario_id"]: name
        #     for s, name in zip(data.scenarios, theta_var_names)
        # }

        sp = [
            ClosedFormRecourse(
                scenario_id=s["scenario_id"],
                scenario_data=s,
                data=data,
                edge_vars=edge_vars,
                t_names=t_names,
                theta_name=theta_names[s["scenario_id"]],
                complicating_vars=complicating_vars,
                depot=0,
            )
            for s in data.scenarios
        ]
        prob = [s["probability"] for s in data.scenarios]

        BendersLibSolver = LogicBasedBenders(
            master_problem=mp,
            sub_problem=SubProblems(sub_problems=sp, prob=prob),
            optimality_cut=RecourseOptimalityCutGenerator,
            feasibility_cut=RecourseFeasibilityCutGenerator,
            complicating_vars=complicating_vars,
        )

        BendersLibSolver.params.use_bnc = True

        BendersLibSolver.register(SubtourEliminationCallback(edge_vars=edge_vars, depot=0))
        BendersLibSolver.solve()


        if master_model.Status == GRB.OPTIMAL:
            print("\n" + "=" * 60)
            print(" BENDERS OPTIMAL SOLUTION FOUND ")
            print("=" * 60)
            print(f"Total Expected Cost: {master_model.ObjVal:.2f}\n")

            print("--- Active Routes ---")
            # Filter for x variables that are practically 1
            active_edges = [(i, j) for (i, j), var in x_vars.items() if var.X > 0.5]
            for i, j in active_edges:
                print(f"Route Edge: ({i} -> {j})")

            print("\n--- Appointment Times ---")
            for i, var in t_vars.items():
                print(f"Customer {i} Scheduled Time: {var.X:.2f}")

            print("\n--- Expected Recourse Costs (Theta) ---")
            for s_id, var in theta_vars.items():
                print(f"Scenario {s_id} Theta: {var.X:.2f}")
            # print("\n--- Expected Recourse Costs (Theta) ---")
            # # Derive theta values directly from the MasterProblem's estimators
            # theta_values = mp.get_estimator_values()
            
            # for s in data.scenarios:
            #     s_id = s['scenario_id']
            #     theta_name = theta_names[s_id]  # Fetch the specific string name used
            #     val = theta_values.get(theta_name, 0.0)
            #     print(f"Scenario {s_id} Theta: {val:.2f}")


        elif master_model.Status == GRB.INFEASIBLE:
            print("\nMaster model is INFEASIBLE. No solution found.")
        else:
            print(f"\nSolver terminated with Gurobi status code: {master_model.Status}")


    @staticmethod
    def _create_master_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict, gp.tupledict]:
        fleet_estimator = FleetSizeEstimator(data=data)
        lb, lu = fleet_estimator.calculate_bounds()
        m_hat = fleet_estimator.evaluate_best_m(l_l=lb, l_u=lu)

        mp = Model("MasterModel")

        I: List[int] = list(range(1, data.num_customers + 1))
        V: List[int] = [0] + I
        E: List[Tuple[int, int]] = [(i, j) for i in V for j in V if i != j]

        x_vars = mp.addVars(E, lb=0, ub=1, vtype=GRB.BINARY, name="x")
        t_vars = mp.addVars(I, lb=0, ub=data.shift_time, vtype=GRB.CONTINUOUS, name="t")
        theta_vars = mp.addVars([s['scenario_id'] for s in data.scenarios],
                                 vtype=GRB.CONTINUOUS, lb=0, name="theta")

        mp.setObjective(
            gp.quicksum(data.hiring_cost * x_vars[i, 0] for i in I)
            + gp.quicksum(data.distance_matrix[i][j] * x_vars[i, j] for (i, j) in E)
            + gp.quicksum(theta_vars[s['scenario_id']] * s['probability'] for s in data.scenarios),
            sense=GRB.MINIMIZE
        )

        mp.addConstr(gp.quicksum(x_vars[0, i] for i in I) <= m_hat)
        mp.addConstrs(gp.quicksum(x_vars[i, j] for i in V if i != j) == 1 for j in I)
        mp.addConstrs(gp.quicksum(x_vars[i, j] - x_vars[j, i] for i in V if i != j) == 0 for j in I)
        mp.addConstr(gp.quicksum(x_vars[0, i] - x_vars[i, 0] for i in I) == 0)

        mp.addConstrs(t_vars[j] >= t_vars[i] + data.estimated_service_times[i]
                      + data.estimated_travel_times[i][j] - data.shift_time * (1 - x_vars[i, j])
                      for i in I for j in I if i != j)
        mp.addConstrs(t_vars[i] + data.estimated_travel_times[i][data.num_customers + 1]
                      + data.estimated_service_times[i] <= data.shift_time
                      for i in I)
        mp.update()

        return mp, x_vars, t_vars, theta_vars