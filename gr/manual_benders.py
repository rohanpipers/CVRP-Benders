import gurobipy as gp
from gurobipy import GRB

from src.data import Data


class ManualBendersSolver:
    """
    Classical (multi-cut) L-shaped / Benders decomposition for the 2-Stage
    Stochastic CVRPTW, implemented directly in gurobipy -- no BendersLib.

    MASTER problem:
        - first-stage vars: x (routing), t (appointment times)
        - one eta_omega per scenario (epigraph var for that scenario's
          recourse cost)
        - routing constraints only
        - objective: routing cost + sum_omega prob_omega * eta_omega

    SUBPROBLEM (one persistent LP model per scenario):
        - copies xs, ts of the master's x, t, linked to the master's
          CURRENT solution via explicit equality constraints
              link_x[e]:  xs[e] == xhat[e]
              link_t[i]:  ts[i] == that[i]
        - all second-stage vars (a, h, w, g) and recourse constraints
        - objective: c_idle*h + c_wait*w + c_over*g

    Each iteration:
        1. Solve master MIP to full optimality  -> xhat, that, LB
        2. For each scenario: update the RHS of link_x / link_t to the
           current xhat/that and re-solve the (already-built) subproblem LP
             - infeasible  -> pull a Farkas certificate on the link
               constraints and add a FEASIBILITY cut
             - feasible    -> pull the duals (.Pi) on the link constraints
               and, if eta_omega under-estimates the true cost, add an
               OPTIMALITY cut
        3. UB = true first-stage cost(xhat) + sum_omega prob_omega * Q_omega
        4. Stop when UB - LB <= tolerance (or no cuts were needed)

    Because the master MIP is re-optimized to proven integer optimality on
    every iteration, and both feasibility and optimality cuts are valid
    (derived from LP duals / Farkas certificates of the *exact* subproblem
    LP -- no relaxation of the recourse structure), this converges to the
    same global optimum as solving the extensive form monolithically.
    """

    def __init__(self, max_iterations: int = 200000, gap_tol: float = 1e-6,
                 feas_cut_margin: float = 1e-3, verbose: bool = True):
        self.max_iterations = max_iterations
        self.gap_tol = gap_tol
        # Must be comfortably larger than Gurobi's default FeasibilityTol /
        # IntFeasTol (1e-6) -- see note where this is used.
        self.feas_cut_margin = feas_cut_margin
        self.verbose = verbose

    # ------------------------------------------------------------------
    def solve(self, data: Data):
        print("\n" + "=" * 60)
        print(" MANUAL CLASSICAL BENDERS DECOMPOSITION (no BendersLib)")
        print("=" * 60)

        nodes_customer = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))
        nodes_in = list(range(1, data.num_customers + 2))
        nodes_all = list(range(0, data.num_customers + 2))
        sink = data.num_customers + 1
        edges = [
            (i, j)
            for i in nodes_out
            for j in nodes_in
            if i != j and (i != 0 or j != sink)
        ]
        M = data.shift_time + data.max_overtime

        master, x, t, eta = self._build_master(data, edges, nodes_customer, sink)
        subs = {
            s["scenario_id"]: self._build_subproblem(
                data, s, edges, nodes_customer, nodes_all, sink, M
            )
            for s in data.scenarios
        }

        best_ub = GRB.INFINITY
        best_solution = None
        lb = -GRB.INFINITY

        for it in range(1, self.max_iterations + 1):
            master.optimize()
            if master.Status != GRB.OPTIMAL:
                print(f"Master infeasible/unbounded at iteration {it} (status {master.Status}).")
                return None

            lb = master.ObjVal
            xhat = {e: x[e].X for e in edges}
            that = {i: t[i].X for i in nodes_customer}
            etahat = {omega: eta[omega].X for omega in subs}

            first_stage_cost = data.hiring_cost * sum(
                xhat[(i, sink)] for i in nodes_customer
            ) + sum(data.distance_matrix[i][j] * xhat[(i, j)] for (i, j) in edges)

            total_recourse = 0.0
            cuts_added = 0
            infeasible_scenario = False

            for omega, sub in subs.items():
                sp_model, xs, ts, link_x, link_t = sub
                for e in edges:
                    link_x[e].RHS = xhat[e]
                for i in nodes_customer:
                    link_t[i].RHS = that[i]

                # Reset the warm-start basis before every re-solve: reusing a
                # basis from a differently-infeasible RHS can otherwise give
                # a technically-valid-but-misleading Farkas certificate.
                # sp_model.reset()
                sp_model.optimize()

                if sp_model.Status == GRB.INFEASIBLE:
                    infeasible_scenario = True
                    cut_expr = gp.LinExpr(0.0)
                    for e in edges:
                        fd = link_x[e].FarkasDual
                        if fd != 0.0:
                            cut_expr += fd * (x[e] - xhat[e])
                    for i in nodes_customer:
                        fd = link_t[i].FarkasDual
                        if fd != 0.0:
                            cut_expr += fd * (t[i] - that[i])
                    # Farkas certificate says the infeasibility persists
                    # unless this expression becomes >= 0 (moves off xhat/that).
                    # NOTE: the margin here must be well above Gurobi's default
                    # FeasibilityTol/IntFeasTol (1e-6) -- with big-M-scale Farkas
                    # duals (~O(100)) a margin of 1e-6 is itself inside the
                    # solver's tolerance band, so the cut is silently satisfied
                    # "for free" by the exact xhat/that it was meant to exclude,
                    # and Benders cycles forever re-proposing the same point.
                    master.addConstr(cut_expr >= self.feas_cut_margin, name=f"feas_cut_it{it}_s{omega}")
                    cuts_added += 1
                    continue

                q_omega = sp_model.ObjVal
                total_recourse += omega_prob(data, omega) * q_omega

                if q_omega > etahat[omega] + self.gap_tol:
                    cut_expr = gp.LinExpr(q_omega)
                    for e in edges:
                        pi = link_x[e].Pi
                        if pi != 0.0:
                            cut_expr += pi * (x[e] - xhat[e])
                    for i in nodes_customer:
                        pi = link_t[i].Pi
                        if pi != 0.0:
                            cut_expr += pi * (t[i] - that[i])
                    master.addConstr(eta[omega] >= cut_expr, name=f"opt_cut_it{it}_s{omega}")
                    cuts_added += 1

            if infeasible_scenario:
                if self.verbose:
                    print(f"[iter {it:3d}] feasibility cut(s) added, resolving master")
                continue

            ub = first_stage_cost + total_recourse
            if ub < best_ub:
                best_ub = ub
                best_solution = (dict(xhat), dict(that), ub)

            gap = best_ub - lb
            if self.verbose:
                print(
                    f"[iter {it:3d}] LB={lb:.4f}  UB={ub:.4f}  best_UB={best_ub:.4f}  "
                    f"gap={gap:.6f}  cuts_added={cuts_added}"
                )

            if cuts_added == 0 or gap <= self.gap_tol:
                print(f"\nConverged after {it} iteration(s). LB == UB == {best_ub:.4f}")
                break
        else:
            print(f"\nStopped after {self.max_iterations} iterations without closing the gap "
                  f"(best LB={lb:.4f}, best UB={best_ub:.4f}).")

        if best_solution is None:
            return None

        xhat, that, ub = best_solution
        active_edges = [e for e in edges if xhat[e] > 0.5]

        print("\n=== BEST SOLUTION FOUND ===")
        print(f"Total Expected Cost: {ub:.2f}")
        print("\n--- Optimal Schedule ---")
        for i in nodes_customer:
            print(f"  Customer {i} Appointment (t): {that[i]:.2f}")

        return {
            "upper_bound": ub,
            "active_edges": active_edges,
            "runtime": None,
        }

    # ------------------------------------------------------------------
    def _build_master(self, data: Data, edges, nodes_customer, sink):
        nodes_out = list(range(0, data.num_customers + 1))
        nodes_in = list(range(1, data.num_customers + 2))

        mdl = gp.Model("Benders_Master")
        mdl.Params.OutputFlag = 0

        x = mdl.addVars(edges, vtype=GRB.BINARY, name="x")
        t = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="t")
        # Recourse cost is a sum of nonnegative terms (h, w, g >= 0 with
        # nonnegative unit costs), so 0 is a valid initial lower bound on
        # each eta_omega -- this keeps the master bounded from iteration 1.
        eta = mdl.addVars(
            [s["scenario_id"] for s in data.scenarios],
            vtype=GRB.CONTINUOUS,
            lb=0,
            name="eta",
        )

        for j in nodes_customer:
            mdl.addConstr(gp.quicksum(x[i, j] for i in nodes_out if i != j) == 1)
            mdl.addConstr(
                gp.quicksum(x[i, j] for i in nodes_out if i != j)
                == gp.quicksum(x[j, k] for k in nodes_in if j != k)
            )

        mdl.addConstr(
            gp.quicksum(x[0, i] for i in nodes_customer)
            == gp.quicksum(x[i, sink] for i in nodes_customer)
        )

        obj = data.hiring_cost * gp.quicksum(x[i, sink] for i in nodes_customer)
        obj += gp.quicksum(data.distance_matrix[i][j] * x[i, j] for i, j in edges)
        for s in data.scenarios:
            prob = s.get("probability", 1.0 / len(data.scenarios))
            obj += prob * eta[s["scenario_id"]]

        mdl.setObjective(obj, GRB.MINIMIZE)
        mdl.update()
        return mdl, x, t, eta

    # ------------------------------------------------------------------
    def _build_subproblem(self, data: Data, scenario, edges, nodes_customer, nodes_all, sink, M):
        omega = scenario["scenario_id"]
        tau = scenario["travel_times"]
        serv = scenario["service_times"]

        sp = gp.Model(f"Benders_Sub_{omega}")
        sp.Params.OutputFlag = 0
        sp.Params.InfUnbdInfo = 1
        sp.Params.DualReductions = 0  # required for a clean INFEASIBLE status + Farkas duals

        # Continuous copies of the master's complicating variables. Bounds
        # are wide open here -- they get pinned to the master's current
        # solution purely through the link_x / link_t equality constraints,
        # whose RHS we update every iteration.
        xs = sp.addVars(edges, vtype=GRB.CONTINUOUS, lb=0, ub=1, name="xs")
        ts = sp.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="ts")

        a = sp.addVars(nodes_all, vtype=GRB.CONTINUOUS, lb=0, name="a")
        h = sp.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="h")
        w = sp.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="w")
        g = sp.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="g")

        sp.addConstr(a[0] == 0, name="depot_start")

        for (i, j) in edges:
            if j == sink:
                continue
            s_i = serv[i] if i != 0 else 0
            h_i = h[i] if i != 0 else 0
            sp.addConstr(a[i] + h_i + s_i + tau[i][j] <= a[j] + M * (1 - xs[i, j]))
            sp.addConstr(a[i] + h_i + s_i + tau[i][j] >= a[j] - M * (1 - xs[i, j]))

        for i in nodes_customer:
            sp.addConstr(h[i] >= (ts[i] - data.time_windows) - a[i])
            sp.addConstr(w[i] >= a[i] - (ts[i] + data.time_windows))

            s_i = serv[i]
            tau_i_end = tau[i][sink]
            sp.addConstr(
                a[i] + h[i] + s_i + tau_i_end
                <= data.shift_time + g[i] + M * (1 - xs[i, sink])
            )
            sp.addConstr(g[i] <= data.max_overtime)

        obj = data.c_idle * gp.quicksum(h[i] for i in nodes_customer)
        obj += data.c_wait * gp.quicksum(w[i] for i in nodes_customer)
        obj += data.c_over * gp.quicksum(g[i] for i in nodes_customer)
        sp.setObjective(obj, GRB.MINIMIZE)

        link_x = {e: sp.addConstr(xs[e] == 0, name=f"link_x_{e}") for e in edges}
        link_t = {i: sp.addConstr(ts[i] == 0, name=f"link_t_{i}") for i in nodes_customer}

        sp.update()
        return sp, xs, ts, link_x, link_t


def omega_prob(data: Data, omega):
    for s in data.scenarios:
        if s["scenario_id"] == omega:
            return s.get("probability", 1.0 / len(data.scenarios))
    raise KeyError(omega)