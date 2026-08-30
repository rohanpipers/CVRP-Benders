import gurobipy as gp
from gurobipy import Model, GRB
from typing import List, Tuple, Dict, Any
import time


from src.data import Data
from gr.handlers.fleet_size_estimator import FleetSizeEstimator


class ExtensiveHistoryTracker:
    """
    Records a convergence trace (wall-clock time, LB, UB, gap) 
    during the Gurobi monolithic solve. This mimics the Benders 
    HistoryTracker by querying Gurobi's internal state.
    """
    def __init__(self, start_time: float, x_vars: gp.tupledict, num_customers: int):
        self.start_time = start_time
        self.history: List[Dict[str, Any]] = []
        self.x_vars = x_vars
        self.num_customers = num_customers

    def __call__(self, model: gp.Model, where: int):
        # Track progress periodically during the MIP optimization phase
        if where == GRB.Callback.MIP:
            ub = model.cbGet(GRB.Callback.MIP_OBJBST)
            lb = model.cbGet(GRB.Callback.MIP_OBJBND)
            
            # Calculate gap safely (avoiding early infinity/zero errors)
            if ub < GRB.INFINITY:
                gap = abs(ub - lb) / abs(ub) if ub != 0 else 0.0
            else:
                gap = 1.0

            self.history.append({
                "time": time.time() - self.start_time,
                "lb": lb,
                "ub": ub,
                "gap": gap,
            })

        # 2. SUBTOUR ELIMINATION (LAZY CONSTRAINTS)
        elif where == GRB.Callback.MIPSOL:
            # Retrieve the current integer solution values
            x_vals = model.cbGetSolution(self.x_vars)
            
            # Extract active edges (ignore tiny floating point values)
            active_edges = [(i, j) for (i, j) in self.x_vars.keys() if x_vals[i, j] > 0.5]
            
            # Find isolated subtours that don't include the depot (0)
            subtours = self._find_subtours(active_edges)
            
            # Add a lazy constraint for each invalid subtour found
            for subtour in subtours:
                model.cbLazy(
                    gp.quicksum(self.x_vars[i, j] for i in subtour for j in subtour if i != j) <= len(subtour) - 1
                )

    def _find_subtours(self, edges: List[Tuple[int, int]]) -> List[List[int]]:
        """
        Helper method to detect cycles among customers (excluding depot).
        """
        adj = {i: [] for i in range(1, self.num_customers + 1)}
        for i, j in edges:
            if i != 0 and j != 0:
                adj[i].append(j)
                
        visited = set()
        subtours = []
        
        for start_node in range(1, self.num_customers + 1):
            if start_node not in visited:
                current = start_node
                path = []
                # Traverse the directed path
                while current not in visited and current in adj and len(adj[current]) > 0:
                    path.append(current)
                    visited.add(current)
                    current = adj[current][0]
                    
                # If the path loops back on itself, a cycle is found
                if current in path:
                    cycle_start_idx = path.index(current)
                    cycle = path[cycle_start_idx:]
                    subtours.append(cycle)
                    
        return subtours


class ExtensiveFormSolver:
    """
    Solves the 2-Stage Stochastic VRPTW monolithically.
    Bypasses Benders Decomposition entirely to guarantee global optimality.
    """
    @staticmethod
    def solve(data: Data):
        model, x_vars, t_vars, w_vars = ExtensiveFormSolver._create_extensive_model(data=data)
        # model.optimize()

        start_time = time.time()
        tracker = ExtensiveHistoryTracker(start_time=start_time, x_vars=x_vars, num_customers=data.num_customers)
        model.optimize(tracker)

        res = {
                "upper_bound": float("inf"),
                "lower_bound": 0.0,
                "gap": 1.0,
                "runtime": getattr(model, "Runtime", 0.0), # Automatically grabs exact Gurobi solve time
                "nodes": getattr(model, "NodeCount", 0),
                "history": tracker.history
                }


        if model.Status in [GRB.OPTIMAL, GRB.TIME_LIMIT]:
            res["upper_bound"] = model.ObjVal
            res["lower_bound"] = model.ObjBound
            if model.ObjVal > 0:
                res["gap"] = max(0.0, (model.ObjVal - model.ObjBound) / model.ObjVal)
            
            print("\n" + "=" * 60)
            print(" BENDERS OPTIMAL SOLUTION FOUND ")
            print("=" * 60)
            print(f"Total Expected Cost: {model.ObjVal:.2f}\n")
            
            print("--- Active Routes ---")
            active_edges = [(i, j) for (i, j), var in x_vars.items() if var.X > 0.5]
            for i, j in active_edges:
                print(f"Route Edge: ({i} -> {j})")
            
            print("\n--- Appointment Times ---")
            for i, var in t_vars.items():
                print(f"Customer {i} Scheduled Time: {var.X:.2f}")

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
            
            print("\n--- Appointment Times ---")
            for i, var in t_vars.items():
                print(f"Customer {i} Scheduled Time: {var.X:.2f}")

            # CALCULATE SERVICE RELIABILITY
            # A subtour is reliable if in a subtour in a given scenario, there is no delay of arrival at the customer, that is the customer has zero waiting time[cite: 1]
            total_reliable_visits = 0
            total_visits = 0

            for s in data.scenarios:
                omega = s["scenario_id"]
                for r in routes:
                    for customer in r:
                        if customer != 0:
                            total_visits += 1
                            # Using a small tolerance to account for floating-point inaccuracies
                            if w_vars[omega][customer].X <= 1e-5:
                                total_reliable_visits += 1

            res["service_reliability"] = total_reliable_visits / total_visits if total_visits > 0 else 0.0
            print(f"\n--- System Metrics ---")
            print(f"System Service Reliability: {res['service_reliability'] * 100:.2f}%")

        return res



    @staticmethod
    def _create_extensive_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict, Dict[Any,Any]]:

        # ESTIMATE FLEET SIZE
        fleet_estimator = FleetSizeEstimator(data=data)
        lb, lu = fleet_estimator.calculate_bounds()
        m_hat  = fleet_estimator.evaluate_best_m(l_l=lb, l_u=lu)


        mp = Model("ExtensiveMasterProblem")
        mp.Params.TimeLimit = 1800

        # INDEX SETS
        I: List[int] = list(range(1, data.num_customers+1))                           # Index set for customers
        V: List[int] = [0] + I                                                        # Index set for Nodes
        E: List[Tuple[int, int]] = [(i,j) for i in V for j in V if i!=j]              # Index set for Edges


        L = data.shift_time
        theta = data.max_overtime
        W = data.time_windows


        # 1st STAGE DECISION VARIABLES
        x_vars = mp.addVars(E, lb=0, ub=1, vtype=GRB.BINARY, name="x")                                 # Routing variables x_ij forall (i,j) in E
        t_vars = mp.addVars(I, lb=0, ub=data.shift_time, vtype=GRB.CONTINUOUS, name="t")               # Appointment times variables t_i forall i in I

        # 2nd STAGE DECISION VARIABLES
        a_vars, h_vars, w_vars, g_vars = {}, {}, {}, {}             # Main decision variables
        gamma_vars, delta_vars, pi_vars, eta_vars = {}, {}, {}, {}  # Auxiliary variables for bilinear terms

        for s in data.scenarios:
            omega = s["scenario_id"]
            a_vars[omega] = mp.addVars(V, lb=0, ub=L, vtype=GRB.CONTINUOUS, name="a")
            h_vars[omega] = mp.addVars(V, lb=0, ub=L, vtype=GRB.CONTINUOUS, name="h")
            w_vars[omega] = mp.addVars(V, lb=0, ub=L, vtype=GRB.CONTINUOUS, name="w")
            g_vars[omega] = mp.addVars(I, lb=0, ub=data.max_overtime, vtype=GRB.CONTINUOUS, name="g")
            gamma_vars[omega] = mp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="gamma")
            delta_vars[omega] = mp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="delta")
            pi_vars[omega] = mp.addVars(I, lb=0, vtype=GRB.CONTINUOUS, name="pi")
            eta_vars[omega] = mp.addVars(I, lb=0, vtype=GRB.CONTINUOUS, name="eta")


        # MASTER CONSTRAINTS
        mp.addConstr(gp.quicksum(x_vars[0,i] for i in I) <= m_hat)                                      # max fleet
        mp.addConstrs(gp.quicksum(x_vars[i,j] for i in V if i != j ) == 1 for j in I)                   # incoming routes
        mp.addConstrs(gp.quicksum(x_vars[i,j] - x_vars[j, i] for i in V if i != j ) == 0 for j in I)    # incoming routes = outgoing routes
        mp.addConstr(gp.quicksum(x_vars[0,i] - x_vars[i,0] for i in I) == 0)                            # outgoing fleet = incoming fleet

        # McCormick Envelopes
        y_vars = mp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="y")            # y_ij = x_ij * (t_j - t_i)

        lo = min(data.estimated_travel_times[0][i] for i in I)                   # lower bound for customer i in I
        up = {i: data.shift_time - data.estimated_service_times[i] for i in I }  # upper bounds for customers i in I

        mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * min((s["service_times"][i] + s["travel_times"][i][j] ) for s in data.scenarios) for (i, j) in E if i!=0 and j!=0)

        mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * (lo - up[i]) for (i,j) in E if i!= 0 and j!= 0)
        mp.addConstrs(y_vars[i, j] <= x_vars[i, j] * (up[j] - lo) for (i,j) in E if i!= 0 and j!= 0)
        mp.addConstrs(y_vars[i, j] <= t_vars[j] - t_vars[i] - (lo - up[i]) + x_vars[i, j] * (lo - up[i]) for (i, j) in E if i!=0 and j!=0)
        mp.addConstrs(y_vars[i, j] >= t_vars[j] - t_vars[i] - (up[j] - lo) + x_vars[i, j] * (up[j] - lo) for (i, j) in E if i!=0 and j!=0)

        mp.addConstrs(t_vars[i] + gp.quicksum( min((s["service_times"][i] + s["travel_times"][i][j]) for s in data.scenarios) * x_vars[i, j] for j in V if j!=i) <= L for i in I)

        # explicit bounds for t_vars
        mp.addConstrs(t_vars[i] >= lo for i in I)
        mp.addConstrs(t_vars[i] <= up[i] for i in I)


        # SUBPROBLEM CONSTRAINTS
        for s in data.scenarios:
            omega = s["scenario_id"]
            tau   = s["travel_times"]
            serv  = s["service_times"]
            serv[0] = 0     # ensure no service time at depot

            mp.addConstrs(a_vars[omega][j] == gp.quicksum(gamma_vars[omega][i,j] + delta_vars[omega][i,j] + (serv[i] + tau[i][j]) * x_vars[i,j] for i in V if i!=j) for j in I)
            mp.addConstrs(g_vars[omega][i] >= pi_vars[omega][i] + eta_vars[omega][i] + (serv[i] + tau[i][0] - L) * x_vars[i,0] for i in I)
            mp.addConstrs(h_vars[omega][i] >= t_vars[i] - W - a_vars[omega][i] for i in I)
            mp.addConstrs(w_vars[omega][i] >= a_vars[omega][i] - (t_vars[i] + W) for i in I)

            # a_vars bounds
            lb = {i: min([tau[0][j] + serv[j] for j in I if j != i] + [tau[0][i]]) for i in I}
            ub = {i: L + theta - serv[i] for i in I}

            ub[0] = 0; lb[0] = 0

            # McCormick Inequalities
            mp.addConstrs(gamma_vars[omega][i,j] <= ub[i]*x_vars[i,j] for (i,j) in E)
            mp.addConstrs(gamma_vars[omega][i,j] >= lb[i]*x_vars[i,j] for (i,j) in E)
            mp.addConstrs(gamma_vars[omega][i,j] <= a_vars[omega][i] - lb[i]*(1-x_vars[i,j]) for (i,j) in E)
            mp.addConstrs(gamma_vars[omega][i,j] >= a_vars[omega][i] - ub[i]*(1-x_vars[i,j]) for (i,j) in E)

            mp.addConstrs(delta_vars[omega][i,j] <= h_vars[omega][i] for (i,j) in E)
            mp.addConstrs(delta_vars[omega][i,j] <= L*x_vars[i,j] for (i,j) in E)
            mp.addConstrs(delta_vars[omega][i,j] >= h_vars[omega][i] - L*(1-x_vars[i,j]) for (i,j) in E)

            mp.addConstrs(pi_vars[omega][i] <= ub[i]*x_vars[i,0] for i in I)
            mp.addConstrs(pi_vars[omega][i] >= lb[i]*x_vars[i,0] for i in I)
            mp.addConstrs(pi_vars[omega][i] <= a_vars[omega][i] - lb[i]*(1-x_vars[i,0]) for i in I)
            mp.addConstrs(pi_vars[omega][i] >= a_vars[omega][i] - ub[i]*(1-x_vars[i,0]) for i in I)

            mp.addConstrs(eta_vars[omega][i] <= h_vars[omega][i] for i in I)
            mp.addConstrs(eta_vars[omega][i] <= L*x_vars[i,0] for i in I)
            mp.addConstrs(eta_vars[omega][i] >= h_vars[omega][i] - L*(1-x_vars[i,0]) for i in I)

            # explicit bounds for a_vars and h_vars
            mp.addConstrs(a_vars[omega][i] >= lb[i] for i in I)
            mp.addConstrs(a_vars[omega][i] <= ub[i] for i in I)
            mp.addConstr(a_vars[omega][0] == 0)
            mp.addConstr(h_vars[omega][0] == 0)


        obj = gp.LinExpr(0.0)

        # Master Objective
        obj += data.hiring_cost * gp.quicksum(x_vars[i,0] for i in I) + gp.quicksum(data.distance_matrix[i][j] * x_vars[i,j] for (i,j) in E)

        # Second Stage Expected Cost
        for s in data.scenarios:
            omega = s["scenario_id"]
            obj += s["probability"] * (
                                        data.c_idle * gp.quicksum(h_vars[omega][i] for i in I) + \
                                        data.c_wait * gp.quicksum(w_vars[omega][i] for i in I) + \
                                        data.c_over * gp.quicksum(g_vars[omega][i] for i in I) 
                                        )

        mp.setObjective(obj, GRB.MINIMIZE)
        mp.update()

        return mp, x_vars, t_vars, w_vars