import gurobipy as gp
from gurobipy import GRB
import numpy as np
from src.data import Data

class StabilizedBendersSolver:
    """
    Implements a Stabilized L-Shaped Method using Core Point Separation (In-Out Method).
    This forces the Subproblem to return Pareto-optimal, steep dual gradients,
    preventing the Dual Degeneracy flatline in continuous stochastic scheduling.
    """
    def __init__(self):
        self.master = None
        self.x = {}
        self.t = {}
        self.theta = {}
        self.M = 10000 
        
        # Core Point definition for stabilization
        self.t_core = {}
        self.x_core = {}

    def solve(self, data: Data):
        print("\n" + "="*60)
        print(" INITIALIZING STABILIZED BENDERS (IN-OUT METHOD)")
        print("="*60)

        self.data = data
        self.master = gp.Model("Stabilized_Master")
        self.master.Params.LazyConstraints = 1
        self.master.Params.TimeLimit = 600
        self.master.Params.OutputFlag = 1

        nodes_cust = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))
        nodes_in = list(range(1, data.num_customers + 2))
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]

        # 1. Master Variables
        self.x = self.master.addVars(edges, vtype=GRB.BINARY, name="x")
        self.t = self.master.addVars(nodes_cust, vtype=GRB.CONTINUOUS, lb=0, name="t")
        self.theta = self.master.addVars([s['scenario_id'] for s in data.scenarios], lb=0, name="theta")

        # 2. Define the strictly interior Core Point
        for i in nodes_cust:
            self.t_core[i] = data.shift_time / 2.0  # Middle of the shift
        for e in edges:
            self.x_core[e] = 1.0 / len(nodes_cust)  # Fractional interior routing

        # 3. Master Constraints (Pure Routing)
        for j in nodes_cust:
            self.master.addConstr(gp.quicksum(self.x[i, j] for i in nodes_out if i != j) == 1)
            self.master.addConstr(
                gp.quicksum(self.x[i, j] for i in nodes_out if i != j) == 
                gp.quicksum(self.x[j, k] for k in nodes_in if j != k)
            )
        self.master.addConstr(
            gp.quicksum(self.x[0, i] for i in nodes_cust) == 
            gp.quicksum(self.x[i, data.num_customers+1] for i in nodes_cust)
        )

        # 4. Master Objective
        obj = gp.LinExpr(0.0)
        obj += data.hiring_cost * gp.quicksum(self.x[i, data.num_customers+1] for i in nodes_cust)
        obj += gp.quicksum(data.distance_matrix[i][j] * self.x[i, j] for i, j in edges)
        
        for s in data.scenarios:
            prob = s.get('probability', 1.0 / len(data.scenarios))
            obj += prob * self.theta[s['scenario_id']]
            
        self.master.setObjective(obj, GRB.MINIMIZE)

        # 5. Attach the Stabilized Callback
        self.master._data = data
        self.master._x = self.x
        self.master._t = self.t
        self.master._theta = self.theta
        self.master._x_core = self.x_core
        self.master._t_core = self.t_core
        self.master._solver_ref = self

        self.master.optimize(self.stabilized_callback)

        if self.master.SolCount > 0:
            active_edges = [(i, j) for i, j in edges if self.x[i, j].X > 0.5]
            return {
                "upper_bound": self.master.ObjVal,
                "lower_bound": self.master.ObjBound,
                "gap": self.master.MIPGap,
                "runtime": self.master.Runtime,
                "nodes": self.master.NodeCount,
                "active_edges": active_edges
            }
        return None

    @staticmethod
    def stabilized_callback(model, where):
        if where == GRB.Callback.MIPSOL:
            data = model._data
            x_val = model.cbGetSolution(model._x)
            t_val = model.cbGetSolution(model._t)
            theta_val = model.cbGetSolution(model._theta)

            # Subtour Elimination
            active_edges = [(i, j) for i, j in model._x.keys() if x_val[i, j] > 0.5]
            subtours = StabilizedBendersSolver.find_subtours(active_edges, data.num_customers)
            if subtours:
                for tour in subtours:
                    expr = gp.quicksum(model._x[i, j] for i in tour for j in tour if i != j and (i, j) in model._x)
                    model.cbLazy(expr <= len(tour) - 1)
                return

            # Subproblem Evaluation & Pareto Cut Generation
            for s in data.scenarios:
                omega = s['scenario_id']
                
                # Step 1: Evaluate the true objective at the proposed point
                true_cost, _ = StabilizedBendersSolver.solve_subproblem(data, s, x_val, t_val)
                
                if true_cost > theta_val[omega] + 1e-4:
                    # Step 2: It is degenerate/violating. Generate a Separation Point (alpha = 0.5)
                    alpha = 0.5
                    x_sep = {e: alpha * x_val[e] + (1 - alpha) * model._x_core[e] for e in model._x.keys()}
                    t_sep = {i: alpha * t_val[i] + (1 - alpha) * model._t_core[i] for i in model._t.keys()}
                    
                    # Step 3: Solve Subproblem at the Separation Point to get STEEP duals
                    _, duals = StabilizedBendersSolver.solve_subproblem(data, s, x_sep, t_sep)
                    
                    # Step 4: Construct the Pareto-Optimal Cut using Master Variables
                    cut_expr = gp.LinExpr(0.0)
                    
                    # Add routing duals (Travel time constraints)
                    for (i, j), pi in duals['travel'].items():
                        tau = s['travel_times'][i][j]
                        serv = s['service_times'][i] if i != 0 else 0
                        rhs_term = serv + tau - data.shift_time * (1 - model._x[i, j])
                        cut_expr += pi * rhs_term

                    # Add scheduling duals (Wait and Idle constraints)
                    for i, pi in duals['wait'].items():
                        cut_expr += pi * (model._t[i] - data.time_windows)
                    for i, pi in duals['idle'].items():
                        cut_expr += pi * (-model._t[i] - data.time_windows)
                        
                    # Add overtime duals
                    for i, pi in duals['over'].items():
                        tau_end = s['travel_times'][i][data.num_customers + 1]
                        serv = s['service_times'][i]
                        rhs_term = serv + tau_end - data.shift_time - data.shift_time * (1 - model._x[i, data.num_customers + 1])
                        cut_expr += pi * rhs_term

                    # Apply the cut globally to the Master Problem
                    model.cbLazy(model._theta[omega] >= cut_expr)

    @staticmethod
    def solve_subproblem(data, scenario, x_fixed, t_fixed):
        """
        Solves the continuous LP Subproblem for a given x and t vector.
        Returns the objective value and the dictionary of dual variables (.Pi).
        """
        sp = gp.Model("Subproblem")
        sp.Params.OutputFlag = 0
        
        nodes_cust = list(range(1, data.num_customers + 1))
        nodes_all = list(range(0, data.num_customers + 2))
        edges = [(i, j) for i in nodes_all for j in nodes_all if i != j and (i != 0 or j != data.num_customers + 1)]
        
        M = data.shift_time + data.max_overtime

        # Recourse Variables
        a = sp.addVars(nodes_all, vtype=GRB.CONTINUOUS, lb=0)
        h = sp.addVars(nodes_cust, vtype=GRB.CONTINUOUS, lb=0)
        w = sp.addVars(nodes_cust, vtype=GRB.CONTINUOUS, lb=0)
        g = sp.addVars(nodes_cust, vtype=GRB.CONTINUOUS, lb=0)

        sp.addConstr(a[0] == 0)

        # Constraints (Keep references to extract duals)
        constrs = {'travel': {}, 'wait': {}, 'idle': {}, 'over': {}}
        
        tau = scenario['travel_times']
        serv = scenario['service_times']

        for (i, j) in edges:
            if j == data.num_customers + 1 or (i, j) not in x_fixed: continue
            s_i = serv[i] if i != 0 else 0
            h_i = h[i] if i != 0 else 0
            
            # Subproblem RHS is hardcoded using the passed fixed values
            rhs_val = s_i + tau[i][j] - M * (1 - x_fixed[i, j])
            constrs['travel'][i, j] = sp.addConstr(a[j] - a[i] - h_i >= rhs_val)

        for i in nodes_cust:
            constrs['wait'][i] = sp.addConstr(a[i] + h[i] >= t_fixed[i] - data.time_windows)
            constrs['idle'][i] = sp.addConstr(w[i] - a[i] >= -t_fixed[i] - data.time_windows)
            
            s_i = serv[i]
            tau_end = tau[i][data.num_customers + 1]
            rhs_val = s_i + tau_end - data.shift_time - M * (1 - x_fixed[i, data.num_customers + 1])
            constrs['over'][i] = sp.addConstr(g[i] - a[i] - h[i] >= rhs_val)

        # Objective
        obj = gp.LinExpr(0.0)
        obj += data.c_idle * gp.quicksum(h[i] for i in nodes_cust)
        obj += data.c_wait * gp.quicksum(w[i] for i in nodes_cust)
        obj += data.c_over * gp.quicksum(g[i] for i in nodes_cust)
        sp.setObjective(obj, GRB.MINIMIZE)

        sp.optimize()

        # Extract Duals
        duals = {
            'travel': {e: c.Pi for e, c in constrs['travel'].items()},
            'wait': {i: c.Pi for i, c in constrs['wait'].items()},
            'idle': {i: c.Pi for i, c in constrs['idle'].items()},
            'over': {i: c.Pi for i, c in constrs['over'].items()}
        }
        
        return sp.ObjVal, duals

    @staticmethod
    def find_subtours(edges, num_customers):
        adj = {i: [] for i in range(num_customers + 2)}
        for u, v in edges:
            adj[u].append(v)
        visited = set()
        subtours = []
        for start_node in range(1, num_customers + 1):
            if start_node not in visited:
                path = []
                curr = start_node
                while curr not in path and curr != 0 and curr != num_customers + 1:
                    path.append(curr)
                    visited.add(curr)
                    curr = adj[curr][0] if adj[curr] else None
                if curr in path:
                    idx = path.index(curr)
                    subtours.append(path[idx:])
        return subtours