# import gurobipy as gp
# from gurobipy import GRB

# from benderslib import AnnotatedBenders, ClassicalBenders
# from benderslib.solvers import Gurobi

# from src.data import Data

# class BendersLibSolver:
#     """
#     Solves the 2-Stage Stochastic CVRPTW using BendersLib to automatically 
#     decompose and coordinate a Gurobi model using Classical Benders.
#     """
#     def solve(self, data: Data):
#         print("\n" + "="*60)
#         print(" INITIALIZING BENDERSLIB DECOMPOSITION SOLVER")
#         print("="*60)

#         mdl = gp.Model("Stochastic_CVRPTW_BendersLib")
#         mdl.Params.TimeLimit = 600
#         mdl.Params.OutputFlag = 1

#         # Sets
#         nodes_customer = list(range(1, data.num_customers + 1))
#         nodes_out = list(range(0, data.num_customers + 1))
#         nodes_in = list(range(1, data.num_customers + 2))
#         nodes_all = list(range(0, data.num_customers + 2)) # Ensure 0 is included!
#         edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]
        
#         M = data.shift_time + data.max_overtime

#         # ==========================================
#         # 1. FIRST STAGE VARIABLES (Master Problem)
#         # ==========================================
#         x = mdl.addVars(edges, vtype=GRB.BINARY, name="x")
#         t = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="t")

#         # ==========================================
#         # 2. SECOND STAGE VARIABLES (Subproblems)
#         # ==========================================
#         a, h, w, g = {}, {}, {}, {}
#         for s in data.scenarios:
#             omega = s['scenario_id']
#             a[omega] = mdl.addVars(nodes_all, vtype=GRB.CONTINUOUS, lb=0, name=f"a_{omega}")
#             h[omega] = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name=f"h_{omega}")
#             w[omega] = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name=f"w_{omega}")
#             g[omega] = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name=f"g_{omega}")

#             # Start depot arrival is always 0
#             mdl.addConstr(a[omega][0] == 0, name=f"depot_start_{omega}")

#         # ==========================================
#         # 3. ROUTING CONSTRAINTS
#         # ==========================================
#         for j in nodes_customer:
#             mdl.addConstr(gp.quicksum(x[i, j] for i in nodes_out if i != j) == 1)
#             mdl.addConstr(
#                 gp.quicksum(x[i, j] for i in nodes_out if i != j) == 
#                 gp.quicksum(x[j, k] for k in nodes_in if j != k)
#             )

#         mdl.addConstr(
#             gp.quicksum(x[0, i] for i in nodes_customer) == 
#             gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer)
#         )

#         # ==========================================
#         # 4. RECOURSE CONSTRAINTS 
#         # ==========================================
#         for s in data.scenarios:
#             omega = s['scenario_id']
#             tau = s['travel_times']
#             serv = s['service_times']

#             for (i, j) in edges:
#                 if j == data.num_customers + 1: continue 
                
#                 s_i = serv[i] if i != 0 else 0
#                 h_i = h[omega][i] if i != 0 else 0
                
#                 mdl.addConstr(
#                     a[omega][i] + h_i + s_i + tau[i][j] <= a[omega][j] + M * (1 - x[i, j])
#                 )
#                 mdl.addConstr(
#                     a[omega][i] + h_i + s_i + tau[i][j] >= a[omega][j] - M * (1 - x[i, j])
#                 )

#             for i in nodes_customer:
#                 mdl.addConstr(h[omega][i] >= (t[i] - data.time_windows) - a[omega][i])
#                 mdl.addConstr(w[omega][i] >= a[omega][i] - (t[i] + data.time_windows))

#                 s_i = serv[i]
#                 tau_i_end = tau[i][data.num_customers + 1]
                
#                 mdl.addConstr(
#                     a[omega][i] + h[omega][i] + s_i + tau_i_end <= data.shift_time + g[omega][i] + M * (1 - x[i, data.num_customers + 1])
#                 )
                
#                 mdl.addConstr(g[omega][i] <= data.max_overtime)

#         # ==========================================
#         # 5. OBJECTIVE FUNCTION
#         # ==========================================
#         obj = gp.LinExpr(0.0)
        
#         # Base Routing Cost
#         obj += data.hiring_cost * gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer)
#         obj += gp.quicksum(data.distance_matrix[i][j] * x[i, j] for i, j in edges)

#         # Expected Recourse Penalty
#         for s in data.scenarios:
#             omega = s['scenario_id']
#             prob = s.get('probability', 1.0 / len(data.scenarios))
            
#             scenario_cost = gp.LinExpr(0.0)
#             scenario_cost += data.c_idle * gp.quicksum(h[omega][i] for i in nodes_customer)
#             scenario_cost += data.c_wait * gp.quicksum(w[omega][i] for i in nodes_customer)
#             scenario_cost += data.c_over * gp.quicksum(g[omega][i] for i in nodes_customer)
            
#             obj += prob * scenario_cost

#         mdl.setObjective(obj, GRB.MINIMIZE)
#         mdl.update()

#         # ==========================================
#         # 6. BENDERSLIB DECOMPOSITION ORCHESTRATION
#         # ==========================================
#         print("Configuring BendersLib Partitioning...")
        
#         # Identify Master Variables (Complicating variables). 
#         # BendersLib accepts a list of the string variable names.
#         complicating_vars = [x[e].VarName for e in edges] + [t[i].VarName for i in nodes_customer]
        
#         # Initialize the Automated Benders wrapper
#         benders = AnnotatedBenders(
#             mdl,
#             solver=Gurobi,
#             complicating_vars=complicating_vars,
#             benders=ClassicalBenders
#         )
        
#         print("\nSolving using BendersLib decomposition...")
#         benders.solve()

#         # Check if the solver successfully converged
#         if mdl.SolCount > 0:
#             print("\n=== OPTIMAL SOLUTION FOUND ===")
#             print(f"Total Expected Cost: {mdl.ObjVal:.2f}")
            
#             print("\n--- Optimal Schedule ---")
#             for i in nodes_customer:
#                 print(f"  Customer {i} Appointment (t): {t[i].X:.2f}")
                
#             active_edges = [(i, j) for i, j in edges if x[i, j].X > 0.5]
#             return {
#                 "upper_bound": mdl.ObjVal,
#                 "active_edges": active_edges,
#                 "runtime": mdl.Runtime
#             }
#         return None


import gurobipy as gp
from gurobipy import GRB

from benderslib import AnnotatedBenders, ClassicalBenders
from benderslib.solvers import Gurobi
from src.data import Data

class BendersLibSolver:
    """
    Solves the 2-Stage Stochastic VRPTW using BendersLib to automatically 
    decompose and coordinate a Gurobi model using Classical Benders.
    """
    def solve(self, data: Data):
        mdl = gp.Model("Stochastic_VRPTW_BendersLib")
        
        # Batch Benchmarking Parameters
        mdl.Params.TimeLimit = 1800
        mdl.Params.OutputFlag = 1  # Silenced for batch runs

        # Sets
        nodes_customer = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))
        nodes_in = list(range(1, data.num_customers + 2))
        nodes_all = list(range(0, data.num_customers + 2)) 
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]
        
        M = data.shift_time + data.max_overtime

        # 1. FIRST STAGE VARIABLES
        x = mdl.addVars(edges, vtype=GRB.BINARY, name="x")
        t = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name="t")

        # 2. SECOND STAGE VARIABLES
        a, h, w, g = {}, {}, {}, {}
        for s in data.scenarios:
            omega = s['scenario_id']
            a[omega] = mdl.addVars(nodes_all, vtype=GRB.CONTINUOUS, lb=0, name=f"a_{omega}")
            h[omega] = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name=f"h_{omega}")
            w[omega] = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name=f"w_{omega}")
            g[omega] = mdl.addVars(nodes_customer, vtype=GRB.CONTINUOUS, lb=0, name=f"g_{omega}")
            mdl.addConstr(a[omega][0] == 0, name=f"depot_start_{omega}")

        # 3. ROUTING CONSTRAINTS
        for j in nodes_customer:
            mdl.addConstr(gp.quicksum(x[i, j] for i in nodes_out if i != j) == 1)
            mdl.addConstr(
                gp.quicksum(x[i, j] for i in nodes_out if i != j) == 
                gp.quicksum(x[j, k] for k in nodes_in if j != k)
            )
        mdl.addConstr(
            gp.quicksum(x[0, i] for i in nodes_customer) == 
            gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer)
        )

        # 4. RECOURSE CONSTRAINTS 
        for s in data.scenarios:
            omega = s['scenario_id']
            tau = s['travel_times']
            serv = s['service_times']
            for (i, j) in edges:
                if j == data.num_customers + 1: continue 
                s_i = serv[i] if i != 0 else 0
                h_i = h[omega][i] if i != 0 else 0
                
                mdl.addConstr(a[omega][i] + h_i + s_i + tau[i][j] <= a[omega][j] + M * (1 - x[i, j]))
                mdl.addConstr(a[omega][i] + h_i + s_i + tau[i][j] >= a[omega][j] - M * (1 - x[i, j]))

            for i in nodes_customer:
                mdl.addConstr(h[omega][i] >= (t[i] - data.time_windows) - a[omega][i])
                mdl.addConstr(w[omega][i] >= a[omega][i] - (t[i] + data.time_windows))
                
                s_i = serv[i]
                tau_i_end = tau[i][data.num_customers + 1]
                mdl.addConstr(a[omega][i] + h[omega][i] + s_i + tau_i_end <= data.shift_time + g[omega][i] + M * (1 - x[i, data.num_customers + 1]))
                mdl.addConstr(g[omega][i] <= data.max_overtime)

        # 5. OBJECTIVE FUNCTION
        obj = gp.LinExpr(0.0)
        obj += data.hiring_cost * gp.quicksum(x[i, data.num_customers+1] for i in nodes_customer)
        obj += gp.quicksum(data.distance_matrix[i][j] * x[i, j] for i, j in edges)

        for s in data.scenarios:
            omega = s['scenario_id']
            prob = s.get('probability', 1.0 / len(data.scenarios))
            scenario_cost = gp.LinExpr(0.0)
            scenario_cost += data.c_idle * gp.quicksum(h[omega][i] for i in nodes_customer)
            scenario_cost += data.c_wait * gp.quicksum(w[omega][i] for i in nodes_customer)
            scenario_cost += data.c_over * gp.quicksum(g[omega][i] for i in nodes_customer)
            obj += prob * scenario_cost

        mdl.setObjective(obj, GRB.MINIMIZE)
        mdl.update()

        # 6. BENDERSLIB ORCHESTRATION
        complicating_vars = [x[e].VarName for e in edges] + [t[i].VarName for i in nodes_customer]
        
        # Suppress BendersLib's own console logging for clean batch runs
        benders = AnnotatedBenders(
            mdl,
            solver=Gurobi,
            complicating_vars=complicating_vars,
            benders=ClassicalBenders
        )
        
        benders.solve()

        # Safe attribute extraction
        has_solution = mdl.SolCount > 0
        return {
            "upper_bound": mdl.ObjVal if has_solution else float('inf'),
            "lower_bound": getattr(mdl, 'ObjBound', 0.0),
            "gap": getattr(mdl, 'MIPGap', 1.0) if has_solution else 1.0,
            "runtime": mdl.Runtime,
            "nodes": getattr(mdl, 'NodeCount', 0.0),
            "active_edges": [(i, j) for i, j in edges if x[i, j].X > 0.5] if has_solution else []
        }