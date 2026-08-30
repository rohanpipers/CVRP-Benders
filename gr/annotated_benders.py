# import gurobipy as gp
# from gurobipy import Model, GRB
# from typing import List, Tuple, Dict, Any
# import time

# from src.data import Data
# from gr.handlers.fleet_size_estimator import FleetSizeEstimator
# from gr.callbacks.history_tracker import HistoryTracker

# # Import BendersLib components
# from benderslib import LShaped, BendersParams, MasterProblem, SubProblems, SubProblem
# from benderslib.solvers import Gurobi

# class BendersDecompositionSolver:
#     """
#     Solves the 2-Stage Stochastic VRPTW using the L-shaped Method via BendersLib.
#     Properly decoupled Master and Subproblems for parallel/efficient scenario evaluation.
#     """
#     @staticmethod
#     def solve(data: Data):
#         start_time = time.time()

#         # 1. Generate the separated Master and Subproblems
#         master_model, x_vars, t_vars, y_vars = BendersDecompositionSolver._create_master_model(data=data)
#         complicating_vars = (
#                 [var.VarName for var in x_vars.values()] +
#                 [var.VarName for var in t_vars.values()] 
#                 # [var.VarName for var in y_vars.values()]
#             ) 
#         master_problem = MasterProblem(Gurobi(master_model))

#         sub_model_tuples = BendersDecompositionSolver._create_subproblems(data=data)
#         sub_problems_list = []
#         sub_problems_prob = []
#         for model, prob in sub_model_tuples:
#             sub_problems_list.append(SubProblem(Gurobi(model)))
#             sub_problems_prob.append(prob)
        
#         # 2. Create and solve using native L-Shaped decomposition
#         benders = LShaped(
#             master_problem=master_problem,
#             sub_problem=SubProblems(sub_problems_list, sub_problems_prob),
#             complicating_vars=complicating_vars,
#             params=BendersParams(
#                 time_limit=1800,
#                 multi_opti_cut=True, # Separate optimality cut for each scenario
#                 multi_feas_cut=True  # Cut off all infeasible scenarios found in an iteration
#             )
#         )

#         history_tracker = HistoryTracker(start_time=start_time)
#         benders.register(history_tracker)
#         benders.solve()
#         runtime = time.time() - start_time

#         history_data = history_tracker.history

#         # Fallback for history tracker
#         if not history_data:
#             result_obj = getattr(benders, 'result', None)
#             lb_list = getattr(result_obj, 'lb_list', []) if result_obj else []
#             ub_list = getattr(result_obj, 'ub_list', []) if result_obj else []
#             if lb_list and ub_list and len(lb_list) == len(ub_list):
#                 print("[history] WARNING: on_iteration_end callback recorded nothing; falling back to result lists.")
#                 n = len(lb_list)
#                 for idx, (lb, ub) in enumerate(zip(lb_list, ub_list)):
#                     gap = abs(ub - lb) / abs(ub) if ub not in (0, float('inf')) else 1.0
#                     history_data.append({
#                         "time": runtime * (idx + 1) / n,
#                         "lb": lb,
#                         "ub": ub,
#                         "gap": gap,
#                     })
        
#         # 3. Extract results from BendersLib's result object
#         result_obj = getattr(benders, "result", None)
#         status = getattr(result_obj, "status", "UNKNOWN") if result_obj else "UNKNOWN"
#         obj_val = getattr(result_obj, "obj", float("inf")) if result_obj else float("inf")
#         bound = getattr(result_obj, "bound", 0.0) if result_obj else 0.0
#         gap = getattr(result_obj, "gap", 1.0) if result_obj else 1.0
#         runtime = getattr(result_obj, "solve_time", runtime) if result_obj else runtime

#         res = {
#             "upper_bound": obj_val,
#             "lower_bound": bound,
#             "gap": gap,
#             "runtime": runtime,
#             "nodes": getattr(result_obj, "iteration", 0),
#             "history": history_data
#         }

#         # 4. Output active routes and optimal schedule
#         if status in ["OPTIMAL", "TIME_LIMIT"] or obj_val < float("inf"):
#             print("\n" + "=" * 60)
#             print(" BENDERS OPTIMAL SOLUTION FOUND ")
#             print("=" * 60)
#             print(f"Total Expected Cost: {obj_val:.2f}\n")
            
#             sol_dict = getattr(result_obj, "solution", {})
            
#             print("--- Active Routes ---")
#             active_edges = [(i, j) for (i, j), var in x_vars.items() if sol_dict.get(var.VarName, 0) > 0.5]
#             for i, j in active_edges:
#                 print(f"Route Edge: ({i} -> {j})")
            
#             print("\n--- Appointment Times ---")
#             for i, var in t_vars.items():
#                 print(f"Customer {i} Scheduled Time: {sol_dict.get(var.VarName, 0):.2f}")

#         return res


#     @staticmethod
#     def _create_master_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict, gp.tupledict]:
#         fleet_estimator = FleetSizeEstimator(data=data)
#         lb_fleet, lu_fleet = fleet_estimator.calculate_bounds()
#         m_hat = fleet_estimator.evaluate_best_m(l_l=lb_fleet, l_u=lu_fleet)

#         mp = Model("MasterModel")

#         I: List[int] = list(range(1, data.num_customers+1))
#         V: List[int] = [0] + I
#         E: List[Tuple[int, int]] = [(i,j) for i in V for j in V if i!=j]

#         L = data.shift_time

#         # 1st STAGE DECISION VARIABLES
#         x_vars = mp.addVars(E, lb=0, ub=1, vtype=GRB.BINARY, name="x")
#         t_vars = mp.addVars(I, lb=0, ub=data.shift_time, vtype=GRB.CONTINUOUS, name="t")
#         y_vars = mp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="y")

#         # MASTER CONSTRAINTS
#         mp.addConstr(gp.quicksum(x_vars[0,i] for i in I) <= m_hat)
#         mp.addConstrs(gp.quicksum(x_vars[i,j] for i in V if i != j ) == 1 for j in I)
#         mp.addConstrs(gp.quicksum(x_vars[i,j] - x_vars[j, i] for i in V if i != j ) == 0 for j in I)
#         mp.addConstr(gp.quicksum(x_vars[0,i] - x_vars[i,0] for i in I) == 0)

#         lo = min(s["travel_times"][0][i] for s in data.scenarios for i in I )                 # lower bound for customer i in I
#         up = {i: L - min(s["service_times"][i] for s in data.scenarios) for i in I}                # upper bounds for customers i in I
        
#         mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * min((s["service_times"][i] + s["travel_times"][i][j] ) for s in data.scenarios) for (i, j) in E if i!=0 and j!=0)

#         mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * (lo - up[i]) for (i,j) in E if i!= 0 and j!= 0)
#         mp.addConstrs(y_vars[i, j] <= x_vars[i, j] * (up[j] - lo) for (i,j) in E if i!= 0 and j!= 0)
#         mp.addConstrs(y_vars[i, j] <= t_vars[j] - t_vars[i] - (lo - up[i]) + x_vars[i, j] * (lo - up[i]) for (i, j) in E if i!=0 and j!=0)
#         mp.addConstrs(y_vars[i, j] >= t_vars[j] - t_vars[i] - (up[j] - lo) + x_vars[i, j] * (up[j] - lo) for (i, j) in E if i!=0 and j!=0)
#         mp.addConstrs(t_vars[i] + data.estimated_service_times[i] + gp.quicksum(data.estimated_travel_times[i][j] * x_vars[i, j] for j in V if j!=i) <= L for i in I)

#         # Master Objective (First-stage Costs only)
#         obj = data.hiring_cost * gp.quicksum(x_vars[i,0] for i in I) + gp.quicksum(data.distance_matrix[i][j] * x_vars[i,j] for (i,j) in E)
#         mp.setObjective(obj, GRB.MINIMIZE)
#         mp.update()

#         return mp, x_vars, t_vars, y_vars

#     @staticmethod
#     def _create_subproblems(data: Data) -> List[Tuple[Model, float]]:
#         sub_models = []
#         I: List[int] = list(range(1, data.num_customers+1))
#         V: List[int] = [0] + I
#         E: List[Tuple[int, int]] = [(i,j) for i in V for j in V if i!=j]

#         L = data.shift_time
#         theta = data.max_overtime
#         W = data.time_windows

#         for s in data.scenarios:
#             omega = s["scenario_id"]
#             tau = s["travel_times"]
#             serv = s["service_times"]
#             prob = s["probability"]
#             serv[0] = 0

#             sp = Model(f"Sub_{omega}")

#             # LINKING VARIABLES: Must use the exact same names as the Master Problem
#             x_sub = sp.addVars(E, lb=0, ub=1, vtype=GRB.CONTINUOUS, name="x")
#             t_sub = sp.addVars(I, lb=0, ub=L, vtype=GRB.CONTINUOUS, name="t")

#             # 2nd STAGE RECOURSE VARIABLES
#             a_vars = sp.addVars(V, lb=0, ub=L, vtype=GRB.CONTINUOUS, name="a")
#             h_vars = sp.addVars(V, lb=0, ub=L, vtype=GRB.CONTINUOUS, name="h")
#             w_vars = sp.addVars(V, lb=0, ub=L, vtype=GRB.CONTINUOUS, name="w")
#             g_vars = sp.addVars(I, lb=0, ub=theta, vtype=GRB.CONTINUOUS, name="g")
#             gamma_vars = sp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="gamma")
#             delta_vars = sp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="delta")
#             pi_vars = sp.addVars(I, lb=0, vtype=GRB.CONTINUOUS, name="pi")
#             eta_vars = sp.addVars(I, lb=0, vtype=GRB.CONTINUOUS, name="eta")

#             # SUBPROBLEM CONSTRAINTS (Using x_sub and t_sub)
#             sp.addConstrs(a_vars[j] == gp.quicksum(gamma_vars[i,j] + delta_vars[i,j] + (serv[i] + tau[i][j]) * x_sub[i,j] for i in V if i!=j) for j in I)
#             sp.addConstrs(g_vars[i] >= pi_vars[i] + eta_vars[i] + (serv[i] + tau[i][0] - L) * x_sub[i,0] for i in I)
#             sp.addConstrs(h_vars[i] >= t_sub[i] - W - a_vars[i] for i in I)
#             sp.addConstrs(w_vars[i] >= a_vars[i] - (t_sub[i] + W) for i in I)

#             lb_a = {i: min([tau[0][j] + serv[j] for j in I if j != i] + [tau[0][i]]) for i in I}
#             ub_a = {i: L + theta - serv[i] for i in I}
#             ub_a[0] = 0; lb_a[0] = 0

#             sp.addConstrs(gamma_vars[i,j] <= ub_a[i]*x_sub[i,j] for (i,j) in E)
#             sp.addConstrs(gamma_vars[i,j] >= lb_a[i]*x_sub[i,j] for (i,j) in E)
#             sp.addConstrs(gamma_vars[i,j] <= a_vars[i] - lb_a[i]*(1-x_sub[i,j]) for (i,j) in E)
#             sp.addConstrs(gamma_vars[i,j] >= a_vars[i] - ub_a[i]*(1-x_sub[i,j]) for (i,j) in E)

#             sp.addConstrs(delta_vars[i,j] <= h_vars[i] for (i,j) in E)
#             sp.addConstrs(delta_vars[i,j] <= L*x_sub[i,j] for (i,j) in E)
#             sp.addConstrs(delta_vars[i,j] >= h_vars[i] - L*(1-x_sub[i,j]) for (i,j) in E)

#             sp.addConstrs(pi_vars[i] <= ub_a[i]*x_sub[i,0] for i in I)
#             sp.addConstrs(pi_vars[i] >= lb_a[i]*x_sub[i,0] for i in I)
#             sp.addConstrs(pi_vars[i] <= a_vars[i] - lb_a[i]*(1-x_sub[i,0]) for i in I)
#             sp.addConstrs(pi_vars[i] >= a_vars[i] - ub_a[i]*(1-x_sub[i,0]) for i in I)

#             sp.addConstrs(eta_vars[i] <= h_vars[i] for i in I)
#             sp.addConstrs(eta_vars[i] <= L*x_sub[i,0] for i in I)
#             sp.addConstrs(eta_vars[i] >= h_vars[i] - L*(1-x_sub[i,0]) for i in I)

#             # Subproblem Objective (Raw cost only, BendersLib handles the probability scaling)
#             obj = (
#                     # data.c_idle * gp.quicksum(h_vars[i] for i in I) + \
#                     # data.c_wait * gp.quicksum(w_vars[i] for i in I) + \
#                     data.c_over * gp.quicksum(g_vars[i] for i in I)
#                   )
            
#             sp.setObjective(obj, GRB.MINIMIZE)
#             sp.update()

#             sub_models.append((sp, prob))
            
#         return sub_models

import gurobipy as gp
from gurobipy import Model, GRB
from typing import List, Tuple, Dict, Any
import time

from src.data import Data
from gr.handlers.fleet_size_estimator import FleetSizeEstimator
from gr.callbacks.history_tracker import HistoryTracker

# Import BendersLib components
from benderslib import AnnotatedBenders, ClassicalBenders, BendersParams
from benderslib.solvers import Gurobi

class BendersDecompositionSolver:
    """
    Solves the 2-Stage Stochastic VRPTW using Classical Benders Decomposition via BendersLib.
    """
    @staticmethod
    def solve(data: Data):
        # 1. Generate the monolithic model
        model, x_vars, t_vars, y_vars = BendersDecompositionSolver._create_extensive_model(data=data)

        # 2. Identify all first-stage decision variables to pass as complicating variables
        # complicating_vars = list(x_vars.values()) + list(t_vars.values()) + list(y_vars.values())
        complicating_vars = (
                [var.VarName for var in x_vars.values()] +
                [var.VarName for var in t_vars.values()] +
                [var.VarName for var in y_vars.values()]
            )   
        # for var in model.getVars():
        #     # First-stage decisions: x (routing), t (appointment times), and y (McCormick auxiliaries)
        #     if var.VarName.startswith("x[") or var.VarName.startswith("t[") or var.VarName.startswith("y["):
        #         complicating_vars.append(var.VarName)

        
        # 3. Create and solve using Annotated Benders decomposition
        benders = AnnotatedBenders(
            model,
            solver=Gurobi,
            complicating_vars=complicating_vars,
            benders=ClassicalBenders,
            params=BendersParams(time_limit=1800)
        )

        
        start_time = time.time()
        history_tracker = HistoryTracker(start_time=start_time)
        benders.register(history_tracker)
        benders.solve()
        runtime = time.time() - start_time

        history_data = history_tracker.history

        if not history_data:
            # Fallback: BendersResult always exposes lb_list/ub_list/obj_list
            # (indexed by iteration, no timestamps) even if the callback
            # somehow recorded nothing -- better than an empty history.
            result_obj = getattr(benders, 'result', None)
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
        
        
        
        # 4. Extract results from BendersLib's result object
        result_obj = getattr(benders, "result", None)
        status = getattr(result_obj, "status", "UNKNOWN") if result_obj else "UNKNOWN"
        obj_val = getattr(result_obj, "obj", float("inf")) if result_obj else float("inf")
        bound = getattr(result_obj, "bound", 0.0) if result_obj else 0.0
        gap = getattr(result_obj, "gap", 1.0) if result_obj else 1.0
        runtime = getattr(result_obj, "solve_time", time.time() - start_time) if result_obj else time.time() - start_time

        res = {
            "upper_bound": obj_val,
            "lower_bound": bound,
            "gap": gap,
            "runtime": runtime,
            "nodes": getattr(result_obj, "iteration", 0), # Benders iterations roughly correspond to node progression
            "history":history_data # Tracked automatically in log instead
        }

        # 5. Output active routes and optimal schedule
        if status in ["OPTIMAL", "TIME_LIMIT"] or obj_val < float("inf"):
            print("\n" + "=" * 60)
            print(" BENDERS OPTIMAL SOLUTION FOUND ")
            print("=" * 60)
            print(f"Total Expected Cost: {obj_val:.2f}\n")
            
            sol_dict = getattr(result_obj, "solution", {})
            
            print("--- Active Routes ---")
            active_edges = [(i, j) for (i, j), var in x_vars.items() if sol_dict.get(var.VarName, 0) > 0.5]
            for i, j in active_edges:
                print(f"Route Edge: ({i} -> {j})")
            
            print("\n--- Appointment Times ---")
            for i, var in t_vars.items():
                print(f"Customer {i} Scheduled Time: {sol_dict.get(var.VarName, 0):.2f}")

        return res


    @staticmethod
    def _create_extensive_model(data: Data) -> Tuple[Model, gp.tupledict, gp.tupledict, gp.tupledict]:

        # ESTIMATE FLEET SIZE
        fleet_estimator = FleetSizeEstimator(data=data)
        lb_fleet, lu_fleet = fleet_estimator.calculate_bounds()
        m_hat  = fleet_estimator.evaluate_best_m(l_l=lb_fleet, l_u=lu_fleet)


        mp = Model("MonolithicModel")
        mp.Params.TimeLimit = 1800

        # INDEX SETS
        I: List[int] = list(range(1, data.num_customers+1))                           
        V: List[int] = [0] + I                                                        
        E: List[Tuple[int, int]] = [(i,j) for i in V for j in V if i!=j]              

        L = data.shift_time
        theta = data.max_overtime
        W = data.time_windows

        # 1st STAGE DECISION VARIABLES
        x_vars = mp.addVars(E, lb=0, ub=1, vtype=GRB.BINARY, name="x")                                 
        t_vars = mp.addVars(I, lb=0, ub=data.shift_time, vtype=GRB.CONTINUOUS, name="t")               

        # 2nd STAGE DECISION VARIABLES
        a_vars, h_vars, w_vars, g_vars = {}, {}, {}, {}             
        gamma_vars, delta_vars, pi_vars, eta_vars = {}, {}, {}, {}  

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
        mp.addConstr(gp.quicksum(x_vars[0,i] for i in I) <= m_hat)                                      
        mp.addConstrs(gp.quicksum(x_vars[i,j] for i in V if i != j ) == 1 for j in I)                   
        mp.addConstrs(gp.quicksum(x_vars[i,j] - x_vars[j, i] for i in V if i != j ) == 0 for j in I)    
        mp.addConstr(gp.quicksum(x_vars[0,i] - x_vars[i,0] for i in I) == 0)                            

        # McCormick Envelopes
        y_vars = mp.addVars(E, lb=0, vtype=GRB.CONTINUOUS, name="y")            

        lo = min(data.estimated_travel_times[0][i] for i in I)                   # lower bound for customer i in I
        up = {i: data.shift_time - data.estimated_service_times[i] for i in I }  # upper bounds for customers i in I
        
        mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * min((s["service_times"][i] + s["travel_times"][i][j] ) for s in data.scenarios) for (i, j) in E if i!=0 and j!=0)

        mp.addConstrs(y_vars[i, j] >= x_vars[i, j] * (lo - up[i]) for (i,j) in E if i!= 0 and j!= 0)
        mp.addConstrs(y_vars[i, j] <= x_vars[i, j] * (up[j] - lo) for (i,j) in E if i!= 0 and j!= 0)
        mp.addConstrs(y_vars[i, j] <= t_vars[j] - t_vars[i] - (lo - up[i]) + x_vars[i, j] * (lo - up[i]) for (i, j) in E if i!=0 and j!=0)
        mp.addConstrs(y_vars[i, j] >= t_vars[j] - t_vars[i] - (up[j] - lo) + x_vars[i, j] * (up[j] - lo) for (i, j) in E if i!=0 and j!=0)

        mp.addConstrs(t_vars[i] + data.estimated_service_times[i] + gp.quicksum(data.estimated_travel_times[i][j] * x_vars[i, j] for j in V if j!=i) <= L for i in I)


        # SUBPROBLEM CONSTRAINTS
        for s in data.scenarios:
            omega = s["scenario_id"]
            tau   = s["travel_times"]
            serv  = s["service_times"]
            serv[0] = 0     

            mp.addConstrs(a_vars[omega][j] == gp.quicksum(gamma_vars[omega][i,j] + delta_vars[omega][i,j] + (serv[i] + tau[i][j]) * x_vars[i,j] for i in V if i!=j) for j in I)
            mp.addConstrs(g_vars[omega][i] >= pi_vars[omega][i] + eta_vars[omega][i] + (serv[i] + tau[i][0] - L) * x_vars[i,0] for i in I)
            mp.addConstrs(h_vars[omega][i] >= t_vars[i] - W - a_vars[omega][i] for i in I)
            mp.addConstrs(w_vars[omega][i] >= a_vars[omega][i] - (t_vars[i] + W) for i in I)

            # a_vars bounds
            lb_a = {i: min([tau[0][j] + serv[j] for j in I if j != i] + [tau[0][i]]) for i in I}
            ub_a = {i: L + theta - serv[i] for i in I}

            ub_a[0] = 0; lb_a[0] = 0

            # McCormick Inequalities
            mp.addConstrs(gamma_vars[omega][i,j] <= ub_a[i]*x_vars[i,j] for (i,j) in E)
            mp.addConstrs(gamma_vars[omega][i,j] >= lb_a[i]*x_vars[i,j] for (i,j) in E)
            mp.addConstrs(gamma_vars[omega][i,j] <= a_vars[omega][i] - lb_a[i]*(1-x_vars[i,j]) for (i,j) in E)
            mp.addConstrs(gamma_vars[omega][i,j] >= a_vars[omega][i] - ub_a[i]*(1-x_vars[i,j]) for (i,j) in E)

            mp.addConstrs(delta_vars[omega][i,j] <= h_vars[omega][i] for (i,j) in E)
            mp.addConstrs(delta_vars[omega][i,j] <= L*x_vars[i,j] for (i,j) in E)
            mp.addConstrs(delta_vars[omega][i,j] >= h_vars[omega][i] - L*(1-x_vars[i,j]) for (i,j) in E)

            mp.addConstrs(pi_vars[omega][i] <= ub_a[i]*x_vars[i,0] for i in I)
            mp.addConstrs(pi_vars[omega][i] >= lb_a[i]*x_vars[i,0] for i in I)
            mp.addConstrs(pi_vars[omega][i] <= a_vars[omega][i] - lb_a[i]*(1-x_vars[i,0]) for i in I)
            mp.addConstrs(pi_vars[omega][i] >= a_vars[omega][i] - ub_a[i]*(1-x_vars[i,0]) for i in I)

            mp.addConstrs(eta_vars[omega][i] <= h_vars[omega][i] for i in I)
            mp.addConstrs(eta_vars[omega][i] <= L*x_vars[i,0] for i in I)
            mp.addConstrs(eta_vars[omega][i] >= h_vars[omega][i] - L*(1-x_vars[i,0]) for i in I)

        obj = gp.LinExpr(0.0)

        # Master Objective
        obj += data.hiring_cost * gp.quicksum(x_vars[i,0] for i in I) + gp.quicksum(data.distance_matrix[i][j] * x_vars[i,j] for (i,j) in E)

        # Second Stage Expected Cost
        for s in data.scenarios:
            omega = s["scenario_id"]
            obj += s["probability"] * (
                                        # data.c_idle * gp.quicksum(h_vars[omega][i] for i in I) + \
                                        # data.c_wait * gp.quicksum(w_vars[omega][i] for i in I) + \
                                        data.c_over * gp.quicksum(g_vars[omega][i] for i in I) 
                                        )

        mp.setObjective(obj, GRB.MINIMIZE)
        mp.update()

        return mp, x_vars, t_vars, y_vars