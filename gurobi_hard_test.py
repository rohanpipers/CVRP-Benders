# import numpy as np
# from dataclasses import dataclass
# from typing import List, Dict, Any

# # Import the orchestrator from your newly created Gurobi solver file
# from gr.gurobi_stochastic_benders_solver import BaseBenders
# from gr.extensive_form_solver import ExtensiveFormSolver
# from gr.automated_benders_solver import BendersLibSolver
# from gr.hybrid_benders_solver import HybridBendersSolver
# # from gr.combinatorial_benders_solver import CombinatorialBendersSolver
# from gr.manual_benders import ManualBendersSolver
# from gr.pareto_benders import StabilizedBendersSolver
# from gr.analytical_benders_solver import AnalyticalBendersSolver
# from gr.logic_based_benders_using_benderslib import CombinatorialBendersSolver
# from gr.optimized_benders import OptimizedBenders
# from gr.exact_benders import ExactBenders

# # ==============================================================================
# # 1. Mock Data Class 
# # ==============================================================================
# @dataclass
# class Data:
#     num_customers: int
#     num_samples: int
#     coords: np.ndarray
#     distance_matrix: List[List[float]]
#     hiring_cost: float
#     shift_time: float
#     max_overtime: float
#     c_wait: float
#     c_idle: float
#     c_over: float
#     time_windows: float
#     scenarios: List[Dict[str, Any]]
#     estimated_travel_times: np.ndarray
#     estimated_service_times: np.ndarray

# # ==============================================================================
# # 2. Build the "Cascading Delay Paradox" Data Payload
# # ==============================================================================
# def build_apsp(edges: List[float]) -> np.ndarray:
#     """Builds a distance matrix that perfectly respects the triangle inequality."""
#     n = len(edges) + 1
#     mat = np.zeros((n, n))
#     for i in range(n):
#         for j in range(n):
#             if i < j:
#                 mat[i, j] = sum(edges[i:j])
#             elif i > j:
#                 mat[i, j] = sum(edges[j:i])
#     return mat

# def create_hard_instance() -> Data:
#     num_cust = 3
#     # Straight line coordinates for visualization if needed
#     coords = np.array([[0,0], [10,0], [25,0], [40,0], [50,0]])
    
#     # Scenario 1: Traffic Jam on Edge 1->2
#     s1_tau = build_apsp([10.0, 25.0, 5.0, 10.0])
    
#     # Scenario 2: Traffic Jam on Edge 2->3
#     s2_tau = build_apsp([10.0, 5.0, 25.0, 10.0])
    
#     # ---------------------------------------------------------
#     # NEW PROBABILITIES: Skewed 80% / 20%
#     # ---------------------------------------------------------
#     p1 = 0.8
#     p2 = 0.2
    
#     est_travel = (s1_tau * p1) + (s2_tau * p2)
#     s_service = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

#     scenarios = [
#         {"scenario_id": 1, "probability": p1, "travel_times": s1_tau.tolist(), "service_times": s_service.tolist()},
#         {"scenario_id": 2, "probability": p2, "travel_times": s2_tau.tolist(), "service_times": s_service.tolist()}
#     ]

#     return Data(
#         num_customers=num_cust, 
#         num_samples=2, 
#         coords=coords, 
#         distance_matrix=est_travel.tolist(),
#         hiring_cost=50.0,       
#         shift_time=80.0,       # Strict shift time (L=60)
#         max_overtime=100.0,      
#         c_wait=4.0,            # High wait penalty
#         c_idle=1.0,            # Low idle penalty
#         c_over=100.0,          # MASSIVE Overtime Penalty 
#         time_windows=0.0,      # Strict appointments (W=0)
#         scenarios=scenarios,
#         estimated_travel_times=est_travel,
#         estimated_service_times=s_service
#     )

# # ==============================================================================
# # 3. Execution
# # ==============================================================================
# if __name__ == "__main__":
#     print("="*60)
#     print(" EXECUTING: THE ASYMMETRIC DELAY PARADOX ")
#     print("="*60)
    
#     hard_data = create_hard_instance()
    
#     # Toggle these to see the difference between Deterministic and Stochastic logic
#     # solver = ExtensiveFormSolver() 
#     # solver = ManualBendersSolver()
#     # solver = HybridBendersSolver()
#     # solver = AnalyticalBendersSolver()
#     # solver = CombinatorialBendersSolver()
#     # solver = BendersLibSolver()
#     # solver = StabilizedBendersSolver()
#     # solver = CombinatorialBendersSolver()
#     solver = OptimizedBenders()
#     # solver = ExactBenders()
    
#     result = solver.solve(hard_data)
    
#     if result:
#         print("\n=== ASYMMETRIC INSTANCE VERIFICATION ===")
#         route_found = all(e in result['active_edges'] for e in [(0,1), (1,2), (2,3), (3,4)])
        
#         print(f"Optimal Routing Found: {route_found}")
        
#         # The new true Stochastic Global Optimum is 120.00
#         # (The Deterministic Combinatorial heuristic will score 128.80)
#         print(f"Expected True Stochastic Objective: 120.00")
#         print(f"Solver Actual Objective:            {result['upper_bound']:.2f}")
        
#         if abs(result['upper_bound'] - 120.0) < 1e-4:
#             print("\nSTATUS: SUCCESS! The solver successfully hedged the 20% risk scenario.")
#         else:
#             print("\nSTATUS: DETERMINISTIC TRAP. The solver over-fitted to the 80% scenario averages.")


# import numpy as np
# from dataclasses import dataclass
# from typing import List, Dict, Any

# from gr.optimized_benders import OptimizedBenders

# # ==============================================================================
# # 1. Mock Data Class 
# # ==============================================================================
# @dataclass
# class Data:
#     num_customers: int
#     num_samples: int
#     coords: np.ndarray
#     distance_matrix: List[List[float]]
#     hiring_cost: float
#     shift_time: float
#     max_overtime: float
#     c_wait: float
#     c_idle: float
#     c_over: float
#     time_windows: float
#     scenarios: List[Dict[str, Any]]
#     estimated_travel_times: np.ndarray
#     estimated_service_times: np.ndarray

# # ==============================================================================
# # 2. Build a Simple, Predictable Instance (The "Trivial Two-Node" Case)
# # ==============================================================================
# def create_simple_instance() -> Data:
#     """
#     Creates a trivial 2-customer instance where the optimal solution is 
#     extremely easy to calculate by hand.

#     Node 0: Depot
#     Node 1: Customer 1
#     Node 2: Customer 2

#     Travel Times (Symmetric):
#     0 -> 1: 10
#     1 -> 2: 10
#     2 -> 0: 10
#     (All other edges are 20, enforcing the 0->1->2->0 route or 0->2->1->0)

#     Service Times: 0 for all.
#     """
#     num_cust = 2
    
#     # Distance/Travel Time Matrix
#     # We want the optimal route to clearly be Depot -> 1 -> 2 -> Depot (or reverse)
#     # Travel time for that route is 10 + 10 + 10 = 30.
#     dist_matrix = [
#         [0.0,  10.0, 20.0], # Depot to 1 is 10, Depot to 2 is 20
#         [10.0, 0.0,  10.0], # 1 to Depot is 10, 1 to 2 is 10
#         [20.0, 10.0, 0.0]   # 2 to Depot is 20, 2 to 1 is 10
#     ]
    
#     # We will use exactly one scenario so the "expected" time matches the matrix perfectly.
#     est_travel = np.array(dist_matrix)
#     s_service = np.array([0.0, 0.0, 0.0])

#     scenarios = [
#         {
#             "scenario_id": 1, 
#             "probability": 1.0, 
#             "travel_times": dist_matrix, 
#             "service_times": s_service.tolist()
#         }
#     ]

#     return Data(
#         num_customers=num_cust, 
#         num_samples=1, 
#         coords=np.zeros((3, 2)), # Dummy coordinates
#         distance_matrix=dist_matrix,
#         hiring_cost=100.0,      # High hiring cost ensures we use 1 vehicle instead of 2 
#         shift_time=50.0,        # Generous shift time (Total route is 30, so no overtime)
#         max_overtime=10.0,      
#         c_wait=5.0,            
#         c_idle=5.0,            
#         c_over=10.0,          
#         time_windows=0.0,       # Exact appointments needed
#         scenarios=scenarios,
#         estimated_travel_times=est_travel,
#         estimated_service_times=s_service
#     )

# # ==============================================================================
# # 3. Execution & Verification
# # ==============================================================================
# if __name__ == "__main__":
#     print("="*60)
#     print(" EXECUTING: TRIVIAL TWO-NODE INSTANCE ")
#     print("="*60)
    
#     simple_data = create_simple_instance()
    
#     # Use your optimized solver
#     solver = OptimizedBenders()
    
#     result = solver.solve(simple_data)
    
#     # ==============================================================================
#     # HAND-CALCULATED EXPECTATIONS
#     # ==============================================================================
#     # Best Route: Depot(0) -> Cust 1 -> Cust 2 -> Depot(0)
#     # Why?
#     # Route 0 -> 1 -> 2 -> 0: Distance = 10 + 10 + 20 = 40.
#     # Route 0 -> 2 -> 1 -> 0: Distance = 20 + 10 + 10 = 40.
#     # Let's say it picks 0 -> 1 -> 2 -> 0.
#     # 
#     # Master Objective:
#     # 1 Vehicle Hiring Cost = 100
#     # Routing Cost = 40
#     # Master Total = 140
#     #
#     # Subproblem (Recourse) Objective:
#     # Route time is 30. Shift is 50. Overtime = 0.
#     # We can perfectly schedule t_1 = 10 and t_2 = 20.
#     # Therefore, Wait = 0, Idle = 0.
#     # Expected Recourse Cost = 0.
#     #
#     # TOTAL EXPECTED OBJECTIVE: 140.00
#     # ==============================================================================
    
#     print("\n=== EXPECTED RESULTS ===")
#     print("Expected Optimal Objective: 140.00")
#     print("Expected Fleet Size: 1")
#     print("Expected Route: Either (0->1, 1->2, 2->0) OR (0->2, 2->1, 1->0)")
#     print("Expected Recourse Cost (Theta): 0.00")
    
#     print("\n(Note: Your solver script does not currently return a dictionary. ")
#     print(" You will need to inspect the stdout logs above to confirm the objective ")
#     print(" matches 140.00 and the route matches the expectations.)")

import numpy as np
from dataclasses import dataclass
from typing import List, Dict, Any

# from gr.exact_benders import ExactBenders
from gr.optimized_benders import OptimizedBenders
from gr.og_benders import OGBenders
from gr.annotated_benders import BendersDecompositionSolver
from gr.extensive_form_solver import ExtensiveFormSolver

# ==============================================================================
# 1. Mock Data Class 
# ==============================================================================
@dataclass
class Data:
    num_customers: int
    num_samples: int
    coords: np.ndarray
    distance_matrix: List[List[float]]
    hiring_cost: float
    shift_time: float
    max_overtime: float
    c_wait: float
    c_idle: float
    c_over: float
    time_windows: float
    scenarios: List[Dict[str, Any]]
    estimated_travel_times: np.ndarray
    estimated_service_times: np.ndarray

# ==============================================================================
# 2. Build the "Traffic Variance" Instance
# ==============================================================================
def create_stochastic_instance() -> Data:
    """
    Creates a 2-customer instance with a 50/50 chance of heavy traffic to Cust 1.
    
    Route Forced by distances: Depot -> 1 -> 2 -> Depot.
    
    Scenario 0 (50%): No Traffic. 
        Depot -> 1 takes 10 mins.
    Scenario 1 (50%): Traffic Jam. 
        Depot -> 1 takes 30 mins.
        
    All other edges take 10 mins in both scenarios.
    
    Penalties: Idle (early) and Wait (late) both cost 10 per minute.
    """
    num_cust = 2
    
    # Base expected travel times (used by Master)
    # 0->1 is 50% * 10 + 50% * 30 = 20
    # Everything else is 10 (or 100 to prevent bad routes)
    dist_matrix = [
        [0.0,  20.0, 100.0], 
        [100.0, 0.0,  10.0], 
        [10.0, 100.0, 0.0]   
    ]
    
    # Scenario 0: Clear Skies
    tau_0 = [
        [0.0,  10.0, 100.0],
        [100.0, 0.0,  10.0],
        [10.0, 100.0, 0.0]
    ]
    
    # Scenario 1: Traffic to Customer 1
    tau_1 = [
        [0.0,  30.0, 100.0],
        [100.0, 0.0,  10.0],
        [10.0, 100.0, 0.0]
    ]

    s_service = np.array([0.0, 0.0, 0.0])

    scenarios = [
        {"scenario_id": 1, "probability": 0.5, "travel_times": tau_0, "service_times": s_service.tolist()},
        {"scenario_id": 2, "probability": 0.5, "travel_times": tau_1, "service_times": s_service.tolist()}
    ]

    return Data(
        num_customers=num_cust, 
        num_samples=2, 
        coords=np.zeros((3, 2)), 
        distance_matrix=dist_matrix,
        hiring_cost=100.0,      
        shift_time=200.0,       # Extremely generous, no overtime interference
        max_overtime=50.0,      
        c_wait=0,            # Symmetrical penalties for easy math
        c_idle=0,            
        c_over=10.0,          
        time_windows=0.0,       
        scenarios=scenarios,
        estimated_travel_times=np.array(dist_matrix),
        estimated_service_times=s_service
    )

# ==============================================================================
# 3. Execution & Verification
# ==============================================================================
if __name__ == "__main__":
    print("="*60)
    print(" EXECUTING: STOCHASTIC VARIANCE INSTANCE ")
    print("="*60)
    
    data = create_stochastic_instance()
    
    # Use your optimized solver
    # solver = OptimizedBenders()
    # solver = BendersDecompositionSolver()
    solver = OGBenders()
    # solver = ExtensiveFormSolver()
    # solver = ExactBenders()
    
    solver.solve(data)
    
    # ==============================================================================
    # THE MATH BEHIND THE EXPECTED SOLUTION
    # ==============================================================================
    # 1. Route Cost (Master):
    #    Hiring = 100
    #    Route Expected Distance (0->1->2->0) = 20 + 10 + 10 = 40
    #    Base Master Cost = 140
    #
    # 2. Appointment Times (t1, t2) & Recourse:
    #    The arrival time at Cust 1 is either 10 (Scen 0) or 30 (Scen 1).
    #    If the Master picks t1 = 30 and t2 = 40 to hedge against the delay:
    #
    #    Evaluating Scenario 0 (Prob 0.5):
    #    - Driver arrives at Cust 1 at t=10. Appointment is 30. 
    #      Driver is Idle for 20 mins. Cost = 20 * 10 = 200.
    #    - Driver departs Cust 1 at t=30. Arrives at Cust 2 at t=40. Appointment is 40.
    #      Perfect! Cost = 0.
    #    - Scen 0 Total = 200.
    #
    #    Evaluating Scenario 1 (Prob 0.5):
    #    - Driver arrives at Cust 1 at t=30. Appointment is 30. Perfect! Cost = 0.
    #    - Driver departs Cust 1 at t=30. Arrives Cust 2 at t=40. Appointment is 40. Perfect! Cost=0.
    #    - Scen 1 Total = 0.
    #
    #    Expected Recourse (Theta) = (0.5 * 200) + (0.5 * 0) = 100.
    #
    # TOTAL OBJECTIVE = 140 (Master) + 100 (Recourse) = 240.00
    # ==============================================================================
    
    # print("\n=== EXPECTED RESULTS ===")
    # print("Expected Optimal Objective: 240.00")
    # print("Expected Fleet Size: 1")
    # print("Expected Total Recourse Cost (Sum of p * theta): 100.00")
    # print("(You should see theta_0 ≈ 200 and theta_1 = 0, or vice versa depending on t1/t2 choices)")