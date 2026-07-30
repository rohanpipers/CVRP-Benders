import numpy as np
from dataclasses import dataclass
from typing import List, Dict, Any

# Import the orchestrator from your newly created Gurobi solver file
from gr.gurobi_stochastic_benders_solver import BaseBenders
from gr.extensive_form_solver import ExtensiveFormSolver
from gr.automated_benders_solver import BendersLibSolver
from gr.hybrid_benders_solver import HybridBendersSolver
from gr.combinatorial_benders_solver import CombinatorialBendersSolver
from gr.manual_benders import ManualBendersSolver
from gr.pareto_benders import StabilizedBendersSolver
from gr.analytical_benders_solver import AnalyticalBendersSolver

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
# 2. Build the "Cascading Delay Paradox" Data Payload
# ==============================================================================
def build_apsp(edges: List[float]) -> np.ndarray:
    """Builds a distance matrix that perfectly respects the triangle inequality."""
    n = len(edges) + 1
    mat = np.zeros((n, n))
    for i in range(n):
        for j in range(n):
            if i < j:
                mat[i, j] = sum(edges[i:j])
            elif i > j:
                mat[i, j] = sum(edges[j:i])
    return mat

def create_hard_instance() -> Data:
    num_cust = 3
    # Straight line coordinates for visualization if needed
    coords = np.array([[0,0], [10,0], [25,0], [40,0], [50,0]])
    
    # Scenario 1: Traffic Jam on Edge 1->2
    s1_tau = build_apsp([10.0, 25.0, 5.0, 10.0])
    
    # Scenario 2: Traffic Jam on Edge 2->3
    s2_tau = build_apsp([10.0, 5.0, 25.0, 10.0])
    
    # ---------------------------------------------------------
    # NEW PROBABILITIES: Skewed 80% / 20%
    # ---------------------------------------------------------
    p1 = 0.8
    p2 = 0.2
    
    est_travel = (s1_tau * p1) + (s2_tau * p2)
    s_service = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

    scenarios = [
        {"scenario_id": 0, "probability": p1, "travel_times": s1_tau.tolist(), "service_times": s_service.tolist()},
        {"scenario_id": 1, "probability": p2, "travel_times": s2_tau.tolist(), "service_times": s_service.tolist()}
    ]

    return Data(
        num_customers=num_cust, 
        num_samples=2, 
        coords=coords, 
        distance_matrix=est_travel.tolist(),
        hiring_cost=50.0,       
        shift_time=80.0,       # Strict shift time (L=60)
        max_overtime=100.0,      
        c_wait=4.0,            # High wait penalty
        c_idle=1.0,            # Low idle penalty
        c_over=100.0,          # MASSIVE Overtime Penalty 
        time_windows=0.0,      # Strict appointments (W=0)
        scenarios=scenarios,
        estimated_travel_times=est_travel,
        estimated_service_times=s_service
    )

# ==============================================================================
# 3. Execution
# ==============================================================================
if __name__ == "__main__":
    print("="*60)
    print(" EXECUTING: THE ASYMMETRIC DELAY PARADOX ")
    print("="*60)
    
    hard_data = create_hard_instance()
    
    # Toggle these to see the difference between Deterministic and Stochastic logic
    # solver = ExtensiveFormSolver() 
    # solver = ManualBendersSolver()
    # solver = HybridBendersSolver()
    solver = AnalyticalBendersSolver()
    # solver = BendersLibSolver()
    # solver = StabilizedBendersSolver()
    # solver = CombinatorialBendersSolver()
    
    result = solver.solve(hard_data)
    
    if result:
        print("\n=== ASYMMETRIC INSTANCE VERIFICATION ===")
        route_found = all(e in result['active_edges'] for e in [(0,1), (1,2), (2,3), (3,4)])
        
        print(f"Optimal Routing Found: {route_found}")
        
        # The new true Stochastic Global Optimum is 120.00
        # (The Deterministic Combinatorial heuristic will score 128.80)
        print(f"Expected True Stochastic Objective: 120.00")
        print(f"Solver Actual Objective:            {result['upper_bound']:.2f}")
        
        if abs(result['upper_bound'] - 120.0) < 1e-4:
            print("\nSTATUS: SUCCESS! The solver successfully hedged the 20% risk scenario.")
        else:
            print("\nSTATUS: DETERMINISTIC TRAP. The solver over-fitted to the 80% scenario averages.")