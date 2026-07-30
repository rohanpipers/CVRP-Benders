import numpy as np
from dataclasses import dataclass
from typing import List, Dict, Any

# Ensure this matches the name of your orchestrator file!
from cplex.bendersAI import BaseBenders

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
    # Straight line coordinates
    coords = np.array([[0,0], [10,0], [25,0], [40,0], [50,0]])
    
    # 1. Scenarios
    # Scenario 1: Jam on 1->2
    s1_tau = build_apsp([10.0, 25.0, 5.0, 10.0])
    
    # Scenario 2: Jam on 2->3
    s2_tau = build_apsp([10.0, 5.0, 25.0, 10.0])
    
    est_travel = (s1_tau + s2_tau) / 2
    s_service = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

    scenarios = [
        {"scenario_id": 1, "probability": 0.5, "travel_times": s1_tau.tolist(), "service_times": s_service.tolist()},
        {"scenario_id": 2, "probability": 0.5, "travel_times": s2_tau.tolist(), "service_times": s_service.tolist()}
    ]

    return Data(
        num_customers=num_cust, num_samples=2, coords=coords, distance_matrix=est_travel.tolist(),
        hiring_cost=50.0,       
        shift_time=60.0,       # Strict shift time
        max_overtime=100.0,      
        c_wait=4.0,            # High wait penalty
        c_idle=1.0,            # Low idle penalty
        c_over=100.0,          # MASSIVE Overtime Penalty 
        time_windows=0.0,      # Strict appointments (W=0)
        scenarios=scenarios,
        estimated_travel_times=est_travel,
        estimated_service_times=s_service
    )

if __name__ == "__main__":
    print("="*60)
    print(" EXECUTING: THE CASCADING DELAY PARADOX ")
    print("="*60)
    
    hard_data = create_hard_instance()
    benders = BaseBenders()
    
    result = benders.solve(hard_data)
    
    if result:
        print("\n=== HARD INSTANCE VERIFICATION ===")
        print(f"Optimal Routing Found: {(0,1) in result['active_edges'] and (1,2) in result['active_edges'] and (2,3) in result['active_edges'] and (3,4) in result['active_edges']}")
        print(f"Expected Minimum Objective: 130.00")
        print(f"Solver Actual Objective:    {result['upper_bound']:.2f}")
        
        if abs(result['upper_bound'] - 130.0) < 1e-4:
            print("\nSTATUS: SUCCESS! Your solver perfectly navigated the stochastic paradox.")
        else:
            print("\nSTATUS: FAILED. Check the callback cut tolerances.")