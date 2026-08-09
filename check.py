import numpy as np
from dataclasses import dataclass
from typing import List, Dict, Any

# Import your orchestrator from your existing file
from gr.extensive_form_solver import ExtensiveFormSolver
from gr.combinatorial_benders_solver import CombinatorialBendersSolver
from gr.optimized_benders import OptimizedBenders
from gr.exact_benders import ExactBenders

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
# 2. Build Toy Data Payload
# ==============================================================================
def create_toy_instance() -> Data:
    num_cust = 2
    
    # Coordinates for a perfect U-shape route
    # Node 0: Start Depot, Node 1: Cust 1, Node 2: Cust 2, Node 3: End Depot
    coords = np.array([
        [0.0, 0.0],   # Start (0)
        [0.0, 10.0],  # Cust 1 (1)
        [10.0, 10.0], # Cust 2 (2)
        [10.0, 0.0]   # End (3)
    ])
    
    # Deterministic Distances (Manhattan-ish)
    dist = [
        [0.0, 10.0, 14.1, 10.0],
        [10.0, 0.0, 10.0, 14.1],
        [14.1, 10.0, 0.0, 10.0],
        [10.0, 14.1, 10.0, 0.0]
    ]
    
    # Scenario 1: Perfect Traffic, Fast Service (50% prob)
    s1_travel = np.array(dist)
    s1_service = np.array([0.0, 5.0, 5.0, 0.0])
    
    # Scenario 2: Bad Traffic (1.5x), Slow Service (50% prob)
    s2_travel = np.array(dist) * 1.5
    s2_service = np.array([0.0, 8.0, 8.0, 0.0])
    
    # Expected estimates for the Root Node Estimator
    est_travel = (s1_travel + s2_travel) / 2
    est_service = (s1_service + s2_service) / 2

    scenarios = [
        {
            "scenario_id": 1, 
            "probability": 0.5, 
            "travel_times": s1_travel.tolist(), 
            "service_times": s1_service.tolist()
        },
        {
            "scenario_id": 2, 
            "probability": 0.5, 
            "travel_times": s2_travel.tolist(), 
            "service_times": s2_service.tolist()
        }
    ]

    return Data(
        num_customers=num_cust,
        num_samples=2,
        coords=coords,
        distance_matrix=dist,
        hiring_cost=50.0,       # Base cost for using a vehicle
        shift_time=50.0,        # Standard shift
        max_overtime=20.0,      # Max allowed overtime
        c_wait=2.0,             # Penalty for being late
        c_idle=2.0,             # Penalty for being early
        c_over=5.0,             # Penalty for overtime
        time_windows=2.0,       # +/- 2 time units of grace period
        scenarios=scenarios,
        estimated_travel_times=est_travel,
        estimated_service_times=est_service
    )

# ==============================================================================
# 3. Execution
# ==============================================================================
if __name__ == "__main__":
    print("="*50)
    print(" INITIALIZING STOCHASTIC TOY EXAMPLE ")
    print("="*50)
    
    # 1. Generate the toy data
    toy_data = create_toy_instance()
    
    # 2. Instantiate the BaseBenders class from your complete_2.py file
    # benders = BaseBenders()
    # benders = ExtensiveFormSolver()
    benders = OptimizedBenders()
    # benders = ExactBenders()  # Use the exact Benders implementation

    
    # 3. Run the solver
    result = benders.solve(toy_data)
    
    # 4. Final verification
    if result:
        print("\n=== TOY EXAMPLE VERIFICATION ===")
        print(f"Is optimal routing 0->1->2->3? : {(0,1) in result['active_edges'] and (1,2) in result['active_edges'] and (2,3) in result['active_edges']}")
        print(f"Edges: {result['active_edges']}")