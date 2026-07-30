import json
from typing import Callable, Tuple, Any
from scipy.spatial import distance_matrix
import numpy as np

from src.data import Data
from src.point_estimators import  (
    calculate_expected_times,
    calculate_best_case_times, 
    calculate_worst_case_times, 
    calculate_percentile_times )


BASE_DIR = "data/input"

class Dataloader:
    """
    This class handles the loading of data
    """

    @staticmethod
    def load_data(num_customers: int, num_samples: int, customer_id: int, estimator_func: Callable[..., Tuple[Any, Any]], **estimator_kwargs) -> Data:
        """
        Load instances for stochastic model
        """

        # Load customer locations
        with open(f"{BASE_DIR}/cus{num_customers}{customer_id}/loc.txt", "r") as f:
            coords = np.array([list(map(float, line.strip().split())) for line in f.readlines()])
        
        # Load uncertain scenarios for service and travel times
        with open(f"{BASE_DIR}/cus{num_customers}{customer_id}/scenarios_{num_samples}.json", 'r') as f:
            scenarios = json.load(f)
        

        # Compute distance matrix based on coordinates
        dist_matrix = np.round(distance_matrix(coords, coords), 2)


        # compute estimated service and travel times based on scenarios
        estimated_service_times, estimated_travel_times = estimator_func(scenarios, **estimator_kwargs)


        # Return Data
        return Data(
            num_customers=num_customers,
            num_samples=num_samples,
            coords=coords,
            scenarios=scenarios,
            distance_matrix=dist_matrix,
            estimated_service_times=estimated_service_times,
            estimated_travel_times=estimated_travel_times,
            c_idle=2.5,
            c_wait=4.0,
            c_over=5.0,
            hiring_cost=100.0,
            shift_time=8.0*60,
            max_overtime=1.0*60,
            time_windows=1.0*60
        )
