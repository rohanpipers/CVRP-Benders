from dataclasses import dataclass
import numpy as np
from typing import Any, Dict, List

@dataclass
class Data:
    """
    Dataclass to define parameters for the model
    """
    num_customers: int
    num_samples: int
    coords: np.ndarray
    scenarios: List[Dict[str, Any]]
    distance_matrix: np.ndarray
    estimated_service_times: np.ndarray
    estimated_travel_times: np.ndarray
    c_idle: float
    c_wait: float
    c_over: float
    hiring_cost: float
    shift_time: float
    max_overtime: float
    time_windows: float
