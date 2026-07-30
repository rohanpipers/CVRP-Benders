import numpy as np
from typing import List, Dict, Any, Tuple


# MEAN TIMES
def calculate_expected_times(scenarios: List[Dict[str, Any]]) -> Tuple[np.ndarray, np.ndarray]:
    """
    Calculates the probability-weighted mean service and travel times 
    from a stochastic scenario JSON file.
    """

    # Figure out the matrix dimensions based on the first scenario
    num_nodes = len(scenarios[0]['service_times'])
    
    # Initialize empty arrays with zeros
    mean_service = np.zeros(num_nodes)
    mean_travel  = np.zeros((num_nodes, num_nodes))

    # Accumulate the weighted values
    for scenario in scenarios:
        p = scenario['probability']
        mean_service += p * np.array(scenario['service_times'])
        mean_travel  += p * np.array(scenario['travel_times'])

    # Round to 2 decimal places to match your earlier data formatting
    mean_service = np.round(mean_service, 2)
    mean_travel  = np.round(mean_travel, 2)

    return mean_service, mean_travel


# MIN TIMES
def calculate_best_case_times(scenarios: List[Dict[str, Any]]) -> Tuple[np.ndarray, np.ndarray]:
    """
    Extracts the absolute minimum service and travel times 
    across all scenarios, ignoring probabilities.
    """

    # 1. Stack all service times into a 2D array (Scenarios x Nodes)
    all_service = np.array([s['service_times'] for s in scenarios])
    
    # 2. Stack all travel times into a 3D array (Scenarios x Nodes x Nodes)
    all_travel = np.array([s['travel_times'] for s in scenarios])

    # 3. Find the minimum value looking "down" through all scenarios (axis 0)
    best_service = np.min(all_service, axis=0)
    best_travel  = np.min(all_travel, axis=0)

    return np.round(best_service, 2), np.round(best_travel, 2)


# MAX TIMES
def calculate_worst_case_times(scenarios: List[Dict[str, Any]]) -> Tuple[np.ndarray, np.ndarray]:
    """
    Extracts the absolute maximum service and travel times 
    across all scenarios, ignoring probabilities.
    """

    # 1. Stack all service times into a 2D array (Scenarios x Nodes)
    all_service = np.array([s['service_times'] for s in scenarios])
    
    # 2. Stack all travel times into a 3D array (Scenarios x Nodes x Nodes)
    all_travel = np.array([s['travel_times'] for s in scenarios])

    # 3. Find the maximum value looking "down" through all scenarios (axis 0)
    worst_service = np.max(all_service, axis=0)
    worst_travel = np.max(all_travel, axis=0)

    return np.round(worst_service, 2), np.round(worst_travel, 2)


# QUANTILE TIMES
def weighted_quantile(values, weights, q):
    """
    Calculates a weighted quantile for a 1D array.
    - values: The data points (e.g., travel times for a specific edge).
    - weights: The probabilities of those data points.
    - q: The target quantile (0.5 for median, 0.75 for 3rd quartile).
    """
    # Sort the values and their corresponding weights
    sorter = np.argsort(values)
    sorted_values = np.array(values)[sorter]
    sorted_weights = np.array(weights)[sorter]
    
    # Calculate the cumulative sum of the probabilities
    cumulative_probs = np.cumsum(sorted_weights)
    
    # Normalize just in case the probabilities don't sum perfectly to 1.0
    cumulative_probs /= cumulative_probs[-1]
    
    # Interpolate to find the exact value at quantile 'q'
    return np.interp(q, cumulative_probs, sorted_values)


def calculate_percentile_times(scenarios: List[Dict[str, Any]], target_quantile: float=0.5):
    """
    Calculates the probability-weighted quantiles for service and travel times.
    """
    num_scenarios = len(scenarios)
    num_nodes = len(scenarios[0]['service_times'])
    
    # Extract probabilities and initialize output matrices
    probs = [s['probability'] for s in scenarios]
    q_service = np.zeros(num_nodes)
    q_travel = np.zeros((num_nodes, num_nodes))

    # 1. Calculate Quantiles for Service Times
    for i in range(num_nodes):
        # Gather the service time for node 'i' across ALL scenarios
        node_i_times = [s['service_times'][i] for s in scenarios]
        q_service[i] = weighted_quantile(node_i_times, probs, target_quantile)

    # 2. Calculate Quantiles for Travel Times
    for i in range(num_nodes):
        for j in range(num_nodes):
            if i != j:
                # Gather the travel time from 'i' to 'j' across ALL scenarios
                edge_ij_times = [s['travel_times'][i][j] for s in scenarios]
                q_travel[i, j] = weighted_quantile(edge_ij_times, probs, target_quantile)

    return np.round(q_service, 2), np.round(q_travel, 2)