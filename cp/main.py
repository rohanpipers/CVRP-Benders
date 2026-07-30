from cplex.src.dataloader import Dataloader
from cplex.src.point_estimators import  (
    calculate_expected_times,
    calculate_best_case_times, 
    calculate_worst_case_times, 
    calculate_percentile_times )

from cplex.src.models.base_benders import BaseBenders

if __name__ == "__main__":
    # Example usage of the Dataloader class
    num_customers = 20
    num_samples = 100
    customer_id = 1

    # Load data using the expected times estimator
    data = Dataloader.load_data(
        num_customers=num_customers,
        num_samples=num_samples,
        customer_id=customer_id,
        estimator_func=calculate_expected_times,
        # target_quantile=0.6
    )

    BaseBenders.solve(data)

    # print("Coordinates:\n", data.coords)
    # print("Distance Matrix:\n", data.distance_matrix)
    # print("Estimated Service Times:\n", data.estimated_service_times)
    # print("Estimated Travel Times:\n", data.estimated_travel_times)