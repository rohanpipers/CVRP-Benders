import os
import numpy as np


def generate_customer_locations(num_customers, num_samples):
    """
    Generate random customer locations and save them to a txt file

    Parameters:
    - num_customers: Number of customers to generate.
    - num_samples: Number of samples to generate.
    - output_dir: Directory where the output file will be saved.
    """
    
    depot = np.array([[0.0, 0.0]])

    for sample_id in range(num_samples):
        # Generate uniform random coordinates across a 50x50 km grid
        # Each row is a [X, Y] pair
        customer_coordinates = np.round(np.random.uniform(-25, 25, size=(num_customers, 2)), 2)

        full_coordinates = np.vstack((depot, customer_coordinates, depot))
        # Save the layout as a list of coordinate dictionaries
        # all_samples_for_size[f"sample_{sample_id}"] = {
        #     "customers": [{"x": float(coord[0]), "y": float(coord[1])} for coord in customer_coordinates]
        # }

        # Ensure the output directory exists
        output_dir = os.path.join(os.getcwd(), f"data/input/cus{num_customers}{sample_id}")
        os.makedirs(output_dir, exist_ok=True)

        # Save the generated data to a JSON file
        output_file_path = os.path.join(output_dir, "loc.txt")

        with open(output_file_path, "w") as f:
            f.write("\n".join([f"{coord[0]} {coord[1]}" for coord in full_coordinates]))

        print(f"Generated {num_samples} samples of {num_customers} customers each and saved to {output_file_path}.")
    

if __name__ == "__main__":
    # Example usage
    num_customers = 40   # Number of customers
    num_samples = 10     # Number of samples to generate
    generate_customer_locations(num_customers, num_samples)
