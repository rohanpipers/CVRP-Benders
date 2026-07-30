import os
import json
import numpy as np
from sklearn.cluster import KMeans
from scipy.spatial import distance_matrix

def batch_process_locations(base_dir):
    """
    Iterates through all subdirectories in base_dir/input, reads loc.txt,
    runs Monte Carlo + K-Means clustering, and saves the scenarios as JSON.
    Values are rounded to 2 decimal places to save space and improve readability.
    """
    # ==========================================
    # 1. Distribution Parameters
    # ==========================================
    cv = 0.20
    sigma_lognorm = np.sqrt(np.log(1 + cv**2))
    mu_lognorm = - (sigma_lognorm**2) / 2

    mean_service = 45.0
    std_service = mean_service / 2.0
    shape_gamma = (mean_service / std_service)**2
    scale_gamma = (std_service**2) / mean_service

    num_samples = 200
    scenarios_to_generate = [5, 10, 20, 40, 60, 80, 100]

    input_dir = os.path.join(base_dir, 'input')
    
    if not os.path.exists(input_dir):
        print(f"Error: Could not find the directory '{input_dir}'")
        return

    # ==========================================
    # 2. Iterate and Process Customer Folders
    # ==========================================
    for folder_name in sorted(os.listdir(input_dir)):
        folder_path = os.path.join(input_dir, folder_name)
        
        if not os.path.isdir(folder_path):
            continue

        # if folder_name.startswith("cus10") or folder_name.startswith("cus20") or folder_name.startswith("cus30") or folder_name.startswith("cus40") or folder_name.startswith("cus5"):
        #     continue
            
        loc_file = os.path.join(folder_path, 'loc.txt')
        
        if not os.path.exists(loc_file):
            print(f"Skipping {folder_name}: No 'loc.txt' found.")
            continue

        print(f"\nProcessing {folder_name}...")
        
        coords = np.loadtxt(loc_file)
        N = len(coords)
        dist_matrix = distance_matrix(coords, coords) 

        # ==========================================
        # 3. Generate Monte Carlo Samples
        # ==========================================
        samples = []
        for _ in range(num_samples):
            service_times = np.random.gamma(shape=shape_gamma, scale=scale_gamma, size=N)
            multipliers = np.random.lognormal(mean=mu_lognorm, sigma=sigma_lognorm, size=(N, N))
            travel_times = dist_matrix * multipliers
            
            feature_vector = np.concatenate([service_times, travel_times.flatten()])
            samples.append(feature_vector)

        samples = np.array(samples)

        # ==========================================
        # 4. Cluster and Save JSON Scenarios
        # ==========================================
        for k in scenarios_to_generate:
            kmeans = KMeans(n_clusters=k, random_state=42, n_init=10)
            labels = kmeans.fit_predict(samples)
            centers = kmeans.cluster_centers_
            counts = np.bincount(labels, minlength=k)
            probs = counts / num_samples
            
            scenario_export = []
            for i in range(k):
                # TRUNCATION APPLIED HERE: np.round(..., 2)
                svc = np.round(centers[i][:N], 2).tolist()
                trv = np.round(centers[i][N:].reshape((N, N)), 2).tolist()
                
                scenario_export.append({
                    "scenario_id": i + 1,
                    "probability": round(float(probs[i]), 4), # Also rounding probability to 4 decimals for cleanliness
                    "cluster_count": int(counts[i]),
                    "service_times": svc,
                    "travel_times": trv
                })
            
            filename = os.path.join(folder_path, f"scenarios_{k}.json")
            with open(filename, 'w') as f:
                json.dump(scenario_export, f, indent=4)
                
            print(f"  -> Saved: scenarios_{k}.json")

if __name__ == "__main__":
    current_directory = os.path.dirname(os.path.abspath(__file__))
    batch_process_locations(current_directory)
    print("\nBatch processing complete.")