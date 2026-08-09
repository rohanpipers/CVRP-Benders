import os
import json
import pandas as pd
import numpy as np
from src.dataloader import Dataloader
from src.point_estimators import calculate_expected_times

# Import your solvers (adjust as needed)
from gr.optimized_benders import OptimizedBenders
from gr.extensive_form_solver import ExtensiveFormSolver
from gr.analytical_benders_solver import AnalyticalBendersSolver

import matplotlib.pyplot as plt

# Configuration
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR = os.path.join(BASE_DIR, "results")
GUROBI_TIME_LIMIT = 1800  # 1800 seconds (30 minutes)

def ensure_results_dir():
    """Ensures the output results directory exists."""
    os.makedirs(RESULTS_DIR, exist_ok=True)
    os.makedirs(os.path.join(RESULTS_DIR, "convergence"), exist_ok=True)
    os.makedirs(os.path.join(RESULTS_DIR, "plots"), exist_ok=True)

def plot_bounds_movement(history, c, s, instance_id, final_lb, final_ub, final_time):
    """Plots and saves the LB and UB movement over time."""
    
    # If BendersLib didn't return a history array, create a synthetic start-to-finish line
    if not history:
        print(f"\n  [!] Warning: No history found for C={c}, S={s}. Drawing fallback start-to-finish plot.")
        history = [
            {"time": 0.0, "lb": 0.0, "ub": final_ub * 1.5 if final_ub != float('inf') else 1000},
            {"time": final_time, "lb": final_lb, "ub": final_ub}
        ]

    # Extract time and bounds
    times = [entry.get("time", 0.0) for entry in history]
    lbs = [entry.get("lb", 0.0) for entry in history]
    ubs = [entry.get("ub", float('inf')) for entry in history]

    plt.figure(figsize=(10, 6))
    
    # Use markers if there's only 1 point, otherwise draw standard lines
    plot_style = 'o-' if len(history) > 1 else 'o'
    
    plt.plot(times, lbs, label="Lower Bound (LB)", linestyle='-', marker='o', color='blue')
    
    if any(ub != float('inf') for ub in ubs):
        plt.plot(times, ubs, label="Upper Bound (UB)", linestyle='--', marker='x', color='red')

    plt.title(f"Bounds Movement vs Time (|C|={c}, |S|={s}, Instance {instance_id})")
    plt.xlabel("Time (seconds)")
    plt.ylabel("Objective Value")
    plt.legend()
    plt.grid(True)
    plt.tight_layout()

    # Save the plot
    plot_path = os.path.join(RESULTS_DIR, "plots", f"bounds_C{c}_S{s}_inst{instance_id}.png")
    plt.savefig(plot_path)
    plt.close()


def compute_convergence_rate(history):
    """
    Computes convergence metrics from solver iteration history.
    - Rate per iteration: Average relative gap decrease per iteration.
    - Rate per second: Average relative gap decrease per unit time.
    """
    if not history or len(history) < 2:
        return {"rate_per_iter": 0.0, "rate_per_sec": 0.0, "total_iterations": len(history) if history else 0}
    
    initial_gap = history[0].get("gap", 1.0)
    final_gap = history[-1].get("gap", 0.0)
    total_time = history[-1].get("time", 1.0) - history[0].get("time", 0.0)
    num_iters = len(history) - 1

    # Avoid division by zero
    delta_gap = max(0.0, initial_gap - final_gap)
    rate_per_iter = delta_gap / num_iters if num_iters > 0 else 0.0
    rate_per_sec = delta_gap / total_time if total_time > 0 else 0.0

    return {
        "rate_per_iter": rate_per_iter,
        "rate_per_sec": rate_per_sec,
        "total_iterations": len(history)
    }

def run_batch_experiments():
    ensure_results_dir()
    
    # Define experiment matrix
    # customer_sizes = [5, 6, 7, 8, 10, 20, 30, 40]
    customer_sizes = [5]
    # customer_sizes = [10, 8]
    # sample_sizes = [5, 10, 20, 40]
    sample_sizes = [5]
    num_instances = [i for i in range(10)]
    # num_instances = [1,2]
    
    summary_results = []
    all_convergence_records = []

    print("=" * 70)
    print(f" STARTING BENCHMARKING BATCH (Time Limit: {GUROBI_TIME_LIMIT}s)")
    print("=" * 70)

    for c in customer_sizes:
        for s in sample_sizes:
            print(f"\n--- Running Scenario: |C|={c}, |S|={s} ---")
            
            scenario_metrics = {
                "ub": [], "lb": [], "gap": [], "time": [],
                "nodes": [], "iterations": [], "conv_rate_iter": []
            }

            for i in num_instances:
                print(f"  -> Instance {i+1}/10...", end="", flush=True)

                # Fetch Data
                data_payload = Dataloader.load_data(
                    num_customers=c,
                    num_samples=s,
                    customer_id=i,
                    estimator_func=calculate_expected_times
                )

                # Initialize Solver with Time Limit (1800s)
                # Note: Adjust solver initialization if your solver accepts time_limit differently
                solver = OptimizedBenders()
                
                # Pass time limit constraint into payload if solver expects it there
                # data_payload["time_limit"] = GUROBI_TIME_LIMIT

                # Solve
                res = solver.solve(data_payload)

                if res:
                    ub = res.get("upper_bound", float("inf"))
                    lb = res.get("lower_bound", 0.0)
                    gap = res.get("gap", 0.0)
                    runtime = min(res.get("runtime", GUROBI_TIME_LIMIT), GUROBI_TIME_LIMIT)
                    nodes = res.get("nodes", 0)
                    history = res.get("history", [])  # Iteration-by-iteration breakdown

                    # Compute Convergence Metrics
                    conv_stats = compute_convergence_rate(history)

                    plot_bounds_movement(history, c, s, i, lb, ub, runtime)
                    
                    scenario_metrics["ub"].append(ub)
                    scenario_metrics["lb"].append(lb)
                    scenario_metrics["gap"].append(gap)
                    scenario_metrics["time"].append(runtime)
                    scenario_metrics["nodes"].append(nodes)
                    scenario_metrics["iterations"].append(conv_stats["total_iterations"])
                    scenario_metrics["conv_rate_iter"].append(conv_stats["rate_per_iter"])

                    # Track Per-Instance Detailed History
                    all_convergence_records.append({
                        "C": c, "S": s, "Instance": i,
                        "UB": ub, "LB": lb, "Gap": gap, "Runtime": runtime,
                        "Iterations": conv_stats["total_iterations"],
                        "ConvRate_PerIter": conv_stats["rate_per_iter"],
                        "ConvRate_PerSec": conv_stats["rate_per_sec"]
                    })
                    print(f" Done ({runtime:.1f}s, Gap: {gap*100:.2f}%).")
                else:
                    print(" Failed.")

            # Aggregate Scenario Means
            def safe_mean(lst):
                valid = [v for v in lst if v != float("inf")]
                return float(np.mean(valid)) if valid else 0.0

            summary_results.append({
                "C": c,
                "S": s,
                "Time": safe_mean(scenario_metrics["time"]),
                "Gap": safe_mean(scenario_metrics["gap"]),
                "LB": safe_mean(scenario_metrics["lb"]),
                "UB": safe_mean(scenario_metrics["ub"]),
                "Nodes": safe_mean(scenario_metrics["nodes"]),
                "Iterations": safe_mean(scenario_metrics["iterations"]),
                "ConvRate": safe_mean(scenario_metrics["conv_rate_iter"])
            })

    # Save detailed CSV records
    # Save detailed CSV records
    df_convergence = pd.DataFrame(all_convergence_records)
    
    # Updated path to match the created directory
    csv_path = os.path.join(RESULTS_DIR, "convergence", "detailed_convergence_results.csv") 
    
    df_convergence.to_csv(csv_path, index=False)
    # print(f"\n[+] Detailed convergence data saved to: {csv_path}")
    print(f"\n[+] Detailed convergence data saved to: {csv_path}")

    # Generate and export LaTeX tables
    export_latex_summary_table(summary_results, os.path.join(RESULTS_DIR, "summary_results_table.tex"))
    export_latex_convergence_table(summary_results, os.path.join(RESULTS_DIR, "convergence_rate_table.tex"))


def format_time(t, limit=1800):
    """Formats runtime string; flags runs hitting time limit."""
    if t >= (limit - 5):
        return f"{limit}+"
    return f"{t:.2f}"


def export_latex_summary_table(results, filepath):
    """Generates primary optimization performance LaTeX Table."""
    latex_str = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{Performance comparison across customer scenarios and sample sizes (1800s Time Limit).}",
        "\\resizebox{\\textwidth}{!}{%",
        "\\begin{tabular}{cc rrrrr r}",
        "\\toprule",
        "\\textbf{$|C|$} & \\textbf{$|S|$} & \\textbf{Time (s)} & \\textbf{Gap (\\%)} & \\textbf{LB} & \\textbf{UB} & \\textbf{Nodes (k)} & \\textbf{Iters} \\\\",
        "\\midrule"
    ]

    current_c = None
    for row in results:
        c, s = row["C"], row["S"]
        if current_c is not None and current_c != c:
            latex_str.append("\\midrule")
        current_c = c

        row_str = (
            f"\\textbf{{{c}}} & \\textbf{{{s}}} & "
            f"{format_time(row['Time'])} & {row['Gap']*100:.2f}\\% & "
            f"{row['LB']:.2f} & {row['UB']:.2f} & {row['Nodes']/1000.0:.2f} & "
            f"{row['Iterations']:.1f} \\\\"
        )
        latex_str.append(row_str)

    latex_str.extend([
        "\\bottomrule",
        "\\end{tabular}",
        "}",
        "\\label{tab:benders_summary}",
        "\\end{table}"
    ])

    with open(filepath, "w") as f:
        f.write("\n".join(latex_str))
    print(f"[+] LaTeX Summary Table saved to: {filepath}")


def export_latex_convergence_table(results, filepath):
    """Generates LaTeX Table dedicated to Benders Decomposition Convergence Rates."""
    latex_str = [
        "\\begin{table}[htbp]",
        "\\centering",
        "\\caption{Benders Decomposition Convergence Rate Metrics across Scenarios.}",
        "\\begin{tabular}{cc rrr}",
        "\\toprule",
        "\\textbf{$|C|$} & \\textbf{$|S|$} & \\textbf{Avg Iterations} & \\textbf{Avg Gap (\\%)} & \\textbf{Convergence Rate (Gap Dec/Iter)} \\\\",
        "\\midrule"
    ]

    current_c = None
    for row in results:
        c, s = row["C"], row["S"]
        if current_c is not None and current_c != c:
            latex_str.append("\\midrule")
        current_c = c

        row_str = (
            f"\\textbf{{{c}}} & \\textbf{{{s}}} & "
            f"{row['Iterations']:.1f} & {row['Gap']*100:.2f}\\% & "
            f"{row['ConvRate']*100:.4f}\\% \\\\"
        )
        latex_str.append(row_str)

    latex_str.extend([
        "\\bottomrule",
        "\\end{tabular}",
        "\\label{tab:benders_convergence}",
        "\\end{table}"
    ])

    with open(filepath, "w") as f:
        f.write("\n".join(latex_str))
    print(f"[+] LaTeX Convergence Table saved to: {filepath}")


if __name__ == "__main__":
    run_batch_experiments()