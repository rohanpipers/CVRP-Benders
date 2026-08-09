# import os
# from src.dataloader import Dataloader

# from gr.extensive_form_solver import ExtensiveFormSolver
# from gr.gurobi_stochastic_benders_solver import BaseBenders
# from gr.automated_benders_solver import BendersLibSolver
# from gr.hybrid_benders_solver import HybridBendersSolver
# from gr.combinatorial_benders_solver import CombinatorialBendersSolver
# from gr.manual_benders import ManualBendersSolver
# from gr.analytical_benders_solver import AnalyticalBendersSolver
# from gr.optimized_benders import OptimizedBenders

# from src.point_estimators import  (
#     calculate_expected_times,
#     calculate_best_case_times, 
#     calculate_worst_case_times, 
#     calculate_percentile_times )

# # def run_batch_experiments():
# #     customer_sizes = [10]
# #     # customer_sizes = [10, 20, 30, 40]
# #     sample_sizes = [40]
# #     # sample_sizes = [20, 40, 60, 80, 100]
# #     # num_instances = 10
# #     num_instances = 1
    
# #     # Store aggregated results
# #     results_log = []
    
# #     for c in customer_sizes:
# #         for s in sample_sizes:
# #             print(f"\n--- Running Configuration: |C|={c}, |S|={s} ---")
            
# #             metrics = {"ub": [], "lb": [], "gap": [], "time": []}
            
# #             for i in range(num_instances):
# #                 print(f"  -> Solving Instance {i+1}/{num_instances}...")
                
# #                 # Load data for this specific instance
# #                 # Ensure Dataloader uses 'i' to fetch the correct customer_id files
# #                 data_payload = Dataloader.load_data(num_customers=c, num_samples=s, customer_id=i, estimator_func=calculate_expected_times,)
                
# #                 # benders = ExtensiveFormSolver()
# #                 # benders = BaseBenders()
# #                 # benders = BendersLibSolver()
# #                 # benders = HybridBendersSolver()
# #                 # benders = CombinatorialBendersSolver()
# #                 benders = ManualBendersSolver()
                
# #                 # Tip: You may want to pass a flag like `plot=False` to solve() 
# #                 # so it doesn't open matplotlib windows during batch runs.
# #                 res = benders.solve(data_payload)
                
# #                 if res:
# #                     metrics["ub"].append(res["upper_bound"])
# #                     metrics["lb"].append(res["lower_bound"])
# #                     metrics["gap"].append(res["gap"])
# #                     metrics["time"].append(res["runtime"])
            
# #             # Aggregate metrics for the table (Mean values)
# #             if metrics["ub"]:
# #                 results_log.append({
# #                     "C": c,
# #                     "S": s,
# #                     "UB": sum(metrics["ub"]) / len(metrics["ub"]),
# #                     "LB": sum(metrics["lb"]) / len(metrics["lb"]),
# #                     "Gap": sum(metrics["gap"]) / len(metrics["gap"]),
# #                     "Time": sum(metrics["time"]) / len(metrics["time"])
# #                 })

# #     # Generate and print the LaTeX Table
# #     # print_latex_table(results_log, filename="benders_results.txt")

# # def print_latex_table(results, filename):
# #     """Generates a LaTeX tabular string from the results dictionary."""
# #     latex_str = [
# #         "\\begin{table}[htbp]",
# #         "\\centering",
# #         "\\begin{tabular}{cccccc}",
# #         "\\hline",
# #         "\\textbf{|C|} & \\textbf{|S|} & \\textbf{UB} & \\textbf{LB} & \\textbf{Gap (\\%)} & \\textbf{Time (s)} \\\\",
# #         "\\hline"
# #     ]
    
# #     for row in results:
# #         # Multiply gap by 100 for percentage formatting
# #         c, s = row['C'], row['S']
# #         ub, lb = row['UB'], row['LB']
# #         gap = row['Gap'] * 100
# #         time = row['Time']
        
# #         row_str = f"{c} & {s} & {ub:.2f} & {lb:.2f} & {gap:.2f}\\% & {time:.2f} \\\\"
# #         latex_str.append(row_str)
        
# #     latex_str.extend([
# #         "\\hline",
# #         "\\end{tabular}",
# #         "\\caption{Average computational results for Benders Decomposition over 10 instances per configuration.}",
# #         "\\label{tab:benders_results}",
# #         "\\end{table}"
# #     ])
    
# #     # print("\n\n" + "="*50)
# #     # print(" LATEX TABLE OUTPUT ")
# #     # print("="*50 + "\n")
# #     # print("\n".join(latex_str))
# #     # print("\n" + "="*50)

# #     filepath = os.path.join(os.getcwd(), filename)
# #     with open(filepath, 'w') as file:
# #         file.write("\n".join(latex_str))
        
# #     print(f"\n" + "="*50)
# #     print(f" SUCCESS: LaTeX table saved to {filepath}")
# #     print("="*50 + "\n")

# # if __name__ == "__main__":
# #     # Run the batch process instead of a single instance
# #     run_batch_experiments()


# # def run_batch_experiments():
# #     # Full configuration space based on your image
# #     customer_sizes = [10, 20, 30, 40]
# #     sample_sizes = [20, 40, 60, 80, 100]
# #     num_instances = 10 
    
# #     # Store aggregated results
# #     results_log = []
    
# #     print("="*60)
# #     print(" STARTING LARGE-SCALE BENCHMARKING BATCH")
# #     print("="*60)
    
# #     for c in customer_sizes:
# #         for s in sample_sizes:
# #             print(f"\n--- Running Configuration: |C|={c}, |S|={s} ---")
            
# #             benders_metrics = {"ub": [], "lb": [], "gap": [], "time": [], "nodes": []}
# #             mip_metrics = {"ub": [], "lb": [], "gap": [], "time": [], "nodes": []}
            
# #             for i in range(num_instances):
# #                 print(f"  -> Solving Instance {i+1}/{num_instances}...", end="", flush=True)
                
# #                 # Fetch Data
# #                 data_payload = Dataloader.load_data(
# #                     num_customers=c, 
# #                     num_samples=s, 
# #                     customer_id=i, 
# #                     estimator_func=calculate_expected_times
# #                 )
                
# #                 # 1. Evaluate BendersLib
# #                 benders_solver = BendersLibSolver()
# #                 res_b = benders_solver.solve(data_payload)
                
# #                 benders_metrics["ub"].append(res_b["upper_bound"])
# #                 benders_metrics["lb"].append(res_b["lower_bound"])
# #                 benders_metrics["gap"].append(res_b["gap"])
# #                 benders_metrics["time"].append(res_b["runtime"])
# #                 benders_metrics["nodes"].append(res_b["nodes"])
                
# #                 # 2. Evaluate Extensive Form (MIP-Full)
# #                 mip_solver = ExtensiveFormSolver()
# #                 res_e = mip_solver.solve(data_payload)
                
# #                 mip_metrics["ub"].append(res_e["upper_bound"])
# #                 mip_metrics["lb"].append(res_e["lower_bound"])
# #                 mip_metrics["gap"].append(res_e["gap"])
# #                 mip_metrics["time"].append(res_e["runtime"])
# #                 mip_metrics["nodes"].append(res_e["nodes"])
                
# #                 print(" Done.")
            
# #             # Aggregate metrics for the table (Mean values over the 10 instances)
# #             def safe_mean(lst):
# #                 valid_vals = [v for v in lst if v != float('inf')]
# #                 return sum(valid_vals) / len(valid_vals) if valid_vals else 0.0
            
# #             results_log.append({
# #                 "C": c, "S": s,
# #                 "Benders": {
# #                     "Time": safe_mean(benders_metrics["time"]),
# #                     "Gap": safe_mean(benders_metrics["gap"]),
# #                     "LB": safe_mean(benders_metrics["lb"]),
# #                     "UB": safe_mean(benders_metrics["ub"]),
# #                     "Nodes": safe_mean(benders_metrics["nodes"])
# #                 },
# #                 "MIP": {
# #                     "Time": safe_mean(mip_metrics["time"]),
# #                     "Gap": safe_mean(mip_metrics["gap"]),
# #                     "LB": safe_mean(mip_metrics["lb"]),
# #                     "UB": safe_mean(mip_metrics["ub"]),
# #                     "Nodes": safe_mean(mip_metrics["nodes"])
# #                 }
# #             })

# #     # Generate and write LaTeX Table
# #     print_latex_table(results_log, filename="benders_results_table.tex")

# # def format_time(t):
# #     """Formats time. If it hit the 3600s limit, format as '3600+'."""
# #     if t >= 3590: # Provide a small buffer for solver teardown times
# #         return "3600+"
# #     return f"{t:.2f}"

# # def print_latex_table(results, filename):
# #     """Generates a LaTeX tabular string mirroring the provided image structure."""
# #     latex_str = [
# #         "\\begin{table}[htbp]",
# #         "\\centering",
# #         "\\caption{Comparison of CPLEX stochastic whole model (MIP-full) and our implemented Benders algorithm (Nodes are per 1,000)}",
# #         "\\resizebox{\\textwidth}{!}{%",
# #         "\\begin{tabular}{l l rrrrr rrrrr}",
# #         "\\toprule",
# #         " & & \\multicolumn{5}{c}{\\textbf{Benders}} & \\multicolumn{5}{c}{\\textbf{MIP-full}} \\\\",
# #         "\\cmidrule(lr){3-7} \\cmidrule(lr){8-12}",
# #         "\\textbf{$|C|$} & \\textbf{$|S|$} & \\textbf{Time} & \\textbf{Gap} & \\textbf{LB} & \\textbf{UB} & \\textbf{Nodes} & \\textbf{Time} & \\textbf{Gap} & \\textbf{LB} & \\textbf{UB} & \\textbf{Nodes} \\\\",
# #         "\\midrule"
# #     ]
    
# #     current_c = None
# #     for row in results:
# #         c, s = row['C'], row['S']
        
# #         # Add visual groupings per customer size just like the image
# #         if current_c is not None and current_c != c:
# #             latex_str.append("\\midrule")
# #         current_c = c
        
# #         b = row['Benders']
# #         m = row['MIP']
        
# #         row_str = (
# #             f"\\textbf{{{c}}} & \\textbf{{{s}}} & "
# #             f"{format_time(b['Time'])} & {b['Gap']*100:.2f}\\% & {b['LB']:.2f} & {b['UB']:.2f} & {b['Nodes']/1000.0:.2f} & "
# #             f"{format_time(m['Time'])} & {m['Gap']*100:.2f}\\% & {m['LB']:.2f} & {m['UB']:.2f} & {m['Nodes']/1000.0:.2f} \\\\"
# #         )
# #         latex_str.append(row_str)
        
# #     latex_str.extend([
# #         "\\bottomrule",
# #         "\\end{tabular}",
# #         "}",
# #         "\\label{tab:benders_comparison}",
# #         "\\end{table}"
# #     ])
    
# #     filepath = os.path.join(os.getcwd(), filename)
# #     with open(filepath, 'w') as file:
# #         file.write("\n".join(latex_str))
        
# #     print(f"\n" + "="*60)
# #     print(f" SUCCESS: LaTeX table perfectly formatted and saved to:\n {filepath}")
# #     print("="*60 + "\n")

# # if __name__ == "__main__":
# #     run_batch_experiments()

# # import os
# # import numpy as np

# # from src.dataloader import Dataloader
# # from src.point_estimators import calculate_expected_times

# # # Import only the Extensive Form solver
# # from gr.extensive_form_solver import ExtensiveFormSolver

# def run_batch_experiments():
#     # Toggle these for testing vs full runs
#     # customer_sizes = [10]
#     # sample_sizes = [20, 40]
#     # num_instances = 1
    
#     # Full configuration space
#     # customer_sizes = [10, 20, 30, 40]
#     customer_sizes = [5] 
#     # sample_sizes = [20, 40, 60, 80, 100]
#     sample_sizes = [10]
#     num_instances = 1
    
#     results_log = []
    
#     print("="*60)
#     # print(" STARTING COMBINATORIAL FORM BENCHMARKING BATCH")
#     print(" STARTING ANALYTICAL FORM BENCHMARKING BATCH")
#     print("="*60)
    
#     for c in customer_sizes:
#         for s in sample_sizes:
#             print(f"\n--- Running Configuration: |C|={c}, |S|={s} ---")
            
#             mip_metrics = {"ub": [], "lb": [], "gap": [], "time": [], "nodes": []}
            
#             for i in range(num_instances):
#                 print(f"  -> Solving Instance {i+1}/{num_instances}...", end="", flush=True)
                
#                 # Fetch Data
#                 data_payload = Dataloader.load_data(
#                     num_customers=c, 
#                     num_samples=s, 
#                     customer_id=i, 
#                     estimator_func=calculate_expected_times
#                 )
                
#                 # Evaluate Extensive Form
#                 # mip_solver = ExtensiveFormSolver()
#                 # mip_solver = HybridBendersSolver()
#                 # mip_solver = AnalyticalBendersSolver()
#                 mip_solver = OptimizedBenders()
#                 res = mip_solver.solve(data_payload)
                
#     #             mip_metrics["ub"].append(res["upper_bound"])
#     #             mip_metrics["lb"].append(res["lower_bound"])
#     #             mip_metrics["gap"].append(res["gap"])
#     #             mip_metrics["time"].append(res["runtime"])
#     #             mip_metrics["nodes"].append(res["nodes"])
                
#     #             print(" Done.")
            
#     #         # Aggregate metrics for the table (Mean values over the 10 instances)
#     #         def safe_mean(lst):
#     #             valid_vals = [v for v in lst if v != float('inf')]
#     #             return sum(valid_vals) / len(valid_vals) if valid_vals else 0.0
            
#     #         results_log.append({
#     #             "C": c, "S": s,
#     #             "MIP": {
#     #                 "Time": safe_mean(mip_metrics["time"]),
#     #                 "Gap": safe_mean(mip_metrics["gap"]),
#     #                 "LB": safe_mean(mip_metrics["lb"]),
#     #                 "UB": safe_mean(mip_metrics["ub"]),
#     #                 "Nodes": safe_mean(mip_metrics["nodes"])
#     #             }
#     #         })

#     # # Generate and write LaTeX Table
#     # print_latex_table(results_log, filename="analytical_small_results_table.tex")

# def format_time(t):
#     """Formats time. If it hit the 3600s limit, format as '3600+'."""
#     if t >= 3590: # Provide a small buffer for solver teardown times
#         return "3600+"
#     return f"{t:.2f}"

# def print_latex_table(results, filename):
#     """Generates a LaTeX tabular string for the Analytical Form results."""
#     latex_str = [
#         "\\begin{table}[htbp]",
#         "\\centering",
#         "\\caption{Computational results for CPLEX stochastic whole model (MIP-full). Nodes are per 1,000.}",
#         "\\resizebox{0.75\\textwidth}{!}{%",
#         "\\begin{tabular}{l l rrrrr}",
#         "\\toprule",
#         "\\textbf{$|C|$} & \\textbf{$|S|$} & \\textbf{Time} & \\textbf{Gap} & \\textbf{LB} & \\textbf{UB} & \\textbf{Nodes} \\\\",
#         "\\midrule"
#     ]
    
#     current_c = None
#     for row in results:
#         c, s = row['C'], row['S']
        
#         # Add visual groupings per customer size just like the image
#         if current_c is not None and current_c != c:
#             latex_str.append("\\midrule")
#         current_c = c
        
#         m = row['MIP']
        
#         row_str = (
#             f"\\textbf{{{c}}} & \\textbf{{{s}}} & "
#             f"{format_time(m['Time'])} & {m['Gap']*100:.2f}\\% & {m['LB']:.2f} & {m['UB']:.2f} & {m['Nodes']/1000.0:.2f} \\\\"
#         )
#         latex_str.append(row_str)
        
#     latex_str.extend([
#         "\\bottomrule",
#         "\\end{tabular}",
#         "}",
#         "\\label{tab:mip_full_results}",
#         "\\end{table}"
#     ])
    
#     filepath = os.path.join(os.getcwd(), filename)
#     with open(filepath, 'w') as file:
#         file.write("\n".join(latex_str))
        
#     print(f"\n" + "="*60)
#     print(f" SUCCESS: LaTeX table perfectly formatted and saved to:\n {filepath}")
#     print("="*60 + "\n")

# if __name__ == "__main__":
#     run_batch_experiments()