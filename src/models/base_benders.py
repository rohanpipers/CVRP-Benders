import cplex
from docplex.mp.model import Model
from cplex.callbacks import LazyConstraintCallback

from ..data import Data
from ..dataloader import Dataloader
from ..fleet_size_estimator import FleetSizeEstimator


class BaseBendersCallback(LazyConstraintCallback):
    def __call__(self):
        return super().__call__()







class BaseBenders:
    def solve(data: Data):
        # M = data.num_customers/2 # Max vehicles
        nodes_customer = list(range(1, data.num_customers + 1))
        nodes_out = list(range(0, data.num_customers + 1))  
        nodes_in = list(range(1, data.num_customers + 2)) 
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != data.num_customers + 1)]

        fleet_size_estimator = FleetSizeEstimator(data)
        l_l, l_u = fleet_size_estimator.calculate_bounds()
        # print(f"lower bound: {l_l}, upperbound: {l_u}")
        m_hat = fleet_size_estimator.evaluate_root_nodes(l_l, l_u)
        # print(f"Best fleet size estimate: {m_hat}")

        # print(edges)
        # master = Model(name="Base_Benders_Master")
        
        # x = master.binary_var_dict(edges, name="x")
        # # t = master.continuous_var_dict(nodes_customer, name="t", lb=0)
        # theta = master.continuous_var_list(data.num_samples, name="theta", lb=0)
        
        # # Objective
        # master.minimize(
        #     data.hiring_cost * master.sum(x[(i, data.num_customers+1)] for i in nodes_customer) + 
        #     master.sum(data.distance_matrix[e[0]][e[1]] * x[e] for e in edges) + 
        #     master.sum(data.scenarios[s]['probability'] * theta[s] for s in range(data.num_samples))
        # )
        
        # # Constraints
        # master.add_constraint(master.sum(x[(0, i)] for i in nodes_customer) <= M)
        
        # for j in nodes_customer:
        #     master.add_constraint(master.sum(x[(i, j)] for i in nodes_out if i != j) == 1)
            
        # for j in nodes_customer:
        #     master.add_constraint(
        #         master.sum(x[(i, j)] for i in nodes_out if i != j) == 
        #         master.sum(x[(j, k)] for k in nodes_in if j != k)
        #     )
            
        # master.add_constraint(
        #     master.sum(x[(0, i)] for i in nodes_customer) == 
        #     master.sum(x[(i, data.num_customers+1)] for i in nodes_customer)
        # )
        
        # # Configure CPLEX parameters for callback integration
        # master.parameters.mip.strategy.search = 1 
        # master.parameters.preprocessing.presolve = 0 
        # master.parameters.timelimit = 120 
        
        # # Register Callback
        # cb = master.register_callback(BaseBendersCallback)
        # cb.x_names = [x[e].name for e in edges]
        # cb.t_names = [t[i].name for i in nodes_customer]
        # cb.theta_names = [theta[s].name for s in range(data.num_samples)]
        # cb.x_map = {e: x[e].name for e in edges}
        # cb.edges = edges
        # cb.nodes = nodes_customer
        # cb.data = data # Pass the entire Data dataclass into the callback

        # print("\nStarting CPLEX Branch-and-Cut...")
        # sol = master.solve(log_output=True)
        
        # if sol:
        #     print("\n=== Optimal Solution Found ===")
        #     print(f"Total Expected Cost: {sol.objective_value:.2f}")
            
        #     # Extract the optimal active edges from the CPLEX solution
        #     active_edges = [e for e in edges if sol.get_value(x[e]) > 0.5]
            
        #     # Call the visualization function
        #     plot_solution(active_edges, data)
        # else:
        #     print("No solution found within time limit.")


    
    @staticmethod
    def _create_x_vars(model: cplex.Cplex):
        pass        

