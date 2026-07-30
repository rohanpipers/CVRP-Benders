from src.data import Data
from typing import Tuple

import cplex
from docplex.mp.model import Model

import math
import numpy as np


class FleetSizeEstimator:
    """
    Fleet-size bounds and root-node evaluation for strengthened formulation
    """
    
    def __init__(self, data: Data):
        self.data = data
        self.max_capacity = data.shift_time + data.max_overtime # L + theta

    def calculate_bounds(self) -> Tuple[int, int]:
        """
        Solve for bounds of vehicle capacity [l_l, l_u]
        """
        # Expected service time for all customers
        total_service = np.sum(self.data.estimated_service_times[1:-1])
        
        # Max and Min travel times attached to each node i in V
        sum_max_travel = 0.0
        sum_min_travel = 0.0
        
        num_nodes = self.data.num_customers + 2
        for i in range(num_nodes):
            # Ignore self-loops (diagonal is 0)
            travel_from_i = [self.data.estimated_travel_times[i, j] for j in range(num_nodes) if i != j]
            travel_to_i = [self.data.estimated_travel_times[j, i] for j in range(num_nodes) if i != j]
            
            sum_max_travel += (max(travel_from_i) + max(travel_to_i))
            sum_min_travel += (min(travel_from_i) + min(travel_to_i))
            
        # Equation 7: Upper bound l_u
        lu_workload = total_service + (0.5 * sum_max_travel)
        l_u = math.ceil(lu_workload / self.max_capacity) # round up the fractional
        
        # Equation 8: Lower bound l_l
        ll_workload = total_service + (0.5 * sum_min_travel)
        l_l = math.ceil(ll_workload / self.max_capacity) # round up the fractional
        
        # Cap upper bound at max possible customers
        l_u = min(l_u, self.data.num_customers)
        l_l = max(1, l_l)
        
        print(f"Fleet Size Bounds Calculated: l_l = {l_l}, l_u = {l_u}")
        return l_l, l_u

    def evaluate_root_nodes(self, l_l: int, l_u: int) -> int:
        """
        Evaluates the root node for each fleet size m in [l_l, l_u] and returns the best m.
        """
        best_m = l_l
        best_cost = float('inf')
        
        for m in range(l_l, l_u + 1):
            print(f"Evaluating root node for fleet size m={m}...")
            # We build a temporary dummy master model just to test the root node
            temp_model = self._build_temp_master(m)
            
            # INSTRUCT CPLEX TO STOP AT THE ROOT NODE (0 integer nodes explored)
            # temp_model.parameters.mip.limits.nodes = 0
            # temp_model.set_results_stream(None) # Keep console clean
            
            sol = temp_model.solve()
            
            if sol:
                cost = sol.objective_value
                print(f" -> Root node cost for m={m}: {cost:.2f}")
                if cost < best_cost:
                    best_cost = cost
                    best_m = m
            else:
                print(f" -> Infeasible at root node for m={m}")
                
        print(f"Optimal estimated fleet size (m_hat): {best_m}")
        return best_m

    def _build_temp_master(self, m: int) -> Model:
        """Builds a bare-bones master problem purely for root-node evaluation."""
        mdl = Model(name=f"RootNode_Eval_{m}")
        
        nodes_customer = list(range(1, self.data.num_customers + 1))
        nodes_out = list(range(0, self.data.num_customers + 1))
        nodes_in = list(range(1, self.data.num_customers + 2))
        
        edges = [(i, j) for i in nodes_out for j in nodes_in if i != j and (i != 0 or j != self.data.num_customers + 1)]
        
        x = mdl.binary_var_dict(edges, name="x")
        t = mdl.continuous_var_dict(nodes_customer, name="t", lb=0)

        # Base Objective (Routing + Hiring, ignoring theta for speed at root)
        mdl.minimize(
            self.data.hiring_cost * mdl.sum(x[(i, self.data.num_customers+1)] for i in nodes_customer) + 
            mdl.sum(self.data.distance_matrix[e[0]][e[1]] * x[e] for e in edges)
        )
        
        # Enforce the specific fleet size 'm'
        mdl.add_constraint(mdl.sum(x[(0, i)] for i in nodes_customer) <= m)
        
        for j in nodes_customer:
            mdl.add_constraint(mdl.sum(x[(i, j)] for i in nodes_out if i != j) == 1)
            mdl.add_constraint(
                mdl.sum(x[(i, j)] for i in nodes_out if i != j) == 
                mdl.sum(x[(j, k)] for k in nodes_in if j != k)
            )

        mdl.add_constraint(
            mdl.sum(x[(0, i)] for i in nodes_customer) == 
            mdl.sum(x[(i, self.data.num_customers+1)] for i in nodes_customer)
        )

        L_shift = self.data.shift_time
        
        for i in nodes_customer:
            s_i = self.data.estimated_service_times[i]
            
            # Equation (1g): Ensure the route can be completed within the regular shift
            tau_i_end = self.data.estimated_travel_times[i][self.data.num_customers + 1]
            mdl.add_constraint(t[i] + s_i + tau_i_end <= L_shift)
            
            # Equation (1f): MTZ constraints for subtour elimination[cite: 10]
            for j in nodes_customer:
                if i != j:
                    tau_ij = self.data.estimated_travel_times[i][j]
                    mdl.add_constraint(
                        s_i + tau_ij <= L_shift * (1 - x[(i, j)]) + t[j] - t[i]
                    )
        
        # # INSTRUCT CPLEX TO STOP AT FIRST INTEGER SOLUTION AT ROOT NODE[cite: 10]
        # mdl.parameters.mip.limits.nodes = 0
        # mdl.parameters.mip.limits.solutions = 1

        # Enable callbacks
        # mdl.parameters.mip.strategy.search = 1 
        # mdl.parameters.preprocessing.presolve = 0 
        
        # Instruct CPLEX to stop at the first valid integer solution at the root node[cite: 10]
        mdl.parameters.mip.limits.nodes = 0
        mdl.parameters.mip.limits.solutions = 1 
        
        # Register the SEC Callback
        # cb = mdl.register_callback(RootNodeSECCallback)
        # cb.x_names = [x[e].name for e in edges]
        # cb.x_map = {e: x[e].name for e in edges}
        # cb.edges = edges
        # cb.nodes_customer = nodes_customer
        # cb.num_customers = self.data.num_customers


        return mdl