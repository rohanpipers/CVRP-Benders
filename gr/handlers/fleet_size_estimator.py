import math
import numpy as np
import gurobipy as gp
from gurobipy import GRB, Model
from typing import Tuple

from src.data import Data


class FleetSizeEstimator:
    """
    Fleet-size bounds and root-node evaluation m_hat for strengthened formulation
    """
    
    def __init__(self, data: Data):
        self.data = data
        # Maximum possible active time for a single vehicle
        self.max_capacity = data.shift_time + data.max_overtime
        self.customers = list(range(1, data.num_customers + 1))
        self.nodes = [0] + self.customers


    def calculate_bounds(self) -> Tuple[int, int]:
        """
        Solve for bounds of vehicle capacity [l_l, l_u]
        """
        # Expected service time for all customers (ignoring depots at 0 and N+1)
        total_service = np.sum(self.data.estimated_service_times[1:-1])
        
        # Max and Min travel times attached to each node i in V
        sum_max_travel = 0.0
        sum_min_travel = 0.0
        
        # num_nodes = self.data.num_customers + 1
        for i in self.nodes:
            # Ignore self-loops (diagonal is 0)
            travel_from_i = [self.data.estimated_travel_times[i, j] for j in self.nodes if i != j]
            travel_to_i = [self.data.estimated_travel_times[j, i] for j in self.nodes if i != j ]
            
            if travel_from_i and travel_to_i:
                sum_max_travel += (max(travel_from_i) + max(travel_to_i))
                sum_min_travel += (min(travel_from_i) + min(travel_to_i))
            
        # Equation 7: Upper bound l_u
        lu_workload = total_service + (0.5 * sum_max_travel)
        l_u = math.ceil(lu_workload / self.max_capacity) 
        
        # Equation 8: Lower bound l_l
        ll_workload = total_service + (0.5 * sum_min_travel)
        l_l = math.ceil(ll_workload / self.max_capacity) 
        
        # Cap upper bound at max possible customers
        l_u = min(l_u, self.data.num_customers)
        l_l = max(1, l_l)
        
        print(f"Fleet Size Bounds Calculated: l_l = {l_l}, l_u = {l_u}")
        return l_l, l_u


    def evaluate_best_m(self, l_l: int, l_u: int) -> int:
        """
        Evaluates the root node for each fleet size m in [l_l, l_u] and returns the best m.
        """
        best_m = l_u
        best_cost = float('inf')
        
        for m in range(l_l, l_u + 1):
            print(f"Evaluating root node for fleet size m={m}...")
            # We build a temporary dummy master model just to test the root node
            temp_model = self._build_temp_master(m)
            
            # Solve the temporary model
            temp_model.optimize()
            
            # Check if Gurobi found a valid solution
            if temp_model.SolCount > 0:
                cost = temp_model.ObjVal
                print(f" -> Root node cost for m={m}: {cost:.2f}")
                if cost < best_cost:
                    best_cost = cost
                    best_m = m
            else:
                print(f" -> Infeasible at root node for m={m}")
                
        print(f"Optimal estimated fleet size (m_hat): {best_m}")
        return best_m


    def _build_temp_master(self, m: int) -> Model:
        """
        Builds a bare-bones master problem purely for root-node evaluation
        """

        mdl = Model(f"RootNode_Eval_{m}")
        
        # Keep console output clean for the temp model
        mdl.Params.OutputFlag = 0

        edges = [(i, j) for i in self.nodes for j in self.nodes if i != j]
        
        # Initialize variables
        x = mdl.addVars(edges, vtype=GRB.BINARY, name="x")
        t = mdl.addVars(self.customers, vtype=GRB.CONTINUOUS, lb=0, name="t")

        # Base Objective (Routing + Hiring, ignoring theta for speed at root)
        mdl.setObjective(
            self.data.hiring_cost * gp.quicksum(x[i, 0] for i in self.customers) + 
            gp.quicksum(self.data.distance_matrix[e[0]][e[1]] * x[e] for e in edges),
            GRB.MINIMIZE
        )

        mdl.addConstr(gp.quicksum(x[0,i] for i in self.customers) <= m)                                              # max fleet
        mdl.addConstrs(gp.quicksum(x[i,j] for i in self.nodes if i != j ) == 1 for j in self.customers)              # incoming routes
        mdl.addConstrs(gp.quicksum(x[i,j] - x[j, i] for i in self.nodes if i != j ) == 0 for j in self.customers)    # incoming routes = outgoing routes
        mdl.addConstr(gp.quicksum(x[0,i] - x[i,0] for i in self.customers) == 0)                                     # outgoing fleet = incoming fleet

        mdl.addConstrs(t[j] >= t[i] + self.data.estimated_service_times[i] + self.data.estimated_travel_times[i][j] - self.data.shift_time*(1 - x[i,j]) for i in self.customers for j in self.customers if i != j) # MTZ - 1
        mdl.addConstrs(t[i] + self.data.estimated_travel_times[i][0] + self.data.estimated_service_times[i] <= self.data.shift_time for i in self.customers) # MTZ - 2
                
        # Instruct Gurobi to stop at the first valid integer solution at the root node
        mdl.Params.NodeLimit = 0
        mdl.Params.SolutionLimit = 1 
        
        return mdl
