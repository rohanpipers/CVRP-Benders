import cplex

from typing import Dict, Tuple, List, Set, Any
from cplex.src.data import Data

# Handler for Elimination of subtours without Depot
class SECHandler:
    def __init__(self, num_customers: int, x_map: Dict[Tuple[int, int], str]):
        self.num_customers = num_customers
        self.x_map = x_map

    def extract_tours(self, active_edges: List[Tuple[int, int]]) -> List[List[Tuple[int, int]]]:
        next_node = {i: j for i, j in active_edges}
        paths: List[List[Tuple[int, int]]] = []
        for i, _ in active_edges:
            if i == 0:
                current_path: List[Tuple[int, int]] = []
                curr = 0
                while curr in next_node:
                    nxt = next_node[curr]
                    current_path.append((curr, nxt))
                    curr = nxt
                    if curr == self.num_customers + 1:
                        break
                paths.append(current_path)
        return paths

    def find_subtours(self, active_edges: List[Tuple[int, int]]) -> List[Set[int]]:
        next_node = {i: j for i, j in active_edges}
        visited: Set[int] = set()
        subtours: List[Set[int]] = []
        for start_node in range(1, self.num_customers + 1):
            if start_node in visited or start_node not in next_node:
                continue
            path: List[int] = []
            curr = start_node
            while curr not in path and curr in next_node and curr not in [0, self.num_customers + 1]:
                path.append(curr)
                curr = next_node[curr]
            if curr in path: 
                cycle_start = path.index(curr)
                cycle = path[cycle_start:]
                subtours.append(set(cycle))
                visited.update(cycle)
            else:
                visited.update(path)
        return subtours

    def build_cut_arrays(self, S: Set[int]) -> Tuple[List[str], List[float]]:
        coef_dict: Dict[str, float] = {}
        for i in S:
            for j in S:
                if i != j and (i, j) in self.x_map:
                    var_name = self.x_map[(i, j)]
                    coef_dict[var_name] = coef_dict.get(var_name, 0.0) + 1.0
        return list(coef_dict.keys()), list(coef_dict.values())


# Handler for handling Overtime tours
class OvertimeHandler:
    def __init__(self, data: Data, x_map: Dict[Tuple[int, int], str], theta_names: List[str]):
        self.data = data
        self.x_map = x_map
        self.theta_names = theta_names

    # def check_overtime(self, tours: List[List[Tuple[int, int]]], scenario: Dict[str, Any]) -> List[Tuple[int, int]]:
    #     tau = scenario['travel_times']
    #     s_time = scenario['service_times']
    #     for tour in tours:
    #         current_time = 0.0
    #         for i, j in tour:
    #             # i, j = edge
    #             current_time += tau[i][j]
    #             if j != self.data.num_customers + 1:
    #                 current_time += s_time[j]
    #         if current_time > self.data.shift_time + self.data.max_overtime:
    #             return tour 
    #     return []

    def check_overtime(self, tours: List[List[Tuple[int, int]]], t_dict: Dict[int, float], scenario: Dict[str, Any]) -> Tuple[List[List[Tuple[int, int]]], Dict[str, Any]]:
        tau = scenario['travel_times']
        s = scenario['service_times']
        W = self.data.time_windows
        L = self.data.shift_time
        max_overtime = self.data.max_overtime
        
        overtime_tours = []
        primal_vals: Dict[str, Any] = {'h': {}, 'w': {}, 'g': {}, 'a': {}}
        total_cost = 0.0

        for path in tours:
            a, h_dict, w_dict, g_dict = {}, {}, {}, {}
            path_cost = 0.0
            
            # Start at the first customer
            first_edge: Tuple[int, int] = path[0]
            i = first_edge[1]
            a[i] = tau[0][i]
            h_dict[i] = max(0, t_dict.get(i, 0.0) - W - a[i])
            w_dict[i] = max(0, a[i] - t_dict.get(i, 0.0) - W)
            g_dict[i] = 0  
            path_cost += (h_dict[i] * self.data.c_idle) + (w_dict[i] * self.data.c_wait)
            
            for (u, v) in path[1:]:
                if v == self.data.num_customers + 1:
                    # Arriving at the end depot
                    # Note: Added h_dict[u] to properly account for idle time at the final customer
                    g_dict[u] = max(0, a[u] + h_dict[u] + s[u] + tau[u][v] - L)  
                    path_cost += (g_dict[u] * self.data.c_over)
                    
                    if g_dict[u] > max_overtime:
                        overtime_tours.append(path)
                else:
                    # Traveling to the next customer
                    a[v] = a[u] + h_dict[u] + s[u] + tau[u][v]
                    h_dict[v] = max(0, t_dict.get(v, 0.0) - W - a[v])
                    w_dict[v] = max(0, a[v] - t_dict.get(v, 0.0) - W)
                    g_dict[v] = 0
                    path_cost += (h_dict[v] * self.data.c_idle) + (w_dict[v] * self.data.c_wait)
                    
            total_cost += path_cost
            primal_vals['a'].update(a)
            primal_vals['h'].update(h_dict)
            primal_vals['w'].update(w_dict)
            primal_vals['g'].update(g_dict)
            
        primal_vals['total_cost'] = total_cost
        
        return overtime_tours, primal_vals

    def find_mis(self, overtime_tour: List[Tuple[int, int]], scenario: Dict) -> List[Tuple[int, int]]:
        current_nodes = [overtime_tour[0][0]] + [e[1] for e in overtime_tour]
        while self._is_sequence_overtime(current_nodes, scenario):
            candidate_removals = []
            for i in range(1, len(current_nodes) - 1):
                node_to_remove = current_nodes[i]
                aux_nodes = current_nodes[:i] + current_nodes[i+1:]
                if self._is_sequence_overtime(aux_nodes, scenario):
                    gain = self._calc_sequence_time(current_nodes, scenario) - self._calc_sequence_time(aux_nodes, scenario)
                    candidate_removals.append((node_to_remove, gain))
            if not candidate_removals:
                break 
            best_node_to_remove = max(candidate_removals, key=lambda x: x[1])[0]
            current_nodes.remove(best_node_to_remove)
        return [(current_nodes[i], current_nodes[i+1]) for i in range(len(current_nodes)-1)]

    def generate_mfs_cut(self, mis_edges: List[Tuple[int, int]], scenario_idx: int) -> Dict:
        ind = [self.theta_names[scenario_idx]]
        val = [1.0]
        M = 10000 
        for e in mis_edges:
            if e in self.x_map:
                ind.append(self.x_map[e])
                val.append(-M)
        surrogate_cost = self.data.c_over * self.data.max_overtime 
        rhs = surrogate_cost - (M * len(mis_edges))
        return {"lin_expr": cplex.SparsePair(ind=ind, val=val), "sense": "G", "rhs": rhs}

    def _calc_sequence_time(self, nodes: List[int], scenario: Dict) -> float:
        time = 0.0
        for idx in range(len(nodes) - 1):
            i, j = nodes[idx], nodes[idx+1]
            time += scenario['travel_times'][i][j]
            if j != self.data.num_customers + 1:
                time += scenario['service_times'][j]
        return time
        
    def _is_sequence_overtime(self, nodes: List[int], scenario: Dict) -> bool:
        return self._calc_sequence_time(nodes, scenario) > self.data.shift_time + self.data.max_overtime


# Handler for dual recourse problem
class DualSPHandler:
    def __init__(self, data: Data):
        self.data = data

    # def calculate_duals(self, tours: List[List[Tuple[int, int]]], t_dict: Dict[int, float], scenario: Dict) -> Tuple[float, Dict]:
    #     tau = scenario['travel_times']
    #     s = scenario['service_times']
    #     total_cost = 0.0
    #     h_dict, w_dict, g_dict = {}, {}, {}
        
    #     for path in tours:
    #         a = {}
    #         path_cost = 0.0
    #         first_edge = path[0]
    #         i = first_edge[1]
    #         a[i] = tau[0][i]
    #         h_dict[i] = max(0, t_dict[i] - self.data.time_windows - a[i])
    #         w_dict[i] = max(0, a[i] - t_dict[i] + self.data.time_windows)
    #         g_dict[i] = 0  
    #         path_cost += (h_dict[i] * self.data.c_idle) + (w_dict[i] * self.data.c_wait)
            
    #         for (u, v) in path[1:]:
    #             if v == self.data.num_customers + 1:
    #                 g_dict[u] = max(0, a[u] + s[u] + tau[u][v] - self.data.shift_time)  
    #                 path_cost += (g_dict[u] * self.data.c_over)
    #             else:
    #                 a[v] = a[u] + h_dict[u] + s[u] + tau[u][v]
    #                 h_dict[v] = max(0, t_dict[v] - self.data.time_windows - a[v])
    #                 w_dict[v] = max(0, a[v] - t_dict[v] + self.data.time_windows)
    #                 path_cost += (h_dict[v] * self.data.c_idle) + (w_dict[v] * self.data.c_wait)
    #         total_cost += path_cost
            
    #     lam, mu, rho, sigma = {}, {}, {}, {}
    #     for path in tours:
    #         customer_nodes = [u for (u, v) in path if u != 0]
    #         if not customer_nodes: continue
    #         m = customer_nodes[-1]
    #         if g_dict.get(m, 0) > 0: mu[m] = self.data.c_over
    #         else: mu[m] = 0
    #         if w_dict.get(m, 0) > 0:
    #             sigma[m] = self.data.c_wait; rho[m] = 0; lam[m] = mu[m] + self.data.c_wait
    #         elif h_dict.get(m, 0) > 0:
    #             sigma[m] = 0; rho[m] = mu[m] + self.data.c_idle; lam[m] = -self.data.c_idle
    #         else:
    #             sigma[m] = 0; rho[m] = 0; lam[m] = mu[m]
    #         for idx in range(len(customer_nodes) - 2, -1, -1):
    #             i = customer_nodes[idx]          
    #             nxt = customer_nodes[idx + 1]    
    #             if w_dict.get(i, 0) > 0:
    #                 sigma[i] = self.data.c_wait; rho[i] = 0; lam[i] = lam[nxt] + self.data.c_wait
    #             elif h_dict.get(i, 0) > 0:
    #                 sigma[i] = 0; rho[i] = lam[nxt] + self.data.c_idle; lam[i] = -self.data.c_idle
    #             else:
    #                 sigma[i] = 0; rho[i] = 0; lam[i] = lam[nxt]
                    
    #     return total_cost, {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma}

    def calculate_duals(self, tours: List[List[Tuple[int, int]]], primal_vals: Dict[str, Any]) -> Dict[str, Dict[int, float]]:
        h_dict = primal_vals['h']
        w_dict = primal_vals['w']
        g_dict = primal_vals['g']
        
        lam, mu, rho, sigma = {}, {}, {}, {}
        
        for path in tours:
            customer_nodes = [u for (u, v) in path if u != 0]
            if not customer_nodes: continue
            
            # Process the last customer node in the tour
            m = customer_nodes[-1]
            if g_dict.get(m, 0) > 0: 
                mu[m] = self.data.c_over
            else: 
                mu[m] = 0
                
            if w_dict.get(m, 0) > 0:
                sigma[m] = self.data.c_wait; rho[m] = 0; lam[m] = mu[m] + self.data.c_wait
            elif h_dict.get(m, 0) > 0:
                sigma[m] = 0; rho[m] = mu[m] + self.data.c_idle; lam[m] = -self.data.c_idle
            else:
                sigma[m] = 0; rho[m] = 0; lam[m] = mu[m]
                
            # Propagate duals backwards
            for idx in range(len(customer_nodes) - 2, -1, -1):
                i = customer_nodes[idx]          
                nxt = customer_nodes[idx + 1]    
                
                if w_dict.get(i, 0) > 0:
                    sigma[i] = self.data.c_wait; rho[i] = 0; lam[i] = lam[nxt] + self.data.c_wait
                elif h_dict.get(i, 0) > 0:
                    sigma[i] = 0; rho[i] = lam[nxt] + self.data.c_idle; lam[i] = -self.data.c_idle
                else:
                    sigma[i] = 0; rho[i] = 0; lam[i] = lam[nxt]
                    
        return {"lam": lam, "mu": mu, "rho": rho, "sigma": sigma}

    # def generate_optimality_cut(self, x_map: Dict, theta_name: str, tours: List, t_dict: Dict, scenario: Dict, duals: Dict) -> Dict:
    #     tau = scenario['travel_times']
    #     s = scenario['service_times']
    #     lam, mu, rho, sigma = duals["lam"], duals["mu"], duals["rho"], duals["sigma"]
    #     M = self.data.shift_time + self.data.max_overtime
        
    #     coef_dict = {theta_name: 1.0}
    #     rhs_value = 0.0

    #     for path in tours:
    #         customer_nodes = [u for (u, v) in path if u != 0]
    #         if not customer_nodes: continue
    #         m = customer_nodes[-1] 
    #         for (i, j) in path:
    #             if j == self.data.num_customers + 1: continue 
    #             s_i = s[i] if i != 0 else 0.0 
    #             tau_ij = tau[i][j]
    #             lambda_j = lam.get(j, 0.0)
    #             if (i, j) in x_map:
    #                 var_name = x_map[(i, j)]
    #                 coef_dict[var_name] = coef_dict.get(var_name, 0.0) - (M * abs(lambda_j))
    #             rhs_value += (lambda_j * (s_i + tau_ij)) - (M * abs(lambda_j))
                
    #         mu_m = mu.get(m, 0.0)
    #         s_m = s[m]
    #         tau_m_end = tau[m][self.data.num_customers + 1]
    #         if (m, self.data.num_customers + 1) in x_map:
    #             var_name = x_map[(m, self.data.num_customers + 1)]
    #             coef_dict[var_name] = coef_dict.get(var_name, 0.0) - (self.data.max_overtime * mu_m)
    #         rhs_value += mu_m * (s_m + tau_m_end - self.data.shift_time) - (self.data.max_overtime * mu_m)
            
    #         for i in customer_nodes:
    #             rho_i = rho.get(i, 0.0)
    #             sigma_i = sigma.get(i, 0.0)
    #             t_i = t_dict.get(i, 0.0)
    #             rhs_value += ((rho_i - sigma_i) * t_i) - (self.data.time_windows * (rho_i + sigma_i))
                
    #     ind = list(coef_dict.keys())
    #     val = list(coef_dict.values())
    #     return {"lin_expr": cplex.SparsePair(ind=ind, val=val), "sense": "G", "rhs": rhs_value}

    def generate_optimality_cut(self, x_map: Dict, t_map: Dict, theta_name: str, tours: List, scenario: Dict, duals: Dict) -> Dict:
        """
        Generates the Benders Optimality cut. 
        Note: We now pass `t_map` (mapping customer index to CPLEX variable name) 
        instead of `t_dict` to ensure the t variables are added to the LHS.
        """
        tau = scenario['travel_times']
        s = scenario['service_times']
        lam, mu, rho, sigma = duals["lam"], duals["mu"], duals["rho"], duals["sigma"]
        M = self.data.shift_time + self.data.max_overtime
        
        coef_dict = {theta_name: 1.0}
        rhs_value = 0.0
        
        for path in tours:
            customer_nodes = [u for (u, v) in path if u != 0]
            if not customer_nodes: continue
            
            # 1. Routing components (lambda terms)
            m = customer_nodes[-1] 
            for (i, j) in path:
                if j == self.data.num_customers + 1: continue 
                s_i = s[i] if i != 0 else 0.0 
                tau_ij = tau[i][j]
                lambda_j = lam.get(j, 0.0)
                
                if (i, j) in x_map:
                    var_name = x_map[(i, j)]
                    # LHS coefficient for x_ij
                    coef_dict[var_name] = coef_dict.get(var_name, 0.0) - (M * abs(lambda_j))
                
                rhs_value += (lambda_j * (s_i + tau_ij)) - (M * abs(lambda_j))
                
            # 2. End depot overtime components (mu terms)
            mu_m = mu.get(m, 0.0)
            s_m = s[m]
            tau_m_end = tau[m][self.data.num_customers + 1]
            
            if (m, self.data.num_customers + 1) in x_map:
                var_name = x_map[(m, self.data.num_customers + 1)]
                coef_dict[var_name] = coef_dict.get(var_name, 0.0) - (self.data.max_overtime * mu_m)
                
            rhs_value += mu_m * (s_m + tau_m_end - self.data.shift_time - self.data.max_overtime)
            
            # 3. Scheduling components (rho and sigma terms)
            for i in customer_nodes:
                rho_i = rho.get(i, 0.0)
                sigma_i = sigma.get(i, 0.0)
                
                # Assign the scheduling variables to the LHS of the cut
                if i in t_map:
                    t_var_name = t_map[i]
                    # Original Eq: RHS has + (rho - sigma)*t
                    # Move to LHS: - (rho - sigma)*t
                    coef_dict[t_var_name] = coef_dict.get(t_var_name, 0.0) - (rho_i - sigma_i)
                
                # Only the Time Windows constant (W) stays on the RHS
                rhs_value -= self.data.time_windows * (rho_i + sigma_i)
                
        ind = list(coef_dict.keys())
        val = list(coef_dict.values())
        return {"lin_expr": cplex.SparsePair(ind=ind, val=val), "sense": "G", "rhs": rhs_value}
