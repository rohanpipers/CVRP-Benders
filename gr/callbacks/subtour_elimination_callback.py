from benderslib import CallbackBase, CST, BendersContext
from gurobipy import Model, quicksum

from collections import defaultdict
from typing import Dict, Any, Tuple


class SubtourEliminationCallback(CallbackBase):
    """
    Fires before each subproblem solve. Repeatedly inspects the master's
    current edge solution, adds a subtour elimination constraint (SEC) for
    every connected component that does NOT contain the depot, and
    re-solves the master -- looping until the master is optimal AND no
    depot-less subtour remains -- before letting BendersLib proceed to the
    subproblems.

    edge_vars: dict mapping (i, j) -> gurobipy variable name, for every
    complicating edge variable in the master.
    """

    def __init__(self, edge_vars: Dict[Tuple[int, int], Any], depot=0):
        self.edge_vars = edge_vars          # {(i, j): var_name}
        self.depot = depot
        self._sec_count = 0

    def on_before_sub_solve(self, context: BendersContext):
        master = context.master_problem
        model = master.model

        while True:
            # if master.status != CST.OPTIMAL:
            #     raise RuntimeError(
            #         f"Master problem is not optimal (status={master.status}) "
            #         "-- cannot check for subtours on a non-optimal solution."
            #     )

            active_edges = self._active_edges(context.current_comp_vals)
            subtours = self._connected_components(active_edges)
            bad = [S for S in subtours if self.depot not in S]

            if not bad:
                break  # master is optimal and subtour-free w.r.t. the depot

            for S in bad:
                self._add_sec(model, S)
            model.update()

            master.solve()
            # refresh what BendersLib will hand to the subproblems
            context.current_comp_vals = master.get_var_values(
                list(context.current_comp_vals.keys())
            )

        return CST.PROCEED

    # ---- helpers -----------------------------------------------------

    def _active_edges(self, comp_vals: Dict[str, float], tol=0.5):
        active = []
        for (i, j), var_name in self.edge_vars.items():
            val = comp_vals.get(var_name)
            if val is not None and val > tol:
                active.append((i, j))
        return active

    def _connected_components(self, edges):
        adj = defaultdict(set)
        for i, j in edges:
            adj[i].add(j)
            # adj[j].add(i)

        seen, components = set(), []
        for node in adj:
            if node in seen:
                continue
            stack, comp = [node], set()
            while stack:
                n = stack.pop()
                if n in comp:
                    continue
                comp.add(n)
                stack.extend(adj[n] - comp)
            seen |= comp
            components.append(comp)
        return components

    def _add_sec(self, model: Model, S):
        self._sec_count += 1
        terms = [
            self.edge_vars[(i, j)]
            for i in S for j in S
            if i != j and (i, j) in self.edge_vars
            and model.getVarByName(self.edge_vars[(i, j)]) is not None
        ]

        terms = [
            var # <--- 2. Put the successfully found variable in the list
            for i in S for j in S
            if i != j and (i, j) in self.edge_vars
            and (var := model.getVarByName(self.edge_vars[(i, j)])) is not None # <-- 1. Fetch it ONCE, assign it to 'var', and check if it's None simultaneously
        ]

        if terms:
            model.addConstr(quicksum(terms) <= len(S) - 1, name=f"SEC_{self._sec_count}")
