import cplex
from benderslib import MasterProblem
from benderslib.solvers import Cplex

# Create a CPLEX model
model = cplex.Cplex()
model.variables.add(names=["x"], types=[model.variables.type.integer])
model.variables.add(names=["z"])
model.linear_constraints.add(lin_expr=[cplex.SparsePair(ind=["z", "x"], val=[1, -1])], senses=["L"], rhs=[0])
model.objective.set_sense(model.objective.sense.minimize)
model.objective.set_linear("x", 1)

# Create a MasterProblem
master_problem = MasterProblem(Cplex(model))
print(master_problem)


