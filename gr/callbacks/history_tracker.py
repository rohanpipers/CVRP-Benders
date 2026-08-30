from benderslib import CallbackBase, BendersContext

from typing import List, Dict, Any
import time


class HistoryTracker(CallbackBase):
    """
    Records a real convergence trace (wall-clock time, LB, UB, gap) at the
    end of every Benders iteration, via `on_iteration_end`. This fires for
    both classical iteration loops AND the branch-and-check method
    (use_bnc=True) -- confirmed against BendersLib's callback timeline --
    unlike `BendersResult`, which only exposes post-hoc `lb_list`/`ub_list`
    with no per-iteration timestamp or gap.
    """
 
    def __init__(self, start_time: float):
        self.start_time = start_time
        self.history: List[Dict[str, Any]] = []

    # Add metrics for each iteration
    def on_iteration_end(self, context: BendersContext):
        state = context.state
        self.history.append({
            "time": time.time() - self.start_time,
            "lb": state.lb,
            "ub": state.ub,
            "gap": state.gap,
        })
