"""Independent evaluation for RC10 transfer trials.

An evaluation result comes from measurements. An agent report, a process
exit code, and a missing attempt journal are not a pass.
"""

from rc10_evals.evaluate import evaluate_trial
from rc10_evals.scene import trials
from rc10_evals.types import TrialResult

__all__ = ["TrialResult", "evaluate_trial", "trials"]
