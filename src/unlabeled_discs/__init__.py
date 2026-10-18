"""Unlabeled unit-disc motion planning with optimality guarantees (Solovey, Yu, Zamir, Halperin, RSS 2015)."""
from .planner import Instance, Move, Solution, plan
from .validate import check_instance, check_solution
from .schedule import parallel_schedule, check_parallel_schedule
from . import scenarios

__version__ = "1.0.0"
__all__ = ["Instance", "Move", "Solution", "plan", "check_instance", "check_solution", "parallel_schedule", "check_parallel_schedule", "scenarios"]
