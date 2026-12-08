"""Normalized discrete coverage AUC (left rectangle convention)."""
from .coverage import fixed_horizon


def coverage_auc(curve, budget):
    return float(fixed_horizon(curve, budget).mean())
