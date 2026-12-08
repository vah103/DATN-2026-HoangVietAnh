"""Occupied/free IoU of completed maps, following the thesis protocol."""
import numpy as np
from scipy.ndimage import binary_fill_holes, binary_dilation


def building_footprint(ground_truth):
    return binary_fill_holes(binary_dilation(np.asarray(ground_truth) == 0, iterations=3))


def completed_occupied(observed, mean, strict=False):
    obs, pred = np.asarray(observed), np.asarray(mean)
    if obs.ndim != 2 or obs.shape != pred.shape or not np.isfinite(pred).all():
        raise ValueError("Expected aligned observation and prediction grids")
    if not np.isin(obs, (0., .5, 1.)).all():
        raise ValueError("Observation labels must be 0, .5, 1")
    return np.where(obs == .5, pred > .5 if strict else pred >= .5, obs == 1)


def class_iou(predicted_occupied, ground_truth_occupied, mask):
    p, g, m = (np.asarray(a, dtype=bool) for a in (predicted_occupied, ground_truth_occupied, mask))
    if p.shape != g.shape or g.shape != m.shape:
        raise ValueError("IoU grid shape mismatch")
    p, g = p[m], g[m]
    tp = int(np.count_nonzero(p & g))
    fp = int(np.count_nonzero(p & ~g))
    fn = int(np.count_nonzero(~p & g))
    tn = len(p)-tp-fp-fn
    occ = tp/(tp+fp+fn) if tp+fp+fn else None
    free = tn/(tn+fp+fn) if tn+fp+fn else None
    return occ, free, (occ+free)/2 if occ is not None and free is not None else None


def evaluate_map(observed, mean, ground_truth):
    obs, gt = np.asarray(observed), np.asarray(ground_truth)
    pred = completed_occupied(obs, mean)
    occupied = gt != 0
    fp = building_footprint(gt)
    unknown = obs == .5
    result = {}
    for scope, mask in (("all", np.ones(gt.shape, bool)), ("footprint", fp),
                        ("unknown", unknown), ("unknown_footprint", unknown & fp)):
        for name, value in zip(("occ", "free", "miou"), class_iou(pred, occupied, mask)):
            result[name+"_"+scope] = value
    strict = completed_occupied(obs, mean, strict=True)
    result["occ_footprint_strict"] = class_iou(strict, occupied, fp)[0]
    result["occ_all_strict"] = class_iou(strict, occupied, np.ones(gt.shape, bool))[0]
    return result


def summarize_curve(curve, budget):
    ticks = list(range(0, budget, 10)) + [budget-1]
    if [r["tick"] for r in curve] != ticks:
        raise ValueError("Expected every 10 ticks plus final budget tick")
    result = {}
    for key, value in curve[-1].items():
        if key in ("tick", "observed_tick", "prediction_tick"):
            continue
        values = [r[key] for r in curve[:-1]]
        result[key+"_final"] = value
        result[key+"_auc10"] = float(np.mean(values)) if all(v is not None for v in values) else None
    return result
