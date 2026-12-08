"""Aggregate archived run-level curves without overwriting source results."""
import argparse
import csv
import json
from pathlib import Path
from collections import defaultdict
import numpy as np
from .coverage import fixed_horizon
from .auc import coverage_auc
from .exploration_time import thresholds
from .iou import summarize_curve
from .observed_area import area_interval
from .travel_distance import travel_distance


def read_json(p):
    return json.loads(p.read_text())


def load_curves(results):
    for item in read_json(results/"run_index.json"):
        d = results/item["data_directory"]
        dataset = item["dataset"]
        if dataset == "kth":
            budget = 1000
            raw = np.load(str(d/"coverage.npy"), allow_pickle=False)
        elif dataset == "gd2":
            budget = 500
            with np.load(str(d/"coverage_curves.npz"), allow_pickle=False) as z:
                raw = z["coverage_reachable"]
        elif dataset == "gazebo":
            budget = 500
            raw = np.asarray(read_json(d/"lidar_metrics_curve.json")["curve"])
        else:
            raise ValueError("Unsupported dataset: "+dataset)
        yield item, d, fixed_horizon(raw, budget)


def write_csv(path, rows):
    if not rows:
        return
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def group_name(item):
    return item["dataset"] if item["dataset"] != "gd2" else "gd2_"+item["case"].split("/")[0]


def aggregate(rows, metrics):
    groups = defaultdict(list)
    for row in rows:
        groups[(row["dataset"], row["method"])].append(row)
    out = []
    for (dataset, method), group in sorted(groups.items()):
        row = dict(dataset=dataset, method=method, n=len(group))
        for key in metrics:
            v = [r[key] for r in group if r.get(key) is not None]
            row[key+"_n"] = len(v)
            row[key+"_mean"] = float(np.mean(v)) if v else None
            row[key+"_sd_sample"] = float(np.std(v, ddof=1)) if len(v)>1 else None
        out.append(row)
    return out


def summarize(results, output):
    results, output = Path(results), Path(output)
    output.mkdir(parents=True, exist_ok=False)
    runs, ious, robot = [], [], []
    for item, d, curve in load_curves(results):
        dataset = group_name(item)
        row = dict(dataset=dataset, case=item["case"], method=item["method"],
                   coverage=float(curve[-1]), auc=coverage_auc(curve,len(curve)))
        row.update(thresholds(curve))
        if item["dataset"] == "gazebo":
            scale = read_json(d/"lidar_metrics_curve.json")["tick_duration_sim_s"]
            row.update({k+"_s":None if row[k] is None else row[k]*scale for k in thresholds(curve)})
        runs.append(row)
        if (d/"iou_metrics.json").is_file():
            values = summarize_curve(read_json(d/"iou_metrics.json")["curve"],len(curve))
            ious.append(dict(dataset=dataset, case=item["case"], method=item["method"], **values))
    for method in ("mapex","mtp","set"):
        d = read_json(results/"turtlebot4"/method/(method+"_series.json"))
        values = area_interval(d["map_t"],d["map_area_m2"],800)
        # Full saved series can include startup/shutdown samples outside mission budget.
        robot.append(dict(method=method, recorded_decisions=len(d["decisions"]),
                          recorded_final_area_m2=d["map_area_m2"][-1], **values))
    write_csv(output/"coverage_runs.csv",runs)
    write_csv(output/"coverage_summary.csv",aggregate(runs,["coverage","auc","t50","t70","t80","t90","t95","t99","t90_s","t95_s"]))
    write_csv(output/"iou_runs.csv",ious)
    write_csv(output/"iou_summary.csv",aggregate(ious,["occ_footprint_final","occ_footprint_auc10","miou_all_final"]))
    write_csv(output/"turtlebot4_recomputed_area.csv",robot)
    return len(runs),len(ious),len(robot)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--results",type=Path,default=Path("results"))
    p.add_argument("--output",type=Path,required=True)
    args=p.parse_args()
    print("Coverage runs, IoU runs, robot series:",summarize(args.results,args.output))


if __name__=="__main__":
    main()
