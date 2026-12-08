"""Plot archived coverage, occupied IoU and observed SLAM area."""
import argparse
from pathlib import Path
from collections import defaultdict
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from .summarize import load_curves, group_name, read_json

COLORS={"MapEx":"#777777","MTP":"#E67E22","SET":"#2878B5","PIPE":"#57965C"}


def save_plot(output, name, series, xlabel, ylabel, percentage=False, marker=None):
    fig,ax=plt.subplots(figsize=(7,4.4))
    for method,x,y in series:
        ax.plot(x,y*100 if percentage else y,label=method,color=COLORS[method],linewidth=1.6)
    if marker is not None:
        ax.axvline(marker,color="black",linestyle=":",linewidth=.8)
    ax.set(xlabel=xlabel,ylabel=ylabel)
    if percentage:
        ax.set_ylim(0,102)
    ax.grid(alpha=.25)
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(str(output/(name+".png")),dpi=180)
    plt.close(fig)


def plot(results, output):
    results,output=Path(results),Path(output)
    output.mkdir(parents=True,exist_ok=False)
    groups,iou=defaultdict(list),defaultdict(list)
    for item,d,curve in load_curves(results):
        key=(group_name(item),item["method"])
        groups[key].append(curve)
        if (d/"iou_metrics.json").is_file():
            rows=read_json(d/"iou_metrics.json")["curve"]
            iou[key].append(np.array([r["occ_footprint"] for r in rows],float))
    for dataset in sorted({k[0] for k in groups}):
        series=[]
        for (g,m),values in sorted(groups.items()):
            if g!=dataset: continue
            y=np.mean(values,axis=0)
            x=np.arange(len(y))*(.3/.26 if dataset=="gazebo" else 1.)
            series.append((m,x,y))
        save_plot(output,dataset+"_coverage",series,"Time (s)" if dataset=="gazebo" else "Timestep","Coverage (%)",True)
    for dataset in sorted({k[0] for k in iou}):
        series=[]
        for (g,m),values in sorted(iou.items()):
            if g!=dataset: continue
            y=np.mean(values,axis=0)
            x=np.r_[np.arange(len(y)-1)*10,(len(y)-1)*10-1]
            series.append((m,x,y))
        save_plot(output,dataset+"_iou",series,"Timestep","Occupied IoU (footprint)")
    series=[]
    for m in ("MapEx","MTP","SET"):
        d=read_json(results/"turtlebot4"/m.lower()/(m.lower()+"_series.json"))
        t=np.array(d["map_t"]); a=np.array(d["map_area_m2"]); keep=t>=0
        series.append((m,t[keep],a[keep]))
    save_plot(output,"turtlebot4_area",series,"Time (s)","Observed free area (m²)",marker=800)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--results",type=Path,default=Path("results"))
    p.add_argument("--output",type=Path,required=True)
    args=p.parse_args()
    plot(args.results,args.output)


if __name__=="__main__":
    main()
