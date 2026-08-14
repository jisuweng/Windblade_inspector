#!/usr/bin/env python3
"""Aggregate online-window summaries and produce deployment tables/plots."""

import argparse
import csv
import itertools
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_csv(path):
    return list(csv.DictReader(open(path, encoding="utf-8")))


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)


def number(row, key):
    try: return float(row[key])
    except (ValueError, KeyError): return math.nan


def choose_best(rows):
    selected = []
    for method in sorted(set(row["method"] for row in rows)):
        candidates = []
        configs = sorted(set((number(r,"window_s"),number(r,"stride_s"))
                             for r in rows if r["method"] == method))
        for window, stride in configs:
            group = [r for r in rows if r["method"] == method
                     and number(r,"window_s") == window and number(r,"stride_s") == stride]
            rates = [number(r,"complete_confirm_rate") for r in group]
            delays = [number(r,"confirm_delay_from_full_s") for r in group]
            false = sum(number(r,"false_confirm_events") for r in group)
            deadline = max(number(r,"deadline_miss_rate") for r in group)
            candidates.append({
                "method":method,"window_s":window,"stride_s":stride,
                "mean_confirm_rate":float(np.nanmean(rates)),
                "worst_confirm_rate":float(np.nanmin(rates)),
                "mean_confirm_delay_from_full_s":float(np.nanmean(delays)) if np.isfinite(delays).any() else math.nan,
                "false_confirm_events":int(false),"worst_deadline_miss_rate":deadline,
            })
        feasible = [r for r in candidates if r["false_confirm_events"] == 0
                    and r["worst_deadline_miss_rate"] <= 0.05]
        pool = feasible or candidates
        pool.sort(key=lambda r:(-r["mean_confirm_rate"],-r["worst_confirm_rate"],
                                r["mean_confirm_delay_from_full_s"] if math.isfinite(r["mean_confirm_delay_from_full_s"]) else 1e9))
        selected.append(pool[0])
    return selected


def reference_directions(path):
    values=np.loadtxt(path,delimiter=',',skiprows=1); directions=[]
    for blade in sorted(set(values[:,3].astype(int))):
        points=values[values[:,3]==blade,:3]; vector=points[-1]-points[0]
        directions.append(vector/np.linalg.norm(vector))
    return np.asarray(directions)


def direction_error(row, reference):
    directions=[]
    for blade in range(3):
        vector=np.asarray([number(row,f"direction_{blade}_{axis}") for axis in "xyz"])
        if not np.isfinite(vector).all() or np.linalg.norm(vector)<1e-9:return math.nan
        directions.append(vector/np.linalg.norm(vector))
    best=math.inf
    for order in itertools.permutations(range(3)):
        errors=[math.degrees(math.acos(np.clip(np.dot(directions[i],reference[order[i]]),-1,1))) for i in range(3)]
        best=min(best,float(np.mean(errors)))
    return best


def task_metrics(summary_rows, best, log_dir, reference):
    output=[]
    for config in best:
        method=config["method"];window=config["window_s"];stride=config["stride_s"]
        for summary in summary_rows:
            if summary["method"]!=method or number(summary,"window_s")!=window:continue
            bag=summary["bag"]
            log=read_csv(log_dir/f"{bag}_{method}_w{window:g}_s{stride:g}.csv")
            confirmed=[r for r in log if r["stage"]=="ROTOR_COMPLETE" and r["rotor_confirmed"]=="True"]
            hub=[math.sqrt(sum(number(r,f"hub_{a}")**2 for a in "xyz")) for r in confirmed]
            angles=[direction_error(r,reference) for r in confirmed]
            angles=[x for x in angles if math.isfinite(x)]
            output.append({
                "bag":bag,"method":method,"window_s":window,"stride_s":stride,
                "tower_false_confirm_events":summary["false_confirm_events"],
                "complete_confirm_rate":summary["complete_confirm_rate"],
                "confirm_delay_from_t0_s":summary["confirm_delay_from_t0_s"],
                "confirm_delay_from_full_s":summary["confirm_delay_from_full_s"],
                "processing_p95_ms":summary["processing_p95_ms"],
                "deadline_miss_rate":summary["deadline_miss_rate"],
                "hub_error_median_m":float(np.median(hub)) if hub else math.nan,
                "branch_direction_error_mean_deg":float(np.mean(angles)) if angles else math.nan,
            })
    return output


def plots(rows, output):
    colors={"M1":"#e53935","M4":"#1e88e5","M5":"#8e24aa"}
    fig,axes=plt.subplots(1,2,figsize=(11,4.2))
    for method in colors:
        group=[r for r in rows if r["method"]==method]
        windows=sorted(set(number(r,"window_s") for r in group))
        rates=[np.nanmean([number(r,"complete_confirm_rate") for r in group if number(r,"window_s")==w]) for w in windows]
        p95=[np.nanmax([number(r,"processing_p95_ms") for r in group if number(r,"window_s")==w]) for w in windows]
        axes[0].plot(windows,rates,"o-",label=method,color=colors[method])
        axes[1].plot(windows,p95,"o-",label=method,color=colors[method])
    axes[0].set(xlabel="Window (s)",ylabel="Mean complete-stage confirmation rate",ylim=(0,1.05))
    axes[1].set(xlabel="Window (s)",ylabel="Worst-bag P95 processing time (ms)")
    for axis in axes:axis.grid(alpha=.25);axis.legend()
    fig.tight_layout();fig.savefig(output/"window_sensitivity.png",dpi=180);plt.close(fig)


def main(args):
    output=Path(args.output);output.mkdir(parents=True,exist_ok=True)
    rows=read_csv(args.angle60)+read_csv(args.angle30)
    write_csv(output/"combined_summary.csv",rows)
    best=choose_best(rows);write_csv(output/"best_configs.csv",best)
    task=task_metrics(rows,best,Path(args.logs),reference_directions(args.reference))
    write_csv(output/"task_metrics.csv",task);plots(rows,output)
    for row in best:print(row)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--angle60",required=True);p.add_argument("--angle30",required=True)
    p.add_argument("--logs",required=True);p.add_argument("--reference",required=True)
    p.add_argument("--output",default="rotor_skeleton_experiment/results/online_analysis")
    main(p.parse_args())
