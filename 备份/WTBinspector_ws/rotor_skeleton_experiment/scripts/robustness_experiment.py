#!/usr/bin/env python3
"""Single-variable online robustness experiment for selected configurations."""

import argparse
import csv
import math
import multiprocessing as mp
import os
import time
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from online_experiment import (ConfirmationState, StageAnnotator, branch_observation,
                               load_labeled_reference, window_cloud)
from rotor_skeleton_benchmark import (Config, METHODS, load_aligned_frames,
                                      preprocess, prune_short_branches)


SELECTED = {"M1": (1.0, 0.1), "M4": (1.0, 0.1), "M5": (0.5, 0.1)}
COMPLETE_HINTS = {"angle60": 63.0, "angle30": 83.4}
CONDITIONS = [
    ("baseline", 1.0), ("retention", 0.50), ("retention", 0.25),
    ("noise", 0.05), ("noise", 0.10),
    ("occlusion", 0.20), ("occlusion", 0.30),
]
CTX = {}


def perturb(points, kind, level, rng, reference_trees):
    if not len(points) or kind == "baseline":
        return points.copy()
    if kind == "retention":
        count = max(1, int(round(level * len(points))))
        return points[rng.choice(len(points), count, replace=False)]
    if kind == "noise":
        return points + rng.normal(0.0, level, points.shape)
    if kind == "occlusion":
        blade = int(rng.integers(0, 3))
        distances = np.column_stack([tree.query(points, k=1)[0]
                                     for tree in reference_trees])
        assignment = np.argmin(distances, axis=1)
        radius = np.linalg.norm(points, axis=1)
        target = assignment == blade
        if not target.any():
            return points.copy()
        lower, upper = np.percentile(radius[target], [2, 98])
        width = level * max(upper-lower, 1e-6)
        start = rng.uniform(lower, max(lower, upper-width))
        keep = ~(target & (radius >= start) & (radius <= start+width))
        return points[keep]
    raise ValueError(kind)


def worker(task):
    method, kind, level, seed = task
    frames=CTX["frames"]; stages=CTX["stages"]; stamps=CTX["stamps"]
    window,stride=SELECTED[method]; rng=np.random.default_rng(seed)
    state=ConfirmationState(); rows=[]; times=[]
    for update_index,(stamp,stage) in enumerate(zip(stamps,stages),1):
        raw=window_cloud(frames,stamp,window)
        changed=perturb(raw,kind,level,rng,CTX["reference_trees"])
        cloud=preprocess(changed,Config(voxel=.20,min_branch_length=.60,max_points=30000),rng) if len(changed) else np.empty((0,3))
        started=time.perf_counter()
        if len(cloud)>=10:
            skeleton=METHODS[method](cloud,.20);skeleton=prune_short_branches(skeleton,.60)
            observation=branch_observation(skeleton)
        else:
            observation={"rotor_candidate":False,"hub":np.full(3,np.nan),"directions":np.empty((0,3))}
        times.append((time.perf_counter()-started)*1000)
        confirmed,_,_,stable=state.update(observation)
        rows.append((stamp,stage,observation["rotor_candidate"],confirmed,stable))
        if update_index % 30 == 0:
            print(f"    {CTX['label']} {method} {kind}={level} seed={seed}: "
                  f"{update_index}/{len(stamps)} updates",flush=True)
    complete=[row for row in rows if row[1]=="ROTOR_COMPLETE"]
    tfull=min((row[0] for row in complete),default=math.nan)
    confirmation=next((row[0] for row in rows if row[0]>=tfull and row[3]),math.nan)
    return {
        "bag":CTX["label"],"method":method,"window_s":window,"stride_s":stride,
        "variable":kind,"level":level,"seed":seed,
        "candidate_rate":sum(row[2] for row in complete)/len(complete) if complete else math.nan,
        "confirm_rate":sum(row[3] for row in complete)/len(complete) if complete else math.nan,
        "confirm_delay_from_full_s":confirmation-tfull if math.isfinite(confirmation) else math.nan,
        "processing_p95_ms":float(np.percentile(times,95)),
        "deadline_miss_rate":sum(value>stride*1000 for value in times)/len(times),
    }


def run_bag(bag,label,reference,seeds,workers):
    print(f"Loading {label}: {bag}",flush=True)
    cache=Path(bag).with_name(f"aligned_{label}.npz")
    if cache.exists():
        values=np.load(cache,allow_pickle=True)
        frames=[(float(t),np.asarray(points,dtype=float))
                for t,points in zip(values["times"],values["points"])]
        print(f"Loaded {len(frames)} aligned frames from {cache}",flush=True)
    else:
        frames=load_aligned_frames(bag,"/wtb/cloud_without_tower")
    labeled=load_labeled_reference(reference)
    # These values come from the geometry-derived stage annotation produced by
    # online_experiment.py. Robustness only needs a compact interval around the
    # first complete observation, so it should not recompute the whole timeline.
    tfull=COMPLETE_HINTS[label]
    # Four seconds cover state-machine warm-up plus three seconds of complete
    # observation, while keeping the 10-seed experiment computationally tractable.
    start=max(frames[0][0],tfull-1.0);end=min(frames[-1][0],tfull+3.0)
    stamps=np.arange(start,end+1e-9,.1)
    stages=["ROTOR_PARTIAL" if stamp<tfull else "ROTOR_COMPLETE" for stamp in stamps]
    global CTX
    CTX={"frames":frames,"stamps":stamps,"stages":stages,"label":label,
         "reference_trees":[cKDTree(labeled[i]) for i in sorted(labeled)]}
    tasks=[]
    for method in SELECTED:
        for kind,level in CONDITIONS:
            task_seeds=[0] if kind=="baseline" else list(range(seeds))
            tasks.extend((method,kind,level,seed) for seed in task_seeds)
    print(f"Running {len(tasks)} robustness groups for {label} on {workers} worker(s)",flush=True)
    if workers==1:
        results=[]
        for index,task in enumerate(tasks,1):
            results.append(worker(task))
            if index%5==0 or index==len(tasks):print(f"  {label}: {index}/{len(tasks)}",flush=True)
        return results
    # Fork workers inherit aligned frames without serializing the multi-GB bag.
    results=[]
    with mp.get_context("fork").Pool(workers) as pool:
        for index,result in enumerate(pool.imap_unordered(worker,tasks,chunksize=1),1):
            results.append(result)
            if index%5==0 or index==len(tasks):print(f"  {label}: {index}/{len(tasks)}",flush=True)
    return results


def write(path,rows):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


def main(args):
    os.environ.setdefault("OMP_NUM_THREADS","1")
    rows=[]
    rows+=run_bag(args.angle60,"angle60",args.reference,args.seeds,args.workers)
    rows+=run_bag(args.angle30,"angle30",args.reference,args.seeds,args.workers)
    write(Path(args.output)/"robustness_runs.csv",rows)
    groups={}
    for row in rows:groups.setdefault((row["bag"],row["method"],row["variable"],row["level"]),[]).append(row)
    summary=[]
    for key,group in sorted(groups.items()):
        summary.append({"bag":key[0],"method":key[1],"variable":key[2],"level":key[3],"runs":len(group),
          "candidate_rate_mean":float(np.nanmean([r["candidate_rate"] for r in group])),
          "confirm_rate_mean":float(np.nanmean([r["confirm_rate"] for r in group])),
          "confirm_rate_std":float(np.nanstd([r["confirm_rate"] for r in group])),
          "confirm_delay_mean_s":float(np.nanmean([r["confirm_delay_from_full_s"] for r in group])) if any(math.isfinite(r["confirm_delay_from_full_s"]) for r in group) else math.nan,
          "processing_p95_mean_ms":float(np.mean([r["processing_p95_ms"] for r in group])),
          "deadline_miss_rate_mean":float(np.mean([r["deadline_miss_rate"] for r in group]))})
    write(Path(args.output)/"robustness_summary.csv",summary)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--angle60",required=True);p.add_argument("--angle30",required=True)
    p.add_argument("--reference",required=True);p.add_argument("--seeds",type=int,default=10)
    p.add_argument("--workers",type=int,default=3)
    p.add_argument("--output",default="rotor_skeleton_experiment/results/robustness")
    main(p.parse_args())
