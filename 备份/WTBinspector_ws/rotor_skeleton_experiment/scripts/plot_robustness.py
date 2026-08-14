#!/usr/bin/env python3
"""Plot aggregated single-variable robustness results."""
import argparse,csv
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

def main(args):
 rows=list(csv.DictReader(open(args.summary,encoding="utf-8")))
 labels=[("baseline",1.0,"Base"),("retention",.5,"Keep 50%"),("retention",.25,"Keep 25%"),
         ("noise",.05,"Noise .05"),("noise",.1,"Noise .10"),
         ("occlusion",.2,"Occ. 20%"),("occlusion",.3,"Occ. 30%")]
 methods=["M1","M4","M5"];colors={"M1":"#e53935","M4":"#1e88e5","M5":"#8e24aa"}
 fig,axes=plt.subplots(1,2,figsize=(13,4.5),sharey=True)
 for axis,bag in zip(axes,["angle60","angle30"]):
  x=np.arange(len(labels));width=.24
  for j,method in enumerate(methods):
   means=[];std=[]
   for variable,level,_ in labels:
    row=next(r for r in rows if r["bag"]==bag and r["method"]==method and r["variable"]==variable and abs(float(r["level"])-level)<1e-8)
    means.append(float(row["confirm_rate_mean"]));std.append(float(row["confirm_rate_std"]))
   axis.bar(x+(j-1)*width,means,width,yerr=std,label=method,color=colors[method],capsize=2)
  axis.set_title(bag);axis.set_xticks(x);axis.set_xticklabels([v[2] for v in labels],rotation=35,ha="right")
  axis.grid(axis="y",alpha=.25);axis.set_ylim(0,1.05)
 axes[0].set_ylabel("Complete-stage confirmation rate");axes[1].legend()
 fig.tight_layout();out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True);fig.savefig(out,dpi=180)

if __name__=="__main__":
 p=argparse.ArgumentParser();p.add_argument("summary");p.add_argument("--output",required=True);main(p.parse_args())
