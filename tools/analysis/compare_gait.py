"""Offline analysis of Barnaby's three completed December 29 walking trials.

Run with BarnabyLab Python. Optional first argument is the directory of NPZ logs.
Outputs are written next to this file. No runtime, hardware or simulator imports.
"""
import csv
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

HERE = Path(__file__).resolve().parent
RUNS = ("123144-905642", "125033-042190", "125959-555791")
CYCLE = 27
LEGS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")
# Reflect right into left coordinates in open_duck_mini_v2.xml.
MIRROR = np.array([-1, -1, -1, 1, 1])


def cycles(x):
    return x.reshape(-1, CYCLE, *x.shape[1:])


def analyze(folder, run, writer):
    path = folder / f"20261229-{run}-first-steps.npz"
    with np.load(path, allow_pickle=False) as d:
        names = d["joints"].tolist()
        obs, t = d["obs"], d["t"]
        goal, q = d["target"], d["q"]
        assert str(d["phase"]) == "done"
        assert np.all(np.diff(t) > 0) and np.allclose(obs[1:, 83:97], goal[:-1])
        assert np.allclose(q, obs[:, 13:27]+obs[0, 83:97])
        home = np.degrees(obs[0, 83:97])
        unfiltered = home + np.degrees(0.25*d["action"])
    indices = np.flatnonzero(obs[:, 6] > 0)
    assert np.all(np.diff(indices) == 1) and np.allclose(obs[:, 7:13], 0)
    assert np.allclose(obs[indices, 6], .12)
    start = indices[0]
    stop = start + len(indices)//CYCLE*CYCLE
    assert stop+8 <= len(t)
    target = np.degrees(goal[start:stop])
    # Feedback is acquired before the next write. Index +1 is the first
    # scan that could reflect this target, not a fully settled position.
    scans = np.stack([np.degrees(q[start+k:stop+k]) for k in range(1, 9)])
    actual = scans[0]
    error = actual-target
    lag_index = np.mean((scans-target)**2, axis=1).argmin(axis=0)
    ms = np.median(np.diff(t))*1000
    for j, name in enumerate(names):
        k = lag_index[j]
        writer.writerow([run, len(target)//CYCLE, name, *[round(float(x), 4) for x in (
            home[j], unfiltered[start:stop,j].mean(), target[:,j].mean(), actual[:,j].mean(),
            error[:,j].mean(), np.abs(error[:,j]).mean(), np.abs(error[:,j]).max(),
            np.ptp(cycles(target[:,j]).mean(0)), np.ptp(cycles(actual[:,j]).mean(0)),
            k+1, ms*(k+1), np.abs(scans[k,:,j]-target[:,j]).mean())]])
    legs = [[names.index(side+"_"+joint) for joint in LEGS] for side in ("left","right")]
    knees = [row[3] for row in legs]
    def gaps(x):
        return x[...,legs[1]]*MIRROR - x[...,legs[0]]
    print(run, len(target), "frames. Mirrored right minus left, degrees")
    for label, x in [("Home",home),("Raw",unfiltered[start:stop].mean(0)),
                     ("Target",target.mean(0)),("Encoder",actual.mean(0)),("Extra",error.mean(0))]:
        print(label, gaps(x).round(3))
    print("Knee fits in ticks", lag_index[knees]+1)
    print("Extra knee gap for 1 to 8 ticks",gaps((scans-target).mean(1))[:,3].round(2))
    # Use one common response alignment when comparing the extremes.
    k = np.mean((scans[:,:,knees]-target[:,knees])**2,axis=(1,2)).argmin()
    for j in knees:
        mask = target[:,j] <= np.quantile(target[:,j],.25)
        print(names[j], "extension shortfall on lowest quarter of targets",
              (scans[k,mask,j]-target[mask,j]).mean().round(2))
    print("knee angles by cycle, target L/R and encoder L/R")
    means = [cycles(x[:,knees]).mean(1) for x in (target,actual)]
    print(np.column_stack(means).round(2))
    return target, actual, legs, means


INK, MUTED, CMD, ENC = "#162e44","#425b70","#1464a0","#b44419"


def style(ax):
    ax.spines[:].set_visible(False)
    ax.grid(axis="y",color="#dbe4ec",lw=.8)
    ax.set_axisbelow(True)
    ax.tick_params(length=0,pad=6,colors=MUTED)


def legend(fig, y):
    fig.legend([Line2D([],[],c=CMD,lw=2.3,ls="--"),Line2D([],[],c=ENC,lw=2.6)],
               ["Requested angle","Encoder reading"],ncol=2,frameon=False,
               loc="upper left",bbox_to_anchor=(.055,y),borderaxespad=0,handlelength=3)


def plot(target, actual, legs, means):
    plt.rcParams.update({"font.size":11,"text.color":INK,"axes.labelcolor":MUTED,
                         "axes.titlecolor":INK,"axes.titleweight":"bold"})
    fig,axes = plt.subplots(1,2,figsize=(11.6,5.25),sharey=True)
    fig.subplots_adjust(left=.085,right=.97,bottom=.21,top=.68,wspace=.16)
    fig.text(.055,.907,"The right knee stays more bent as the walk progresses",size=19,weight="bold")
    fig.text(.055,.842,"Barnaby   /   Five-second walk   /   Mean knee angle per complete gait cycle",color=MUTED)
    legend(fig,.805)
    for side,ax in enumerate(axes):
        style(ax)
        ax.set_title(("Left knee","Right knee")[side],loc="left",pad=10)
        ax.set(ylim=(75,87),xlim=(.8,10.45),xticks=range(1,10),xlabel="Gait cycle")
        for data,color,ls in zip(means,[CMD,ENC],["--","-"]):
            y=data[:,side]
            ax.plot(range(1,10),y,ls=ls,color=color,lw=2.4,marker="o",ms=5)
            ax.text(9.22,y[-1],f"{y[-1]:.1f}°",va="center",color=color,weight="bold")
    axes[0].set_ylabel("Knee bend (degrees)")
    fig.text(.055,.043,"Higher means more bent. Each target is paired with the next encoder scan. The final partial cycle is excluded.",size=10,color=MUTED)
    fig.savefig(HERE/"Barnaby-knees.png",dpi=150)
    plt.close(fig)

    fig,axes=plt.subplots(5,2,figsize=(11,12),sharex=True,sharey="row")
    fig.subplots_adjust(left=.095,right=.96,bottom=.105,top=.829,hspace=.34,wspace=.13)
    fig.text(.055,.95,"How closely did the legs follow their targets?",size=19,weight="bold")
    fig.text(.055,.915,"Five-second walk   /   Mean of nine complete cycles   /   Joint angles in degrees",color=MUTED)
    legend(fig,.896)
    for row,label in enumerate(["Hip yaw","Hip roll","Hip pitch","Knee","Ankle"]):
        for side in range(2):
            ax=axes[row,side]
            style(ax)
            if not row:
                ax.set_title(("Left leg","Right leg, mirrored")[side],pad=12)
            if not side:
                ax.set_ylabel(label+" (°)")
            j=legs[side][row]
            for x,c,ls in [(target,CMD,"--"),(actual,ENC,"-")]:
                y=cycles(x[:,j]).mean(0)
                if side:
                    # Interpolate the right trace by half a 27-tick cycle.
                    y=MIRROR[row]*(np.roll(y,13)+np.roll(y,14))/2
                ax.plot(np.arange(28)/27*100,np.r_[y,y[0]],color=c,lw=2.15,ls=ls)
            ax.set(xlim=(0,100),xticks=[0,25,50,75,100])
            if row==4:
                ax.set_xlabel("Gait cycle (%)")
    fig.text(.055,.036,"Right leg shifted by half a cycle. Hip signs are mirrored. Each reading comes from the scan after the command.\nThe remaining horizontal offset shows the response lag. Each pair shares a vertical scale.",color=MUTED,size=10)
    fig.savefig(HERE/"Barnaby-leg-traces.png",dpi=140)
    plt.close(fig)


if __name__=="__main__":
    folder=Path(sys.argv[1]) if len(sys.argv)>1 else HERE.parent.parent/"BarnabyRuntime"/"runs"
    with (HERE/"Barnaby-joints.csv").open("w",newline="",encoding="utf-8") as file:
        writer=csv.writer(file)
        writer.writerow(["run","complete_cycles","joint","stand_deg","pre_limit_target_deg",
                         "mean_target_deg","mean_next_scan_deg","mean_measured_minus_target_deg",
                         "mean_absolute_error_deg","peak_absolute_error_deg","mean_cycle_target_range_deg",
                         "mean_cycle_measured_range_deg","best_shift_ticks","best_shift_approx_ms",
                         "mean_absolute_error_at_best_shift_deg"])
        for run in RUNS:
            data=analyze(folder,run,writer)
    plot(*data)
