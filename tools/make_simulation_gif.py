#!/usr/bin/env python3
"""Regenerate the animated simulation figure from the committed run data."""
import pathlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
ROOT=pathlib.Path(__file__).resolve().parent.parent
plt.rcParams.update({"figure.facecolor":"#111318","axes.facecolor":"#111318","text.color":"#f2f2f2","axes.edgecolor":"#555","axes.labelcolor":"#f2f2f2","xtick.color":"#bbb","ytick.color":"#bbb","font.size":10})
RED="#e63946"; TEAL="#2ec4b6"; AMBER="#f4a261"; SKY="#6cb4ee"
def save(fig,update,frames,out,fps=12):
    anim=FuncAnimation(fig,update,frames=frames,interval=1000//fps)
    out.parent.mkdir(parents=True,exist_ok=True)
    anim.save(out,writer=PillowWriter(fps=fps)); print("wrote",out)
def idx(n,frames): return max(2,int(n*(frames+1)/FRAMES))
FRAMES=44

import importlib.util
spec=importlib.util.spec_from_file_location("sim",ROOT/"tools/simulate_filter.py"); sim=importlib.util.module_from_spec(spec); spec.loader.exec_module(sim)
times,tr,tp,fr,fp,er,ep,st,base,sh,el,results=sim.run_simulation()
fig,(a1,a2)=plt.subplots(2,1,sharex=True,figsize=(8,3.8))
fig.suptitle(f"Complementary filter simulation: roll RMSE {results['roll_rmse_deg']} deg")
for ax in (a1,a2): ax.grid(alpha=.25)
a1.set(ylabel="roll (deg)",xlim=(0,max(times)),ylim=(-42,42))
a2.set(xlabel="time (s)",ylabel="pitch (deg)",ylim=(-32,32))
l1,=a1.plot([],[],color=SKY,lw=1.4,label="true"); l2,=a1.plot([],[],color=RED,lw=2,label="filtered"); a1.legend(fontsize=8)
l3,=a2.plot([],[],color=SKY,lw=1.4); l4,=a2.plot([],[],color=TEAL,lw=2)
def update(f):
    i=idx(len(times),f)
    l1.set_data(times[:i],tr[:i]); l2.set_data(times[:i],fr[:i]); l3.set_data(times[:i],tp[:i]); l4.set_data(times[:i],fp[:i])
    return l1,l2,l3,l4
save(fig,update,FRAMES,ROOT/"docs/simulation.gif")
