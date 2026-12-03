"""Rebuild documentation figures from the saved grid generator and trial JSON."""
from pathlib import Path
import importlib.util
import json
import os

os.environ.setdefault('MPLCONFIGDIR', '/tmp/meam-clearance-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Rectangle, Patch
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RESULTS = ROOT/'code/sim/robot/tests/results'
MEDIA = HERE/'media'
spec = importlib.util.spec_from_file_location('map_generator', ROOT/'code/sim/world/generate_map_obstacles.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
os.environ.update(TEAM12_RAMP_ENTRY_EXCLUSION_M='0', TEAM12_RAMP_CORRIDOR_WIDTH_M='0',
                  TEAM12_RAMP_CORRIDOR_CENTER_Y_M='.55', TEAM12_RAMP_CORRIDOR_ENTRY_X_M='1.50')
base = set(m.make_map(m.WORLD.read_text())[0])
os.environ['TEAM12_RAMP_CORRIDOR_WIDTH_M'] = '.02'
lane = set(m.make_map(m.WORLD.read_text())[0])
colors = ['#d8eee2', '#56616d', '#efb16a']

def grid(ax, cells, zoom=False):
    values = np.zeros((70, 70))
    for x, y in cells:
        if x < 70 and y < 70:
            values[y, x] = 1 if (x, y) in base else 2
    ax.pcolormesh(np.linspace(-1.8288, 1.8288, 71), np.linspace(-.762, .762, 71),
                  values, cmap=ListedColormap(colors), vmin=0, vmax=2,
                  edgecolors='#ffffff', linewidth=.22, shading='flat', rasterized=True)
    for x0, x1, label in [(-1.4097, -.4572, 'Red ramp'),(-.4572,.4572,'Flat platform'),(.4572,1.4097,'Blue ramp')]:
        ax.add_patch(Rectangle((x0,.2667),x1-x0,.4953,fill=False,edgecolor='#263442',linewidth=1.2))
        ax.text((x0+x1)/2,.80,label,ha='center',va='bottom',fontsize=11)
    ax.set_xlim(-1.85,1.85);ax.set_ylim(.20 if zoom else -.79,.86)
    ax.set_aspect('equal');ax.set_xlabel('World X (m)');ax.set_ylabel('World Y (m)')
    ax.spines[['top','right']].set_visible(False)

def save(fig, name):
    fig.savefig(MEDIA/(name+'.png'),dpi=180,bbox_inches='tight',facecolor='white')
    fig.savefig(MEDIA/(name+'.svg'),bbox_inches='tight',facecolor='white')
    plt.close(fig)

fig, axes = plt.subplots(2,1,figsize=(13,9),gridspec_kw={'height_ratios':[2.1,1]})
grid(axes[0],lane);grid(axes[1],lane,True)
axes[0].set_title('Selected ramp corridor: 12/12 arrivals in the original scenario set',loc='left',pad=26,fontsize=15)
axes[1].set_title('Ramp detail: one valid row on each incline; no added exclusions on the platform',loc='left',pad=26,fontsize=11)
fig.legend(handles=[Patch(color=c,label=l) for c,l in zip(colors,['Valid target cell','Original obstacle / clearance exclusion','Added lane exclusion'])],loc='lower center',ncol=3,frameon=False)
fig.subplots_adjust(hspace=.65,bottom=.10)
save(fig,'narrow-lane-grid')

fig, axes = plt.subplots(2,1,figsize=(13,7.5))
base_results=json.loads((RESULTS/'ramp_trials_2026-12-03.json').read_text())['variants']['baseline']['trials']
validation=json.loads((RESULTS/'ramp_corridor_trials_2026-12-03.json').read_text())['variants']['corridor-validate-negative']['trials']
for ax, cells, rows, title in [(axes[0],base,base_results,'Original map: recorded final positions after 12 timeouts'),(axes[1],lane,validation,'Narrow lane: off-center platform / −15° heading validation')]:
    grid(ax,cells,True);ax.set_title(title,loc='left',pad=26,fontsize=12)
    for success,marker,color,label in [(True,'o','#1d5f9e','Arrived'),(False,'x','#b6202d','Timed out')]:
        selected=[r for r in rows if (r['mode']=='ArrivedAtDestination')==success]
        if selected: ax.scatter([r['position'][0] for r in selected],[r['position'][1] for r in selected],marker=marker,c=color,s=44,linewidths=1.8,label=label,zorder=5)

fig.legend(*axes[1].get_legend_handles_labels(),loc='lower center',bbox_to_anchor=(.5,.07),frameon=False,ncol=2)
fig.text(.5,.025,'Recorded final chassis positions. Coincident endpoints overlap.',ha='center',fontsize=10)
fig.subplots_adjust(hspace=.7,bottom=.20)
save(fig,'recorded-stuck-positions')
