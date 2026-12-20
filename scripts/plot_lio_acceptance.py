#!/usr/bin/env python3
"""Plot the latest attempts from the offline six-case summary; no ROS inputs."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def draw(base):
    summary = json.loads((base/'lio_summary.json').read_text())
    fig, axes = plt.subplots(3, 4, figsize=(16, 9), layout='constrained')
    names = {'avia':'Avia', 'mid360':'MID-360', 'os1_64':'OS1-64'}
    for case in summary['cases']:
        task = case['task']
        i = list(names).index(case['lidar'])
        j = 0 if task == 'forest' else 2
        track, error = axes[i, j:j+2]
        label = names[case['lidar']] + ('  /  Forest' if j == 0 else '  /  Warehouse')
        passed = case['passed']
        track.set_title(label, loc='left', weight='bold')
        error.set_title('PASS' if passed else 'UNVERIFIED / FAILED', loc='right',
                        color='#13735a' if passed else '#b34932', weight='bold')
        if not case.get('metrics'):
            track.text(.5, .5, case['reason'], ha='center', transform=track.transAxes, wrap=True)
            continue
        folder = base/case['directory']/'mission/evaluation'
        start = min(case['metrics'][name]['start_s'] for name in ('fast_lio2','ekf2'))
        for name, legend, color in [('fast_lio2','FAST-LIO2','#0069b4'), ('ekf2','PX4 EKF2','#df682b')]:
            arr = np.loadtxt(folder/(name+'.csv'), delimiter=',', skiprows=1)
            if name == 'fast_lio2':
                track.plot(arr[:,1], arr[:,2], lw=3.5, label='Gazebo', color='#9da9b2')
                track.scatter(*arr[0,1:3], s=22, c='#222f40', marker='o', zorder=4)
                track.scatter(*arr[-1,1:3], s=40, c='#222f40', marker='x', zorder=5)
            t = arr[:,0]
            gaps = np.flatnonzero(np.diff(t)>case['metrics'][name]['gap_threshold_s'])+1
            arr = np.insert(arr, gaps, np.nan, axis=0)
            track.plot(arr[:,4], arr[:,5], lw=1.5 if name == 'fast_lio2' else .8, label=legend, color=color)
            error.plot(arr[:,0]-start, arr[:,7]*100, lw=.9, color=color)
        track.set(xlabel='X (m)', ylabel='Y (m)')
        if j == 2:
            track.set_aspect('equal', adjustable='datalim')
        error.set(xlabel='Elapsed simulation time (s)', ylabel='3D error (cm)', ylim=(0,None))
    for ax in axes.flat:
        ax.grid(alpha=.2)
        ax.spines[['top','right']].set_visible(False)
    fig.suptitle(f"GPS-free SITL    /    XY trajectory and 3D position error    /    {summary['passed']} of 6 passed",
                 fontsize=16, weight='bold', x=.02, ha='left')
    for ax in axes.flat:
        handles, labels = ax.get_legend_handles_labels()
        if handles:
            fig.legend(handles, labels, loc='upper right', ncol=3, frameon=False)
            break
    fig.savefig(base/'localization.png', dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    draw(parser.parse_args().batch)
