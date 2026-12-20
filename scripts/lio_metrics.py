#!/usr/bin/env python3
"""Offline only. Compare poses at sample time in a fixed, initial local frame."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def pose_row(m, received):
    p, q = m.pose.pose.position, m.pose.pose.orientation
    return (m.header.stamp.sec+m.header.stamp.nanosec*1e-9,
            p.x, p.y, p.z, q.x, q.y, q.z, q.w, received)


def compare(truth, estimate, max_interval):
    if len(estimate)<3 or len(truth)<3:
        raise ValueError('insufficient samples')
    truth = truth[np.r_[True, np.diff(truth[:, 0])>0]]
    raw = estimate[:, 0]
    tt = truth[:, 0]
    if np.any(np.diff(tt)<=0) or np.any(np.diff(raw)<=0):
        raise ValueError('non-monotone sample times')
    right = np.searchsorted(tt, raw).clip(1,len(tt)-1)
    valid = ((raw>=tt[0]) & (raw<=tt[-1]) & (tt[right]-tt[right-1]<=.1))
    e = estimate[valid]
    if len(e)<3:
        raise ValueError('insufficient overlapping samples')
    t = e[:, 0]
    ref = np.stack([np.interp(t, tt, truth[:,i]) for i in (1,2,3)],axis=1)
    rq = Slerp(tt,Rotation.from_quat(truth[:,4:8]))(t)
    eq = Rotation.from_quat(e[:,4:8])
    alignment = rq[0]*eq[0].inv()
    xyz = alignment.apply(e[:,1:4]-e[0,1:4])+ref[0]
    eq = alignment*eq
    absolute = np.linalg.norm(xyz-ref,axis=1)
    angle = np.rad2deg((rq.inv()*eq).magnitude())
    # Only compare real sample pairs in the same uninterrupted segment.
    gaps = np.diff(t)>max_interval
    segment = np.r_[0,np.cumsum(gaps | (np.diff(np.flatnonzero(valid))>1))]
    j = np.searchsorted(t,t+1-.015).clip(0,len(t)-1)
    i = np.flatnonzero((np.abs(t[j]-t-1)<=.025) & (segment[j]==segment))
    j = j[i]
    if not len(i):
        raise ValueError('no continuous one-second pairs')
    delta = eq[i].inv().apply(xyz[j]-xyz[i])-rq[i].inv().apply(ref[j]-ref[i])
    rot = (rq[i].inv()*rq[j]).inv()*(eq[i].inv()*eq[j])
    rmse = lambda x: float(np.sqrt(np.mean(x*x)))
    latency = (estimate[:,8]-raw)*1000
    length = np.linalg.norm(np.diff(ref,axis=0),axis=1)[~gaps].sum()
    stats = dict(samples=len(t), excluded_samples=len(raw)-len(t), start_s=t[0], end_s=t[-1],
                 ate_rmse_m=rmse(absolute), ate_max_m=absolute.max(), orientation_rmse_deg=rmse(angle),
                 rpe_interval_s=1., rpe_pairs=len(i), rpe_rmse_m=rmse(np.linalg.norm(delta,axis=1)),
                 rpe_rotation_rmse_deg=rmse(np.rad2deg(rot.magnitude())), end_drift_m=absolute[-1],
                 path_m=length, drift_percent=100*absolute[-1]/length if length>1 else None,
                 rate_hz=(len(raw)-1)/(raw[-1]-raw[0]), longest_interval_s=np.diff(raw).max(),
                 gap_count=int((np.diff(raw)>max_interval).sum()), gap_threshold_s=max_interval,
                 sim_latency_ms_p50=float(np.median(latency)),sim_latency_ms_p95=float(np.percentile(latency,95)))
    return stats, np.column_stack((t,ref,xyz,absolute,angle))


def evaluate(directory):
    out = {}
    with np.load(directory/'localization.npz') as poses:
        for name, gap in (('fast_lio2',.25),('ekf2',.10)):
            stats, trajectory = compare(poses['truth'], poses[name],gap)
            np.savetxt(directory/(name+'.csv'),trajectory,delimiter=',',fmt='%.8f',
                       header='t,truth_x,truth_y,truth_z,x,y,z,error_m,angle_deg',comments='')
            out[name] = stats
        out['end_to_start_m'] = float(np.linalg.norm(poses['truth'][-1,1:4]-poses['truth'][0,1:4]))
    (directory/'localization.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    return out


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('directory',type=Path)
    print(json.dumps(evaluate(p.parse_args().directory),indent=2))
