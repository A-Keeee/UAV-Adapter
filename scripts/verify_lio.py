#!/usr/bin/env python3
"""Independent SITL provenance checks. Never publish or supply inputs to ROS."""
import argparse
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from pyulog import ULog


def audit_scene(scene):
    scene = Path(scene)
    model = json.loads((scene/'vehicle.json').read_text())['model']
    sdf = ET.parse(scene/'models'/model/'model.sdf')
    topics = ['estimator_status_flags', 'vehicle_visual_odometry', 'vehicle_status',
              'vehicle_gps_position', 'sensor_gps']
    ev = ['estimator_aid_src_ev_'+axis for axis in ('pos','vel','hgt','yaw')]
    gps = ['estimator_aid_src_gnss_'+axis for axis in ('pos','vel','hgt','yaw')]
    files = list(scene.glob('px4/log/*/*.ulg'))
    if len(files)!=1:
        raise ValueError('Need a single complete PX4 boot log')
    u = ULog(str(files[0]),message_name_filter_list=topics+ev+gps)
    params = {k:u.initial_parameters.get(k) for k in ('EKF2_GPS_CTRL','EKF2_HGT_REF','EKF2_EV_CTRL','EKF2_MAG_TYPE','EKF2_BARO_CTRL')}
    flags = u.get_dataset('estimator_status_flags').data
    actual = {name:int(sum(np.count_nonzero(d.data['fused']) for d in u.data_list if d.name==name))
              for name in ev+gps}
    changes = [list(v) for v in u.changed_parameters if v[1] in params]
    gps_flags = sum(int(np.count_nonzero(flags[k])) for k in
                    ('cs_gnss_pos','cs_gnss_vel','cs_gps_hgt','cs_gnss_yaw'))
    full_ev = np.logical_and.reduce([flags[k] for k in ('cs_ev_hgt','cs_ev_vel','cs_ev_yaw','cs_ev_pos')])
    # VehicleStatus.ARMING_STATE_ARMED == 2 for the pinned PX4 messages.
    status = u.get_dataset('vehicle_status').data
    armed = status['timestamp'][status['arming_state'] == 2]
    interval = np.zeros(len(full_ev), dtype=bool)
    if armed.size:
        interval = (flags['timestamp'] >= armed[0]) & (flags['timestamp'] <= armed[-1])
    gnss_messages = sum(len(d.data['timestamp']) for d in u.data_list
                        if d.name in ('vehicle_gps_position', 'sensor_gps'))
    flight = dict(armed_status_samples=int(armed.size), estimator_samples=int(interval.sum()),
                  full_ev_samples=int(full_ev[interval].sum()),
                  disarmed_at_end=bool(status['arming_state'][-1] != 2),
                  ulog_dropouts=len(u.dropouts))
    ev_logs = [d for d in u.data_list if d.name=='vehicle_visual_odometry']
    ev_samples = sum(len(d.data['timestamp']) for d in ev_logs)
    no_navsat = not sdf.findall(".//sensor[@type='navsat']")
    transitions = []
    for line in (scene/'external.log').read_text().splitlines():
        event = re.search(r'\{"state":.*\}',line)
        if event:
            transitions.append(json.loads(event.group()))
    passed = bool(no_navsat and params['EKF2_GPS_CTRL']==0 and params['EKF2_HGT_REF']==3
                  and params['EKF2_EV_CTRL']==15 and params['EKF2_MAG_TYPE']==5
                  and params['EKF2_BARO_CTRL']==0 and not changes and not gps_flags and not gnss_messages
                  and not any(actual[k] for k in gps) and all(actual[k]>0 for k in ev)
                  and len(ev_logs)==1 and ev_samples>0 and full_ev.any()
                  and (not armed.size or (interval.any() and full_ev[interval].any()))
                  and any(t['state']=='ready' for t in transitions)
                  and not any(t['state']=='failed' for t in transitions))
    return dict(verified=passed,ulog=str(files[0]),parameters=params,changes=changes,
                navsat_absent=no_navsat,gnss_flags=gps_flags,gnss_messages=gnss_messages,
                flight=flight,fused_samples=actual,
                simultaneous_ev_status_samples=int(full_ev.sum()),ev_logged_samples=ev_samples,
                health_transitions=transitions)


def verify(folder):
    mission = folder/'mission'
    run = json.loads((mission/'run.json').read_text())
    if run['scene'].get('localization')!='fast_lio2':
        raise ValueError('different localization source')
    report = audit_scene(run['scene']['scene_directory'])
    report['metrics']=json.loads((mission/'evaluation/localization.json').read_text())
    flight = report['flight']
    report['verified'] &= (flight['armed_status_samples'] > 0 and flight['disarmed_at_end']
                           and all(report['metrics'].get(k, {}).get('rpe_pairs', 0) > 0
                                   for k in ('fast_lio2', 'ekf2')))
    (folder/'lio_evidence.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('scene',type=Path)
    info=audit_scene(p.parse_args().scene)
    print(json.dumps(info,indent=2))
    raise SystemExit(0 if info['verified'] else 1)
