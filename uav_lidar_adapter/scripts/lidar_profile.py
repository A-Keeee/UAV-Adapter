#!/usr/bin/python3
"""Validate adapter settings and optionally exec the installed ROS 2 node."""
import argparse
import json
import math
import os
from pathlib import Path
import re

import yaml


def number(value, key):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f'{key} 必须为有限数值')
    return float(value)


def frame(value, key):
    if not isinstance(value, str) or not re.fullmatch(r'[a-zA-Z0-9_][a-zA-Z0-9_.-]*(/[a-zA-Z0-9_.-]+)*', value):
        raise ValueError(f'{key} 需填写有效坐标系名，不能以 / 开头')
    return value


def section(data, name):
    value = data.get(name, {})
    if not isinstance(value, dict):
        raise ValueError(f'{name} 必须是映射')
    return value


def extrinsic(data, name, mode):
    if mode == 'external':
        return None
    cfg = section(data, name)
    t, q = cfg.get('translation_m'), cfg.get('quaternion_xyzw')
    if mode == 'auto' and t is None and q is None:
        return None
    if not isinstance(t, list) or len(t) != 3 or not isinstance(q, list) or len(q) != 4:
        raise ValueError(f'{name} 需同时提供三维平移和 xyzw 四元数')
    values = [number(x, name) for x in t + q]
    if abs(math.hypot(*values[3:]) - 1) > 1e-3:
        raise ValueError(f'{name} 必须使用单位四元数')
    return values


def runtime_settings(profile):
    cloud = section(profile, 'cloud')
    nav = section(profile, 'navigation')
    imu = section(section(profile, 'localization'), 'imu')
    tf = section(profile, 'static_tf')
    health = section(profile, 'health')
    if set(tf) - {'base', 'imu'} or set(health) - {'timeout_s', 'min_hz', 'min_valid_ratio', 'max_age_s'}:
        raise ValueError('static_tf 或 health 包含未知参数')
    for mode in tf.values():
        if mode not in ('auto', 'publish', 'external'):
            raise ValueError('静态 TF 模式只能为 auto、publish 或 external')
    if cloud.get('offered_qos') == 'best_effort' and profile['adapter']['reliable_input']:
        raise ValueError('Best Effort 驱动不能匹配 Reliable 订阅')
    params = {'profile_enabled': True}
    if cloud.get('frame_id') is not None:
        params['expected_frame'] = frame(cloud['frame_id'], 'cloud.frame_id')
    base_tf = extrinsic(nav, 'base_T_origin', tf.get('base', 'auto'))
    imu_tf = extrinsic(imu, 'imu_T_origin', tf.get('imu', 'external'))
    if base_tf or imu_tf:
        origin = frame(nav.get('origin_frame'), 'navigation.origin_frame')
        base = frame(nav.get('base_frame', 'base_link'), 'navigation.base_frame')
        if origin in (base, nav.get('odom_frame', 'odom'), 'map'):
            raise ValueError('雷达原点必须是独立的传感器坐标系')
        params['origin_frame'] = origin
        if base_tf:
            params.update(base_frame=base, base_T_origin=base_tf)
        if imu_tf:
            child = frame(imu.get('frame_id'), 'imu.frame_id')
            if child in (base, origin, nav.get('odom_frame', 'odom'), 'map'):
                raise ValueError('IMU 子坐标系冲突')
            params.update(imu_frame=child, imu_T_origin=imu_tf)
    rate = cloud.get('rate_hz')
    if rate is not None and number(rate, 'cloud.rate_hz') <= 0:
        raise ValueError('cloud.rate_hz 必须为正')
    minimum = health.get('min_hz')
    if minimum is None:
        minimum = 0.8 * rate if rate else 0.0
    params.update(timeout_s=number(health.get('timeout_s', 1.0), 'timeout_s'),
                  min_hz=number(minimum, 'min_hz'),
                  min_valid_ratio=number(health.get('min_valid_ratio', 0), 'min_valid_ratio'),
                  max_age_s=number(health.get('max_age_s', 0), 'max_age_s'))
    if (params['timeout_s'] <= 0 or params['min_hz'] < 0 or params['max_age_s'] < 0
            or not 0 <= params['min_valid_ratio'] <= 1):
        raise ValueError('health 参数范围错误')
    return params


def adapter_args(profile):
    if not isinstance(profile, dict) or type(profile.get('version')) is not int or profile['version'] != 1:
        raise ValueError('version 必须为整数 1')
    cfg = profile.get('adapter')
    keys = {'input', 'points', 'raw', 'reliable_input', 'message_type', 'xyz_unit'}
    if not isinstance(cfg, dict) or set(cfg) != keys:
        raise ValueError('adapter 必须且只能包含 ' + ', '.join(sorted(keys)))
    if cfg['message_type'] != 'sensor_msgs/msg/PointCloud2' or cfg['xyz_unit'] != 'm':
        raise ValueError('驱动需先输出米制 sensor_msgs/msg/PointCloud2')
    if type(cfg['reliable_input']) is not bool:
        raise ValueError('reliable_input 必须为 true 或 false')
    args = ['--ros-args', '-p', 'reliable_input:=' + str(cfg['reliable_input']).lower()]
    topics = {'/tf_static', '/tf', '/lidar/health'}
    for key in ('input', 'points', 'raw'):
        topic = cfg[key]
        if not isinstance(topic, str) or not re.fullmatch(r'(/[a-zA-Z_][a-zA-Z_0-9]*)+', topic):
            raise ValueError(f'{key} 需填写 ROS 2 绝对话题名')
        if topic in topics:
            raise ValueError('输入和两路输出话题必须互异，不能占用 TF 或健康话题')
        topics.add(topic)
        args.extend(['-r', f'/lidar/{key}:={topic}'])
    settings = runtime_settings(profile)
    for key, value in settings.items():
        args.extend(['-p', key + ':=' + json.dumps(value)])
    print('启用静态 TF', [k for k in ('base_T_origin', 'imu_T_origin') if k in settings],
          '最低频率', settings['min_hz'], 'Hz，超时', settings['timeout_s'], 's')
    return args


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('profile', type=Path)
    parser.add_argument('--run', action='store_true', help='检查后仅启动适配节点')
    opts = parser.parse_args()
    try:
        args = adapter_args(yaml.safe_load(opts.profile.read_text(encoding='utf-8')))
    except (ValueError, OverflowError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    print('适配器配置检查通过，尚未核验实际数据、标定或定位能力。', flush=True)
    if opts.run:
        node = Path(__file__).with_name('lidar_adapter')
        os.execv(node, [str(node), *args])


if __name__ == '__main__':
    main()
