#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Portable GUI navigation settings stored inside the colored Waypoint CSV.

The existing feasibility evaluator/profile hash and six Autoware columns
remain unchanged. This module is used only by Python3 GUI/export tools.
"""
import csv
import json
import math
from nav_trajectory_feasibility import profile_for, profile_id
from nav_recovery_planner import RecoveryConfig

COLUMN = 'navigation_settings_json'
SCHEMA = 'hunter_navigation_gui_v1'
PROFILE_LIMITS = {
    'lookahead_ratio': (.1, 20.), 'min_lookahead_m': (.1, 30.),
    'vehicle_width_m': (.60, 2.50), 'corridor_half_width_m': (.45, 1.75),
    'deviation_limit_m': (.30, 1.00), 'obstacle_stop_m': (1.50, 10.00),
    'speed_mps': (.05, 5.00), 'spacing_m': (.05, 5.00),
}
RECOVERY_LIMITS = {
    'front': (.20, 2.), 'rear': (.20, 2.), 'axle': (0., 2.),
    'radius': (.50, 5.), 'distance': (.20, .80), 'speed': (.05, .15),
    'margin': (.20, .60), 'attempts': (1, 3),
}


def _number(value, lo, hi, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError('無效導航參數：' + name)
    if not math.isfinite(value) or not lo <= value <= hi:
        raise ValueError('導航參數超出範圍：' + name)
    if round(value,2) != value:
        raise ValueError('CSV 導航參數超出 GUI 小數精度：' + name)
    return float(value)


def build_settings(profile, ndt_score_limit, recovery_enabled, recovery):
    obj = dict(schema=SCHEMA, feasibility_profile=profile,
               ndt_score_limit=ndt_score_limit,
               recovery_enabled=recovery_enabled, recovery=recovery)
    return validate_settings(obj)


def validate_settings(obj):
    if not isinstance(obj, dict) or obj.get('schema') != SCHEMA:
        raise ValueError('不支援的 CSV 導航參數格式')
    try:
        p = obj['feasibility_profile']
        r = obj['recovery']
        if not isinstance(p, dict) or not isinstance(r, dict):
            raise ValueError('CSV 導航參數格式錯誤')
        numbers = {k: _number(p[k], *limits, k) for k, limits in PROFILE_LIMITS.items()}
        canonical = profile_for(numbers['lookahead_ratio'], numbers['min_lookahead_m'],
                                numbers['vehicle_width_m'], numbers['corridor_half_width_m'],
                                numbers['deviation_limit_m'], numbers['obstacle_stop_m'],
                                numbers['speed_mps'], spacing=numbers['spacing_m'])
        if p != canonical or profile_id(p) != profile_id(canonical):
            raise ValueError('CSV 預檢參數格式或版本不一致')
        if p['corridor_half_width_m'] < round(p['vehicle_width_m']/2.0+.15, 2):
            raise ValueError('CSV 走廊半寬小於車體安全設定下限')
        score = _number(obj['ndt_score_limit'], .10, 10., 'ndt_score_limit')
        enabled = obj['recovery_enabled']
        if not isinstance(enabled, bool):
            raise ValueError('無效 Recovery 啟用設定')
        recovery = {k: _number(r[k], *limits, k) for k, limits in RECOVERY_LIMITS.items()}
        if int(recovery['attempts']) != recovery['attempts']:
            raise ValueError('Recovery attempts 必須為整數')
        recovery['attempts'] = int(recovery['attempts'])
        if enabled:
            RecoveryConfig(p['vehicle_width_m'], recovery['front'], recovery['rear'],
                           recovery['axle'], recovery['radius'], recovery['distance'],
                           recovery['speed'], recovery['attempts'], recovery['margin'])
    except KeyError as exc:
        raise ValueError('CSV 缺少導航參數：' + str(exc))
    return dict(schema=SCHEMA, feasibility_profile=canonical, ndt_score_limit=score,
                recovery_enabled=enabled, recovery=recovery)


def encode_settings(settings, profile):
    """Verify the exact profile used by the evaluator before exporting."""
    data = validate_settings(settings)
    if profile_id(data['feasibility_profile']) != profile_id(profile):
        raise ValueError('錄製／預檢參數與 CSV 導航參數不一致')
    return json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False)


def read_settings(path):
    """None means a legacy CSV, not permission to assume missing settings."""
    with open(path, encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames or COLUMN not in reader.fieldnames:
            return None
        expected = None
        for row in reader:
            raw = row.get(COLUMN)
            if not raw:
                raise ValueError('CSV 導航設定欄位不完整')
            data = validate_settings(json.loads(raw))
            if expected is None:
                expected = data
            elif data != expected:
                raise ValueError('同一 CSV 內的導航參數不一致')
            if row.get('check_profile') != profile_id(data['feasibility_profile']):
                raise ValueError('CSV 預檢識別碼與導航設定不一致')
            if row.get('segment_status') not in ('PASS', 'WARN', 'FAIL', 'PENDING'):
                raise ValueError('CSV 缺少有效彩色預檢狀態')
        if expected is None:
            raise ValueError('CSV 沒有導航設定資料')
        return expected
