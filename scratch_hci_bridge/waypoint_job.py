"""Scratch の経路・刃先移動・接地中プリミティブを、実行ノード（tb20e_waypoint_executor）へ渡す仕事に組み立てる。

目的: HTTP 仕様は 1 要求につき cmd と val の 1 値だけなので、通過点のような複数の値は、値ごとのコマンドで
      バッファへ積み、確定のコマンドで 1 件の仕事（JSON）にする。ここでは ROS を使わず、組み立てと状態管理だけを行う。
      ノード（node.py）は組み立てた仕事を実行ノードへ送り、終了理由を Scratch のレポータへ返す。
コマンド（すべて type=command。値の意味）:
  path_begin                 経路の点列を空にする（値は使わない）。
  wp_r / wp_z / wp_phi       縦断面の点の値を仮置きする。wp_dt（所要時間 [s]）で点として確定する。
  swing_theta / swing_dt     旋回の点。swing_dt で確定する。
  path_speed                 経路の速さ [%]。次の 1 回の実行にだけ使い、実行後は 100 に戻す。
  path_run / path_run_contact  積んだ点列を実行する（後者は接地・停滞で打ち切る）。実行後に点列は空になる。
  tip_r / tip_z / tip_phi    刃先移動。tip_phi で確定して実行する。
  prim_strength / prim_seconds / prim_target / prim_quantity_{r,z,phi}   接地中プリミティブの引数を仮置きする。
                             prim_seconds は最大秒、prim_target は押し付けでは目標深さ z[m]、動かすでは目標の量の値。
  press_<関節>_<向き> / drive_<関節>_<向き>   仮置きの引数で押し付け（目標深さ z まで、最大秒）・動かすを実行する（値は使わない）。
排他と終了理由の返却は node.py の ScratchHciBridge が WaypointJob を使って行う。
"""
from __future__ import annotations

import json
import math

# 接地中プリミティブの関節と向き。tb20e_waypoint_executor.planner.DIRECTION_SIGN と同じ（旋回は対象外）。
PRIMITIVE_DIRECTIONS = {'boom': ('down', 'up'), 'arm': ('retract', 'extend'), 'bucket': ('scoop', 'dump')}
QUANTITIES = ('r', 'z', 'phi')
PRESS_COMMANDS = {f'press_{axis}_{d}': (axis, d) for axis, ds in PRIMITIVE_DIRECTIONS.items() for d in ds}
DRIVE_COMMANDS = {f'drive_{axis}_{d}': (axis, d) for axis, ds in PRIMITIVE_DIRECTIONS.items() for d in ds}
QUANTITY_COMMANDS = {f'prim_quantity_{q}': q for q in QUANTITIES}
BUFFER_COMMANDS = frozenset((
    'path_begin', 'wp_r', 'wp_z', 'wp_phi', 'wp_dt', 'swing_theta', 'swing_dt', 'path_speed',
    'tip_r', 'tip_z', 'prim_strength', 'prim_seconds', 'prim_target'))
# 実行を始めるコマンド。仕事を 1 件作る。
RUN_COMMANDS = frozenset(('path_run', 'path_run_contact', 'tip_phi', *PRESS_COMMANDS, *DRIVE_COMMANDS))
WAYPOINT_COMMANDS = frozenset((*BUFFER_COMMANDS, *RUN_COMMANDS, *QUANTITY_COMMANDS))
# 終了理由。既存の接地動作（reached/contact/stalled/blocked/failed）に、検査での拒否 rejected と時間切れ timeout を足す。
OUTCOMES = ('reached', 'contact', 'stalled', 'blocked', 'timeout', 'failed', 'rejected')
MAX_SPEED_PCT = 1000.0


def positive(value):
    return math.isfinite(value) and value > 0


class WaypointBuffer:
    """値ごとのコマンドで積んだ引数を保持し、実行コマンドで仕事（dict）にする。不正な順序・値は受け付けない。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.points, self.swing_points = [], []
        self.planar, self.swing, self.tip = {}, {}, {}
        self.speed_pct = 100.0
        self.primitive = {}

    def apply(self, command, value):
        """コマンドを適用する。戻り値は (受理したか, 実行する仕事または None)。仕事には id を足していない。"""
        if not math.isfinite(value):
            return False, None
        if command == 'path_begin':
            self.points, self.swing_points, self.planar, self.swing = [], [], {}, {}
        elif command in ('wp_r', 'wp_z', 'wp_phi'):
            self.planar[command[3:]] = value
        elif command == 'wp_dt':
            if not positive(value) or set(self.planar) != {'r', 'z', 'phi'}:
                return False, None
            self.points.append(dict(self.planar, dt=value))
            self.planar = {}
        elif command == 'swing_theta':
            self.swing['theta'] = value
        elif command == 'swing_dt':
            if not positive(value) or 'theta' not in self.swing:
                return False, None
            self.swing_points.append(dict(self.swing, dt=value))
            self.swing = {}
        elif command == 'path_speed':
            if not (0 < value <= MAX_SPEED_PCT):
                return False, None
            self.speed_pct = value
        elif command in ('path_run', 'path_run_contact'):
            if not self.points and not self.swing_points:
                return False, None
            request = dict(kind='path', points=self.points, swing_points=self.swing_points, speed_pct=self.speed_pct,
                           until_contact=command == 'path_run_contact')
            self.points, self.swing_points, self.planar, self.swing, self.speed_pct = [], [], {}, {}, 100.0
            return True, request
        elif command in ('tip_r', 'tip_z'):
            self.tip[command[4:]] = value
        elif command == 'tip_phi':
            if set(self.tip) != {'r', 'z'}:
                return False, None
            request = dict(kind='move', target=dict(self.tip, phi=value))
            self.tip = {}
            return True, request
        elif command in ('prim_strength', 'prim_seconds', 'prim_target'):
            self.primitive[command[5:]] = value
        elif command in QUANTITY_COMMANDS:
            self.primitive['quantity'] = QUANTITY_COMMANDS[command]
        elif command in PRESS_COMMANDS:
            axis, direction = PRESS_COMMANDS[command]
            if not {'strength', 'seconds', 'target'} <= set(self.primitive):
                return False, None
            request = dict(kind='press', axis=axis, direction=direction, strength_pct=self.primitive['strength'],
                           depth_z=self.primitive['target'], max_sec=self.primitive['seconds'])
            self.primitive = {}
            return True, request
        elif command in DRIVE_COMMANDS:
            axis, direction = DRIVE_COMMANDS[command]
            if not {'strength', 'seconds', 'target', 'quantity'} <= set(self.primitive):
                return False, None
            request = dict(kind='drive', axis=axis, direction=direction, strength_pct=self.primitive['strength'],
                           until=dict(quantity=self.primitive['quantity'], value=self.primitive['target']),
                           timeout_sec=self.primitive['seconds'])
            self.primitive = {}
            return True, request
        else:
            return False, None
        return True, None


class WaypointJob:
    """実行ノードに渡した仕事 1 件の状態。同時に 1 件だけで、終了理由は次の仕事まで残す。

    state: 'idle'（仕事なし）/ 'sending'（要求を出し、実行ノードの受理を待つ）/ 'running'（実行中）。
    outcome: 直近の終了理由（OUTCOMES のどれか）。実行中は 'running'、一度も実行していなければ 'idle'。
    """

    def __init__(self, accept_timeout_sec=3.0, status_timeout_sec=2.0):
        self.accept_timeout, self.status_timeout = accept_timeout_sec, status_timeout_sec
        self.counter = 0
        self.reset()

    def reset(self):
        self.state, self.id, self.outcome = 'idle', None, 'idle'
        self.stretch, self.speed_scale, self.rejected_point, self.detail = 1.0, 1.0, 0, ''
        self.started_at = self.last_seen_at = 0.0
        self.kind = ''

    @property
    def active(self):
        return self.state != 'idle'

    def start(self, request, now):
        """仕事を始める。id を付けた要求（JSON 文字列）を返す。実行中なら None（呼び出し側が排他で拒否する）。"""
        if self.active:
            return None
        self.counter += 1
        self.state, self.id, self.outcome = 'sending', f'job{self.counter}', 'running'
        self.stretch, self.speed_scale, self.rejected_point, self.detail = 1.0, 1.0, 0, ''
        self.started_at = self.last_seen_at = now
        self.kind = request['kind']
        return json.dumps(dict(request, id=self.id), ensure_ascii=False)

    def finish(self, outcome, detail=''):
        self.state, self.outcome, self.detail = 'idle', outcome, detail

    def on_status(self, text, now):
        """実行ノードの status（JSON 文字列）を取り込む。この仕事に関係する終了なら True。"""
        try:
            body = json.loads(text)
        except ValueError:
            return False
        if not self.active or body.get('id') != self.id:
            return False
        self.last_seen_at = now
        self.stretch = float(body.get('stretch', self.stretch))
        self.speed_scale = float(body.get('speed_scale', self.speed_scale))
        if body.get('state') == 'running':
            self.state = 'running'
            return False
        self.rejected_point = int(body.get('rejected_point', 0) or 0)
        outcome = body.get('outcome')
        self.finish(outcome if outcome in OUTCOMES else 'failed', str(body.get('detail', '')))
        return True

    def check_timeouts(self, now):
        """実行ノードが応答しない時の理由（なければ None）。受理待ちと、実行中の生存通知の途絶を見る。"""
        if self.state == 'sending' and now-self.started_at > self.accept_timeout:
            return 'executor_unavailable'
        if self.state == 'running' and now-self.last_seen_at > self.status_timeout:
            return 'executor_lost'
        return None
