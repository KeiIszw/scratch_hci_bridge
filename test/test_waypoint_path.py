"""経路・刃先移動・接地中プリミティブの受け渡しと、実行ノードとの排他・終了理由の返却を検証する。

確かめること:
  * 値ごとのコマンドが、仕様どおりの仕事（JSON）に組み上がる。不正な順序・値は受け付けない。
  * 仕事の間は motion_status が busy で、軸マスクが全軸許可になり、ブリッジ自身の関節軌道を送らない。
  * 仕事の間のブリッジの関節指令は拒否され、仕事ごと止まる（二重に動かさない）。
  * 終了理由（reached/contact/stalled/blocked/timeout/rejected/failed）が reporter で読め、failed は異常として残る。
  * 仕事の後、scheduler が古い目標を捨てて実測基準で再開できる。
  * 実行ノードが応答しない時、中止して異常にする。
"""
import json
import math
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from bridge_test_helpers import Harness
from scratch_hci_bridge.command_state import SUPPORTED_COMMANDS
from scratch_hci_bridge.waypoint_job import WAYPOINT_COMMANDS, WaypointBuffer, WaypointJob
from test_catch_up_axis_mask import _Publisher


def run(buffer, *commands):
    """(コマンド, 値) の並びを順に適用し、最後の結果 (受理, 仕事) を返す。"""
    result = (True, None)
    for command, value in commands:
        result = buffer.apply(command, value)
        assert result[0], command
    return result


# Scratch の定義（tb20e_motion_capture の waypoint_sb3）が送るコマンド。tb20e_ros2 側のテストが同じ集合を固定している。
SCRATCH_DEFINITION_COMMANDS = {
    'path_begin', 'wp_r', 'wp_z', 'wp_phi', 'wp_dt', 'swing_theta', 'swing_dt', 'path_speed', 'path_run', 'path_run_contact',
    'tip_r', 'tip_z', 'tip_phi', 'prim_strength', 'prim_seconds', 'prim_target',
    'prim_quantity_r', 'prim_quantity_z', 'prim_quantity_phi',
    *(f'{kind}_{axis}_{d}' for kind in ('press', 'drive') for axis, ds in
      (('boom', ('down', 'up')), ('arm', ('retract', 'extend')), ('bucket', ('scoop', 'dump'))) for d in ds)}


def test_commands_are_registered_with_the_bridge():
    assert WAYPOINT_COMMANDS == SCRATCH_DEFINITION_COMMANDS
    assert WAYPOINT_COMMANDS <= SUPPORTED_COMMANDS
    assert {'path_run', 'path_run_contact', 'tip_phi', 'press_boom_down', 'drive_bucket_scoop'} <= WAYPOINT_COMMANDS


def test_path_is_built_from_per_value_commands_and_resets_after_run():
    buffer = WaypointBuffer()
    accepted, request = run(
        buffer, ('path_begin', 0),
        ('wp_r', 2.28), ('wp_z', 0.01), ('wp_phi', -154.6), ('wp_dt', 0.9),
        ('wp_r', 2.27), ('wp_z', 0.38), ('wp_phi', -140.5), ('wp_dt', 0.2),
        ('swing_theta', -53.0), ('swing_dt', 2.75), ('path_speed', 80), ('path_run_contact', 0))
    assert request == dict(kind='path', until_contact=True, speed_pct=80,
                           points=[dict(r=2.28, z=0.01, phi=-154.6, dt=0.9), dict(r=2.27, z=0.38, phi=-140.5, dt=0.2)],
                           swing_points=[dict(theta=-53.0, dt=2.75)])
    # 実行後は点列が空で、速さは 100 に戻る。空の経路は実行できない。
    assert buffer.apply('path_run', 0) == (False, None)
    _, again = run(buffer, ('wp_r', 1), ('wp_z', 1), ('wp_phi', 1), ('wp_dt', 1), ('path_run', 0))
    assert again['speed_pct'] == 100 and again['until_contact'] is False


def test_incomplete_or_invalid_points_are_refused():
    buffer = WaypointBuffer()
    assert buffer.apply('wp_dt', 1.0) == (False, None)            # r, z, 角度が未設定。
    run(buffer, ('wp_r', 1), ('wp_z', 1), ('wp_phi', 1))
    assert buffer.apply('wp_dt', 0) == (False, None)              # 所要時間は正。
    assert buffer.apply('wp_dt', math.nan) == (False, None)
    assert buffer.apply('swing_dt', 1.0) == (False, None)         # θが未設定。
    assert buffer.apply('path_speed', 0) == (False, None) and buffer.apply('path_speed', 1001) == (False, None)
    assert buffer.apply('tip_phi', -30) == (False, None)          # r, z が未設定。
    assert buffer.apply('press_boom_down', 0) == (False, None)    # 強さ・最大秒・目標深さが未設定。
    assert buffer.apply('drive_boom_down', 0) == (False, None)


def test_run_with_missing_arguments_reports_rejected():
    b = Bridge()
    assert b.command('path_run') is False
    assert b.reporter('path_status') == 'rejected' and b.requests.values == []
    assert b.bridge._motion_status() == 0


def test_path_begin_discards_a_half_built_path():
    buffer = WaypointBuffer()
    run(buffer, ('wp_r', 1), ('wp_z', 1), ('wp_phi', 1), ('wp_dt', 1), ('swing_theta', 5))
    run(buffer, ('path_begin', 0))
    assert buffer.apply('path_run', 0) == (False, None)
    assert buffer.apply('swing_dt', 1) == (False, None)


def test_tip_move_and_primitives():
    buffer = WaypointBuffer()
    assert run(buffer, ('tip_r', 3.0), ('tip_z', -0.17), ('tip_phi', -61.3))[1] == dict(
        kind='move', target=dict(r=3.0, z=-0.17, phi=-61.3))
    assert run(buffer, ('prim_strength', 69), ('prim_seconds', 1.35), ('prim_target', -0.74), ('press_boom_down', 0))[1] == dict(
        kind='press', axis='boom', direction='down', strength_pct=69, depth_z=-0.74, max_sec=1.35)
    assert run(buffer, ('prim_strength', 86), ('prim_seconds', 4.5), ('prim_target', -163.7),
               ('prim_quantity_phi', 0), ('drive_bucket_scoop', 0))[1] == dict(
        kind='drive', axis='bucket', direction='scoop', strength_pct=86, timeout_sec=4.5,
        until=dict(quantity='phi', value=-163.7))
    # 使った引数は残さない（前の値で次の動作が走らない）。
    assert buffer.apply('press_arm_retract', 0) == (False, None)


def test_press_without_target_depth_is_refused():
    """押し付けは目標深さ z が必須（時間だけの旧形では実行しない）。"""
    buffer = WaypointBuffer()
    run(buffer, ('prim_strength', 69), ('prim_seconds', 1.35))
    assert buffer.apply('press_boom_down', 0) == (False, None)


def test_job_tracks_status_and_timeouts():
    job = WaypointJob(accept_timeout_sec=3, status_timeout_sec=2)
    text = job.start(dict(kind='move', target={}), now=0)
    assert json.loads(text)['id'] == job.id == 'job1' and job.active and job.outcome == 'running'
    assert job.start(dict(kind='move'), now=0) is None            # 同時に 1 件だけ。
    assert job.check_timeouts(2.9) is None and job.check_timeouts(3.1) == 'executor_unavailable'
    assert not job.on_status(json.dumps(dict(id='other', state='done', outcome='reached')), 1)
    assert not job.on_status(json.dumps(dict(id='job1', state='running', stretch=1.3)), 1) and job.state == 'running'
    assert job.check_timeouts(2.9) is None and job.check_timeouts(3.1) == 'executor_lost'
    assert job.on_status(json.dumps(dict(id='job1', state='done', outcome='rejected', rejected_point=3, detail='x')), 2)
    assert (job.outcome, job.rejected_point, job.stretch, job.active) == ('rejected', 3, 1.3, False)
    assert job.start(dict(kind='move'), now=5) and job.id == 'job2' and job.rejected_point == 0
    assert job.on_status(json.dumps(dict(id='job2', state='done', outcome='unknown_value')), 6) and job.outcome == 'failed'


class Bridge:
    """Harness に、実行ノードとの受け渡し（publisher・購読）と軸マスクの記録を足したもの。"""

    def __init__(self):
        self.h = Harness()
        bridge = self.h.bridge
        self.requests, self.cancels = _Publisher(), _Publisher()
        bridge._waypoint_buffer = WaypointBuffer()
        bridge._waypoint_job = WaypointJob()
        bridge._waypoint_request_publisher = self.requests
        bridge._waypoint_cancel_publisher = self.cancels
        bridge._active_axis_mask_publisher = _Publisher()
        bridge._catch_up_axes_in_mask = False
        self.bridge = bridge
        self.masks = bridge._active_axis_mask_publisher.values

    def command(self, command, value=0.0):
        return self.bridge._command_callback(command, value)

    def start_path(self):
        # 仕事の開始時刻を 0 に固定し、タイムアウトの判定を時刻の指定だけで試せるようにする。
        with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.0):
            for command, value in (('wp_r', 2.3), ('wp_z', 0.1), ('wp_phi', -140), ('wp_dt', 1.0), ('path_run', 0)):
                result = self.command(command, value)
        return result

    def status(self, **body):
        body.setdefault('id', self.bridge._waypoint_job.id)
        self.bridge._waypoint_status_callback(SimpleNamespace(data=json.dumps(body)))

    def reporter(self, name):
        return self.bridge._sensor_reporter(name, 0)


def test_path_run_sends_one_request_and_holds_exclusive_control():
    b = Bridge()
    assert b.start_path() is not False
    assert len(b.requests.values) == 1
    request = json.loads(b.requests.values[0])
    assert request['kind'] == 'path' and request['id'] == 'job1' and request['points'][0]['dt'] == 1.0
    assert b.bridge._motion_status() == 1 and b.reporter('path_status') == 'running'
    assert b.masks[-1] == 0b1111                               # 実行ノードが全軸を動かせる。
    # 仕事の間は、schedulerに待ち行列があってもブリッジの関節軌道を送らない。
    b.h.scheduler.update_http_target('boom_down', 5, base_duration_sec=1, now=0)
    b.h.tick(0.1)
    assert b.h.sent == []


def test_joint_command_during_path_is_refused_and_stops_the_job():
    b = Bridge()
    b.start_path()
    assert b.command('boom_down', 5) is False
    assert json.loads(b.cancels.values[0])['id'] == 'job1'
    assert b.reporter('path_status') == 'failed' and b.bridge._waypoint_job.detail == 'path_active_conflict'
    assert b.bridge._motion_status() == -1                     # 異常として残る（resetまで再始動させない）。
    assert b.h.scheduler.motion_error() == 'path_active_conflict'


@pytest.mark.parametrize('command', ['boom_angle', 'arm_extend', 'bucket_scoop_until_contact', 'boom_stop'])
def test_every_bridge_trajectory_command_conflicts_with_a_running_path(command):
    b = Bridge()
    b.start_path()
    assert b.command(command, 10) is False


def test_speed_limit_and_barrier_commands_do_not_conflict_with_a_path():
    b = Bridge()
    b.start_path()
    assert b.command('boom_speed', 10) is not False and b.command('barrier', 1) is not False
    assert b.bridge._path_active()


def test_start_is_refused_while_joint_motion_is_queued():
    b = Bridge()
    b.command('boom_down', 5)
    assert b.h.scheduler.has_work()
    assert b.start_path() is False
    assert b.requests.values == [] and b.bridge._waypoint_job.outcome == 'failed'
    assert b.reporter('path_status') == 'failed'
    assert b.h.scheduler.motion_error() == 'path_rejected_busy'


@pytest.mark.parametrize('outcome', ['reached', 'contact', 'stalled', 'blocked', 'timeout', 'rejected'])
def test_outcomes_are_reported_and_release_the_mask(outcome):
    b = Bridge()
    b.start_path()
    b.status(state='running', stretch=1.0)
    assert b.reporter('path_status') == 'running'
    b.status(state='done', outcome=outcome, stretch=1.3, rejected_point=2 if outcome == 'rejected' else 0, detail='d')
    assert b.reporter('path_status') == outcome and b.reporter('path_stretch') == '1.300'
    assert b.reporter('path_rejected_point') == ('2' if outcome == 'rejected' else '0')
    assert b.bridge._motion_status() == 0                      # 異常にしない。次の動作へ進める。
    assert b.masks[-1] == 0


def test_failed_outcome_is_latched_as_a_motion_failure():
    b = Bridge()
    b.start_path()
    b.status(state='done', outcome='failed', detail='ground_unknown')
    assert b.reporter('path_status') == 'failed'
    assert b.bridge._motion_status() == -1 and b.h.scheduler.motion_error() == 'path_ground_unknown'


def test_scheduler_restarts_from_measured_position_after_a_path():
    """経路の前の目標（古い基準）が残ると、次の goal が関節を経路の前の位置へ戻してしまう。"""
    b = Bridge()
    s = b.h.scheduler
    assert s.update_http_target('boom_down', 10, base_duration_sec=1, now=0)
    s.stop('stopped')
    s.accept_motion()
    s._commanded_targets_rad['boom'] = math.radians(-40)       # 経路の前の目標が残っている状態。
    b.start_path()
    b.status(state='done', outcome='reached')
    assert s._commanded_targets_rad == {} and s._timeline is None
    s.update_from_joint_state(['swing_joint', 'boom_joint', 'arm_joint', 'bucket_joint'],
                              [0.0, math.radians(-20), 2.0, 1.0], now=0)
    assert s.update_http_target('boom_down', 5, base_duration_sec=1, now=0)
    assert s._timeline.axes['boom'][-1].target == pytest.approx(math.radians(-15))   # 実測 -20° からの相対。


def test_silent_executor_aborts_the_job():
    b = Bridge()
    b.start_path()
    with patch('scratch_hci_bridge.node.time.monotonic', return_value=10.0):
        b.bridge._on_timer()
    assert json.loads(b.cancels.values[0])['id'] == 'job1'
    assert b.h.scheduler.motion_error() == 'path_executor_unavailable'
    assert b.reporter('path_status') == 'failed' and b.bridge._motion_status() == -1


def test_stop_cancels_the_job_and_reset_clears_the_outcome():
    b = Bridge()
    b.start_path()
    b.command('stop')
    assert json.loads(b.cancels.values[0])['id'] == 'job1' and b.reporter('path_status') == 'failed'
    b.command('reset')
    assert b.reporter('path_status') == 'idle' and b.bridge._motion_status() == 0
    # 古い仕事の終了通知は、次の仕事を終わらせない。
    b.start_path()
    b.status(id='job1', state='done', outcome='reached')
    assert b.reporter('path_status') == 'running'


def test_lease_expiry_stops_a_running_path():
    b = Bridge()
    bridge = b.bridge
    bridge._lease_enabled, bridge._client_lease_sec, bridge._last_http_at = True, 2, 0
    b.start_path()
    with patch('scratch_hci_bridge.node.time.monotonic', return_value=1.5):
        b.status(state='running')
        bridge._on_timer()
    assert bridge._path_active()
    with patch('scratch_hci_bridge.node.time.monotonic', return_value=2.5):
        b.status(state='running')
        bridge._on_timer()
    assert not bridge._path_active() and b.h.scheduler.motion_error() == 'lease_expired'


def test_http_exposes_path_commands_and_reporters():
    """Scratch の HTTP（type/cmd/val の 1 値ずつ）だけで、点列の受け渡しと終了理由の取得ができる。"""
    from threading import Thread
    from scratch_hci_bridge.command_state import CommandState
    from scratch_hci_bridge.http_server import create_http_server
    from test_http_server import _get
    b = Bridge()
    bridge = b.bridge
    server = create_http_server('127.0.0.1', 0, CommandState(), bridge._command_callback, bridge._motion_status,
                                b.h.scheduler.motion_error, None, bridge._motion_lock,
                                sensor_reporter_callback=bridge._sensor_reporter)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = f'http://127.0.0.1:{server.server_port}/?type='
    try:
        for command, value in (('wp_r', 2.3), ('wp_z', 0.1), ('wp_phi', -140), ('wp_dt', 1.0), ('path_run', 0)):
            assert _get(f'{base}command&cmd={command}&val={value}')[0] == 200
        assert _get(f'{base}reporter&cmd=path_status&val=0')[:2] == (200, 'running')
        assert _get(f'{base}reporter&cmd=motion_status&val=0')[1] == 'busy'
        b.status(state='done', outcome='rejected', rejected_point=2, detail='x')
        assert _get(f'{base}reporter&cmd=path_status&val=0')[1] == 'rejected'
        assert _get(f'{base}reporter&cmd=path_rejected_point&val=0')[1] == '2'
        assert _get(f'{base}reporter&cmd=path_status&val=1')[0] == 400
        assert _get(f'{base}command&cmd=wp_dt&val=1')[0] == 400            # 点の値が揃っていない。
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2.0)
