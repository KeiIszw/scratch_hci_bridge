"""ブーム下げ抵抗停止の切り替えと車体ロール/ピッチによる傾き緊急停止を検証する。"""
import importlib.util
import logging
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

from scratch_hci_bridge.trajectory_scheduler import TrajectoryScheduler
from bridge_test_helpers import Harness
from test_load_stall import observe, submitted
from test_sync_safety import NAMES, scheduler
from test_track_timeline import add


def test_boom_down_does_not_load_stall_by_default():
    """既定ではブーム下げ方向だけ抵抗停止を行わない。"""
    s = scheduler()
    submitted(s, command='boom_down', delta=30, speed=15)
    observe(s, 0.02, 4.0)
    assert s.stall_joints() == 'none'
    assert s.motion_outcome() != 'resistance'
    assert s.motion_status() == 1


@pytest.mark.parametrize('cmd', ['boom_up', 'arm_extend', 'arm_retract', 'bucket_dump', 'bucket_scoop'])
def test_other_axes_and_boom_up_still_load_stall(cmd):
    """ブーム上げ・アーム・バケットは従来通り抵抗停止する。"""
    s = scheduler()
    submitted(s, command=cmd, delta=30, speed=15)
    observe(s, 0.02, 4.0)
    expected_axis = cmd.split('_')[0]
    assert s.stall_joints() == expected_axis
    assert s.motion_outcome() == 'resistance'


def test_boom_down_load_stall_can_be_reenabled():
    """boom_down_load_stall_enabled=True ならブーム下げも抵抗停止する。"""
    s = TrajectoryScheduler(feedback_timeout_sec=0, boom_down_load_stall_enabled=True)
    s.update_from_joint_state(NAMES, [0.0, math.radians(-50), 2.0, 1.0], now=0.0)
    submitted(s, command='boom_down', delta=30, speed=15)
    observe(s, 0.02, 4.0)
    assert s.stall_joints() == 'boom'
    assert s.motion_outcome() == 'resistance'


def test_tilt_stop_latches_after_hold_sec_and_cancels_active_goal():
    """傾きが閾値超で hold 秒続くと tilt_stop でラッチし、駆動停止と cancel を行う。"""
    from test_catch_up_axis_mask import harness, mask

    h = harness()
    s = h.scheduler
    assert add(s, command='boom_down', delta=30, speed=15)
    h.tick(0.0)
    handle = h.accept(0, now=0.0)
    h.bridge._state.apply_command('left_crawler_speed', 1.0)
    assert mask(h) == 2

    # 基準姿勢 (0, 0) を設定する。
    with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.0):
        h.bridge._tilt_roll_callback(SimpleNamespace(data=0.0))
        h.bridge._tilt_pitch_callback(SimpleNamespace(data=0.0))
    assert s.tilt_angle_deg() == pytest.approx(0.0)

    # 0.2s 未満ではまだ止まらない。
    for t in (0.10, 0.20, 0.29):
        with patch('scratch_hci_bridge.node.time.monotonic', return_value=t):
            h.bridge._tilt_pitch_callback(SimpleNamespace(data=-5.5))
        assert s.motion_status() == 1

    # 0.2s 到達で tilt_stop により緊急停止する。
    with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.31):
        h.bridge._tilt_pitch_callback(SimpleNamespace(data=-5.5))
    assert s.motion_status() == -1
    assert s.motion_error() == 'tilt_stop'
    assert s.motion_outcome() == 'abnormal'
    assert handle.cancel_calls == 1
    assert h.bridge._state.next_frame().linear_velocity == 0.0
    assert mask(h) == 0
    assert not s.update_http_target('boom_up', 5.0, now=0.4)


def test_short_tilt_spike_does_not_trigger_tilt_stop():
    """hold より短い傾きでは止まらず、閾値以下に戻ると継続時間もリセットされる。"""
    s = scheduler()
    s.update_tilt_roll(0.0, now=0.0)
    s.update_tilt_pitch(0.0, now=0.0)

    # 1回目の揺れ: 0.18s（0.20s 未満）
    s.update_tilt_pitch(-6.0, now=0.10)
    s.update_tilt_pitch(-6.0, now=0.28)
    assert s.motion_status() == 0

    # 一旦 5.0° 以下へ戻る。
    s.update_tilt_pitch(-4.5, now=0.29)
    assert s.motion_status() == 0

    # 2回目の揺れ: 再び 0.18s（累積では 0.36s だが連続 0.20s 未満）
    s.update_tilt_pitch(-6.0, now=0.35)
    s.update_tilt_pitch(-6.0, now=0.53)
    assert s.motion_status() == 0
    assert s.motion_error() == ''


def test_reset_keeps_initial_baseline_and_combines_roll_pitch():
    """reset は起動時の水平基準を保持したまま、ロール・ピッチ合成角での傾きを監視する。"""
    s = scheduler()
    s.update_tilt_roll(0.0, now=0.0)
    s.update_tilt_pitch(0.0, now=0.0)

    # 3.6° と 3.6° の合成傾きは約 5.09° > 5.0°。
    s.update_tilt_roll(3.6, now=0.10)
    s.update_tilt_pitch(3.6, now=0.10)
    s.update_tilt_pitch(3.6, now=0.31)
    assert s.motion_status() == -1
    assert s.motion_error() == 'tilt_stop'

    # reset でも初期基準 (0, 0) を取り直さず、現在の傾き約 5.09° をそのまま保持する。
    s.stop(reset=True)
    assert s.motion_status() == 0
    assert s.motion_error() == ''
    s.update_tilt_roll(3.6, now=0.40)
    s.update_tilt_pitch(3.6, now=0.40)
    assert s.tilt_angle_deg() == pytest.approx(5.09, abs=0.05)

    # 水平へ戻すと基準との差は 0° へ戻る（傾いた姿勢を基準にしていない証拠）。
    s.update_tilt_roll(0.0, now=0.50)
    s.update_tilt_pitch(0.0, now=0.50)
    assert s.tilt_angle_deg() == pytest.approx(0.0, abs=1e-6)


def test_recovery_allows_returning_to_level_without_retriggering():
    """tilt_stop 後の reset 後、水平へ戻る動きでは hold 秒以上留まっても再停止しない。"""
    s = scheduler()
    s.update_tilt_roll(0.0, now=0.0)
    s.update_tilt_pitch(0.0, now=0.0)

    # 6.0° で tilt_stop。
    s.update_tilt_pitch(-6.0, now=0.10)
    s.update_tilt_pitch(-6.0, now=0.31)
    assert s.motion_status() == -1
    assert s.motion_error() == 'tilt_stop'

    # reset 後の回復閾値は 6.0 + 1.0 = 7.0°。
    s.stop(reset=True)
    assert s.tilt_recovery_threshold_deg() == pytest.approx(7.0, abs=1e-6)

    # 6.5°（< 7.0°）→ 5.5° → 0.0° へ戻す間、各姿勢に 0.3s 留まっても再停止しない。
    for t, pitch in ((0.40, -6.5), (0.75, -6.5), (0.80, -5.5), (1.15, -5.5), (1.20, 0.0), (1.50, 0.0)):
        s.update_tilt_pitch(pitch, now=t)
        assert s.motion_status() == 0
        assert s.motion_error() == ''


def test_recovery_stops_when_tilt_exceeds_reset_angle_plus_margin():
    """tilt_stop 後の reset 後は、reset 時の傾き＋余裕を超えた時だけ再停止する。"""
    s = TrajectoryScheduler(feedback_timeout_sec=0, tilt_stop_recovery_margin_deg=1.5)
    s.update_from_joint_state(NAMES, [0.0, math.radians(-50), 2.0, 1.0], now=0.0)
    s.update_tilt_roll(0.0, now=0.0)
    s.update_tilt_pitch(0.0, now=0.0)

    s.update_tilt_pitch(-6.0, now=0.10)
    s.update_tilt_pitch(-6.0, now=0.31)
    assert s.motion_error() == 'tilt_stop'

    s.stop(reset=True)
    assert s.tilt_recovery_threshold_deg() == pytest.approx(7.5, abs=1e-6)

    # 7.4°（<= 6.0 + 1.5）では hold 秒を超えても止まらない。
    s.update_tilt_pitch(-7.4, now=0.40)
    s.update_tilt_pitch(-7.4, now=0.70)
    assert s.motion_status() == 0

    # 7.6°（> 7.5）が 0.2s 続くと再び tilt_stop でラッチする。
    s.update_tilt_pitch(-7.6, now=0.80)
    s.update_tilt_pitch(-7.6, now=1.01)
    assert s.motion_status() == -1
    assert s.motion_error() == 'tilt_stop'


def test_recovery_returns_to_normal_threshold_below_tilt_stop_deg():
    """傾きが tilt_stop_deg 未満に回復したら通常の閾値（5.0°）判定へ戻る。"""
    s = scheduler()
    s.update_tilt_roll(0.0, now=0.0)
    s.update_tilt_pitch(0.0, now=0.0)

    s.update_tilt_pitch(-6.0, now=0.10)
    s.update_tilt_pitch(-6.0, now=0.31)
    assert s.motion_error() == 'tilt_stop'

    s.stop(reset=True)
    assert s.tilt_recovery_threshold_deg() == pytest.approx(7.0, abs=1e-6)

    # 4.9° (< 5.0°) まで戻ると回復モードが解除され通常判定に戻る。
    s.update_tilt_pitch(-4.9, now=0.40)
    assert s.tilt_recovery_threshold_deg() is None
    assert s.motion_status() == 0

    # 通常判定に戻ったため、次は 5.5°（< 7.0° だが > 5.0°）でも 0.2s 続けば停止する。
    s.update_tilt_pitch(-5.5, now=0.50)
    s.update_tilt_pitch(-5.5, now=0.71)
    assert s.motion_status() == -1
    assert s.motion_error() == 'tilt_stop'


def test_tilt_rebase_command_updates_baseline_via_http():
    """基準取り直し指令（tilt_rebase）が HTTP 経由で現在姿勢を新基準に設定し、reset と分離される。"""
    from threading import Thread
    from scratch_hci_bridge.command_state import CommandState
    from scratch_hci_bridge.http_server import create_http_server
    from test_http_server import _get

    h = Harness()
    s = h.scheduler
    state = CommandState()
    server = create_http_server(
        '127.0.0.1',
        0,
        state,
        lambda cmd, val: h.bridge._command_callback(cmd, val),
        s.motion_status,
        s.motion_error,
        None,
        h.bridge._motion_lock,
    )
    server_thread = Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    try:
        base_url = f'http://127.0.0.1:{server.server_port}'
        # 初期水平基準 (0, 0) を作る。
        with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.0):
            h.bridge._tilt_roll_callback(SimpleNamespace(data=0.0))
            h.bridge._tilt_pitch_callback(SimpleNamespace(data=0.0))

        # 6.0° で tilt_stop させる。
        with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.10):
            h.bridge._tilt_pitch_callback(SimpleNamespace(data=-6.0))
        with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.31):
            h.bridge._tilt_pitch_callback(SimpleNamespace(data=-6.0))
        assert s.motion_status() == -1

        # tilt_stop 中は tilt_rebase でも解除できず reset が必要（reset と責務分離）。
        code, body, _ = _get(f'{base_url}/?type=command&cmd=tilt_rebase&val=0')
        assert code == 400
        assert 'reset required' in body

        # reset で解除すると回復モードになるが、基準は (0, 0) のまま。
        code, body, _ = _get(f'{base_url}/?type=command&cmd=reset&val=0')
        assert code == 200 and body == 'OK'
        assert s.tilt_angle_deg() == pytest.approx(6.0, abs=1e-6)
        assert s.tilt_recovery_threshold_deg() == pytest.approx(7.0, abs=1e-6)

        # 新しい角度 -6.0° で tilt_rebase を送ると、-6.0° が新基準になり傾きは 0° へ更新される。
        with patch('scratch_hci_bridge.trajectory_scheduler.time.monotonic', return_value=0.40):
            code, body, _ = _get(f'{base_url}/?type=command&cmd=tilt_rebase&val=0')
        assert code == 200 and body == 'OK'
        assert s.tilt_angle_deg() == pytest.approx(0.0, abs=1e-6)
        assert s.tilt_recovery_threshold_deg() is None

        # 新基準 (-6.0°) から 5.0° 超傾くと（例: -11.5°）停止する。
        with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.50):
            h.bridge._tilt_pitch_callback(SimpleNamespace(data=-11.5))
        with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.71):
            h.bridge._tilt_pitch_callback(SimpleNamespace(data=-11.5))
        assert s.motion_status() == -1
        assert s.motion_error() == 'tilt_stop'
    finally:
        server.shutdown()
        server.server_close()
        server_thread.join(timeout=2.0)


def test_tilt_timeout_starts_after_first_sample_and_warns_when_missing():
    """初回IMU未着の間は警告のみで指令を拒否せず、受信後の途絶だけstaleで止める。"""
    h = Harness()
    h.scheduler = TrajectoryScheduler(feedback_timeout_sec=0.5, tilt_stop_enabled=True)
    h.scheduler.update_from_joint_state(NAMES, [0.0, math.radians(-50), 2.0, 1.0], now=0.0)
    h.bridge._trajectory_scheduler = h.scheduler
    h.bridge._tilt_started_at = 0.0
    h.bridge._tilt_roll_topic = '/TB20e_0/current_body_roll_angle'
    h.bridge._tilt_pitch_topic = '/TB20e_0/current_body_pitch_angle'
    h.bridge._waiting_for_tilt_reported = False

    assert add(h.scheduler, command='boom_down', delta=10, now=0.0)
    h.tick(0.0)
    assert len(h.sent) == 1
    assert len(h.bridge.get_logger().warning_messages) == 1
    assert h.scheduler.motion_status() == 1

    # 初回IMUを受信した後は、joint_state が新しくても IMU 途絶で stale 停止する。
    h.accept(0, now=0.1)
    with patch('scratch_hci_bridge.node.time.monotonic', return_value=0.2):
        h.bridge._tilt_roll_callback(SimpleNamespace(data=0.0))
        h.bridge._tilt_pitch_callback(SimpleNamespace(data=0.0))
    assert h.scheduler.tilt_ever_received()
    h.scheduler.update_from_joint_state(NAMES, [0.0, math.radians(-48), 2.0, 1.0], now=0.8)
    h.tick(0.8)
    assert h.scheduler.motion_status() == -1
    assert h.scheduler.motion_error() == 'stale'


@pytest.mark.parametrize('kwargs', [
    {'tilt_stop_deg': 0.0},
    {'tilt_stop_deg': -1.0},
    {'tilt_stop_deg': float('nan')},
    {'tilt_stop_hold_sec': -0.1},
    {'tilt_stop_hold_sec': float('inf')},
    {'tilt_stop_recovery_margin_deg': -0.1},
    {'tilt_stop_recovery_margin_deg': float('nan')},
    {'tilt_stop_recovery_margin_deg': float('inf')},
    {'tilt_stop_recovery_margin_deg': True},
])
def test_invalid_tilt_parameters_rejected(kwargs):
    with pytest.raises(ValueError):
        TrajectoryScheduler(**kwargs)


def test_tilt_and_boom_down_launch_parameters():
    """launch経由で新しいbool/float/strパラメータが型付きでノードへ渡ることを確認する。"""
    root = Path(__file__).parents[1]
    spec = importlib.util.spec_from_file_location('bridge_launch', root / 'launch/scratch_hci_bridge.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with patch('launch.logging.get_logger', return_value=logging.getLogger(__name__)):
        context = LaunchContext()
        context.launch_configurations.update(
            boom_down_load_stall_enabled='true',
            tilt_stop_enabled='false',
            tilt_stop_deg='6.5',
            tilt_stop_hold_sec='0.35',
            tilt_stop_recovery_margin_deg='1.75',
            tilt_roll_topic='/custom/roll',
            tilt_pitch_topic='/custom/pitch',
        )
        description = module.generate_launch_description()
        for action in description.entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        node = next(action for action in description.entities if isinstance(action, Node))
        parameters = evaluate_parameters(context, node._Node__parameters)[0]
    assert parameters['boom_down_load_stall_enabled'] is True
    assert parameters['tilt_stop_enabled'] is False
    assert parameters['tilt_stop_deg'] == 6.5
    assert parameters['tilt_stop_hold_sec'] == 0.35
    assert parameters['tilt_stop_recovery_margin_deg'] == 1.75
    assert parameters['tilt_roll_topic'] == '/custom/roll'
    assert parameters['tilt_pitch_topic'] == '/custom/pitch'
