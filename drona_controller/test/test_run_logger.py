import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

import pytest
import rclpy
from geometry_msgs.msg import Transform, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, Int16MultiArray, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint
from whycode_interfaces.msg import Marker, MarkerArray

from drona_controller.tools import run_logger as rl

NAMES = ['tpluto_1', 'tpluto_4']


def test_columns_fixed_order_and_naming():
    cols = rl.columns(NAMES)
    assert cols[:len(rl.GLOBAL_COLS)] == rl.GLOBAL_COLS
    assert cols[len(rl.GLOBAL_COLS)] == 'tpluto_1_ref_x'
    assert cols.index('tpluto_4_ref_x') == len(rl.GLOBAL_COLS) + len(rl.DRONE_COLS)
    assert len(cols) == len(set(cols)) == len(rl.GLOBAL_COLS) + 2 * len(rl.DRONE_COLS)
    for c in ('meas_x', 'vision_age', 'vbat', 'cam_latency', 'msp_rtt', 'gt_z', 'mode'):
        assert f'tpluto_1_{c}' in cols


class Feeder(Node):

    def __init__(self, gt=False):
        super().__init__('fake_topics')
        self.gt = gt
        P = lambda t, topic: self.create_publisher(t, topic, 10)  # noqa: E731
        self.p = {}
        for ns in NAMES:
            self.p[ns] = dict(est=P(Odometry, f'/{ns}/state_estimate'), gt=P(Odometry, f'/{ns}/ground_truth/odom'),
                              ref=P(MultiDOFJointTrajectoryPoint, f'/{ns}/trajectory_ref'),
                              vis=P(Bool, f'/{ns}/state_estimate/vision_ok'), mode=P(String, f'/{ns}/flight_mode'),
                              rc=P(Int16MultiArray, f'/{ns}/rc_command'), bat=P(Float64MultiArray, f'/{ns}/battery'),
                              msp=P(Float64MultiArray, f'/{ns}/msp_stats'), ev=P(String, f'/{ns}/events'),
                              mk=P(MarkerArray, f'/{ns}/whycon/markers'))
        self.status = P(Float64MultiArray, '/vf_cbf_formation/status')
        self.fev = P(String, '/vf_cbf_formation/events')

    def publish(self, k):
        for i, ns in enumerate(NAMES):
            p = self.p[ns]
            o = Odometry()
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = 0.1 * i, 0.5 + i, 0.9
            o.twist.twist.linear.x = 0.05
            p['est'].publish(o)
            if self.gt:
                p['gt'].publish(o)
            m = MultiDOFJointTrajectoryPoint()
            tr = Transform()
            tr.translation.x, tr.translation.y, tr.translation.z = 0.0, 0.5 + i, 0.9
            m.transforms, m.velocities = [tr], [Twist()]
            p['ref'].publish(m)
            p['mode'].publish(String(data='HOLD' if k > 5 else 'TAKEOFF'))
            p['vis'].publish(Bool(data=not (ns == 'tpluto_1' and 15 <= k < 25)))
            p['rc'].publish(Int16MultiArray(data=[1500, 1490, 1500, 1600, 1800]))
            p['bat'].publish(Float64MultiArray(data=[3.912, 4.15, 123.0, 412.0, 74.0, 0.0]))
            p['msp'].publish(Float64MultiArray(data=[18.0, 100.0, 300.0, 2.0, 3.912, 0.01]))
            ma = MarkerArray()
            ma.header.stamp = self.get_clock().now().to_msg()
            mk = Marker()
            mk.id = 1 if ns == 'tpluto_1' else 4
            mk.position.position.x, mk.position.position.y, mk.position.position.z = 1.35 + 0.1 * i, 0.80 + 0.2, 0.9
            ma.markers = [mk]
            p['mk'].publish(ma)
        if k == 8:
            self.p['tpluto_1']['ev'].publish(String(data='mode|TAKEOFF -> HOLD (reached hover height)'))
            self.fev.publish(String(data='phase|LIFT -> ASSEMBLE at t=1.0s'))
        self.status.publish(Float64MultiArray(data=[1.0, 0.1 * k, 1.0, 0.62, 0.4, 0.0, 0.0, 0.0, 0.0]))


def run(tmp_path, is_sim, legacy=True):
    out = tmp_path / ('sim' if is_sim else 'hw')
    rclpy.init(args=['--ros-args', '-p', f'drones:={NAMES}', '-p', f'out_dir:={out}', '-p', 'report:=false',
                     '-p', f'is_sim:={str(is_sim).lower()}', '-p', 'marker_ids:=[1, 4]',
                     '-p', 'arena_offset_x:=-1.35', '-p', 'arena_offset_y:=-0.80', '--log-level', 'error']
               + (['-p', f"legacy_csv:={out / 'legacy.csv'}"] if legacy else []))
    logger, feeder = rl.RunLogger(), Feeder(gt=is_sim)
    ex = SingleThreadedExecutor()
    ex.add_node(logger)
    ex.add_node(feeder)
    t0, k = time.time(), 0
    while time.time() - t0 < 2.5:
        feeder.publish(k)
        k += 1
        t1 = time.time()
        while time.time() - t1 < 0.05:
            ex.spin_once(timeout_sec=0.01)
    logger.close()
    logger.destroy_node()
    feeder.destroy_node()
    rclpy.shutdown()
    return out


def read(path):
    with open(path) as fh:
        return list(csv.DictReader(fh))


@pytest.fixture(scope='module')
def runs(tmp_path_factory):
    tmp = tmp_path_factory.mktemp('runlog')
    return run(tmp, False), run(tmp, True, legacy=False)


def test_schema_identical_sim_and_hw(runs):
    hw, sim = runs
    with open(hw / 'run.csv') as a, open(sim / 'run.csv') as b:
        ha, hb = a.readline().strip().split(','), b.readline().strip().split(',')
    assert ha == hb == rl.columns(NAMES)


def test_values_nan_and_meas(runs):
    hw, sim = runs
    rows = read(hw / 'run.csv')
    assert len(rows) > 60
    last = rows[-1]
    assert math.isnan(float(last['tpluto_1_gt_x'])) and math.isnan(float(last['t_sim']))
    assert float(last['tpluto_4_est_y']) == pytest.approx(1.5) and float(last['tpluto_1_est_vx']) == pytest.approx(0.05)
    assert float(last['tpluto_1_ref_y']) == pytest.approx(0.5)
    assert last['tpluto_1_mode'] == 'HOLD' and last['mode'] == 'HOLD'
    assert float(last['tpluto_1_vbat']) == pytest.approx(3.912) and float(last['tpluto_1_soc']) == 74
    assert float(last['tpluto_1_msp_rtt']) == 18 and float(last['tpluto_1_msp_drops']) == 2
    assert float(last['tpluto_1_rc_throttle']) == 1600
    assert last['part'] == 'formation' and last['phase'] == 'ASSEMBLE' and float(last['cbf_active']) == 1
    assert float(last['min_neighbor_dist']) == pytest.approx(math.hypot(0.1, 1.0), abs=1e-3)
    assert math.isnan(float(last['cbf_slack']))
    meas = [r for r in rows if r['tpluto_4_meas_x'] != 'nan']
    assert meas
    m = meas[-1]
    assert float(m['tpluto_4_meas_x']) == pytest.approx(0.2) and float(m['tpluto_4_meas_y']) == pytest.approx(-0.1)
    assert float(m['tpluto_4_meas_z']) == pytest.approx(0.9)
    assert float(m['tpluto_1_vision_age']) < 0.2 and float(m['tpluto_1_cam_latency']) >= 0.0
    srows = read(sim / 'run.csv')
    assert not math.isnan(float(srows[-1]['tpluto_1_gt_z'])) and not math.isnan(float(srows[-1]['t_sim']))


def test_events(runs):
    hw, _ = runs
    ev = read(hw / 'events.csv')
    kinds = [(e['drone'], e['event']) for e in ev]
    assert ('logger', 'logger_start') in kinds and ('logger', 'logger_stop') in kinds
    assert ('tpluto_1', 'vision_lost') in kinds
    regained = [e for e in ev if e['event'] == 'vision_regained']
    assert regained and regained[0]['drone'] == 'tpluto_1' and regained[0]['detail'].startswith('after ')
    assert ('tpluto_1', 'mode') in kinds
    assert any(e['drone'] == 'vf_cbf_formation' and e['event'] == 'phase' for e in ev)
    assert ('logger', 'part') in kinds
    assert list(ev[0].keys()) == rl.EVENT_COLS


def test_legacy_csv_and_meta(runs):
    hw, _ = runs
    from drona_controller.formation.flight_csv import header
    with open(hw / 'legacy.csv') as fh:
        assert fh.readline().strip().split(',') == header(NAMES)
    leg = read(hw / 'legacy.csv')
    assert leg and leg[-1]['part'] == 'formation' and leg[-1]['phase'] == 'ASSEMBLE'
    meta = json.load(open(hw / 'meta.json'))
    assert meta['drones'] == NAMES and meta['sim'] is False and meta['rows'] > 60 and meta['dropped'] == 0
    assert meta['git'] and len(meta['git']['commit']) == 40


def test_flush_survives_kill(tmp_path):
    out = tmp_path / 'killed'
    proc = subprocess.Popen([sys.executable, '-m', 'drona_controller.tools.run_logger', '--ros-args',
                             '-p', "drones:=['tpluto_7']", '-p', f'out_dir:={out}', '-p', 'report:=false',
                             '--log-level', 'error'])
    rclpy.init()
    feeder = Node('kill_feeder')
    pub = feeder.create_publisher(Odometry, '/tpluto_7/state_estimate', 10)
    t0 = time.time()
    n = 0
    while time.time() - t0 < 20.0:
        o = Odometry()
        o.pose.pose.position.z = 0.5
        pub.publish(o)
        time.sleep(0.02)
        if (out / 'run.csv').exists():
            with open(out / 'run.csv') as fh:
                n = sum(1 for _ in fh) - 1
            if n >= 60:
                break
    proc.send_signal(signal.SIGKILL)
    proc.wait(10)
    feeder.destroy_node()
    rclpy.shutdown()
    with open(out / 'run.csv') as fh:
        lines = fh.read().splitlines()
    assert len(lines) - 1 >= 60
    cols = rl.columns(['tpluto_7'])
    assert all(len(ln.split(',')) == len(cols) for ln in lines)
    assert any(ln.split(',')[cols.index('tpluto_7_est_z')] == '0.5' for ln in lines[1:])
