#!/usr/bin/env python3
"""Closed-loop SIL flight test for the ROSflight multirotor simulation.

Sequence (the same steps as the ROSflight simulator tutorial):
  1. wait for rosflight_io to connect to the SIL firmware,
  2. load the multirotor firmware parameters and calibrate the IMU,
  3. arm through the simulated RC arm switch,
  4. release the RC override so that offboard /command is used,
  5. command level attitude with a constant throttle for a few seconds,
  6. drop the throttle and disarm.
The test passes if the firmware armed, offboard control was active, the vehicle climbed,
and the attitude stayed close to level. The truth trajectory is written as CSV.
"""

import csv
import math
import os
import sys
import tempfile
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_srvs.srv import Trigger

from rosflight_msgs.msg import Command, SimState, Status
from rosflight_msgs.srv import ParamFile, ParamGet

ERROR_INVALID_MIXER = 0x0001  # rosflight_firmware StateManager::ERROR_INVALID_MIXER


def quat_to_roll_pitch(q):
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


class FlightTest(Node):
    def __init__(self):
        super().__init__('osrr_flight_test')
        self.status = None
        self.truth = []  # (t, x, y, z, roll, pitch)
        self.t0 = time.monotonic()
        self.create_subscription(Status, 'status', self.on_status, 10)
        self.create_subscription(SimState, 'sim/truth_state', self.on_truth, 10)
        self.cmd_pub = self.create_publisher(Command, 'command', 10)

    def on_status(self, msg):
        self.status = msg

    def on_truth(self, msg):
        p = msg.pose.position
        roll, pitch = quat_to_roll_pitch(msg.pose.orientation)
        self.truth.append((time.monotonic() - self.t0, p.x, p.y, p.z, roll, pitch))

    def spin_for(self, seconds, publish_cmd=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if publish_cmd is not None:
                publish_cmd.header.stamp = self.get_clock().now().to_msg()
                self.cmd_pub.publish(publish_cmd)
            rclpy.spin_once(self, timeout_sec=0.02)

    def call(self, srv_type, name, request, timeout=30.0):
        client = self.create_client(srv_type, name)
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'service {name} not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if future.result() is None:
            raise RuntimeError(f'service {name} did not answer')
        return future.result()


def param_differs(current, wanted):
    return abs(current - wanted) > 1e-6 * max(1.0, abs(wanted))


def load_params(node, param_file, out_dir, attempts=5):
    """Load a ROSflight parameter YAML through rosflight_io, sending only changed values.

    rosflight_io's ParamManager::set_param_value queues a MAVLink message even when the value
    is unchanged, and Param::requestSet leaves that message uninitialised in that case. The
    resulting garbage packet regularly makes the SIL firmware drop the next PARAM_SET (e.g.
    PRIMARY_MIXER after the unchanged RC_F_AXIS), leaving the mixer invalid and the vehicle
    unable to arm. Loading a file that holds only the differing values avoids it; the load is
    repeated until rosflight_io reports every value as set.
    """
    with open(param_file) as f:
        entries = yaml.safe_load(f)
    wanted = {p['name']: float(p['value']) for p in entries}
    types = {p['name']: int(p['type']) for p in entries}
    for attempt in range(1, attempts + 1):
        pending = []
        for name, value in wanted.items():
            res = node.call(ParamGet, 'param_get', ParamGet.Request(name=name))
            if res.exists and param_differs(res.value, value):
                pending.append({'name': name, 'type': types[name], 'value': value})
        log(f'parameters: {len(pending)} of {len(wanted)} differ from the firmware values')
        if not pending:
            return True
        diff_file = os.path.join(out_dir, 'params_to_set.yaml')
        with open(diff_file, 'w') as f:
            yaml.safe_dump(pending, f)
        res = node.call(ParamFile, 'param_load_from_file', ParamFile.Request(filename=diff_file))
        log(f'param_load_from_file (attempt {attempt}): success={res.success}')
        node.spin_for(0.05 * len(pending) + 2.0)
    return False


def log(msg):
    print(f'[demo] {msg}', flush=True)


def make_command(throttle):
    cmd = Command()
    cmd.mode = Command.MODE_ROLL_PITCH_YAWRATE_THROTTLE
    cmd.ignore = Command.IGNORE_NONE
    # u = [Fx, Fy, Fz, Qx, Qy, Qz]; multirotor thrust axis is Fz (RC_F_AXIS = 2)
    cmd.u[2] = float(throttle)
    return cmd


def main():
    throttle = float(os.environ.get('DEMO_THROTTLE', '0.5'))
    climb_s = float(os.environ.get('DEMO_CLIMB_SECONDS', '3'))
    out_dir = os.environ.get('DEMO_OUTPUT_DIR') or tempfile.mkdtemp(prefix='rosflight_demo_')
    os.makedirs(out_dir, exist_ok=True)

    rclpy.init()
    node = FlightTest()
    ok = True
    try:
        log('waiting for firmware status from rosflight_io ...')
        deadline = time.monotonic() + 60
        while node.status is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.status is None:
            raise RuntimeError('no /status from rosflight_io (SIL firmware not connected)')
        # rosflight_io silently ignores parameters it has not received from the firmware yet,
        # so the parameter file must only be loaded after the full parameter list arrived.
        deadline = time.monotonic() + 60
        while not node.call(Trigger, 'all_params_received', Trigger.Request()).success:
            if time.monotonic() > deadline:
                raise RuntimeError('rosflight_io did not receive all firmware parameters')
            node.spin_for(0.5)
        log('rosflight_io received all firmware parameters')

        param_file = os.path.join(
            get_package_share_directory('rosflight_sim'),
            'params',
            'multirotor_firmware',
            'multirotor_combined.yaml',
        )
        # Let the SIL firmware finish its boot-time initialisation, then load the multirotor
        # parameters (see load_params for why only changed values are sent).
        node.spin_for(5.0)
        if not load_params(node, param_file, out_dir):
            raise RuntimeError('firmware parameters could not be set')
        node.spin_for(2.0)
        mixer_ok = not (node.status.error_code & ERROR_INVALID_MIXER)
        log(f'mixer valid: {mixer_ok}')
        res = node.call(Trigger, 'calibrate_imu', Trigger.Request())
        log(f'calibrate_imu: success={res.success} {res.message}')
        node.spin_for(3.0)

        res = node.call(Trigger, 'toggle_arm', Trigger.Request())
        log(f'toggle_arm: {res.message}')
        node.spin_for(2.0)
        s = node.status
        log(
            f'status after arm: armed={s.armed} failsafe={s.failsafe} '
            f'error_code={s.error_code} rc_override=0x{s.rc_override:x}'
        )
        armed = s.armed

        res = node.call(Trigger, 'toggle_override', Trigger.Request())
        log(f'toggle_override: {res.message}')
        cmd = make_command(throttle)
        node.spin_for(1.0, cmd)
        s = node.status
        offboard = s.offboard
        log(
            f'status with offboard command: armed={s.armed} offboard={s.offboard} '
            f'rc_override=0x{s.rc_override:x}'
        )

        i0 = len(node.truth)
        z0 = node.truth[-1][3] if node.truth else float('nan')
        log(f'climbing: throttle={throttle} for {climb_s} s (start z={z0:.3f} m, NED)')
        node.spin_for(climb_s, cmd)
        flight = node.truth[i0:]
        node.spin_for(1.0, make_command(0.0))
        node.call(Trigger, 'toggle_arm', Trigger.Request())
        node.spin_for(1.0)
        log(f'disarmed: armed={node.status.armed}')

        if not flight:
            raise RuntimeError('no sim/truth_state received during the flight')
        z_end = flight[-1][3]
        climb = z0 - z_end  # NED: up is -z
        max_tilt = max(max(abs(r), abs(p)) for _, _, _, _, r, p in flight)
        drift = math.hypot(flight[-1][1] - flight[0][1], flight[-1][2] - flight[0][2])
        log(
            f'truth: climbed {climb:.2f} m in {climb_s} s, max tilt {math.degrees(max_tilt):.2f} deg, '
            f'horizontal drift {drift:.2f} m, {len(flight)} truth samples'
        )

        csv_path = os.path.join(out_dir, 'truth_trajectory.csv')
        with open(csv_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'z', 'roll', 'pitch'])
            w.writerows(node.truth)
        log(f'trajectory written to {csv_path}')

        checks = {
            'armed': armed,
            'offboard': offboard,
            'climbed > 1 m': climb > 1.0,
            'max tilt < 10 deg': math.degrees(max_tilt) < 10.0,
        }
        for k, v in checks.items():
            log(f'check {k}: {"ok" if v else "FAILED"}')
        ok = all(checks.values())
    except RuntimeError as e:
        log(f'error: {e}')
        ok = False
    finally:
        node.destroy_node()
        rclpy.shutdown()
    log(f'RESULT: {"PASS" if ok else "FAIL"}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
