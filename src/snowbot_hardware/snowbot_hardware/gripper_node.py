"""Native Snowbot gripper commands; measured state comes from PositionObservation."""
from collections import deque
from concurrent.futures import TimeoutError as FutureTimeout
import json
import math
import os
import time
from pathlib import Path
from std_msgs.msg import String
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import qos_profile_sensor_data
from snowbot_hardware.gripper import GripperController, SIDES, GROUPS, JOINTS, MASKS, native_command
from snowbot_hardware.parameters import TARGET_FEEDBACK_MAX_AGE_S, load_mode_config, mode_config_digest
from bindu_contracts.teleoperation import VRFrame
from bindu_interfaces.msg import GripperState, VRInput
from bindu_interfaces.srv import GripperControl, Lease
from bindu_runtime.common import seconds, stamp


class GripperCollisionGuard:
    """Check each bounded finger movement against the measured robot configuration."""
    def __init__(self, robot):
        import numpy as np
        from bindu_contracts.teleoperation import load_tool_config
        from bindu_kinematics.tool_geometry import make_collision_checker
        from .protocol import SLOT_MASKS
        tool = load_tool_config(robot.tool_config)
        recipe = tool['demo']
        if not recipe.get('collision_pair_policy'):
            raise ValueError('GRIPPER_COLLISION_POLICY_REQUIRED')
        grip = np.linalg.inv(np.asarray(tool['left_to_tool']).reshape(4, 4)) @ np.r_[recipe['grip_offset_m'], 1.]
        self.interval = tool['collision_joint_step_rad']
        self.required_mask = sum(SLOT_MASKS.values())
        self.identity = np.eye(4)
        self.checkers = {}
        for side, link in (('left', 'arm_l_link_8'), ('right', 'arm_r_link_8')):
            finger = dict(recipe, left_grip_in_tool_m=grip[:3], moving_collision_links=[link],
                          independent_revolute_joints=[JOINTS[side],JOINTS['right' if side == 'left' else 'left']])
            self.checkers[side] = make_collision_checker(robot.display_urdf, finger, tool_present=False,
                                                         validation_only=True)

    def check(self, side, position, measured, other_target, deadline):
        joint = JOINTS[side]
        other = JOINTS['left' if side == 'right' else 'right']
        start = measured[joint]
        if not all(math.isfinite(v) for v in (start, measured[other], position, other_target)):
            raise RuntimeError('GRIPPER_COLLISION_STATE_NONFINITE')
        steps = max(1, math.ceil(abs(position-start) / self.interval))
        other_steps = math.ceil(abs(other_target-measured[other]) / self.interval)
        self.check_rows(side, position, measured, other_target, steps, other_steps, range(other_steps+1), deadline)

    def check_rows(self, side, position, measured, other_target, steps, other_steps, rows, deadline):
        joint = JOINTS[side]
        other = JOINTS['left' if side == 'right' else 'right']
        start = measured[joint]
        # Independent actuators can reach their in-flight endpoints at different times.
        if other_steps and self.checkers[side].disjoint_sweeps(measured):
            # Only the opposing leaf moves with its opening. All remaining pairs
            # depend on this finger alone, so one complete row covers their sweep.
            rows = (0,) if 0 in rows else ()
        for j in rows:
            opposite = measured[other] + (other_target-measured[other])*j/max(1, other_steps)
            samples = []
            for i in range(steps+1):
                q = dict(measured)
                q[joint], q[other] = start + (position-start)*i/steps, opposite
                samples.append(dict(q=q, tool=self.identity, t=i/steps))
            try:
                self.checkers[side](samples, deadline=deadline)
            except (ValueError, TimeoutError) as exc:
                raise RuntimeError(str(exc)) from exc


def _init_collision_worker(robot_path):
    from bindu_runtime.robot_setup import RobotSetup
    global _worker_guard
    _worker_guard = GripperCollisionGuard(RobotSetup.load(robot_path))


def _collision_worker_ready():
    return _worker_guard.interval, _worker_guard.required_mask


def _check_collision_rows(*args):
    _worker_guard.check_rows(*args)


class ParallelGripperGuard:
    """Dedicated geometry processes; only the adapter can publish an accepted command."""
    def __init__(self, robot_path):
        from concurrent.futures import ProcessPoolExecutor
        from multiprocessing import get_context
        count = min(4, len(os.sched_getaffinity(0)))
        self.workers = []
        try:
            ready = []
            for _ in range(count):
                pool = ProcessPoolExecutor(1, mp_context=get_context('spawn'),
                                           initializer=_init_collision_worker, initargs=(robot_path,))
                self.workers.append(pool)
                ready.append(pool.submit(_collision_worker_ready))
            for future in ready:
                self.interval, self.required_mask = future.result()
        except BaseException:
            self.close()
            raise

    def close(self):
        for pool in self.workers:
            pool.shutdown(wait=False, cancel_futures=True)
        self.workers.clear()

    def check(self, side, position, measured, other_target, deadline):
        joint = JOINTS[side]
        other = JOINTS['left' if side == 'right' else 'right']
        if not all(math.isfinite(v) for v in (position, other_target, measured[joint], measured[other])):
            raise RuntimeError('GRIPPER_COLLISION_STATE_NONFINITE')
        steps = max(1, math.ceil(abs(position-measured[joint]) / self.interval))
        other_steps = math.ceil(abs(other_target-measured[other]) / self.interval)
        rows = other_steps+1
        count = min(rows, len(self.workers))
        if not count:
            raise RuntimeError('GRIPPER_COLLISION_WORKERS_STOPPED')
        futures = []
        try:
            for i in range(count):
                part = range(rows*i//count, rows*(i+1)//count)
                futures.append(self.workers[i].submit(_check_collision_rows,side,position,measured,
                                                      other_target,steps,other_steps,part,deadline))
            for future in futures:
                future.result(timeout=max(0.,deadline-time.perf_counter()))
            if time.perf_counter() >= deadline:
                raise TimeoutError()
        except (TimeoutError, FutureTimeout) as exc:
            raise RuntimeError('GEOMETRY_VALIDATION_BUDGET') from exc
        finally:
            for future in futures:
                future.cancel()


class SnowbotGrippers:
    def __init__(self, devices):
        self.devices, self.node = devices, devices.node
        node = self.node
        node.declare_parameter('gripper_config', '', descriptor=ParameterDescriptor(read_only=True))
        self.core = None
        path = node.get_parameter('gripper_config').value
        if not path:
            return
        cfg = load_mode_config(path,node.runtime_mode)
        self.config_hash = mode_config_digest(cfg,node.runtime_mode)
        if cfg.get('simulation_only', False) is not False:
            raise ValueError('REAL_GRIPPER_CONFIG_REQUIRED')
        prefix = node.get_parameter('vendor_namespace').value.rstrip('/')
        self.topics = {side: prefix+'/gripper/'+side+'_cmd' for side in SIDES}
        self.sent_positions = {}
        self.reported_stop_failure = None
        enabled = node.robot_io.command_enabled or getattr(node, 'gripper_only', False)
        self.publishers = ({side: node.create_publisher(devices.array_type, topic, 1)
                            for side, topic in self.topics.items()}
                           if enabled and (cfg.get('calibrated') or
                               cfg.get('allow_uncalibrated_direct', False)) else {})
        self.collision_guard = None
        if self.publishers and cfg.get('collision_robot_config'):
            from bindu_contracts.resources import resource_file
            self.collision_guard = ParallelGripperGuard(resource_file(cfg['collision_robot_config']))
        self.core = GripperController(node.profile, cfg, self.send, self.health, node.now, self.arms_idle,
                                      enabled=enabled, require_driver_ack=False,
                                      runtime_parameters=getattr(devices,'runtime_parameters',None))
        self.bind_services()
        node.create_subscription(String,'gripper/state_trace_request',self.publication_trace,10)

    def bind_services(self):
        node = self.node
        self.publications={side:deque(maxlen=256) for side in SIDES}
        self.state_pub = node.create_publisher(GripperState, 'gripper/state', 10)
        node.create_service(Lease, 'gripper/lease', self.lease)
        node.create_service(GripperControl, 'gripper/control', self.control)
        input_topic=('teleop/vr/gripper_input' if self.core.cfg.get('independent_trigger_control',False)
                     else 'teleop/vr/input')
        node.create_subscription(VRInput, input_topic, self.input, qos_profile_sensor_data)

    def arms_idle(self):
        engine = getattr(self.node, 'engine', None)
        if getattr(self.node, 'gripper_only', False):
            from .session import CONTROL_NAMES, CONTROL_MASK
            obs = self.devices.health.require_observation(TARGET_FEEDBACK_MAX_AGE_S)
            velocities = self.devices.io.last_feedback.joint_velocities
            return bool(engine and not engine.stop_fault and not engine.lease_id and
                not engine.active and not engine.stopping and obs.valid_mask & CONTROL_MASK == CONTROL_MASK and
                all(math.isfinite(velocities.get(n, math.inf)) and
                    abs(velocities[n]) <= self.node.profile.feedback_tolerances['joint_velocity']
                    for n in CONTROL_NAMES))
        # Independent fingers may move during arm execution; fault barriers remain.
        return bool(engine and not engine.stop_fault and
            (self.core.cfg.get('independent_trigger_control',False) or
             not engine.lease_id and not engine.active and not engine.stopping))

    def health(self):
        sides = self.core.feedback_sides()
        obs = self.devices.health.require_observation(self.core.cfg['feedback_max_age'])
        for side, slot in (('left', 7), ('right', 15)):
            if side not in sides:
                continue
            if not obs.valid_mask & MASKS[side]:
                raise RuntimeError(f'GRIPPER_DRIVER_FEEDBACK_INVALID:{side}:slot={slot}')
            if obs.status[slot] & 8:
                raise RuntimeError(f'GRIPPER_DRIVER_FAULT:{side}:slot={slot}:status=0x{obs.status[slot]:04x}')
        for side in sides:
            topic = self.topics[side]
            if side not in self.publishers or self.devices.graph.count_publishers(topic) != 1:
                raise RuntimeError('GRIPPER_COMMAND_PUBLISHER_CONFLICT:'+side)
            readers = self.devices.graph.get_subscriptions_info_by_topic(topic)
            if not any(info.node_namespace.rstrip('/')+'/'+info.node_name == self.devices.receivers['head']
                       and info.topic_type == 'std_msgs/msg/Float64MultiArray' for info in readers):
                raise RuntimeError('GRIPPER_RECEIVER_UNAVAILABLE:'+side)
        self.devices.health.require_gripper_freshness()
        result = dict(self.devices.health.messages['servo'])
        result['sample'] = obs.pdo_sample
        return result

    def send(self, side, position, hold, sequence):
        self.health()
        cfg = self.core.cfg['grippers'][side]
        # Native servo topics interpolate each target but have no speed cap.
        # Bound target increments here; a delivery gap cannot create a large step.
        now = time.monotonic()
        last = self.sent_positions.get(side)
        previous, when = (last[0], last[1]) if last else (self.core.q[JOINTS[side]], now)
        if not hold:
            step = cfg['max_speed']*min(max(now-when, 0.), self.node.profile.control_period)
            position = previous+max(-step, min(step, position-previous))
            if self.collision_guard is not None:
                guard = self.collision_guard
                obs = self.devices.health.observation
                if obs.valid_mask & guard.required_mask != guard.required_mask:
                    raise RuntimeError('GRIPPER_COLLISION_STATE_INCOMPLETE')
                measured = self.devices.io.last_feedback.positions
                other = 'left' if side == 'right' else 'right'
                target = measured[JOINTS[other]]
                pending = self.sent_positions.get(other)
                if pending and self.core.channels[other]['state'] in ('MOVING', 'STOPPING'):
                    target = pending[0]
                guard.check(side, position, measured, target, time.perf_counter()+self.node.profile.control_period)
                self.devices.health.require_observation(self.core.cfg['feedback_max_age'])
                self.devices.health.require_gripper_freshness()
        values = native_command(position, cfg)
        self.publishers[side].publish(self.devices.array_type(data=values))
        self.sent_positions[side] = (position, now, sequence, hold, self.core.epoch)

    def lease(self, req, reply):
        try:
            if self.node.closing:
                raise RuntimeError('SHUTDOWN')
            self.core.lease(req.operation, req.owner, req.resources, req.lease_id, req.epoch)
            reply.ok, reply.code = True, 'OK'
        except RuntimeError as exc:
            reply.ok, reply.code = False, str(exc)
        reply.lease_id, reply.epoch, reply.profile_hash = self.core.lease_id, self.core.epoch, self.node.profile.digest
        return reply

    def control(self, req, reply):
        try:
            if self.node.closing:
                raise RuntimeError('SHUTDOWN')
            self.core.command(req.operation, req.side, req.lease_id, req.epoch, req.sequence,
                seconds(req.stamp), req.valid_for, position=req.position,
                load_state=req.load_state, external_support=req.external_support)
            reply.accepted, reply.code = True, 'REQUEST_ACCEPTED'
        except (RuntimeError, ValueError) as exc:
            reply.accepted, reply.code = False, str(exc)
        return reply

    def input(self, msg):
        if self.node.matches_mode(msg):
            previous=self.core.last_request_rejection
            frame = VRFrame(msg.source_id, msg.seq, seconds(msg.stamp), msg.side, tuple(msg.pose), msg.grip, msg.trigger,
                msg.init, msg.stop, msg.valid, msg.clutch_seq, msg.mapping, msg.buttons, tuple(int(value) for value in msg.button_edges), msg.virtual_grip)
            self.core.input(frame)
            if self.core.last_request_rejection is not previous:
                self.node.event('GRIPPER_REQUEST_REJECTED',json.dumps(self.core.last_request_rejection))

    def log_stop_failure(self):
        first = self.core.first_stop_failure
        if first is None or first is self.reported_stop_failure:
            return
        channels = {}
        for side, data in first['channels'].items():
            entry = dict(data)
            for key in ('measured_position_rad', 'measured_velocity_rad_s'):
                if entry[key] is not None and not math.isfinite(entry[key]):
                    entry[key] = None
            last = self.sent_positions.get(side)
            entry['last_published'] = None if last is None else dict(
                position_rad=last[0], send_started_steady_s=last[1], local_sequence=last[2],
                hold=last[3], lease_epoch=last[4])
            channels[side] = entry
        self.node.event('GRIPPER_STOP_DETAIL', json.dumps(dict(first, channels=channels,
                        driver_ack_available=self.core.require_driver_ack), allow_nan=False))
        self.reported_stop_failure = first

    def publication_trace(self, request):
        try:
            trace=json.loads(request.data)
            if trace['instance']!=self.node.instance_id or trace['run']!=self.node.run_id:
                return
            history=self.publications[trace['side']]
            start,end=trace['cache_received_ns'],trace['checked_ns']
            state_ns,measurement_ns=trace['cached_state_ns'],trace['cached_measurement_ns']
            if not all(type(v) is int for v in (start,end,state_ns,measurement_ns)) or end<start:
                raise ValueError('invalid trace timestamps')
        except (ValueError,KeyError,TypeError) as exc:
            self.node.get_logger().warn('GRIPPER_STATE_TRACE_INVALID: '+str(exc),throttle_duration_sec=1.)
            return
        rows=[r for r in history if r[0]<=end and r[1]>=start]
        complete=bool(history and (len(history)<history.maxlen or history[0][0]<=start))
        self.node.event('GRIPPER_STATE_PUBLISH_WINDOW',json.dumps(dict(trace,complete=complete,
            newer_state_returns=sum(start<=r[1]<=end and r[2]>state_ns for r in rows),
            newer_valid_measurement_returns=sum(start<=r[1]<=end and r[4] and r[3]>measurement_ns for r in rows),
            fields=['publish_start_ns','publish_return_ns','state_stamp_ns','measurement_stamp_ns','valid','state'],
            rows=rows)))

    def tick(self):
        self.core.tick()
        self.log_stop_failure()
        for side in SIDES:
            data = self.core.snapshot(side)
            when = data.pop('feedback_stamp')
            msg=GripperState(stamp=stamp(self.node.now()), feedback_stamp=stamp(when),
                runtime_mode=self.node.runtime_mode, instance_id=self.node.instance_id, profile_hash=self.node.profile.digest,
                config_hash=self.config_hash, **data)
            started=time.monotonic_ns()
            self.state_pub.publish(msg)
            self.publications[side].append((started,time.monotonic_ns(),
                msg.stamp.sec*10**9+msg.stamp.nanosec,msg.feedback_stamp.sec*10**9+msg.feedback_stamp.nanosec,
                msg.feedback_valid,msg.state))

    def stop(self):
        if self.core:
            try:
                self.core.stop('GRIPPER_SHUTDOWN', revoke=True)
                self.log_stop_failure()
            finally:
                if self.collision_guard is not None:
                    self.collision_guard.close()

    @property
    def stopping(self):
        return bool(self.core and any(c['state'] == 'STOPPING' for c in self.core.channels.values()))


def run_gripper_open(node, spin, clock=time.monotonic):
    """One explicit endpoint operation; never acquires the arm execution lease."""
    core = node.grippers.core
    deadline = clock()+5.
    # DDS can deliver feedback before resolving the command receiver's name.
    while (core.feedback_stamp == 0. or node.snowbot_devices.health.progress is None or
           not all(any(info.node_namespace.rstrip('/')+'/'+info.node_name == node.snowbot_devices.receivers['head']
                       and info.topic_type == 'std_msgs/msg/Float64MultiArray'
                       for info in node.snowbot_devices.graph.get_subscriptions_info_by_topic(node.grippers.topics[side]))
                   for side in SIDES)):
        if clock() >= deadline:
            raise RuntimeError('GRIPPER_FEEDBACK_OR_RECEIVER_WAIT_TIMEOUT')
        spin()
    core.lease('acquire', 'open-grippers', tuple(GROUPS.values()))
    lease, epoch = core.lease_id, core.epoch
    failure = None
    try:
        sequence = 0
        for operation, side in (('authorize_direct', ''), ('open', 'left'), ('open', 'right')):
            sequence += 1
            core.command(operation, side, lease, epoch, sequence, node.now(),
                         core.cfg['command_ttl'], load_state='unknown')
        renewed = clock()
        deadline = renewed+core.cfg['motion_timeout']+core.cfg['stop_timeout']
        while not all(c['state'] == 'SUCCEEDED' for c in core.channels.values()):
            for c in core.channels.values():
                if c['state'] in ('FAILED', 'CANCELED'):
                    raise RuntimeError(c['code'])
            if clock() >= deadline:
                raise RuntimeError('GRIPPER_OPEN_TIMEOUT')
            if clock()-renewed >= .5:
                core.lease('renew', lease_id=lease, epoch=epoch)
                renewed = clock()
            spin()
    except BaseException as exc:
        failure = exc
    finally:
        if core.lease_id == lease and core.epoch == epoch:
            core.lease('release', lease_id=lease, epoch=epoch)
        deadline = clock()+core.cfg['stop_timeout']
        while any(c['state'] == 'STOPPING' for c in core.channels.values()) and clock() < deadline:
            spin()
        if core.fault or any(c['state'] == 'STOPPING' for c in core.channels.values()):
            raise RuntimeError(str(failure or '')+';'+(core.fault or 'GRIPPER_STOP_UNCONFIRMED')) from failure
    if failure is not None:
        raise failure
    return {side: core.q[JOINTS[side]] for side in SIDES}
