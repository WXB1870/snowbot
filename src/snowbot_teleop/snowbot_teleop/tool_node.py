"""Snowbot gripper policy attached to the generic bimanual tool node."""
import json
import math
import time
import uuid

import numpy as np

from bindu_runtime.bimanual_tool_node import BimanualToolNode
from bindu_runtime.common import seconds, spin
from snowbot_hardware.gripper import validate_config, JOINTS
from .hard_contact import (HardContact, LiftOverload, ShovelKinematics, LIFT_OVERLOAD, LIFT_RETRIED,
                           RETRACT_DISTANCE_M, RETRACTED, RETRACTING)


def load_grippers(config, profile, mode):
    from snowbot_hardware.parameters import select_mode_config
    return validate_config(select_mode_config(config,mode), profile), dict(JOINTS)


def load_tool(node, config):
    from rcl_interfaces.msg import ParameterDescriptor
    from snowbot_hardware.parameters import apply_deployment_ground_clearance, load_parameters, apply_tool_timing, require_dual_axial_grasp
    require_dual_axial_grasp(config)
    node.runtime_parameters = load_parameters(node.declare_parameter(
        'parameters_config', '', descriptor=ParameterDescriptor(read_only=True)).value or None)
    config = apply_deployment_ground_clearance(node, config)
    return apply_tool_timing(config, node.runtime_parameters)


class SnowbotToolNode(BimanualToolNode):
    def worker_factory(self, *args, **kwargs):
        from .compute import configured_command, RemoteBimanualWorker
        command = configured_command(self.simulation)
        if command:
            return RemoteBimanualWorker(command, *args, **kwargs)
        return super().worker_factory(*args, **kwargs)

    def __init__(self):
        super().__init__(gripper_config_loader=lambda config,profile: load_grippers(config,profile,self.runtime_mode),
                         tool_config_loader=load_tool)
        if self.input_source == 'vr':
            self.cfg['recovery_velocity_tolerance_rad_s'] = self.runtime_parameters['pico']['recovery_velocity_tolerance_rad_s']
        self.contact_guard = None
        self.contact_latched = False
        self.lift_guard = None
        self.lift_retry = None
        config = self.cfg.get('hard_contact', {})
        lift = self.cfg.get('lift_overload', {})
        if type(config.get('enabled', False)) is not bool:
            raise ValueError('SHOVEL_HARD_CONTACT_ENABLED')
        if type(lift.get('enabled', False)) is not bool:
            raise ValueError('SHOVEL_LIFT_OVERLOAD_ENABLED')
        if config.get('enabled') or lift.get('enabled'):
            if self.simulation or not self.trajectory_reference or self.input_source != 'vr':
                raise ValueError('SHOVEL_HARD_CONTACT_REQUIRES_REAL_PICO_POSITION_SESSION')
            self.configure_contact(config, lift)

    def configure_contact(self, config, lift):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from snowbot_ctl_msgs.msg import PositionObservation, PositionSessionState
        from snowbot_hardware.protocol import GraphSnapshot
        from snowbot_hardware.session import SessionHealth
        from std_msgs.msg import String

        if not hasattr(BimanualToolNode, 'follow_interlock'):
            raise RuntimeError('SHOVEL_HARD_CONTACT_REQUIRES_PAIRED_BINDU')
        if config.get('enabled'):
            self.contact_guard = HardContact(config, ShovelKinematics(self.cfg, self.names))
        if lift.get('enabled'):
            self.lift_guard = LiftOverload(lift, ShovelKinematics(self.cfg, self.names))
        self.contact_health = SessionHealth(self.now)
        self.contact_q = None
        self.contact_pico = None
        self.contact_graph = GraphSnapshot(self)
        self.contact_servo = self.declare_parameter('servo_receiver_node', '').value or '/servo_node'
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PositionObservation, '/bindu/position/observation', self.contact_observe, qos)
        self.create_subscription(PositionSessionState, '/bindu/position/servo_state', self.contact_servo_state, qos)
        self.create_subscription(String, 'teleop/pico/state', self.contact_pico_state, 1)
        self.follow_interlock = self.shovel_interlock
        self.protective_candidate = self.check_protective_candidate

    def servo_source(self, topic, kind):
        endpoints = self.contact_graph.get_publishers_info_by_topic(topic)
        return (len(endpoints) == 1 and endpoints[0].topic_type == 'snowbot_ctl_msgs/msg/'+kind and
                endpoints[0].node_namespace.rstrip('/')+'/'+endpoints[0].node_name == self.contact_servo)

    def contact_observe(self, msg):
        if not self.servo_source('/bindu/position/observation', 'PositionObservation'):
            self.contact_health.invalid = 'SHOVEL_HARD_CONTACT_FEEDBACK_SOURCE'
            return
        try:
            self.contact_q, _, _ = self.contact_health.observe(msg)
        except ValueError:
            return  # SessionHealth retains the specific rejection for the interlock.

    def contact_servo_state(self, msg):
        if self.servo_source('/bindu/position/servo_state', 'PositionSessionState'):
            try:
                self.contact_health.state('servo', msg)
            except ValueError:
                self.contact_health.states.pop('servo', None)
        else:
            self.contact_health.states.pop('servo', None)

    def contact_pico_state(self, msg):
        try:
            self.contact_pico = json.loads(msg.data)
        except ValueError:
            self.contact_pico = None

    def contact_sample(self, max_age):
        msg = self.contact_health.require_observation(max_age)
        right_force = getattr(msg, 'wrench', ())[6:9]
        sensor_age = getattr(msg, 'sensor_age', ())
        publication_age = max(0., self.now()-seconds(msg.header.stamp))
        if (msg.valid_mask != 0xfffff or not (getattr(msg, 'sensor_valid_mask', 0) & 2) or
                len(right_force) != 3 or len(sensor_age) != 2 or not all(math.isfinite(x) for x in right_force) or
                not 0 <= sensor_age[1] <= max_age - publication_age):
            raise RuntimeError('SHOVEL_HARD_CONTACT_WRENCH_UNAVAILABLE')
        stamp, servo = self.contact_health.states.get('servo', (0., None))
        if (servo is None or not servo.feedback_ready or not 0 <= self.now()-stamp <= self.cfg['feedback_max_age'] or
                servo.stop_policy != 'measured_hold'):
            raise RuntimeError('SHOVEL_HARD_CONTACT_POWERED_HOLD_UNAVAILABLE')
        return self.contact_q, right_force

    def check_protective_candidate(self, measured, reference, positions):
        if self.contact_guard is not None and self.contact_guard.contact is not None:
            self.contact_guard.candidate(measured, reference, positions)

    def shovel_interlock(self, goal, session, accepted, protective_accepted):
        task = goal.request.task_id
        guard = self.lift_guard
        if guard is not None and task.startswith('pico_'):
            if task.startswith('pico_retry_'):
                retry = self.lift_retry
                if (retry is None or task != retry['task'] or time.monotonic() >= retry['deadline']
                        or retry.setdefault('session', session.identity) != session.identity):
                    raise RuntimeError('SHOVEL_LIFT_RETRY_AUTHORITY_LOST')
                joints, wrench = self.contact_sample(guard.max_age)
                pose, load = guard.observe(joints, wrench, session.anchor_tool)
                if load >= guard.trip_n:
                    raise RuntimeError('SHOVEL_LIFT_RETRY_OVERLOADED')
                target = retry['target']
                error = np.linalg.norm(((target-pose) @ np.r_[retry['point'], 1.])[:3])
                if (protective_accepted and error <= .01 and
                        np.linalg.norm(target[:3,:3]-pose[:3,:3]) <= .05):
                    raise RuntimeError(LIFT_RETRIED)
                return target
            if session.target is not None and (self.contact_guard is None or self.contact_guard.contact is None):
                joints, wrench = self.contact_sample(guard.max_age)
                pose, load = guard.observe(joints, wrench, session.anchor_tool)
                if (guard.lifting(pose, session.target, session.control_point_in_tool)
                        and load >= guard.trip_n):
                    nonce = uuid.uuid4().hex
                    point = np.asarray(session.control_point_in_tool).copy()
                    # Retry the lift in the chassis frame after retreat. Keep the
                    # measured tip attitude and horizontal position when resuming.
                    target = pose.copy()
                    target[2,3] += ((session.target-pose) @ np.r_[point, 1.])[2]
                    self.lift_retry = dict(task='pico_retry_'+task[5:]+'_'+nonce,
                                           deadline=time.monotonic()+18., target=target, point=point)
                    self.event('SHOVEL_LIFT_OVERLOAD', json.dumps(dict(force_n=load,
                        measurement_stamp=self.contact_health.measurement_stamp, retreat_m=RETRACT_DISTANCE_M)),
                        task)
                    raise RuntimeError(LIFT_OVERLOAD+nonce)
        if self.contact_guard is not None:
            return self.protect_shovel(goal, session, accepted, protective_accepted)
        return None

    def protect_shovel(self, goal, session, accepted, protective_accepted):
        if not goal.request.task_id.startswith('pico_') or session.target is None:
            return None
        guard = self.contact_guard
        now = time.monotonic()
        try:
            q, right_force = self.contact_sample(guard.max_age)
            if guard.contact is None:
                if not guard.scan(q, right_force, session.anchor_tool, session.target, now,
                                  self.contact_health.measurement_stamp, session.control_point_in_tool):
                    return None
                self.contact_latched = True
                goal.publish_feedback(self.contact_feedback(session, accepted))
                self.event('SHOVEL_HARD_CONTACT', json.dumps(dict(
                    force_n=guard.trip_load, sample=self.contact_health.sample,
                    push_direction_in_base=guard.force_direction.tolist(),
                    retract_m=RETRACT_DISTANCE_M)), goal.request.task_id)
            view = self.contact_pico
            if (not isinstance(view, dict) or view.get('coordinator_id') != goal.request.task_id[5:] or
                    view.get('profile_hash') != self.profile.digest or view.get('simulated') is not False or
                    not 0 <= self.now()-view.get('stamp', 0.) <= self.cfg['feedback_max_age']):
                raise RuntimeError('SHOVEL_HARD_CONTACT_BASE_STATE_UNAVAILABLE')
            base = view.get('base')
            if base and base['writable'] and base['stop_confirmed'] is not True:
                raise RuntimeError('SHOVEL_HARD_CONTACT_BASE_MOVING_OR_UNCONFIRMED')
            if not protective_accepted and now-guard.trip_at >= guard.takeover_s:
                raise RuntimeError('SHOVEL_HARD_CONTACT_TAKEOVER_TIMEOUT')
            pose, force = guard.observe(q, right_force, session.anchor_tool)
            target, progress, arrived = guard.target(pose, force, now)
            if protective_accepted and arrived:
                self.event('SHOVEL_HARD_CONTACT_RETRACT_END', json.dumps(dict(
                    measured_retract_m=progress, sample=self.contact_health.sample)), goal.request.task_id)
                raise RuntimeError(RETRACTED)
            return target
        except (ValueError, RuntimeError) as exc:
            self.contact_latched = True
            if str(exc) == RETRACTED:
                raise
            raise RuntimeError('SHOVEL_HARD_CONTACT_STOP:'+str(exc)) from exc

    def contact_feedback(self, session, accepted):
        from bindu_interfaces.action import TeleopSession
        return TeleopSession.Feedback(session_id=session.identity, mode=RETRACTING,
                                       accepted_commands=accepted)

    def goal(self, request):
        retry = self.lift_retry
        if self.contact_latched or (request.task_id.startswith('pico_retry_') and
                (retry is None or retry['task'] != request.task_id or 'session' in retry
                 or time.monotonic() >= retry['deadline'])):
            from rclpy.action import GoalResponse
            return GoalResponse.REJECT
        return super().goal(request)

    async def recover(self, request, reply):
        if not self.contact_latched:
            return await super().recover(request, reply)

        def check_load():
            q, right_force = self.contact_sample(self.contact_guard.max_age)
            _, force = self.contact_guard.observe(q, right_force, self.contact_guard.anchor)
            if not self.contact_guard.released(force):
                raise RuntimeError('SHOVEL_HARD_CONTACT_LOAD_NOT_RELEASED')

        try:
            check_load()
            reply = await super().recover(request, reply)
            if reply.ok:
                check_load()
                self.contact_guard.clear()
                self.contact_latched = False
        except (ValueError, RuntimeError) as exc:
            reply.ok, reply.code = False, str(exc)
        return reply


def main(args=None):
    spin(SnowbotToolNode, args)


if __name__ == '__main__':
    main()
