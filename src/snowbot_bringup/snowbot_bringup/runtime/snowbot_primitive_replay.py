"""Operator-run replay of certified Snowbot atomic joint targets.

Preview is offline. --execute uses an already running session_v3 executor;
Prepare is an empty-hand entry to the library's loading pose. No driver
startup, motor enabling, encoder homing, or base commands are performed.
Prepare opens/closes the grippers only after separate operator Enter confirmations.
"""
import argparse
import json
import math
from pathlib import Path
import time
import uuid

from snowbot_hardware.session import (
    REPLAY_GROUPS as GROUPS, REPLAY_NAMES as NAMES,
)
from snowbot_teleop.replay import (
    kinematic_digest, load_library, load_replay,
    plan_from_current, plan_prepare, run_replay,
)


def load_replay_robot(robot_config):
    from bindu_contracts.resources import package_share
    from bindu_contracts.teleoperation import load_tool_config
    from bindu_runtime.robot_setup import RobotSetup

    if robot_config is None:
        robot_config = package_share('snowbot_bringup')/'config/robots/snowbot/model/robot_snowbot_real.json'
    robot = RobotSetup.load(robot_config)
    return robot, load_tool_config(robot.tool_config)


def replay_collision_checker(robot, tool_config, manifest, library, *, skip_collision_checks=False):
    if skip_collision_checks:
        return None
    recipe = tool_config['demo']
    override = manifest.get('held_tool_urdf')
    if not (override or recipe.get('collision_pair_policy')):
        return None

    import numpy as np
    from bindu_kinematics.tool_geometry import make_collision_checker

    recipe = dict(recipe, left_grip_in_tool_m=(np.linalg.inv(np.array(tool_config['left_to_tool']).reshape(4,4))
                  @ np.r_[recipe['grip_offset_m'], 1.])[:3].tolist())
    if not override:
        return make_collision_checker(robot.display_urdf, recipe, tool_present=True, validation_only=True)

    # Inherit the site's active body pairs and grasp calibration. Only the mounted tool differs.
    import tempfile
    from bindu_contracts.resources import resource_file
    policy = json.loads(resource_file(recipe.get('collision_pair_policy') or
        'package://snowbot_description/config/held_shovel_collisions.json').read_text())
    policy['tool']['urdf'] = str(resource_file(override, owner=library))
    with tempfile.TemporaryDirectory(prefix='snowbot-replay-tool-') as directory:
        selected = Path(directory)/'collision-pairs.json'
        selected.write_text(json.dumps(policy))
        checker = make_collision_checker(robot.display_urdf, dict(recipe, collision_pair_policy=str(selected)),
                                         tool_present=True, validation_only=True)
        if not getattr(checker, 'collision_pairs', ()):
            raise ValueError('REPLAY_COLLISION_PAIR_POLICY_REQUIRED')
        return checker


def confirm_prepare_grippers(port, operation):
    message = ('Prepare 已到位；按 Enter 打开双爪以装夹雪铲：' if operation == 'open' else
               '装夹雪铲后按 Enter 关闭双爪：')
    if input(message).strip():
        raise RuntimeError('PREPARE_OPERATOR_CANCELED')
    port.grippers(operation)


def execute(args, plan, *, prepared_tool=None):
    # Deliberately absent from offline preview and unit tests.
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from bindu_interfaces.msg import ExecutionState, GripperState, MotionCommand, RuntimeEvent
    from bindu_interfaces.srv import Lease, SubmitMotion, ControlExecution, GripperControl
    from std_srvs.srv import Trigger
    from bindu_runtime.common import stamp

    from bindu_contracts.resources import package_share
    from snowbot_hardware.parameters import load_parameters, load_mode_config
    if prepared_tool is None:
        robot, tool_config = load_replay_robot(args.robot_config)
    else:
        robot, tool_config, held_checker = prepared_tool
    settings = load_parameters(args.parameters_config)
    gripper_path = args.gripper_config
    if gripper_path is None:
        gripper_path = robot.tool_config.with_name('grippers.json')
        if not gripper_path.is_file():
            gripper_path = package_share('snowbot_bringup')/'config/robots/snowbot/devices/grippers.json'
    gripper_config = load_mode_config(gripper_path, 'real')
    configured_margin = tool_config.get('posture_reference_margin_rad', 0.)
    if abs(configured_margin-plan.reference_margin_rad) > 1e-10:
        raise ValueError('REPLAY_REFERENCE_MARGIN_CONFIG_MISMATCH')
    if kinematic_digest(robot.urdf) != plan.kinematics:
        raise ValueError('REPLAY_KINEMATICS_MISMATCH')
    empty_handed = args.action == 'Prepare'
    if not empty_handed and args.tool_id != plan.tool_id:
        raise ValueError('REPLAY_TOOL_ID_MISMATCH')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    from snowbot_bringup.visualization.snowbot_diagnostics import DiagnosticWriter
    args.output.touch(exist_ok=False)
    log = DiagnosticWriter(args.output, sampling=False)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('snowbot_primitive_replay_'+uuid.uuid4().hex[:8])
    ns = '/'+args.namespace.strip('/')
    latest, task = {}, 'primitive-'+uuid.uuid4().hex

    def record(kind, **data):
        value = dict(kind=kind, steady=time.monotonic(), **data)
        if kind == 'trajectory_sample':
            # Bulk JSON encoding precedes the lease; disk I/O uses the existing writer.
            log.write_text('diagnostics', json.dumps(value, allow_nan=False)+'\n')
        else:
            log.write_json_line('diagnostics', value)

    def receive(kind):
        def callback(msg):
            latest[kind] = (msg, time.monotonic())
            if kind == 'state':
                record('diagnostic', stamp=msg.stamp.sec+msg.stamp.nanosec*1e-9,
                       feedback_stamp=msg.feedback_stamp.sec+msg.feedback_stamp.nanosec*1e-9,
                       reference_stamp=msg.reference.header.stamp.sec+msg.reference.header.stamp.nanosec*1e-9,
                       joint_names=list(msg.joints.name), measured_q=list(msg.joints.position),
                       measured_qd=list(msg.joints.velocity), reference_names=list(msg.reference.name),
                       reference_q=list(msg.reference.position), reference_qd=list(msg.reference.velocity),
                       reference_qdd=list(msg.reference_accelerations))
        return callback

    node.create_subscription(ExecutionState, ns+'/execution/state', receive('state'), 10)
    def gripper_state(msg):
        key = 'gripper_'+msg.side
        signature = (msg.epoch, msg.state, msg.code)
        previous = latest.get(key)
        if previous is None or signature != previous[0]:
            when = msg.stamp.sec+msg.stamp.nanosec*1e-9
            latest[key] = (signature, when)
            record('gripper_state', side=msg.side, epoch=msg.epoch, state=msg.state, code=msg.code, stamp=when)
    node.create_subscription(GripperState, ns+'/gripper/state', gripper_state, 10)
    def event(msg):
        if msg.state == 'GRIPPER_STOP_DETAIL':
            detail = json.loads(msg.code)
            latest['gripper_stop'] = detail
            record('gripper_stop', **detail)
        if msg.task_id == task:
            record('event', state=msg.state, code=msg.code)
            if msg.state == 'REPLAY_RESULT':
                latest['result'] = json.loads(msg.code)
    node.create_subscription(RuntimeEvent, ns+'/events', event, 100)
    leases = node.create_client(Lease, ns+'/execution/lease')
    submit = node.create_client(SubmitMotion, ns+'/execution/submit')
    control = node.create_client(ControlExecution, ns+'/execution/control')
    holds = node.create_client(Trigger, ns+'/execution/held_reference')
    gripper_leases = node.create_client(Lease, ns+'/gripper/lease')
    gripper_control = node.create_client(GripperControl, ns+'/gripper/control')

    def wait(predicate, timeout):
        end = time.monotonic()+timeout
        while not predicate():
            if time.monotonic() >= end:
                raise RuntimeError('REPLAY_WAIT_TIMEOUT')
            rclpy.spin_once(node, timeout_sec=.005)

    def call(client, request, timeout=.25):
        if not client.service_is_ready():
            raise RuntimeError('REPLAY_SERVICE_UNAVAILABLE')
        future = client.call_async(request)
        wait(future.done, timeout)
        reply = future.result()
        if not (reply.ok if hasattr(reply, 'ok') else reply.accepted):
            raise RuntimeError(reply.code)
        return reply

    class Port:
        lease = None
        def __init__(self):
            self.receipts = []

        @staticmethod
        def steady(): return time.monotonic()
        @staticmethod
        def ros(): return node.get_clock().now().nanoseconds*1e-9

        def grippers(self, operation):
            # Reuse configured endpoints and leases; the operator confirms the grasp.
            confirmed_at, confirmed_steady = self.ros(), self.steady()
            wait(lambda: latest['state'][0].stamp.sec+latest['state'][0].stamp.nanosec*1e-9 >= confirmed_at and
                 latest['state'][1] >= confirmed_steady, 1.)
            self.state()
            lease = call(gripper_leases, Lease.Request(operation='acquire', owner=task,
                         resources=['left_tool_axis', 'right_tool_axis']))
            sequence = 0
            def command(operation, side=''):
                nonlocal sequence
                sequence += 1
                call(gripper_control, GripperControl.Request(operation=operation, side=side,
                    lease_id=lease.lease_id, epoch=lease.epoch, sequence=sequence,
                    stamp=stamp(self.ros()), valid_for=gripper_config['command_ttl'], load_state='unknown'))
            failure = None
            try:
                command('authorize_direct')
                for side in ('left', 'right'):
                    command(operation, side)
                renewed = self.steady()
                end = renewed+gripper_config['motion_timeout']+gripper_config['stop_timeout']
                while self.steady() < end:
                    self.state()
                    if self.steady()-renewed >= .5:
                        call(gripper_leases, Lease.Request(operation='renew', lease_id=lease.lease_id, epoch=lease.epoch))
                        renewed = self.steady()
                    rclpy.spin_once(node, timeout_sec=.005)
            except BaseException as exc:
                failure = exc
                detail = latest.get('gripper_stop', {})
                if str(exc) == 'GRIPPER_STALE_LEASE':
                    if detail.get('stamp', 0.) >= confirmed_at:
                        raise RuntimeError('GRIPPER_STOP_UNCONFIRMED:'+detail['reason']) from exc
                    for side in ('left','right'):
                        observed = latest.get('gripper_'+side)
                        if observed and observed[1] >= confirmed_at:
                            (epoch, state, code), _ = observed
                            if epoch in (lease.epoch, lease.epoch+1) and state in ('STOPPING','CANCELED','FAULT'):
                                raise RuntimeError(f'GRIPPER_STALE_LEASE: {side} {state} {code}') from exc
                raise
            finally:
                try:
                    released = call(gripper_leases, Lease.Request(operation='release', lease_id=lease.lease_id, epoch=lease.epoch))
                    record('gripper_release', operation=operation, epoch=released.epoch)
                except RuntimeError as exc:
                    record('gripper_release_failed', operation=operation, error=str(exc))
                    if failure is None:
                        raise
            q, v = self.state()
            record('grippers', operation=operation, measured_q_rad={n:q[n] for n in ('arm_l_joint_8', 'arm_r_joint_8')})
            if operation == 'close':
                print('双爪关爪指令已完成，请现场确认雪铲已夹牢。')
        @staticmethod
        def wait_until(due): wait(lambda: time.monotonic() >= due, max(.1, due-time.monotonic()+.1))
        def state(self):
            state, received = latest['state']
            source = state.stamp.sec+state.stamp.nanosec*1e-9
            if not (0 <= self.steady()-received <= timing['state_max_age_s'] and
                    0 <= self.ros()-source <= timing['state_max_age_s']):
                raise RuntimeError('REPLAY_STATE_TIMEOUT')
            return dict(zip(state.joints.name, state.joints.position)), dict(zip(state.joints.name, state.joints.velocity))

        def nominal_reference(self):
            future = holds.call_async(Trigger.Request())
            wait(future.done, .25)
            reply = future.result()
            if not reply.success:
                raise RuntimeError(reply.message)
            data = json.loads(reply.message)
            self.planning_revision = data['revision']
            self.planning_context = data['instance_id']
            return data['positions']

        def prepare(self, plan):
            from trajectory_msgs.msg import JointTrajectoryPoint
            from builtin_interfaces.msg import Duration
            self.replay_identity = uuid.uuid4().hex
            # Only the final planned trajectory is serialized and certified.
            points = []
            for t,q,v,a in plan.trajectory_knots():
                at = stamp(t)
                points.append(JointTrajectoryPoint(positions=list(q), velocities=list(v),
                    accelerations=list(a), time_from_start=Duration(sec=at.sec, nanosec=at.nanosec)))
            record('trajectory', identity=self.replay_identity, joint_names=list(NAMES),
                   sample_period_s=timing['period_s'], stage='prepared_reference')
            checker = None
            if not empty_handed:
                checker = (replay_collision_checker(robot, tool_config, manifest, args.library,
                                                   skip_collision_checks=args.skip_collision_checks)
                           if prepared_tool is None else held_checker)
            if checker is not None:
                import numpy as np
                context = self.collision_context
                samples = []
                # The selected policy reconstructs the shovel from the two hand frames.
                identity = np.eye(4)
            for k in range(math.ceil(plan.duration/timing['period_s'])+1):
                t = min(k*timing['period_s'], plan.duration)
                q,v,a = plan.state(t)
                record('trajectory_sample', t=t, q=q, qd=v, qdd=a)
                if checker is not None:
                    samples.append(dict(t=t, q=context | dict(zip(NAMES, q)), tool=identity))
            if checker is not None:
                checker(samples, reuse_validated_poses=False)
            # Slow preparation cannot turn queued observations into current data.
            prepared_at = self.ros()
            wait(lambda: latest['state'][0].stamp.sec+latest['state'][0].stamp.nanosec*1e-9 >= prepared_at, 1.)
            if checker is not None or (not empty_handed and args.skip_collision_checks):
                fresh, _ = self.state()
                if any(abs(fresh[n]-value) > args.start_tolerance for n,value in self.collision_context.items()):
                    raise RuntimeError('REPLAY_COLLISION_CONTEXT_CHANGED')
            msg = MotionCommand(schema_version=2, runtime_mode='real', command_id=self.replay_identity,
                task_id=task, observation_id=getattr(self, 'planning_context', ''),
                profile_hash=robot.profile.digest,
                mode=('prepared_entry' if empty_handed else 'prepared_trajectory')+('_impedance' if args.execution_mode == 'impedance' else ''),
                resource_groups=list(GROUPS), joint_names=list(NAMES), points=points,
                expected_revision=self.planning_revision, stamp=stamp(self.ros()), valid_for=timing['command_ttl_s'])
            call(submit, SubmitMotion.Request(command=msg), settings['pico']['validation_worker_timeout_s'])

        def acquire(self):
            request = Lease.Request(operation='acquire_replay', owner=task, resources=list(GROUPS))
            while True:
                future = leases.call_async(request)
                wait(future.done, .25)
                reply = future.result()
                if reply.ok:
                    self.lease = reply
                    return
                if not reply.code.startswith('WAIT_REST'):
                    raise RuntimeError(reply.code)
                if not getattr(self, 'waiting', False):
                    print(reply.code, flush=True)
                self.waiting = True
                self.wait_until(self.steady()+timing['period_s'])

        def renew(self):
            self.receipts.append((self.steady(), 'renew', leases.call_async(Lease.Request(
                operation='renew', lease_id=self.lease.lease_id, epoch=self.lease.epoch))))

        def poll(self):
            remaining = []
            for started, operation, future in self.receipts:
                if not future.done():
                    if self.steady()-started >= timing['rpc_timeout_s']:
                        raise RuntimeError('REPLAY_RPC_TIMEOUT:'+operation)
                    remaining.append((started, operation, future))
                    continue
                reply = future.result()
                if not (reply.ok if operation=='renew' else reply.accepted):
                    raise RuntimeError(reply.code)
            self.receipts = remaining

        def send(self, source):
            msg = MotionCommand(schema_version=2, runtime_mode='real', command_id=uuid.uuid4().hex,
                task_id=task, observation_id=self.replay_identity, profile_hash=robot.profile.digest,
                lease_id=self.lease.lease_id, epoch=self.lease.epoch, mode='trajectory_heartbeat',
                resource_groups=list(GROUPS), joint_names=list(NAMES), stamp=stamp(source), valid_for=timing['command_ttl_s'])
            self.receipts.append((self.steady(), 'submit', submit.call_async(SubmitMotion.Request(command=msg))))
            record('heartbeat', source_stamp=source, phase='sent')

        def outcome(self):
            if latest.get('result') is None:
                self.state()
            return latest.get('result')

        def finish(self):
            if self.lease is None:
                return None
            reply = call(control, ControlExecution.Request(operation='replay_stop',
                lease_id=self.lease.lease_id, epoch=self.lease.epoch))
            result = json.loads(reply.code)
            end = self.steady()+robot.profile.stop_timeout+.2
            while not result['final']:
                if self.steady() >= end:
                    raise RuntimeError('REPLAY_STOP_RESULT_TIMEOUT')
                self.wait_until(self.steady()+timing['period_s'])
                result = json.loads(call(control, ControlExecution.Request(operation='replay_result',
                    lease_id=self.lease.lease_id, epoch=self.lease.epoch)).code)
            self.lease = None
            return result

    manifest = load_library(args.library.resolve())
    port = Port()
    try:
        wait(lambda: 'state' in latest and leases.service_is_ready() and submit.service_is_ready() and control.service_is_ready(), 5.)
        timing = json.loads(call(leases, Lease.Request(operation='ready', resources=list(GROUPS))).code)
        q, v = port.state()
        port.collision_context = {n: value for n, value in q.items() if n not in NAMES}
        port.planning_revision = latest['state'][0].revision
        if args.action == 'Prepare':
            initial = dict(q)
            record('prepare_start', measured_q_rad=initial)
            reference = port.nominal_reference() if args.execution_mode == 'impedance' or any(
                max(robot.profile.limits[n][0]-initial[n], initial[n]-robot.profile.limits[n][1], 0.)
                > robot.profile.feedback_tolerances['joint_position'] for n in NAMES) else None
            plan = plan_prepare(args.library, robot, initial, args.speed, reference=reference,
                                check_collisions=not args.skip_collision_checks)
            record('prepare_reference', source=plan.start_reference_source,
                   reference_q_rad=dict(zip(NAMES, plan.points[0])))
        else:
            if manifest.get('transition_validation_passed'):
                anchor = port.nominal_reference() if args.execution_mode=='impedance' else q
                plan = plan_from_current(args.library, args.action, anchor, args.speed, args.waist_lead,
                                         args.start_tolerance, hold_s=getattr(args, 'transition_hold_s', None))
                plan.validate_profile(robot.profile)
        record('plan', path_collision_checks_enabled=not args.skip_collision_checks, execution_mode=args.execution_mode,
               tool_present=not empty_handed, route=list(getattr(plan, 'route', (args.action,))),
               action=args.action, duration_s=plan.duration, speed=plan.speed,
               profile_hash=robot.profile.digest, tool_id=plan.tool_id, waist_lead_s=plan.waist_lead_s,
               posture_reference_margin_rad=plan.reference_margin_rad)
        result = run_replay(plan, port, timing=timing)
        if args.action == 'Prepare':
            confirm_prepare_grippers(port, 'open')
            confirm_prepare_grippers(port, 'close')
        record('result', **result)
        print(json.dumps(result))
    except (Exception, KeyboardInterrupt) as exc:
        record('result', completed=False, error=str(exc) or type(exc).__name__)
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()
        log.close()


def replay_action(args, parser, *, prepared_tool=None):
    manifest = load_library(args.library.resolve())
    if args.action == 'Prepare':
        plan = load_replay(args.library, manifest['home_node'].split(':')[0], args.speed, waist_lead_s=0.)
        if not args.execute:
            print(json.dumps(dict(action='Prepare', execution_mode=args.execution_mode, empty_handed=True,
                start_source='fresh measured joints on execute; full path checked before lease',
                goal_q_rad=dict(zip(plan.names, manifest['nodes'][manifest['preparation']['goal_node']])),
                posture_reference_margin_rad=plan.reference_margin_rad,hardware_commands=False)))
            return
    elif args.execute and manifest.get('transition_validation_passed'):
        # Execution selects the route once, from the executor's current snapshot.
        plan = load_replay(args.library, manifest['home_node'].split(':')[0], args.speed, args.waist_lead)
    elif manifest.get('transition_validation_passed'):
        start = args.from_node or manifest['home_node']
        plan = plan_from_current(args.library, args.action, dict(zip(NAMES, manifest['nodes'][start])),
                                 args.speed, args.waist_lead, args.start_tolerance,
                                 hold_s=getattr(args, 'transition_hold_s', None))
    else:
        plan = load_replay(args.library, args.action, args.speed, args.waist_lead)
    if args.execute:
        if not args.output or (args.action != 'Prepare' and not args.tool_id):
            parser.error('--execute requires --output, and --tool-id except for empty-handed Prepare')
        execute(args, plan, prepared_tool=prepared_tool)
    else:
        print(json.dumps(dict(execution_mode=args.execution_mode, route=list(getattr(plan, 'route', (args.action,))), action=args.action, duration_s=plan.duration, speed=args.speed,
                              waist_lead_s=plan.waist_lead_s, posture_reference_margin_rad=plan.reference_margin_rad,
                              start_q_rad=dict(zip(plan.names, plan.points[0])),
                              end_q_rad=dict(zip(plan.names, plan.points[-1])),
                              tool_id=plan.tool_id, hardware_commands=False)))


def interactive_replay(args, parser):
    manifest = load_library(args.library.resolve())
    items = manifest.get('transfers', {}) | manifest['actions']
    state, node = 'ready', args.from_node or manifest['preparation']['goal_node']
    commands = {
        'ready': {'1': ('Push', 'pushed'), '2': ('SideScoop', 'scooped')},
        'pushed': {'': ('PushReverse', 'ready')},
        'scooped': {'3': ('Flip', 'dumped'), '': ('Home', 'ready')},
        'dumped': {'': ('Home', 'ready')},
    }
    prompts = {
        'ready': '输入 1 前推或 2 侧前铲，按 Enter 执行',
        'pushed': '前推完成，直接按 Enter 拉回',
        'scooped': '侧前铲完成，输入 3 后按 Enter 翻倒，或直接按 Enter 回到侧前铲初始位',
        'dumped': '翻倒完成，直接按 Enter 连续退回侧前铲初始位',
    }
    short_library = args.library.parent.parent/'primitive-library-1450/manifest.json'
    short = load_library(short_library.resolve()) if short_library.is_file() else None
    short_mode = args.library.resolve() == short_library.resolve()
    at_loading_pose = node == manifest['preparation']['goal_node']
    can_select_short = (short and short.get('validation_passed') and short.get('transition_validation_passed')
                        and short['paired_tool_id'] == args.tool_id == manifest['tool_id'] and at_loading_pose
                        and manifest['nodes'][node] == short['nodes'][short['preparation']['goal_node']])
    commands['short_ready'] = {'4': ('Push', 'short_pushed')}
    commands['short_pushed'] = {'': ('PushReverse', 'short_ready')}
    prompts['short_ready'] = '145 cm 铲：输入 4 前推'
    prompts['short_pushed'] = '145 cm 前推完成，按 Enter 用短铲轨迹拉回'
    if short_mode:
        if args.tool_id != manifest['tool_id']:
            raise ValueError('REPLAY_TOOL_ID_MISMATCH')
        state = 'short_ready'
    elif can_select_short:
        commands['ready']['4'] = ('Push', 'short_pushed')
        prompts['ready'] = '按已装铲具选择：149.5 cm 输入 1 前推或 2 侧前铲，145 cm 输入 4 前推'
    robot, tool_config = load_replay_robot(args.robot_config)
    checker = replay_collision_checker(robot, tool_config, manifest, args.library,
                                       skip_collision_checks=args.skip_collision_checks)
    while True:
        options = commands[state]
        prompt = prompts[state]
        push = items['Push']
        if node in (push['start_node'], push['end_node']) and node != manifest['preparation']['goal_node']:
            options = options | {'5': ('ReturnToPrepare', 'short_ready' if short_mode else 'ready')}
            prompt += '，或输入 5 持铲回到 Prepare'
        try:
            choice = input('\n等待输入（'+prompt+'，q 退出）：').strip()
        except (EOFError, KeyboardInterrupt):
            return
        if choice.lower() == 'q':
            return
        if choice not in options:
            print('当前状态不能执行该输入。')
            continue
        action, following = options[choice]
        selected = argparse.Namespace(**vars(args))
        if choice == '4' and not short_mode:
            short_mode = True
            manifest = short
            items = manifest['transfers'] | manifest['actions']
            node = manifest['preparation']['goal_node']
            checker = replay_collision_checker(robot, tool_config, manifest, short_library,
                                               skip_collision_checks=args.skip_collision_checks)
        if short_mode:
            selected.library = short_library
            selected.tool_id = manifest['tool_id']
        elif '4' in commands['ready']:
            # Returning to a long-tool start does not remount a different shovel.
            del commands['ready']['4']
            prompts['ready'] = '149.5 cm 铲：输入 1 前推或 2 侧前铲'
        selected.action, selected.from_node = action, node
        selected.transition_hold_s = 0.
        selected.output = args.output_dir/(time.strftime('%Y%m%d-%H%M%S')+'-'+
                                          selected.action+'-'+uuid.uuid4().hex[:8]+'.jsonl')
        replay_action(selected, parser, prepared_tool=(robot, tool_config, checker))
        state = following
        if action == 'ReturnToPrepare':
            node = manifest['preparation']['goal_node']
        elif action == 'Home':
            node = manifest['home_node']
        else:
            node = items[action]['end_node']


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', type=Path, required=True)
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument('--action', choices=('Push', 'SideScoop', 'Flip', 'Home', 'Prepare'))
    selection.add_argument('--interactive', action='store_true', help='Staged replay menu; 4 selects the 145 cm push when available')
    parser.add_argument('--from-node', help='Offline route preview from a certified node; default home node')
    parser.add_argument('--speed', type=float, default=1., help='0 < speed <= 1; scales certified timing')
    parser.add_argument('--waist-lead', type=float, help='Waist command lead in real seconds; default from validated library')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--execution-mode', choices=('position','impedance'), default='position',
                        help='Must match the already running backend; never switches its mode')
    parser.add_argument('--skip-collision-checks', action='store_true',
                        help='Skip replay path CAD checks for this invocation')
    parser.add_argument('--robot-config', type=Path)
    parser.add_argument('--parameters-config', type=Path)
    parser.add_argument('--gripper-config', type=Path)
    parser.add_argument('--tool-id')
    parser.add_argument('--namespace', default='bindu_snowbot')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--output-dir', type=Path, help='Interactive mode: one new JSONL log per selected action')
    parser.add_argument('--start-tolerance', type=float, default=math.radians(2),
                        help='Start-node matching tolerance in rad; default/max 2 deg')
    args = parser.parse_args(argv)
    if args.interactive:
        if not args.execute or not args.tool_id or not args.output_dir or args.output:
            parser.error('--interactive requires --execute --tool-id --output-dir; omit --output')
        return interactive_replay(args, parser)
    if args.output_dir:
        parser.error('--output-dir requires --interactive')
    return replay_action(args, parser)


if __name__ == '__main__':
    main()
