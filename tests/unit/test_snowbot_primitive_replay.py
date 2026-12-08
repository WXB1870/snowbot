"""Offline takeover and preset launch regression checks; no ROS or hardware."""
import json
import ast
import math
from pathlib import Path
from types import SimpleNamespace as S
import unittest

from snowbot_teleop.replay import NAMES, Replay, run_replay
from tools.deployment.deploy import executor_command


TIMING = dict(period_s=.02, command_ttl_s=.25, renewal_period_s=.5, rpc_timeout_s=.25)


class HeldPrepareTimingTests(unittest.TestCase):
    def test_small_spline_overshoot_is_repaired_within_joint_limit(self):
        from bindu_contracts.profile import Profile
        from bindu_contracts.resources import package_share
        from bindu_kinematics.bimanual import time_loaded_prepare
        from snowbot_teleop.replay import check_held_prepare_dynamics

        config=package_share('snowbot_bringup')/'config/robots/snowbot/model'
        profile=Profile.load(config/'snowbot_real_position.json')
        names=('arm_r_joint_2',)
        waypoints=[[-.65],[-.005],[0.],[-.3]]
        caps=[[1.],[4.5],[162.]]
        unbounded,_=time_loaded_prepare(waypoints,caps,5.)
        with self.assertRaisesRegex(ValueError,'INVALID_PREPARED_CURVE'):
            check_held_prepare_dynamics(profile,names,unbounded,caps)
        bounded,samples=time_loaded_prepare(waypoints,caps,5.,[profile.limits[names[0]]])
        check_held_prepare_dynamics(profile,names,bounded,caps)
        self.assertLessEqual(float(samples.max()),0.)
        self.assertEqual(bounded[-1][1],waypoints[-1])

    def test_five_second_curve_keeps_moving_through_intermediate_points(self):
        from bindu_contracts.profile import Profile
        from bindu_contracts.resources import package_share
        from bindu_kinematics.bimanual import time_loaded_prepare
        from snowbot_hardware.parameters import load_mode_config
        from snowbot_teleop.replay import check_held_prepare_dynamics

        config=package_share('snowbot_bringup')/'config/robots/snowbot'
        thor=load_mode_config(config/'control/teleop_thor.json','real')
        self.assertEqual(thor['held_prepare_duration'],5.)
        self.assertEqual(thor['prepare_duration'],7.5)
        profile=Profile.load(config/'model/snowbot_real_position.json')
        names=('arm_l_joint_1',)
        points=[[0.],[.3],[.8],[1.]]
        for velocity in (1.,.12):
            with self.subTest(velocity=velocity):
                caps=[[velocity],[4.5],[162.]]
                knots,_=time_loaded_prepare(points,caps,thor['held_prepare_duration'])
                check_held_prepare_dynamics(profile,names,knots,caps)
                self.assertEqual(knots[-1][0]==5.,velocity==1.)
                self.assertGreaterEqual(knots[-1][0],1./velocity)
                self.assertEqual(knots[0][2:],([0.],[0.]))
                self.assertEqual(knots[-1][2:],([0.],[0.]))
                self.assertGreater(min(knot[2][0] for knot in knots[1:-1]),0.)


class Port:
    def __init__(self):
        self.now, self.acquired_at, self.sent, self.stops = 0., None, [], 0
        self.result = None
        self.delay = 0.
        self.error = None
    def steady(self): return self.now
    def ros(self): return 100.+self.now
    def wait_until(self, due): self.now = max(self.now, due)+self.delay
    def prepare(self, plan): self.now += .147  # Bulk logs and serialization precede control.
    def acquire(self): self.acquired_at = self.now
    def renew(self): pass
    def poll(self): pass
    def send(self, source):
        if self.error: raise RuntimeError(self.error)
        self.sent.append(source)
        if len(self.sent) == 3:
            self.result = dict(completed=True, final=True, stop_confirmed=True, error=None,
                nominal_arrival_confirmed=False, measured_arrival_confirmed=True,
                measured_end_error_rad={}, details=[])
    def outcome(self): return self.result
    def finish(self):
        self.stops += 1
        return self.result or dict(completed=False, final=True, stop_confirmed=True, error=None,
            nominal_arrival_confirmed=False, measured_arrival_confirmed=False,
            measured_end_error_rad=None, details=[])


class ReplayTakeoverTests(unittest.TestCase):
    def runtime_port(self, delay=.16, error=None):
        from unittest.mock import Mock
        source=Path(__file__).resolve().parents[2]/'src/snowbot_bringup/snowbot_bringup/runtime/snowbot_primitive_replay.py'
        cls=next(n for n in ast.walk(ast.parse(source.read_text())) if isinstance(n,ast.ClassDef) and n.name=='Port')
        clock=[0.];sent=[];renewed=[]
        def reply(operation, request):
            issued=clock[0]
            if operation=='submit':sent.append((issued,request.command.stamp))
            else:renewed.append(issued)
            value=(S(accepted=not error,code=error,revision=len(sent)) if operation=='submit' else
                   S(ok=True,lease_id='lease',epoch=2,profile_hash='profile'))
            return S(done=lambda:clock[0]>=issued+delay,result=lambda:value)
        def call(client,request,timeout=.25):
            future=client.call_async(request);deadline=clock[0]+timeout
            while not future.done():
                if clock[0]>=deadline:raise RuntimeError('REPLAY_WAIT_TIMEOUT')
                clock[0]+=.005
            return future.result()
        scope=dict(timing=TIMING,task='test',robot=S(profile=S(digest='profile')),GROUPS=('arm',),NAMES=NAMES,
            stamp=lambda t:t,MotionCommand=lambda **kw:S(**kw),uuid=S(uuid4=lambda:S(hex='command')),
            Lease=S(Request=lambda **kw:S(**kw)),SubmitMotion=S(Request=lambda **kw:S(**kw)),record=Mock(),
            leases=S(call_async=lambda req:reply('renew',req)),submit=S(call_async=lambda req:reply('submit',req)),call=call)
        exec(compile(ast.Module(body=[cls],type_ignores=[]),str(source),'exec'),scope)
        p=scope['Port']();p.steady=lambda:clock[0];p.ros=lambda:100.+clock[0]
        p.wait_until=lambda due:clock.__setitem__(0,max(clock[0],due))
        p.prepare=lambda plan:None;p.acquire=lambda:None;p.lease=S(lease_id='lease',epoch=2)
        p.replay_identity='replay';p.sent=sent;p.renewed=renewed
        def outcome():
            return (dict(completed=True,final=True,stop_confirmed=True,error=None,details=[])
                    if clock[0]>=1.2 else None)
        p.outcome=outcome
        p.finish=Mock(side_effect=lambda:outcome() or dict(completed=False,final=True,stop_confirmed=True,error='CANCELED',details=[]))
        return p

    def test_slow_real_rpc_receipts_do_not_starve_the_20ms_heartbeat_or_renewal(self):
        for delay in (.16,.24):
            with self.subTest(delay=delay):
                p=self.runtime_port(delay);self.replay(p)
                self.assertGreater(len(p.sent),50);self.assertGreaterEqual(len(p.renewed),2)
                self.assertLess(max(b[0]-a[0] for a,b in zip(p.sent,p.sent[1:])),.021)
                for issued,source in p.sent:self.assertAlmostEqual(source,100.+issued)
                self.assertLessEqual(len(p.receipts),14)
                p.finish.assert_called_once()

    def test_delayed_rpc_rejection_and_missing_reply_still_finish_once(self):
        for delay,error,expected in ((.16,'COMMAND_TIMEOUT','COMMAND_TIMEOUT'),(10.,None,'REPLAY_RPC_TIMEOUT')):
            with self.subTest(expected=expected):
                p=self.runtime_port(delay,error)
                with self.assertRaisesRegex(RuntimeError,expected):self.replay(p)
                p.finish.assert_called_once()

    def replay(self, port):
        return run_replay(Replay((0., .02), ((0.,)*16, (0.,)*16), NAMES, 'tool', 'hash', 1.),
                          port, timing=TIMING)

    def test_bulk_preparation_cannot_consume_first_heartbeat_budget(self):
        port = Port()
        result = self.replay(port)
        self.assertTrue(result['completed'])
        self.assertAlmostEqual(port.acquired_at, .147)
        self.assertEqual(port.sent, [100.147, 100.167, 100.187])
        self.assertEqual(port.stops, 1)

    def test_late_client_cannot_redate_old_command_and_finishes_once(self):
        port = Port(); port.delay = .3
        with self.assertRaisesRegex(RuntimeError, 'REPLAY_STREAM_LATE'):
            self.replay(port)
        self.assertEqual(port.sent, [])
        self.assertEqual(port.stops, 1)

    def test_command_timeout_survives_invalid_lease_and_stop_failure_details(self):
        port = Port(); port.error = 'INVALID_LEASE'
        port.finish = lambda: dict(completed=False, final=True, stop_confirmed=False,
            nominal_arrival_confirmed=False, measured_arrival_confirmed=False,
            measured_end_error_rad=None, error='COMMAND_TIMEOUT;STOP_UNCONFIRMED:vendor_hold',
            details=['vendor_hold'])
        with self.assertRaises(RuntimeError) as caught:
            self.replay(port)
        result = json.loads(str(caught.exception))
        self.assertTrue(result['error'].startswith('COMMAND_TIMEOUT'))
        self.assertIn('INVALID_LEASE', result['details'])
        self.assertFalse(result['completed'] or result['stop_confirmed'])

    def test_local_cancel_cause_and_external_cancel_are_not_replaced_by_invalid_lease(self):
        for cause in ('KeyboardInterrupt', 'INVALID_LEASE'):
            port = Port(); port.error = cause
            port.finish = lambda: dict(completed=False, final=True, stop_confirmed=True,
                nominal_arrival_confirmed=False, measured_arrival_confirmed=False,
                measured_end_error_rad=None, error='CANCELED', details=[])
            with self.assertRaises(RuntimeError) as caught:
                self.replay(port)
            result = json.loads(str(caught.exception))
            self.assertEqual(result['error'], 'KeyboardInterrupt' if cause == 'KeyboardInterrupt' else 'CANCELED')
            self.assertIn('CANCELED' if cause == 'KeyboardInterrupt' else 'INVALID_LEASE', result['details'])
            self.assertTrue(result['stop_confirmed'])

    def test_current_preset_entry_passes_selected_dynamics(self):
        for mode in ('position', 'impedance'):
            command = executor_command(Path('/config'), Path('/runs'), mode, 'bindu_snowbot')
            for argument in ('trajectory_max_velocity:=1.25',
                             'trajectory_max_acceleration:=4.5', 'trajectory_max_jerk:=259.2'):
                self.assertIn(argument, command)


class GripperOnlyTests(unittest.TestCase):
    def setUp(self):
        from bindu_contracts.profile import Profile
        from snowbot_hardware.parameters import load_mode_config
        from snowbot_hardware.gripper import GripperController, SIDES, GROUPS, JOINTS
        root = Path(__file__).resolve().parents[2]
        cfg = root/'src/snowbot_bringup/config/robots/snowbot'
        self.profile = Profile.load(cfg/'model/snowbot_real_position.json')
        config = load_mode_config(cfg/'devices/grippers.json', 'real')
        self.clock, self.sent, self.goals = 10., [], {}
        self.q = {JOINTS[s]: config['grippers'][s]['closed'] for s in SIDES}
        self.health = dict(sample=1, operation_enabled_mask=0xfffff)
        def send(side, position, hold, sequence):
            self.sent.append((side, position, hold))
            self.goals[side] = position
        self.core = GripperController(self.profile, config, send, lambda:self.health,
            lambda:self.clock, lambda:True, enabled=True, steady=lambda:self.clock,
            require_driver_ack=False)
        self.observe()
        receiver = S(node_namespace='/', node_name='servo_node', topic_type='std_msgs/msg/Float64MultiArray')
        graph = S(get_subscriptions_info_by_topic=lambda topic:[receiver])
        self.node = S(grippers=S(core=self.core, topics={s:s+'_cmd' for s in SIDES}),
                      snowbot_devices=S(health=S(progress=10.), graph=graph, receivers={'head':'/servo_node'}),
                      now=lambda:self.clock)
        source = root/'src/snowbot_hardware/snowbot_hardware/gripper_node.py'
        tree = ast.parse(source.read_text())
        runner = next(n for n in tree.body if getattr(n, 'name', '') == 'run_gripper_open')
        ns = dict(time=S(monotonic=lambda:self.clock), GROUPS=GROUPS, JOINTS=JOINTS, SIDES=SIDES)
        exec(compile(ast.Module(body=[runner], type_ignores=[]), str(source), 'exec'), ns)
        run_open = ns['run_gripper_open']
        self.run_open = lambda spin:run_open(self.node, spin, lambda:self.clock)
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SnowbotGrippers')
        idle = next(n for n in cls.body if getattr(n, 'name', '') == 'arms_idle')
        from snowbot_hardware.parameters import TARGET_FEEDBACK_MAX_AGE_S
        ns = dict(math=math, __package__='snowbot_hardware', TARGET_FEEDBACK_MAX_AGE_S=TARGET_FEEDBACK_MAX_AGE_S)
        exec(compile(ast.Module(body=[idle], type_ignores=[]), str(source), 'exec'), ns)
        self.arms_idle = ns['arms_idle']

    def observe(self):
        self.core.observe(self.q, dict.fromkeys(self.q, 0.), dict(left=0., right=0.), self.clock)

    def step(self, track=True):
        from snowbot_hardware.gripper import JOINTS
        self.clock += .01
        self.health['sample'] += 1
        if track:
            self.q.update({JOINTS[s]:q for s,q in self.goals.items()})
        self.observe()
        self.core.tick()

    def test_open_confirms_measured_endpoints_and_releases_without_closing(self):
        measured = self.run_open(self.step)
        self.assertEqual(measured, {s:self.core.cfg['grippers'][s]['open'] for s in ('left', 'right')})
        self.assertFalse(self.core.lease_id)
        self.assertTrue(all(c['state'] != 'STOPPING' for c in self.core.channels.values()))
        self.assertTrue(all(q == self.core.cfg['grippers'][s]['open'] for s,q,hold in self.sent))

    def test_manual_endpoint_timeout_does_not_report_success(self):
        with self.assertRaisesRegex(RuntimeError, 'MANUAL_ENDPOINT_STOPPED'):
            self.run_open(lambda:self.step(track=False))
        self.assertFalse(self.core.lease_id)

    def start_both_with_cached_feedback(self):
        from snowbot_hardware.session import SessionHealth
        from snowbot_hardware.gripper import GROUPS
        session = SessionHealth(lambda:self.clock, lambda:self.clock)
        def sample():
            ns = round(self.clock*1e9)-1000
            msg = S(header=S(stamp=S(sec=ns//10**9,nanosec=ns%10**9)), boot_id=1,
                    pdo_sample=self.health['sample'], pdo_age=0., wkc=67, expected_wkc=67,
                    valid_mask=0, status=[])
            session.observe(msg)
        def health():
            session.require_observation(self.core.cfg['feedback_max_age'])
            session.require_gripper_freshness()
            return self.health
        sample()
        self.core.health = health
        self.core.lease('acquire', 'test', tuple(GROUPS.values()))
        for i,(op,side) in enumerate((('authorize_direct',''),('open','left'),('open','right'))):
            self.core.command(op,side,self.core.lease_id,self.core.epoch,i,self.clock,.2)
        return sample

    def test_delayed_fingers_stop_on_new_sample_without_restarting_motion(self):
        sample = self.start_both_with_cached_feedback()
        self.clock += .061903
        self.core.tick()
        self.assertEqual([entry[2] for entry in self.sent], [False]*4)
        self.clock += .025
        self.core.tick()
        self.assertFalse(self.core.fault)
        self.assertFalse(self.core.lease_id)
        self.assertEqual(len(self.sent),4)
        self.assertTrue(all(c['code']=='WAITING_FOR_HOLD_FEEDBACK' for c in self.core.channels.values()))
        self.clock += .005
        self.health['sample'] += 1
        self.q.update(arm_l_joint_8=.11,arm_r_joint_8=-.12)
        sample()
        self.observe()
        self.core.tick()
        self.assertEqual(self.sent[4:],[('left',.11,True),('right',-.12,True)])
        self.assertTrue(all(c['state']=='STOPPING' for c in self.core.channels.values()))
        for _ in range(15):
            self.clock += .01
            self.health['sample'] += 1
            sample()
            self.observe()
            self.core.tick()
        self.assertEqual(len(self.sent),6)
        self.assertTrue(all(c['state']=='CANCELED' for c in self.core.channels.values()))
        self.assertFalse(self.core.fault)

    def test_missing_finger_feedback_escalates_without_publishing_a_hold(self):
        self.start_both_with_cached_feedback()
        self.clock += .085
        self.core.tick()
        self.clock += .085
        self.core.tick()
        self.assertFalse(self.core.fault)
        self.assertEqual(len(self.sent),2)
        self.clock += .031
        self.core.tick()
        self.assertIn('GRIPPER_STOP_UNCONFIRMED',self.core.fault)
        self.assertEqual(len(self.sent),2)
        self.assertTrue(all(c['state']=='FAULT' for c in self.core.channels.values()))

    def test_unsettled_delayed_stop_keeps_original_deadline(self):
        sample = self.start_both_with_cached_feedback()
        self.clock += .084
        self.core.tick()
        until = self.core.channels['left']['steady_deadline']
        while self.clock < until:
            self.clock += .011
            self.health['sample'] += 1
            sample()
            self.core.observe(self.q,dict.fromkeys(self.q,.2),dict(left=0.,right=0.),self.clock)
            self.core.tick()
        self.assertIn('HOLD_TIMEOUT',self.core.fault)
        self.assertEqual(len(self.sent),4)

    def test_cancel_releases_lease_and_confirms_gripper_stop(self):
        first = [True]
        def spin():
            if first:
                first.pop()
                raise KeyboardInterrupt()
            self.step()
        with self.assertRaises(KeyboardInterrupt):
            self.run_open(spin)
        self.assertFalse(self.core.lease_id)
        self.assertFalse(any(c['state'] == 'STOPPING' for c in self.core.channels.values()))

    def test_stale_feedback_cannot_be_reported_as_open(self):
        def spin():
            self.clock += .01
            self.core.tick()
        with self.assertRaisesRegex(RuntimeError, 'GRIPPER_STOP_UNCONFIRMED'):
            self.run_open(spin)
        self.assertFalse(self.core.lease_id)
        first = self.core.first_stop_failure
        self.assertIn('STALE', first['reason'])
        self.assertTrue(any(ch['previous_state'] == 'MOVING' for ch in first['channels'].values()))
        self.core.fail('SECONDARY_FAULT')
        self.assertIs(self.core.first_stop_failure, first)

    def test_gripper_only_requires_valid_stationary_arms_without_arm_lease(self):
        from snowbot_hardware.session import CONTROL_NAMES, CONTROL_MASK
        velocities = dict.fromkeys(CONTROL_NAMES, 0.)
        obs = S(valid_mask=CONTROL_MASK)
        engine = S(stop_fault='', lease_id='', active=None, stopping=None)
        devices = S(health=S(require_observation=lambda max_age:obs),
                    io=S(last_feedback=S(joint_velocities=velocities)))
        runtime = S(node=S(engine=engine, gripper_only=True, profile=self.profile), devices=devices)
        self.assertTrue(self.arms_idle(runtime))
        velocities[CONTROL_NAMES[0]] = self.profile.feedback_tolerances['joint_velocity']*2
        self.assertFalse(self.arms_idle(runtime))
        velocities[CONTROL_NAMES[0]] = 0.
        obs.valid_mask = 0
        self.assertFalse(self.arms_idle(runtime))
        obs.valid_mask = CONTROL_MASK
        engine.active = object()
        self.assertFalse(self.arms_idle(runtime))


if __name__ == '__main__':
    unittest.main()
