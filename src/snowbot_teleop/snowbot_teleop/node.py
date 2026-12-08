"""PICO coordinator over shared position operations or legacy demo actuators.

Use the existing mode/tool Actions and shared execution lease. All motion and
actuator handoffs wait for fresh stop feedback; stale completions cannot rearm.
"""
import json
import math
import os
import time
import uuid
from snowbot_hardware.parameters import parameters_for
from copy import copy
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.task import Future
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger, SetBool
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from bindu_contracts.teleoperation import VRFrame, load_tool_config
from snowbot_teleop.control import (
    FOLLOW_PAUSE_CODES, FLIP_STAGES, PICO_MAPPING, PicoControl, PicoFeedback, recoverable_motion_failure,
    temporary_capture_refusal,
)
from snowbot_teleop.hard_contact import BaseRetreat, LIFT_RETRIED, RETRACTING, lift_retry_nonce
from bindu_kinematics.bimanual_worker import BimanualWorker
from bindu_interfaces.msg import VRInput, ExecutionState, MotionCommand, TeleopModeState, RecorderHealth, RuntimeEvent
from bindu_execution.interpolation import Curve, State
from bindu_interfaces.srv import Lease, SubmitMotion, ControlExecution, PicoContext, ResetToolReference
from bindu_interfaces.action import SelectTeleopMode, TeleopSession
from bindu_runtime.common import RuntimeNode, seconds, stamp, spin, joints_at_rest
from bindu_runtime.stop_evidence import stop_feedback_matches, sampled_nominal_reference


class Superseded(RuntimeError):
    pass


def prepare_start_tolerance(profile,cfg):
    """Bound snapshot drift independently of the final arrival tolerance."""
    value=float(cfg.get('prepare_start_tolerance_rad',.0001))
    if not math.isfinite(value) or not 0<value<=profile.feedback_tolerances['joint_position']:
        raise RuntimeError('PICO_PREPARE_START_TOLERANCE_INVALID')
    return value


def prepare_reference(profile,names,measured):
    """Keep explicit A references legal without rewriting measured feedback."""
    result=dict(measured)
    tolerance=profile.feedback_tolerances['joint_position']
    for n in names:
        q=measured[n];lo,hi=profile.limits[n]
        if not math.isfinite(q) or not lo-tolerance<=q<=hi+tolerance:
            raise RuntimeError('PREPARE_START_JOINT_LIMIT:'+n)
        result[n]=min(hi,max(lo,q))
    return result


class PicoNode(RuntimeNode):
    def __init__(self):
        super().__init__('pico_control', allow_hardware=True, default_mode='simulation')
        self.declare_parameter('recording_enabled',True,descriptor=ParameterDescriptor(read_only=True))
        self.recording_enabled=self.get_parameter('recording_enabled').value
        share=Path(get_package_share_directory('snowbot_bringup'))
        self.declare_parameter('pico_config',str(share/'config/examples/snowbot/pico_snowbot_sim.json'),descriptor=ParameterDescriptor(read_only=True))
        self.declare_parameter('tool_config',str(share/'config/examples/snowbot/bimanual_snowbot_shovel.json'),descriptor=ParameterDescriptor(read_only=True))
        self.declare_parameter('model_root',str(Path(get_package_share_directory('snowbot_description'))/'urdf'),descriptor=ParameterDescriptor(read_only=True))
        self.declare_parameter('device_backend','kinematic',descriptor=ParameterDescriptor(read_only=True))
        if 'position_protocol' in self._parameter_overrides:
            raise ValueError('SNOWBOT_POSITION_PROTOCOL_REMOVED: session_v3 is fixed; remove position_protocol')
        self.execution_mode=self.declare_parameter('execution_mode','position',descriptor=ParameterDescriptor(read_only=True)).value
        self.declare_parameter('gripper_config','',descriptor=ParameterDescriptor(read_only=True))
        self.declare_parameter('base_config','',descriptor=ParameterDescriptor(read_only=True))
        self.declare_parameter('command_enabled',False,descriptor=ParameterDescriptor(read_only=True))
        from snowbot_hardware.parameters import apply_deployment_ground_clearance, load_parameters, apply_tool_timing, load_mode_config, require_dual_axial_grasp
        self.runtime_parameters=load_parameters(self.declare_parameter('parameters_config','',descriptor=ParameterDescriptor(read_only=True)).value or None)
        self.base = None
        self.base_retreat = None
        self.lift_retrying = False
        self.dump_ground = None
        if self.get_parameter('base_config').value:
            from bindu_runtime.teleop_base import TeleopBase
            pico = self.runtime_parameters['pico']
            self.base = TeleopBase(self, self.get_parameter('base_config').value,
                                  self.get_parameter('command_enabled').value,
                                  pair_max_skew_s=pico['pair_max_skew_s'])
        self.cfg=load_mode_config(self.get_parameter('pico_config').value,self.runtime_mode)
        self.position_contract=self.declare_parameter('position_contract',False,descriptor=ParameterDescriptor(read_only=True)).value
        if self.cfg.get('schema_version') != (2 if self.position_contract else 1):
            raise ValueError('PICO_CONFIG_SCHEMA')
        if self.cfg.get('mapping')!=PICO_MAPPING:
            raise ValueError('PICO_CONFIG_RUNTIME_MODE_MISMATCH')
        from bindu_runtime.teleop_deployment import execution_backend, TARGET_STREAM_LIMIT_DEFAULTS, target_stream_limits
        self.backend=execution_backend(self.runtime_mode,self.get_parameter('device_backend').value,self.execution_mode)
        if self.position_contract and not self.simulation:
            self.trajectory_limits=target_stream_limits({
                key:self.declare_parameter(key,default,descriptor=ParameterDescriptor(read_only=True)).value
                for key,default in TARGET_STREAM_LIMIT_DEFAULTS.items()})
        if not self.position_contract and self.backend!='kinematic':
            raise ValueError('PICO_ACTUATOR_BACKEND_UNAVAILABLE:'+self.backend)
        self.tool_cfg=load_tool_config(self.get_parameter('tool_config').value)
        if self.position_contract:
            require_dual_axial_grasp(self.tool_cfg)
            self.tool_cfg = apply_deployment_ground_clearance(self, self.tool_cfg)
            self.tool_cfg=apply_tool_timing(self.tool_cfg,self.runtime_parameters)
        self.automatic_close_grippers=self.cfg.get('automatic_close_grippers',False)
        if type(self.automatic_close_grippers) is not bool or (self.automatic_close_grippers and not self.position_contract):
            raise ValueError('PICO_AUTO_CLOSE_CONFIG')
        policy=self.tool_cfg.get('measured_grasp_policy','enforce')
        if policy not in ('enforce','unheld_test'):
            raise ValueError('PICO_MEASURED_GRASP_POLICY')
        self.unheld_test=policy=='unheld_test'
        confirmation=(self.cfg.get('tool_grasp_confirmation') if self.position_contract else
                      self.tool_cfg.get('tool_grasp_confirmation','calibrated'))
        if confirmation not in ('calibrated','operator'):
            raise ValueError('PICO_TOOL_GRASP_CONFIRMATION_CONFIG')
        self.operator_grasp=confirmation=='operator'
        self.operator_grasp_positions={}
        if self.operator_grasp and not self.unheld_test and not self.position_contract:
            raise ValueError('PICO_OPERATOR_GRASP_REQUIRES_MEASURED_REFERENCE')
        if (not self.tool_cfg.get('right_axial_grasp') or self.tool_cfg.get('collision_scope')!='configured_tool_geometry' or
                not self.position_contract and not self.tool_cfg.get('demo',{}).get('initial_positions_rad')):
            raise ValueError('PICO_REQUIRES_AXIAL_SHOVEL_CONFIG')
        self.tool_cfg['urdf']=str(Path(self.get_parameter('model_root').value)/self.tool_cfg['urdf'])
        self.groups=tuple(self.tool_cfg['resource_groups'])+(() if self.position_contract else
            tuple(self.cfg['grippers'][s]['group'] for s in ('left','right')))
        if len(set(self.groups))!=len(self.groups) or any(g not in self.profile.groups for g in self.groups):
            raise ValueError('PICO_RESOURCE_LAYOUT')
        self.names=tuple(n for g in self.groups for n in self.profile.groups[g])
        for side in (() if self.position_contract else ('left','right')):
            item=self.cfg['grippers'][side]
            if tuple(self.profile.groups[item['group']])!=(item['joint'],):raise ValueError('PICO_GRIPPER_LAYOUT')
            targets=[item[k] for k in ('open','closed','virtual')]
            if (any(type(q) not in (float,int) or not math.isfinite(q) or
                    not self.profile.limits[item['joint']][0]<=q<=self.profile.limits[item['joint']][1] for q in targets)
                    or len(set(targets))!=3):raise ValueError('PICO_GRIPPER_TARGETS')
        initial_load=self.cfg.get('initial_load_state','unknown')
        if initial_load not in ('unknown','empty') or (initial_load!='unknown' and not (self.simulation and self.position_contract)):
            raise ValueError('PICO_STARTUP_LOAD_MUST_BE_UNKNOWN')
        if not self.simulation and self.cfg.get('device_initial_positions_rad'):
            raise ValueError('REAL_REQUIRES_MEASURED_INITIAL_STATE')
        self.declare_parameter('simulation_demo',False)
        self.simulation_demo=self.get_parameter('simulation_demo').value
        if type(self.simulation_demo) is not bool or (self.simulation_demo and
                (not self.simulation or self.backend!='kinematic' or self.position_contract)):
            raise ValueError('PICO_DEMO_REQUIRES_KINEMATIC_SIMULATION')
        if self.simulation_demo:
            from bindu_teleoperation.simulation_fixture import short_rod_config
            self.tool_cfg=short_rod_config(self.tool_cfg)
        self.prepare_positions=(self.cfg.get('prepare_positions_rad') if self.position_contract else
            (self.cfg.get('simulation_demo_prepare_positions_rad',
            self.tool_cfg['demo']['initial_positions_rad']) if self.simulation_demo else
            self.tool_cfg['demo']['initial_positions_rad']))
        self.primitive_library = None
        if self.position_contract and self.cfg.get('primitive_library'):
            from bindu_contracts.resources import resource_file
            from snowbot_teleop.replay import replay_graph, NAMES
            self.primitive_library = resource_file(self.cfg['primitive_library'])
            library, _, _ = replay_graph(self.primitive_library, 1., None, 0.)
            self.prepare_positions = (self.cfg.get('prepare_positions_rad') or
                dict(zip(NAMES, library['nodes'][library['home_node']])))
        prepare_names=[n for g in self.tool_cfg['resource_groups'] for n in self.profile.groups[g]]
        if self.prepare_positions is not None and (not set(prepare_names)<=set(self.prepare_positions) or any(
                not math.isfinite(self.prepare_positions[n]) or
                not self.profile.limits[n][0]<=self.prepare_positions[n]<=self.profile.limits[n][1]
                for n in prepare_names)):
            raise ValueError('PICO_PREPARE_PRESET_INVALID')
        if not 0 < float(self.cfg['prepare_duration']) <= 60:
            raise ValueError('PICO_PREPARE_DURATION_INVALID')
        self.held_prepare_duration=float(self.cfg.get('held_prepare_duration',self.cfg['prepare_duration']))
        if not 0 < self.held_prepare_duration <= 60:
            raise ValueError('PICO_HELD_PREPARE_DURATION_INVALID')
        self.prepare_position_tolerance=float(self.cfg.get('prepare_position_tolerance_rad',.002))
        if not math.isfinite(self.prepare_position_tolerance) or self.prepare_position_tolerance<=0:
            raise ValueError('PICO_PREPARE_TOLERANCE_INVALID')
        self.prepare_limit_max=float(self.cfg.get('prepare_limit_recovery_max_rad',0.))
        if (not math.isfinite(self.prepare_limit_max) or
                not 0<=self.prepare_limit_max<=self.prepare_position_tolerance):
            raise ValueError('PICO_PREPARE_LIMIT_RECOVERY_CONFIG')
        if self.simulation:
            self.prepare_limit_max=0.
        self.control=PicoControl(initial_load=initial_load,simulation_demo=self.simulation_demo,
                                 max_age=self.tool_cfg['feedback_max_age'],guided_loading=self.position_contract,
                                 dual_modes=self.position_contract,direct_grippers=self.position_contract,
                                 initial_mode=self.cfg.get('initial_teleop_mode','independent_arms'),
                                 pose_jump_translation_m=self.cfg.get('pose_jump_translation_m',.35),
                                 pose_jump_rotation_rad=self.cfg.get('pose_jump_rotation_rad',1.2),
                                 settings=self.runtime_parameters['pico'])
        self.control.ground_recovery_enabled=bool(self.position_contract and self.tool_cfg.get('ground_recovery'))
        self.ground_recovery_plan=None
        self.ground_recovery_observation=None
        validation_cfg=dict(self.tool_cfg,worker_timeout=self.runtime_parameters['pico']['validation_worker_timeout_s'])
        self.flip_paths=None
        self.flip_pool=None
        self.flip_prewarm_requested=False
        self.flip_prewarm_future=None
        self.flip_stream=None
        from .compute import configured_command
        self.compute_command=configured_command(self.simulation)
        self.flip_identity=None
        if (self.position_contract and not self.unheld_test and
                self.tool_cfg.get('grasp_reference_source')=='measured_axial' and
                self.tool_cfg.get('vr_ground_limit',{}).get('tool_id')=='g099-curved' and
                self.cfg.get('compact_flip')):
            from bindu_contracts.resources import resource_file
            self.flip_settings=str(resource_file(self.cfg['compact_flip']))
            self.dump_recipe=json.loads(Path(self.flip_settings).read_text())
            self.control.flip_enabled=True
            self.control.early_flip_prepare=self.execution_mode=='impedance'
        recovery=self.cfg.get('prepare_collision_recovery')
        if recovery is not None:
            if not self.position_contract:
                raise ValueError('PICO_PREPARE_RECOVERY_REQUIRES_POSITION_CONTRACT')
            from bindu_kinematics.tool_geometry import InitialSelfCollisionRecovery
            validation_cfg['prepare_collision_recovery']=InitialSelfCollisionRecovery(recovery).config
            self.control.collision_return_enabled=True
        validation_cfg['prepare_limit_recovery_max_rad']=self.prepare_limit_max
        validation_cfg['prepare_reference_max_offset_rad']=self.prepare_position_tolerance
        self.validation_cfg=validation_cfg
        self.validator=self.make_validator()
        self.validation_result=None
        self.prepare_recovery=None
        self.prepare_limit_reference=None
        self.prepare_limit_start=None
        self.frames={};self.state=self.mode=None;self.handoff_complete=False
        self.tool_goal=None;self.tool_result=None;self.tool_phase='inactive'
        self.lease=None;self.pending_intent=None;self.running=None
        self.waiters=set();self.stop_request=None;self.confirmed_stop=None;self.release_until=0.;self.recording=None;self.record_future=None
        self.tool_request=None
        self.last_status=0.;self.last_phase=None
        self.last_prepare_check=None
        self.last_context_at=self.control.context_at
        self.projection_timings=[]
        self.projection_source=None
        self.last_pair_at=None
        self.last_tick_at=None
        self.motion_limit=None;self.motion_limit_stamp=0.
        self.position_ops = None
        self.head = None
        if self.position_contract and self.cfg.get('head_control', False):
            from .head import TeleopHead
            self.head = TeleopHead(self)
        if self.position_contract:
            from .position import PositionOperations
            self.position_ops = PositionOperations(self, self.get_parameter('gripper_config').value)
        self.independent_grippers=bool(self.position_ops and
            self.position_ops.config.get('independent_trigger_control',False))
        self.control.independent_grippers=self.independent_grippers
        self.control.continuous_axial=self.position_contract
        self.leases=self.create_client(Lease,'execution/lease')
        self.submit=self.create_client(SubmitMotion,'execution/submit')
        self.stop_client=self.create_client(ControlExecution,'execution/control')
        self.prepare_hold_client=(self.create_client(Trigger,'execution/held_reference')
                                  if self.position_contract and not self.simulation else None)
        self.ready_client=self.create_client(Trigger,'teleop/tool_ready')
        self.grasp_reference_reset_client=self.create_client(ResetToolReference,'teleop/tool_reference_reset')
        self.tool_recover_client=self.create_client(ResetToolReference,'teleop/tool_recover')
        self.arms_ready_client=self.create_client(Trigger,'teleop/arms_ready') if self.position_contract else None
        self.record_client=self.create_client(SetBool,'recorder/capture') if self.recording_enabled else None
        self.modes=ActionClient(self,SelectTeleopMode,'teleop/select_mode')
        self.tools=ActionClient(self,TeleopSession,'teleop/tool_session')
        self.projected=self.create_publisher(VRInput,'teleop/vr/input',10)
        self.gripper_projected=(self.create_publisher(VRInput,'teleop/vr/gripper_input',10)
                                if self.independent_grippers else None)
        self.display=self.create_publisher(String,'teleop/pico/state',10)
        self.operator_state=self.create_publisher(String,'teleop/state',10)
        self.create_subscription(VRInput,'teleop/vr/raw',self.on_frame,10)
        self.create_subscription(ExecutionState,'execution/state',self.on_state,10)
        self.create_subscription(RuntimeEvent,'events',self.on_motion_event,20)
        if self.recording_enabled:
            self.create_subscription(RecorderHealth,'recorder/health',self.on_recording,5)
        self.create_subscription(TeleopModeState,'teleop/mode_state',self.on_mode,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(PicoContext,'teleop/pico/context',self.on_context)
        self.create_timer(.005,self.tick)

    def on_state(self,msg):
        self.state=msg if self.matches_mode(msg) and msg.profile_hash==self.profile.digest else None

    def on_recording(self,msg):
        if self.matches_mode(msg) and msg.run_id==self.run_id and 0<=self.now()-seconds(msg.stamp)<.75:
            self.recording=msg.capture_enabled

    def on_mode(self,msg):
        self.mode=msg if self.matches_mode(msg) and msg.profile_hash==self.profile.digest else None

    def reading(self):
        s=self.state
        if s and ((self.lease is not None and s.instance_id!=self.lease[1]) or
                (self.tool_request is not None and (s.instance_id!=self.tool_request['instance_id'] or
                    s.lease_active and s.lease_epoch!=self.tool_request['epoch']))):
            raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
        if s is not None and s.stop_failures:
            raise RuntimeError('PICO_STOP_UNCONFIRMED:'+s.code)
        if s is not None and not 0<=self.now()-seconds(s.feedback_stamp)<=self.tool_cfg['feedback_max_age']:
            raise RuntimeError('PICO_FEEDBACK_STALE')
        if (s is None or s.profile_hash!=self.profile.digest or s.device_backend!=self.backend or s.simulated != self.simulation or
                len(s.joints.name)!=len(s.joints.position) or len(set(s.joints.name))!=len(s.joints.name) or
                not all(math.isfinite(q) for q in s.joints.position)):
            raise RuntimeError('PICO_FEEDBACK_UNAVAILABLE')
        measured=dict(zip(s.joints.name,s.joints.position))
        if not set(self.profile.limits)<=set(measured):raise RuntimeError('PICO_FEEDBACK_LAYOUT')
        return s,measured

    def feedback(self, *, for_recovery=False):
        try:
            s,q=self.reading()
            gripper_readings=None
            if self.position_ops and getattr(self,'independent_grippers',False):
                gripper_readings={side:self.position_ops.reading(side,for_arms=True) for side in ('left','right')}
            modes=list(self.position_ops.modes(require_stationary=self.control.phase!='following',readings=gripper_readings)) if self.position_ops else []
            for side in (() if self.position_ops else ('left','right')):
                cfg=self.cfg['grippers'][side];value=q[cfg['joint']]
                modes.append(next((m for m in ('closed','open','virtual') if abs(value-cfg[m])<.003),'unknown'))
            stopped=((self.handoff_complete or not s.lease_active) and s.state not in ('RUNNING','STOPPING') and not s.reference.name and
                     (not self.position_ops or self.position_ops.stopped(gripper_readings)))
            if self.base and self.base.writable and self.base.cfg['require_feedback']:
                clock = time.monotonic()
                if not self.base.core.healthy(self.now(), clock):
                    raise RuntimeError('BASE_FEEDBACK_UNAVAILABLE')
                stopped = stopped and self.base.core.stopped(self.now(), clock)
            if self.head and self.head.writable:
                stopped = stopped and self.head.stopped()
            # A new executor's idle display cannot erase an outstanding stop.
            if self.stop_request is not None:
                if self.stop_request['failed'] or time.monotonic()>=self.stop_request['deadline']:
                    raise RuntimeError('PICO_STOP_UNCONFIRMED')
                stopped=False
            pause_confirmed = stopped and s.state=='CANCELED' and s.code=='PAUSE_CONFIRMED'
            measured_rest = stopped and joints_at_rest(s.joints,self.names,self.profile.feedback_tolerances.get('joint_velocity',.01))
            recovery_ready = (for_recovery and stopped and joints_at_rest(s.joints,self.names,
                              parameters_for(self,'pico')['recovery_velocity_tolerance_rad_s']))
            idle_pause_scope=()
            if (s.state=='CANCELED' and s.code=='PAUSE_CONFIRMED' and not s.reference.name and
                    not s.lease_active and self.handoff_complete and self.stop_request is None and
                    self.tool_request is None and self.tool_goal is None and self.lease is None):
                idle_pause_scope=(s.instance_id,s.lease_epoch)
            return PicoFeedback(seconds(s.feedback_stamp),measured_rest,tuple(modes),
                                pause_confirmed=pause_confirmed,recovery_ready=recovery_ready,
                                idle_pause_scope=idle_pause_scope)
        except RuntimeError as exc:
            return PicoFeedback(0.,False,healthy=False,fault=str(exc))

    def on_context(self,req,reply):
        self.control.update_feedback(self.feedback(),self.now())
        try:
            expected=(self.control.source+':'+self.instance_id) if self.control.source else None
            if req.source_id!=expected:raise ValueError('PICO_COORDINATOR_SOURCE_CHANGED')
            self.control.context(self.control.source,req.expected_generation,req.load_state,req.external_support,self.now())
            reply.success,reply.code=True,'OPERATOR_DECLARATION_ACCEPTED_NOT_SENSOR_PROOF'
            self.event('PICO_CONTEXT',json.dumps(self.control.snapshot()))
        except ValueError as exc:reply.success,reply.code=False,str(exc)
        reply.generation=self.control.generation
        return reply

    def on_motion_event(self,msg):
        if (msg.run_id!=self.run_id or msg.runtime_mode!=self.runtime_mode or
                msg.component!='execution' and msg.task_id!='pico_'+self.instance_id):return
        if msg.component=='execution':
            owned = (msg.task_id=='pico_'+self.instance_id or
                getattr(msg,'command_id','').startswith(self.instance_id+'_')) or (not msg.task_id and
                (self.tool_request is not None or self.lease is not None or self.control.fault_active))
            if not owned:return
            if msg.state=='STOP_CHECK':
                try:detail=json.loads(msg.code)
                except (ValueError,TypeError):return
                if not isinstance(detail,dict):return
                self.stop_diagnostic=detail
                observed=detail.get('observed') or {}
                if (isinstance(observed,dict) and type(observed.get('session_reason')) is int and
                        observed['session_reason']>=3):
                    code='SNOWBOT_SESSION_STOPPED:'+str(observed['session_reason'])
                    if self.control.record_fault(code,seconds(msg.stamp),device=True):
                        self.control.lock(code,self.now())
            elif (msg.state in ('STOPPING','FAILED','DEVICE_FEEDBACK_DETAIL','DEVICE_COMMAND_DETAIL') and
                    msg.code not in ('CANCELED','OK','SHUTDOWN')):
                if self.control.record_fault(msg.code,seconds(msg.stamp)):
                    self.control.lock(msg.code,self.now())
            return
        if msg.state in ('BIMANUAL_CAPTURED','BIMANUAL_ENDED'):
            self.motion_limit=None
        elif msg.state=='BIMANUAL_QP_RESULT':
            try:
                value=json.loads(msg.code)
                self.motion_limit=value.get('geometry_step')
                self.motion_limit_stamp=seconds(msg.stamp)
            except (ValueError,TypeError):pass

    def on_frame(self,msg):
        if not self.matches_mode(msg) or msg.side not in ('left','right'):return
        if self.control.superseded_input(msg.source_id, msg.seq):
            return
        self.frames[msg.side]=msg
        if set(self.frames)!= {'left','right'}:return
        a,b=self.frames['left'],self.frames['right']
        if a.source_id!=b.source_id or a.seq!=b.seq:return
        now=self.now()
        received_monotonic=time.monotonic()
        previous_monotonic=getattr(self,'last_pair_monotonic',None)
        monotonic_gap=None if previous_monotonic is None else received_monotonic-previous_monotonic
        warning_s = self.runtime_parameters['diagnostics']['input_gap_warning_s']
        if self.last_pair_at is not None and (now-self.last_pair_at>warning_s or
                monotonic_gap is not None and monotonic_gap>warning_s):
            self.event('PICO_INPUT_DELIVERY_GAP',json.dumps(dict(
                interval_s=now-self.last_pair_at,interval_clock='ros_callback',
                monotonic_interval_s=monotonic_gap,
                input_age_s=now-seconds(a.stamp),source_stamp_s=seconds(a.stamp),
                source_id=a.source_id,seq=a.seq)))
        self.last_pair_at=now
        self.last_pair_monotonic=received_monotonic
        pair=tuple(VRFrame(m.source_id,m.seq,seconds(m.stamp),m.side,tuple(m.pose),m.grip,m.trigger,
                          m.init,m.stop,m.valid,m.clutch_seq,m.mapping,m.buttons,tuple(int(v) for v in m.button_edges),m.virtual_grip,
                          tuple(m.stick),head_pose=tuple(getattr(m,'head_pose',())),
                          head_stamp=seconds(m.head_stamp) if getattr(m,'head_pose',()) else 0.,
                          head_age_s=getattr(m,'head_age_s',0.),head_source_id=getattr(m,'head_source_id',''),
                          head_seq=int(getattr(m,'head_seq',0)))
                   for m in (a,b))
        if self.control.expired_pair(pair, now):
            return
        if self.base:
            self.base.ingest(pair, now)
        self.control.update_feedback(self.feedback(),self.now())
        previous=(self.control.source,self.control.seq)
        previous_frames=self.control.frames
        previous_reason=self.control.reason
        previous_jump=self.control.last_pose_jump
        self.control.ingest(*pair,self.now())
        if self.control.last_pose_jump is not previous_jump:
            self.event('PICO_POSE_JUMP',json.dumps(self.control.last_pose_jump))
        if self.control.last_prepare_check is not self.last_prepare_check:
            self.last_prepare_check=self.control.last_prepare_check
            self.event('PICO_PREPARE_CHECK',json.dumps(self.last_prepare_check))
        if self.control.reason=='PICO_PAIR_INVALID' and previous_reason!=self.control.reason:
            self.event('PICO_PAIR_DIAGNOSTIC',json.dumps(dict(now=self.now(),frames=[
                dict(stamp=f.stamp,seq=f.seq,side=f.side,source=f.source_id,mapping=f.mapping,
                     valid=f.valid,init=f.init,grip=f.grip,trigger=f.trigger,buttons=f.buttons,
                     edges=f.button_edges,clutch_seq=f.clutch_seq) for f in pair])))
        if self.control.reason=='PICO_TIME_REVERSED' and previous_reason!=self.control.reason:
            self.event('PICO_TIME_DIAGNOSTIC',json.dumps(dict(
                now=self.now(),source=a.source_id,previous_seq=previous[1],input_seq=a.seq,
                frames=[dict(side=new.side,previous_stamp=old.stamp,input_stamp=new.stamp,
                             interval_s=new.stamp-old.stamp)
                        for old,new in zip(previous_frames,pair)])))
        if self.control.source!=a.source_id or self.control.seq!=a.seq or previous==(a.source_id,a.seq):return
        if self.head:
            self.head.core.ingest(*pair, now, time.monotonic())
        allowed=(self.control.phase in ('engaging','following') or
                 self.control.phase=='lift_overload' and getattr(self,'lift_retrying',False)) and self.now()>=self.release_until
        publish_started=time.monotonic()
        for i,m in enumerate((a,b)):
            hand_allowed=allowed and (self.control.teleop_mode!='independent_arms' or self.control.squeeze_released[i])
            projected=VRInput(stamp=m.stamp,source_id=m.source_id+':'+self.instance_id,runtime_mode=m.runtime_mode,
                seq=m.seq,side=m.side,pose=m.pose,grip=m.grip if hand_allowed else 0.,trigger=m.trigger if getattr(self,'independent_grippers',False) or not self.position_contract else 0.,
                init=False,stop=self.control.phase in ('locked','idle_stop_check') or not self.handoff_complete,valid=m.valid,clutch_seq=m.clutch_seq,
                mapping=PICO_MAPPING,buttons=0 if self.position_contract else m.buttons,
                button_edges=([0]*6+[int(v) for v in m.button_edges[6:8]] if getattr(self,'independent_grippers',False) else
                              [0]*8 if self.position_contract else m.button_edges),
                virtual_grip=self.control.virtual,stick=m.stick,
                head_pose=getattr(m,'head_pose',()),head_stamp=getattr(m,'head_stamp',m.stamp),
                head_age_s=getattr(m,'head_age_s',0.),head_seq=int(getattr(m,'head_seq',0)),
                head_source_id=(m.head_source_id+':'+self.instance_id
                    if getattr(m,'head_source_id','')==m.source_id else getattr(m,'head_source_id','')))
            if allowed and i==1:
                right_publish=time.monotonic()
            self.projected.publish(projected)
            if self.independent_grippers:
                # Ordinary arm handoff must not erase independent trigger edges.
                # Keep the arm stream fenced and all global gripper stops intact.
                gripper_frame=copy(projected)
                gripper_frame.stop=(m.stop or self.control.phase in ('checking','locked','idle_stop_check','flipping','flip_wait','contact_retracting','lift_overload') or
                    self.control.reason=='FLIP_RELEASED' and self.control.pending is not None or
                    self.control.fault_active or bool(self.control.stop_failure or self.control.recovery_required))
                self.gripper_projected.publish(gripper_frame)
        self.projected_publish_s=time.monotonic()-publish_started
        if self.projection_timings and (not allowed or self.projection_source!=projected.source_id):
            self.flush_projection_timings()
        if allowed:
            self.projection_source=projected.source_id
            self.projection_timings.append((a.seq,max(pair[0].stamp,pair[1].stamp),
                                            now,received_monotonic,publish_started,right_publish))
            if len(self.projection_timings)>=16:
                self.flush_projection_timings()

    def flush_projection_timings(self):
        self.event('PICO_PROJECTION_TIMING',json.dumps(dict(source_id=self.projection_source,
            fields=['seq','source_ros','pair_ready_ros','pair_ready_monotonic',
                    'publish_loop_started_monotonic','right_publish_monotonic'],pairs=self.projection_timings)))
        self.projection_timings.clear()

    async def pause(self):
        future=Future(executor=self.executor);self.waiters.add(future)
        try:await future
        finally:self.waiters.discard(future)

    def current(self,intent):
        if not self.control.pending or self.control.pending.token!=intent.token:
            raise Superseded('PICO_OPERATION_SUPERSEDED')
        self.control.tick(self.now())
        if not self.control.pending or self.control.pending.token!=intent.token:raise Superseded('PICO_OPERATION_SUPERSEDED')

    async def wait(self,future,timeout=None):
        if timeout is None: timeout=parameters_for(self,'pico')['rpc_timeout_s']
        started=time.monotonic();end=started+timeout;outcome='exception'
        try:
            while not future.done():
                if time.monotonic()>end:
                    outcome='timeout'
                    raise RuntimeError('PICO_RPC_TIMEOUT')
                await self.pause()
            result=future.result();outcome='completed'
            return result
        finally:
            self.event('PICO_RPC_TIMING',json.dumps(dict(elapsed_s=time.monotonic()-started,
                timeout_s=timeout,outcome=outcome)))

    def begin_stop_wait(self,instance_id,epoch,lease_active):
        if self.stop_request is not None:
            self.stop_unconfirmed(self.stop_request,'PREVIOUS_REQUEST_UNCONFIRMED')
        self.confirmed_stop=None
        self.stop_diagnostic=None
        self.stop_request=dict(instance_id=instance_id,epoch=epoch,lease_active=lease_active,
            requested=self.now(),deadline=time.monotonic()+getattr(getattr(self,'profile',None),'stop_timeout',5.)+parameters_for(self,'pico')['stop_wait_margin_s'],failed=False)
        self.handoff_complete=False
        return self.stop_request

    def stop_unconfirmed(self,request,reason):
        # A delayed coroutine must not fail/clear a newer request or goal.
        if request is self.stop_request and request['failed']:
            raise RuntimeError('PICO_STOP_UNCONFIRMED:'+request.get('failure_reason','PREVIOUS_REQUEST_UNCONFIRMED'))
        self.control.record_fault('PICO_STOP_UNCONFIRMED:'+reason,self.now(),
                                  kind='request' if reason=='REQUEST_NOT_CURRENT' else 'stop')
        if request is self.stop_request and not request['failed']:
            request['failed']=True
            request['failure_reason']=reason
            s=self.state
            self.event('PICO_STOP_UNCONFIRMED',json.dumps(dict(
                reason=reason,requested_instance_id=request['instance_id'],expected_epoch=request['epoch'],
                expected_lease_active=request['lease_active'],requested_at=request['requested'],
                deadline_monotonic=request['deadline'],
                observed_instance_id=s.instance_id if s else None,
                observed_epoch=s.lease_epoch if s else None,state=s.state if s else None,
                code=s.code if s else None)))
        raise RuntimeError('PICO_STOP_UNCONFIRMED:'+reason)

    async def stopped(self,request,*,clear=True,lease=None):
        if request is not self.stop_request:
            self.stop_unconfirmed(request,'REQUEST_NOT_CURRENT')
        if request['failed']:
            raise RuntimeError('PICO_STOP_UNCONFIRMED:'+request.get('failure_reason','PREVIOUS_REQUEST_UNCONFIRMED'))
        next_renewal=0.
        while time.monotonic()<request['deadline']:
            if request is not self.stop_request:
                self.stop_unconfirmed(request,'REQUEST_NOT_CURRENT')
            if request['failed']:
                raise RuntimeError('PICO_STOP_UNCONFIRMED:'+request.get('failure_reason','PREVIOUS_REQUEST_UNCONFIRMED'))
            if lease is not None and time.monotonic()>=next_renewal:
                next_renewal=time.monotonic()+parameters_for(self,'pico')['stop_renewal_period_s']
                reply=await self.wait(self.leases.call_async(Lease.Request(operation='renew',
                    lease_id=lease.lease_id,epoch=lease.epoch)),
                    min(parameters_for(self,'pico')['renewal_timeout_s'],max(0.,request['deadline']-time.monotonic())))
                if not (reply.ok and reply.lease_id==lease.lease_id and
                        reply.epoch==lease.epoch and reply.profile_hash==self.profile.digest):
                    self.stop_unconfirmed(request,'LEASE_RENEW_REJECTED:'+reply.code)
            s=self.state
            if s and (s.stop_failures or 'EMERGENCY_STOP' in s.code or s.code=='STOP_FEEDBACK_TIMEOUT'):
                self.stop_unconfirmed(request,'EXECUTION_STOP_FAILED')
            try:s,_=self.reading()
            except RuntimeError:
                await self.pause();continue
            if (stop_feedback_matches(s,instance_id=request['instance_id'],epoch=request['epoch'],
                    lease_active=request['lease_active'],profile_hash=self.profile.digest,
                    simulated=self.simulation,requested=request['requested'],now=self.now(),
                    max_age=self.tool_cfg['feedback_max_age'],position_pause=True,
                    at_rest=lambda joints:joints_at_rest(joints,self.names,self.profile.feedback_tolerances.get('joint_velocity',.01))) and
                    (not self.position_ops or self.position_ops.stopped())):
                if clear:
                    self.confirmed_stop=dict(request)
                    self.stop_request=None
                    if not request['lease_active']:
                        self.handoff_complete=True
                return
            await self.pause()
        self.stop_unconfirmed(request,'DEADLINE_EXPIRED')

    async def cancel_tool(self):
        if self.stop_request is not None:
            return await self.stopped(self.stop_request)
        if self.lease is not None:
            await self.release_lease()
        goal,result=self.tool_goal,self.tool_result
        context=self.tool_request
        if context is None:
            s=self.state
            request=self.begin_stop_wait(s.instance_id if s and goal is None else '',
                                         s.lease_epoch if s else -1,False)
        else:
            context['canceling']=True
            request=self.begin_stop_wait(context['instance_id'],context['epoch']+1,False)
        try:
            if goal is None and context is not None:
                # A timed-out send_goal can still be accepted later. Settle
                # that exact request and cancel its handle; idle is no proof.
                future=context['future']
                handle=await self.wait(future,max(0.,request['deadline']-time.monotonic()))
                if self.tool_request is not context:self.stop_unconfirmed(request,'TOOL_REQUEST_CHANGED')
                if handle.accepted:
                    goal=self.tool_goal=handle
                    result=self.tool_result=handle.get_result_async()
                else:
                    # An explicitly rejected Action never acquired a lease.
                    request['epoch']=context['epoch']-1
            if goal is not None:
                await self.wait(goal.cancel_goal_async(),min(2.,max(0.,request['deadline']-time.monotonic())))
                if result is None:self.stop_unconfirmed(request,'TOOL_RESULT_MISSING')
                ended=await self.wait(result,min(7.,max(0.,request['deadline']-time.monotonic())))
                code=ended.result.code
                if 'STOP_UNCONFIRMED' in code:
                    self.stop_unconfirmed(request,'TOOL_STOP_UNCONFIRMED')
                prefix='BIMANUAL_LEASE_NOT_ACQUIRED:'
                if code.startswith(prefix):
                    try:proof=json.loads(code[len(prefix):])
                    except (ValueError,TypeError):
                        self.stop_unconfirmed(request,'TOOL_NO_GRANT_EVIDENCE_INVALID')
                    if (context is None or not isinstance(proof,dict) or
                            proof.get('instance_id')!=context['instance_id'] or
                            proof.get('profile_hash')!=self.profile.digest or
                            type(proof.get('epoch')) is not int or proof['epoch']!=context['epoch']-1):
                        self.stop_unconfirmed(request,'TOOL_NO_GRANT_EVIDENCE_MISMATCH')
                    request['epoch']=proof['epoch']
                if (self.tool_goal is not goal or self.tool_result is not result or
                        self.tool_request is not context):
                    self.stop_unconfirmed(request,'TOOL_GOAL_CHANGED')
            await self.stopped(request)
        except Exception as exc:
            if str(exc).startswith('PICO_STOP_UNCONFIRMED:'):raise
            self.stop_unconfirmed(request,type(exc).__name__+':'+str(exc))
        self.tool_goal=self.tool_result=None;self.tool_phase='inactive'
        self.tool_request=None

    async def wait_operation_rest(self,intent):
        """Use the existing stop deadline to check all writable resources at rest."""
        request=self.confirmed_stop
        while True:
            self.current(intent)
            s=self.state
            if (not request or request is not self.confirmed_stop or s is None or s.lease_active or
                    (s.instance_id,s.lease_epoch)!=(request['instance_id'],request['epoch'])):
                raise RuntimeError('PICO_STOP_UNCONFIRMED:OPERATION_SCOPE_CHANGED')
            if time.monotonic()>=request['deadline']:
                raise RuntimeError('PICO_STOP_UNCONFIRMED:OPERATION_REST')
            now=self.now()
            self.control.update_feedback(self.feedback(),now)
            if self.control.rest(now):return
            await self.pause()

    async def release_lease(self):
        if self.lease is None:return
        if self.stop_request is not None:
            return await self.stopped(self.stop_request)
        ownership=self.lease
        lease,instance_id=ownership
        pending_grant=hasattr(lease,'done')
        request=self.begin_stop_wait(instance_id,-1 if pending_grant else lease.epoch,True)
        try:
            if pending_grant:
                lease=await self.wait(lease,max(0.,request['deadline']-time.monotonic()))
                if self.lease is not ownership:self.stop_unconfirmed(request,'LEASE_REQUEST_CHANGED')
                if lease.profile_hash!=self.profile.digest:self.stop_unconfirmed(request,'PROFILE_MISMATCH')
                request['epoch']=lease.epoch
                if not lease.ok:
                    if lease.lease_id:self.stop_unconfirmed(request,'LEASE_NOT_OWNED')
                    request['lease_active']=False
                    await self.stopped(request)
                    self.lease=None
                    return
            reply=await self.wait(self.stop_client.call_async(ControlExecution.Request(operation='hold',
                lease_id=lease.lease_id,epoch=lease.epoch)),min(2.,max(0.,request['deadline']-time.monotonic())))
            if reply.ok:await self.stopped(request,clear=False,lease=lease)
            elif reply.code!='INVALID_LEASE':self.stop_unconfirmed(request,reply.code)
            # Keep one original deadline across hold and release. INVALID_LEASE
            # only permits checking the already-revoked next epoch below.
            request.update(epoch=lease.epoch+1,lease_active=False,requested=self.now())
            reply=await self.wait(self.leases.call_async(Lease.Request(operation='release',lease_id=lease.lease_id,epoch=lease.epoch)),
                min(2.,max(0.,request['deadline']-time.monotonic())))
            if not reply.ok and not (reply.code=='INVALID_LEASE' and not reply.lease_id and
                    reply.epoch==lease.epoch+1 and reply.profile_hash==self.profile.digest):
                self.stop_unconfirmed(request,reply.code)
            await self.stopped(request)
        except Exception as exc:
            if str(exc).startswith('PICO_STOP_UNCONFIRMED:'):raise
            self.stop_unconfirmed(request,type(exc).__name__+':'+str(exc))
        if self.lease is ownership:self.lease=None

    async def prepare_hold_reference(self,intent,*,lease=None,previous=None,allow_feedback_fault=False,require_rest=True):
        """Authenticate the PAUSE identity, normally with measured rest."""
        self.current(intent)
        if not self.prepare_hold_client or self.stop_request is not None:
            raise RuntimeError('PREPARE_LIMIT_RECOVERY_HOLD_REQUIRED')
        reply=await self.wait(self.prepare_hold_client.call_async(Trigger.Request()))
        self.current(intent)
        if not reply.success:raise RuntimeError(reply.message)
        try:
            data=json.loads(reply.message);s,q=self.reading()
            stopped_state=(s.state in ('READY','CANCELED','SUCCEEDED') or
                allow_feedback_fault and s.state=='FAILED' and s.code=='DEVICE_FEEDBACK_ERROR')
            if (s.stop_failures or not stopped_state or
                    s.lease_active is not (lease is not None) or
                    data['instance_id']!=s.instance_id or data['profile_hash']!=self.profile.digest or
                    data['lease_id']!=(lease.lease_id if lease else '') or
                    data['epoch']!=(lease.epoch if lease else s.lease_epoch) or
                    data['revision']!=s.revision or
                    not 0<=self.now()-data['stamp']<=self.tool_cfg['feedback_max_age'] or
                    set(data['positions'])!=set(self.names) or
                    any(type(data[k]) is not int or data[k]<=0 for k in ('boot_id','session','sequence')) or
                    (require_rest and not joints_at_rest(s.joints,self.names,
                        parameters_for(self,'execution')['held_reference_velocity_tolerance_rad_s']))):
                raise ValueError('identity')
            if previous is not None and any(data[k]!=previous[k] for k in
                    ('instance_id','profile_hash','boot_id','session','sequence','positions')):
                raise ValueError('hold changed')
            if any(not math.isfinite(v) or not self.profile.limits[n][0]<=v<=self.profile.limits[n][1]
                   for n,v in data['positions'].items()):raise ValueError('limits')
        except (KeyError,TypeError,ValueError) as exc:
            raise RuntimeError('PREPARE_LIMIT_RECOVERY_HOLD_CHANGED') from exc
        return data

    async def wait_flip_start(self,intent):
        self.current(intent)
        self.control.reason='FLIP_WAIT_REST'
        deadline=time.monotonic()+self.profile.stop_timeout
        tolerance=parameters_for(self,'execution')['held_reference_velocity_tolerance_rad_s']
        while not (self.feedback().stopped and joints_at_rest(self.state.joints,self.names,tolerance)):
            if time.monotonic()>=deadline:
                raise RuntimeError('FLIP_START_NOT_SETTLED')
            await self.pause()
            self.current(intent)


    async def prepare_primitive(self, intent):
        """A return from a certified held-tool node, using the same transition graph."""
        from snowbot_teleop.replay import plan_from_current, replay_follow_limits
        self.current(intent)
        state, measured = self.reading()
        if not joints_at_rest(state.joints, self.names, parameters_for(self, 'execution')['prepare_start_velocity_tolerance_rad_s']):
            raise RuntimeError('PREPARE_REQUIRES_STATIONARY_START')
        anchor=measured
        if getattr(self,'execution_mode','position')=='impedance':
            self.primitive_nominal_hold=await self.prepare_hold_reference(intent)
            anchor=self.primitive_nominal_hold['positions']
            limits=replay_follow_limits(self.tool_cfg,'impedance')
            if any(abs(measured[n]-anchor[n])>limits[n] for n in self.names):
                raise RuntimeError('REPLAY_TRACKING_ERROR')
        try:
            plan = plan_from_current(self.primitive_library, 'Home', anchor)
        except RuntimeError as exc:
            if str(exc).startswith('REPLAY_UNKNOWN_START'):
                # A validates a dynamic return when no certified node matches.
                return False
            raise
        self.prepare_limit_reference=self.prepare_limit_start=self.prepare_recovery=None
        self.event('PICO_PRIMITIVE_HOME', json.dumps(dict(
            route=list(plan.route), duration_s=plan.duration)))
        await self.move(intent, dict(zip(plan.names, plan.points[-1])), plan.duration, replay=plan)
        return True

    def check_prepare_validator(self):
        if self.validator.failure:
            raise RuntimeError('PICO_PREPARE_VALIDATOR_FAILED:'+self.validator.failure)

    async def wait_prepare_validator(self,intent,timeout):
        self.current(intent)
        if self.validator.failure and intent.operation=='prepare':
            try:
                self.validator.close()
                self.validator=self.make_validator()
            except (RuntimeError,OSError) as exc:
                raise RuntimeError('PICO_PREPARE_VALIDATOR_FAILED:'+str(exc)) from exc
            self.validation_result=None
        deadline=time.monotonic()+timeout
        while True:
            self.current(intent)
            self.check_prepare_validator()
            if self.validator.ready and not self.validator.busy:return deadline
            if time.monotonic()>=deadline:raise RuntimeError('PICO_PREPARE_VALIDATOR_TIMEOUT')
            await self.pause()

    async def prepare_held_tool(self,intent,flip_return=None):
        """Plan a synchronized return from the authenticated stopped hold."""
        from snowbot_teleop.replay import check_held_prepare_dynamics

        if self.prepare_positions is None or not self.feedback().stopped:
            raise RuntimeError('PREPARE_HELD_REQUIRES_PRESET_AND_STOP')
        hold=await self.prepare_hold_reference(intent)
        _,measured=self.reading()
        anchor=hold['positions']
        timeout=parameters_for(self,'pico')['validation_worker_timeout_s']
        deadline=await self.wait_prepare_validator(intent,timeout)
        self.validation_result=None
        caps=[[min(getattr(self.profile,getter)(name),self.trajectory_limits['trajectory_max_'+field])
               for name in self.names] for getter,field in (
                   ('speed','velocity'),('acceleration','acceleration'),('jerk','jerk'))]
        routes=[[]]
        if (flip_return is not None and flip_return.names==self.names and
                max(abs(anchor[n]-q) for n,q in zip(self.names,flip_return.points[0]))
                <= self.prepare_position_tolerance):
            routes=[]
            for duration in (.75*flip_return.duration,flip_return.duration):
                count=max(1,math.ceil(duration/.25))
                routes.append([list(flip_return.sample(duration*k/count)) for k in range(1,count+1)])
        target=dict(positions=[self.prepare_positions[n] for n in self.names],
                    routes=routes,caps=caps,duration=self.held_prepare_duration)
        self.validator.reset_grasp_reference()
        if not self.validator.submit('plan_loaded_prepare',intent.token,measured,target,
                reference=[anchor[n] for n in self.names],dt=self.prepare_position_tolerance):
            raise RuntimeError('PICO_PREPARE_VALIDATOR_BUSY')
        knots=await self.held_prepare_validation(intent,deadline)
        check_held_prepare_dynamics(self.profile,self.names,knots,caps)
        await self.prepare_hold_reference(intent,previous=hold)
        self.check_held_prepare_start(measured)
        self.event('PICO_HELD_PREPARE_TRAJECTORY',json.dumps(dict(
            requested_duration_s=self.held_prepare_duration,duration_s=knots[-1][0])))
        return hold,measured,knots

    async def held_prepare_validation(self,intent,deadline):
        self.check_prepare_validator()
        while self.validation_result is None:
            self.current(intent)
            self.check_prepare_validator()
            if time.monotonic()>=deadline:raise RuntimeError('PICO_HELD_PREPARE_VALIDATION_TIMEOUT')
            await self.pause()
        kind,token,value=self.validation_result
        self.validation_result=None
        if token!=intent.token or kind!='result':raise RuntimeError(str(value))
        return value

    def check_held_prepare_start(self,measured):
        _,current=self.reading()
        tolerance=prepare_start_tolerance(self.profile,self.cfg)
        if any(abs(current[n]-value)>tolerance for n,value in measured.items()):
            raise RuntimeError('PREPARE_STATE_CHANGED')

    async def execute_held_prepare(self,intent,hold,measured,knots):
        self.check_prepare_validator()
        timing=parameters_for(self,'replay')
        identifier=uuid.uuid4().hex
        task='pico_held_prepare_'+identifier
        execution_instance=hold['instance_id']
        points=[]
        for t,q,v,a in knots:
            sec,nanosec=divmod(round(t*1e9),1000000000)
            points.append(JointTrajectoryPoint(positions=list(q),velocities=list(v),accelerations=list(a),
                time_from_start=Duration(sec=sec,nanosec=nanosec)))
        mode='prepared_trajectory'+('_impedance' if self.execution_mode=='impedance' else '')
        layout=dict(schema_version=2,runtime_mode=self.runtime_mode,task_id=task,
                    profile_hash=self.profile.digest,resource_groups=list(self.groups),
                    joint_names=list(self.names),valid_for=timing['command_ttl_s'])
        prepared=MotionCommand(**layout,mode=mode,command_id=identifier,observation_id=execution_instance,
            expected_revision=hold['revision'],stamp=stamp(self.now()),points=points)
        response=await self.wait(self.submit.call_async(SubmitMotion.Request(command=prepared)),
                                 parameters_for(self,'pico')['validation_worker_timeout_s'])
        self.current(intent)
        if not response.accepted:raise RuntimeError(response.code)
        try:
            deadline=time.monotonic()+parameters_for(self,'pico')['motion_completion_grace_s']
            while True:
                self.current(intent)
                future=self.leases.call_async(Lease.Request(operation='acquire_replay',owner=task,
                                                            resources=list(self.groups)))
                self.lease=(future,execution_instance)
                lease=await self.wait(future)
                if lease.ok:
                    self.lease=(lease,execution_instance)
                    break
                if lease.lease_id or lease.profile_hash!=self.profile.digest:
                    raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
                self.lease=None
                if not lease.code.startswith('WAIT_REST') or time.monotonic()>=deadline:
                    raise RuntimeError(lease.code)
                await self.pause()
            if lease.profile_hash!=self.profile.digest:raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
            while (self.state.instance_id!=execution_instance or not self.state.lease_active
                   or self.state.lease_epoch!=lease.epoch):
                self.current(intent)
                if time.monotonic()>=deadline:raise RuntimeError('PICO_LEASE_FEEDBACK_TIMEOUT')
                await self.pause()
            await self.prepare_hold_reference(intent,lease=lease,previous=hold)
            await self.reset_grasp_reference(intent)
            self.check_held_prepare_start(measured)
            self.current(intent)
            await self.stream_held_prepare(intent,layout,identifier,execution_instance,lease,knots[-1][0],timing)
        finally:
            await self.release_lease()

    async def stream_held_prepare(self,intent,layout,identifier,instance,lease,duration,timing):
        started=time.monotonic()
        deadline=started+duration+timing['start_lead_s']+parameters_for(self,'pico')['motion_completion_grace_s']
        next_send=next_renew=next_check=started
        last_check=started
        check_pending=False
        send=renew=None
        sent_at=renewed_at=started
        while time.monotonic()<deadline:
            self.current(intent)
            state,measured=self.reading()
            now=time.monotonic()
            if state.instance_id!=instance:
                raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
            if state.lease_epoch==lease.epoch+1 and not state.lease_active:
                reply=await self.wait(self.stop_client.call_async(ControlExecution.Request(operation='replay_result',
                    lease_id=lease.lease_id,epoch=lease.epoch)))
                if not reply.ok:raise RuntimeError(reply.code)
                result=json.loads(reply.code)
                if not result['final']:
                    await self.pause()
                    continue
                if not result['stop_confirmed']:
                    raise RuntimeError('PICO_STOP_UNCONFIRMED:HELD_PREPARE_RESULT')
                if not (result['completed'] and result['measured_arrival_confirmed']):
                    raise RuntimeError(result.get('error') or 'PREPARE_HELD_ARRIVAL_UNCONFIRMED')
                self.check_prepare_validator()
                if check_pending:await self.held_prepare_validation(intent,now+self.tool_cfg['feedback_max_age'])
                _,measured=self.reading()
                if not self.validator.submit('check_loaded_prepare_feedback',intent.token,measured):
                    raise RuntimeError('PICO_PREPARE_VALIDATOR_BUSY')
                await self.held_prepare_validation(intent,now+self.tool_cfg['feedback_max_age'])
                return
            if not state.lease_active or state.lease_epoch!=lease.epoch:
                raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
            self.check_prepare_validator()
            if check_pending and self.validation_result is not None:
                await self.held_prepare_validation(intent,now)
                check_pending=False
                last_check=now
            if now-last_check>=self.tool_cfg['feedback_max_age']:
                raise RuntimeError('PICO_HELD_PREPARE_FEEDBACK_UNCONFIRMED')
            if not check_pending and now>=next_check:
                if not self.validator.submit('check_loaded_prepare_feedback',intent.token,measured):
                    raise RuntimeError('PICO_PREPARE_VALIDATOR_BUSY')
                check_pending=True
                next_check=now+.04
            if send is not None and send.done():
                if not send.result().accepted and send.result().code not in ('STOPPING','INVALID_LEASE'):
                    raise RuntimeError(send.result().code)
                send=None
            elif send is not None and now-sent_at>=timing['rpc_timeout_s']:
                raise RuntimeError('PREPARE_HELD_HEARTBEAT_TIMEOUT')
            if renew is not None and renew.done():
                if not renew.result().ok and renew.result().code not in ('STOPPING','INVALID_LEASE'):
                    raise RuntimeError(renew.result().code)
                renew=None
            elif renew is not None and now-renewed_at>=timing['rpc_timeout_s']:
                raise RuntimeError('PREPARE_HELD_RENEW_TIMEOUT')
            if state.state!='STOPPING':
                if send is None and now>=next_send:
                    command=MotionCommand(**layout,mode='trajectory_heartbeat',command_id=uuid.uuid4().hex,
                        observation_id=identifier,lease_id=lease.lease_id,epoch=lease.epoch,stamp=stamp(self.now()))
                    send=self.submit.call_async(SubmitMotion.Request(command=command))
                    sent_at=now
                    next_send=now+timing['period_s']
                if renew is None and now>=next_renew:
                    renew=self.leases.call_async(Lease.Request(operation='renew',lease_id=lease.lease_id,epoch=lease.epoch))
                    renewed_at=now
                    next_renew=now+timing['renewal_period_s']
            await self.pause()
        raise RuntimeError('PICO_HELD_PREPARE_TIMEOUT')

    async def reset_grasp_reference(self,intent):
        self.current(intent)
        request=ResetToolReference.Request(execution_instance_id=self.state.instance_id,epoch=self.state.lease_epoch)
        deadline=time.monotonic()+parameters_for(self,'pico')['rpc_timeout_s']
        while True:
            self.current(intent)
            reply=await self.wait(self.grasp_reference_reset_client.call_async(request),max(0.,deadline-time.monotonic()))
            self.current(intent)
            if reply.ok:return
            if reply.code!='BIMANUAL_REFERENCE_STATE_PENDING':raise RuntimeError(reply.code)
            if time.monotonic()>=deadline:raise RuntimeError('PICO_RPC_TIMEOUT')
            await self.pause()

    async def ground_request(self,intent,operation,measured,reference):
        self.validation_result=None
        if not self.validator.submit(operation,intent.token,measured,reference=reference):
            raise RuntimeError('GROUND_RECOVERY_WORKER_BUSY')
        deadline=time.monotonic()+parameters_for(self,'pico')['validation_worker_timeout_s']
        while self.validation_result is None:
            self.current(intent)
            if time.monotonic()>deadline:raise RuntimeError('GROUND_RECOVERY_WORKER_TIMEOUT')
            await self.pause()
        kind,token,value=self.validation_result
        self.validation_result=None
        if token!=intent.token or kind!='result':
            self.event('GROUND_RECOVERY_DIAGNOSTIC',json.dumps(dict(token=token,detail=self.validator.diagnostic)))
            raise RuntimeError(str(value))
        return value

    async def ground_recovery(self,intent):
        # B's stop/ownership recheck is reused; no driver recovery or enable is requested.
        self.ground_recovery_observation=None
        await self.recover(intent)
        held=await self.prepare_hold_reference(intent)
        _,measured=self.reading()
        plan=await self.ground_request(intent,'ground_recovery_path',measured,
                                      [held['positions'][n] for n in self.names])
        plan.update(hold=held,next_monitor=0.)
        self.ground_recovery_plan=plan
        self.ground_recovery_observation=plan['initial']
        self.event('GROUND_RECOVERY_PLANNED',json.dumps(plan))
        try:
            await self.move(intent,dict(zip(self.names,plan['positions'])),plan['duration_s'])
            while not self.monitor_ground_recovery(intent):
                self.current(intent)
                await self.pause()
            _,measured=self.reading()
            # The final read is measured and made only after the normal stop/lease release.
            status=await self.ground_request(intent,'ground_recovery_status',measured,plan['positions'])
            status['lifted_m']=status['height_m']-plan['initial']['height_m']
            self.accept_ground_observation(status)
            self.event('GROUND_RECOVERY_STEP_COMPLETE',json.dumps(status))
        finally:self.ground_recovery_plan=None

    def make_validator(self, grasp_checkpoint=None):
        options=dict(preload_path_checks=True, grasp_checkpoint=grasp_checkpoint)
        if self.compute_command:
            from .compute import RemoteBimanualWorker
            return RemoteBimanualWorker(self.compute_command, self.validation_cfg, self.profile, **options)
        return BimanualWorker(self.validation_cfg,self.profile,**options)

    async def remote_compact_flip(self, intent, feedback):
        from queue import Empty
        from .compute import flip_stream

        if self.flip_stream is None:
            self.flip_stream=flip_stream(self.compute_command,self.tool_cfg,self.profile,self.flip_settings,self.names)
            ready=False
        else:
            ready=True
        stream=self.flip_stream
        deadline=time.monotonic()+parameters_for(self,'pico')['validation_worker_timeout_s']
        try:
            if ready:
                stream.requests.put_nowait((intent.token,feedback))
            while True:
                self.current(intent)
                if time.monotonic()>=deadline:
                    raise RuntimeError('FLIP_PLANNER_TIMEOUT')
                try:
                    kind,token,value=stream.results.get_nowait()
                except Empty:
                    await self.pause()
                    continue
                if kind=='fatal':
                    raise RuntimeError('FLIP_PLANNER_REMOTE:'+value)
                if kind=='ready':
                    stream.requests.put_nowait((intent.token,feedback))
                    continue
                if token!=intent.token:
                    raise RuntimeError('FLIP_PLANNER_REMOTE_TOKEN')
                if kind=='error':
                    raise RuntimeError(value)
                return value
        except BaseException:
            # A second press always starts a new stream after cancellation or failure.
            self.flip_stream=None
            stream.close()
            raise

    def flip_planner(self):
        from concurrent.futures import ProcessPoolExecutor
        from multiprocessing import get_context
        from snowbot_teleop.compact_flip import geometry

        if self.flip_pool is None:
            self.flip_pool=ProcessPoolExecutor(max_workers=1,mp_context=get_context('spawn'),
                initializer=geometry,initargs=(self.flip_settings,self.tool_cfg['urdf']))
        return self.flip_pool

    def poll_flip_prewarm(self, healthy):
        if self.flip_prewarm_future is not None and self.flip_prewarm_future.done():
            error=self.flip_prewarm_future.exception()
            self.flip_prewarm_future=None
            if error is not None:
                self.get_logger().warning('Flip planner prewarm failed: '+str(error))
            return
        if self.flip_prewarm_requested or not (healthy and self.validator.ready and self.control.flip_enabled):
            return
        self.flip_prewarm_requested=True
        if self.flip_pool is None:
            try:
                # Spawn the worker and run its initializer without supplying a robot pose.
                self.flip_prewarm_future=self.flip_planner().submit(time.monotonic)
            except (OSError, RuntimeError) as exc:
                self.get_logger().warning('Flip planner prewarm could not start: '+str(exc))

    async def local_compact_flip(self,intent,feedback):
        from concurrent.futures.process import BrokenProcessPool
        from snowbot_teleop.compact_flip import plan_flip

        pool=self.flip_planner()
        future=None
        try:
            future=pool.submit(plan_flip,self.flip_settings,self.tool_cfg,self.profile,feedback,self.names)
            deadline=time.monotonic()+parameters_for(self,'pico')['validation_worker_timeout_s']
            while not future.done():
                self.current(intent)
                if time.monotonic()>=deadline:raise RuntimeError('FLIP_PLANNER_TIMEOUT')
                await self.pause()
            return future.result()
        except BrokenProcessPool:
            # Rebuild lazily on a new X press after the operator sees the rejection.
            self.flip_pool=None
            pool.shutdown(wait=False,cancel_futures=True)
            raise
        finally:
            if future is not None and not future.done():future.cancel()

    async def plan_compact_flip(self,intent,feedback):
        from snowbot_teleop.replay import Replay
        compute = self.remote_compact_flip if self.compute_command else self.local_compact_flip
        times,points=await compute(intent,feedback)
        flip=Replay(tuple(times),tuple(map(tuple,points)),self.names,'g099-curved','',1.)
        returned=Replay(tuple(flip.duration-t for t in reversed(flip.times)),
                        flip.points[::-1],self.names,flip.tool_id,'',1.)
        self.flip_paths={FLIP_STAGES[0]:flip,FLIP_STAGES[1]:returned}

    def accept_ground_observation(self,value):
        initial=self.ground_recovery_plan['initial'];cfg=self.tool_cfg['ground_recovery']
        if (value['relative_position_error_m']>initial['relative_position_error_m']+cfg['relative_position_margin_m'] or
                value['relative_rotation_error_rad']>initial['relative_rotation_error_rad']+cfg['relative_rotation_margin_rad'] or
                value['height_m']<initial['height_m']-cfg['relative_position_margin_m']):
            raise RuntimeError('GROUND_RECOVERY_GEOMETRY_WORSENED')
        self.ground_recovery_observation=value

    def monitor_ground_recovery(self,intent,state=None,measured=None,lease=None):
        plan=self.ground_recovery_plan;now=time.monotonic()
        if self.validator.busy or self.validation_result is not None:
            if now-self.validator.submitted>self.tool_cfg['feedback_max_age']:
                raise RuntimeError('GROUND_RECOVERY_MONITOR_TIMEOUT')
            if self.validation_result is not None:
                kind,token,value=self.validation_result
                if token!=intent.token or kind!='result':raise RuntimeError(str(value))
                self.accept_ground_observation(value)
                self.validation_result=None
            else:return False
        if state is not None and now>=plan['next_monitor']:
            # Before the first target, the authenticated PAUSE is the reference.
            reference=[plan['hold']['positions'][n] for n in self.names]
            if 'stream_started' in plan:
                sample=sampled_nominal_reference(state,self.names,lease.epoch,self.now(),self.tool_cfg['feedback_max_age'],
                    wait_until=plan['stream_started']+self.tool_cfg['feedback_max_age'],steady_now=now)
                if sample is None:return
                reference=sample[0]
            self.validation_result=None
            if not self.validator.submit('ground_recovery_status',intent.token,measured,reference=reference):
                raise RuntimeError('GROUND_RECOVERY_WORKER_BUSY')
            plan['next_monitor']=now+.1
        return not self.validator.busy

    async def move(self,intent,targets,duration,*,fit_duration=False,limit_exit=False,replay=None,checked_start=None,
                   flip_start=None):
        self.current(intent)
        if not self.feedback().stopped:raise RuntimeError('PICO_MOTION_REQUIRES_STOP')
        arrival_tolerance=(self.prepare_position_tolerance if intent.operation=='prepare'
                           else self.profile.feedback_tolerances['joint_position'])
        nominal_arrival=self.position_contract and getattr(self,'execution_mode','position')=='impedance'
        if nominal_arrival and replay is not None:
            from snowbot_teleop.replay import replay_follow_limits
            follow_limits=replay_follow_limits(self.tool_cfg,'impedance')
        execution_instance_id=self.state.instance_id
        future=self.leases.call_async(Lease.Request(operation='acquire',
            owner=self.instance_id,resources=list(self.groups)))
        self.lease=(future,execution_instance_id)
        try:
            lease=await self.wait(future)
            if not lease.ok or lease.profile_hash!=self.profile.digest:
                raise RuntimeError(lease.code if not lease.ok else 'PROFILE_MISMATCH')
        except Exception:
            # A lost grant reply is not a rejected grant. Cleanup settles that
            # exact future before releasing, or retains an unconfirmed barrier.
            await self.release_lease()
            raise
        self.lease=(lease,execution_instance_id)
        try:
            self.current(intent)
            deadline=time.monotonic()+1.
            while not (self.state and self.state.instance_id==execution_instance_id and
                       self.state.lease_active and self.state.lease_epoch==lease.epoch):
                self.current(intent)
                if time.monotonic()>deadline:raise RuntimeError('PICO_LEASE_FEEDBACK_TIMEOUT')
                await self.pause()
            if checked_start is not None:
                held=None if self.simulation else await self.prepare_hold_reference(intent,lease=lease)
                s,q=self.reading()
                tolerance=prepare_start_tolerance(self.profile,self.cfg)
                if (not joints_at_rest(s.joints,checked_start,parameters_for(self,'execution')['prepare_start_velocity_tolerance_rad_s']) or
                        any(abs(q[n]-v)>tolerance for n,v in checked_start.items()) or
                        held is not None and any(abs(v-checked_start[n])>tolerance for n,v in held['positions'].items())):
                    raise RuntimeError('PREPARE_STATE_CHANGED')
            else:
                s,q=self.reading()
            end=[targets.get(n,q[n]) for n in self.names]
            recovery=(getattr(self,'prepare_limit_reference',None)
                      if intent.operation=='prepare' else None)
            recovery_progress={}
            if recovery is not None:
                from bindu_kinematics.bimanual_worker import prepare_limit_reference
                held=await self.prepare_hold_reference(intent,lease=lease,previous=recovery)
                s,q=self.reading()
                if not joints_at_rest(s.joints,self.names,parameters_for(self,'execution')['prepare_start_velocity_tolerance_rad_s']):
                    raise RuntimeError('PREPARE_REQUIRES_STATIONARY_START')
                changed=max(self.names,key=lambda n:abs(q[n]-self.prepare_limit_start[n]))
                tolerance=prepare_start_tolerance(self.profile,self.cfg)
                if abs(q[changed]-self.prepare_limit_start[changed])>tolerance:
                    self.event('PICO_PREPARE_START_CHANGED',json.dumps(dict(joint=changed,
                        before_rad=self.prepare_limit_start[changed],after_rad=q[changed],
                        delta_rad=q[changed]-self.prepare_limit_start[changed],tolerance_rad=tolerance,
                        before_feedback_stamp=getattr(self,'prepare_limit_start_stamp',None),
                        after_feedback_stamp=seconds(s.feedback_stamp) if hasattr(s,'feedback_stamp') else None)))
                    raise RuntimeError('PREPARE_STATE_CHANGED')
                start=prepare_limit_reference(self.profile,self.names,q,held['positions'],targets,
                                             self.prepare_limit_max,self.prepare_position_tolerance)
                recovery_progress={n:(-1 if q[n]<self.profile.limits[n][0] else 1,q[n])
                    for n in self.names if not self.profile.limits[n][0]<=q[n]<=self.profile.limits[n][1]}
                # Reuse the existing conservative collision-escape speed cap.
                if recovery_progress:
                    speed=self.cfg.get('prepare_collision_recovery',{}).get('max_joint_speed_rad_s',.05)
                    duration=max(duration,2.5*max(abs(start[n]-v) for n,v in zip(self.names,end))/speed)
            else:
                start=prepare_reference(self.profile,self.names,q) if self.position_contract and intent.operation=='prepare' else q
            if intent.operation=='ground_recovery':
                plan=self.ground_recovery_plan
                held=await self.prepare_hold_reference(intent,lease=lease,previous=plan['hold'])
                s,q=self.reading()
                start=held['positions']
                if max(abs(q[n]-v) for n,v in zip(self.names,plan['measured_start']))>prepare_start_tolerance(self.profile,self.cfg):
                    raise RuntimeError('GROUND_RECOVERY_START_CHANGED')
            if limit_exit and not recovery_progress:
                raise RuntimeError('PREPARE_LIMIT_RECOVERY_HOLD_REQUIRED')
            arrival_names=set(recovery_progress) if limit_exit else set(self.names)
            revision=s.revision;segment=0
            if replay is not None:
                anchor=q
                if nominal_arrival:
                    held=await self.prepare_hold_reference(intent,lease=lease,previous=self.primitive_nominal_hold)
                    anchor=held['positions']
                    if flip_start is not None:
                        s,q=self.reading()
                        revision=s.revision
                        if any(abs(q[n]-anchor[n])>follow_limits[n] for n in self.names):
                            raise RuntimeError('REPLAY_TRACKING_ERROR')
                        # CAD validation also assumes the other model joints stayed fixed.
                        tolerance=self.profile.feedback_tolerances['joint_position']
                        if any(abs(q[n]-flip_start[n])>tolerance for n in flip_start.keys()-self.names):
                            raise RuntimeError('PREPARE_STATE_CHANGED')
                tolerance=(self.profile.feedback_tolerances['joint_position']
                           if intent.operation in FLIP_STAGES and not nominal_arrival else .01)
                if tuple(self.names)!=replay.names or max(abs(anchor[n]-x) for n,x in zip(self.names,replay.points[0]))>tolerance:
                    raise RuntimeError('PREPARE_STATE_CHANGED')
            elif getattr(self,'primitive_library',None) and intent.operation=='prepare':
                travel=max(abs(end[i]-start[n]) for i,n in enumerate(self.names) if n.startswith('body_joint_'))
                duration=max(duration,1.875*travel/.05,(5.774*travel/.12)**.5)
                for name, target in zip(self.names, end):
                    distance = abs(target - start[name])
                    duration = max(duration, 1.875 * distance / self.profile.speed(name),
                                   math.sqrt(5.774 * distance / self.profile.acceleration(name)),
                                   (60. * distance / self.profile.jerk(name)) ** (1. / 3.))
            before=State.rest(tuple(start[n] for n in self.names));after=State.rest(tuple(end))
            curve=None if replay is not None else Curve.between(0.,duration,before,after)
            if replay is None and not curve.valid(self.profile,self.names):raise RuntimeError('PICO_MOTION_LIMITS')
            if fit_duration and replay is None:
                # Fit simulation-demo preparation and small grasp changes to
                # the same v/a/jerk limits. Loading/unloading and the strict
                # preparation flow retain their configured duration.
                # Keep transport reserve beyond the 120 ms reference horizon;
                # fitting the mathematical curve to its exact jerk boundary
                # leaves no budget for timestamp/service scheduling jitter.
                while duration*.75>=.3:
                    candidate=Curve.between(0.,duration*.75,before,after)
                    if not candidate.valid(self.profile,self.names):break
                    duration*=.75;curve=candidate
            if intent.operation=='prepare' and self.position_contract:
                await self.reset_grasp_reference(intent)
            self.event('PICO_ACTUATOR_STARTED',json.dumps(dict(operation=intent.operation,
                duration_s=duration,position_tolerance_rad=arrival_tolerance,
                fit_duration=fit_duration,simulated_actuator=self.simulation)))
            started=self.now();command_id=self.instance_id+'_'+str(intent.token)+'_'+uuid.uuid4().hex[:8]
            deadline=time.monotonic()+duration+parameters_for(self,'pico')['motion_completion_grace_s'];renew_at=0.;next_submit=0.
            renewal=None;renewal_started=0.
            submissions=[];msg=None
            replay_tick=0;replay_steady=time.monotonic();nominal_sample_seen=False
            while time.monotonic()<deadline:
                self.current(intent)
                state,measured=self.reading();now=self.now()
                if replay is not None:
                    if nominal_arrival and any(abs(measured[n]-x)>follow_limits[n]
                            for n,x in zip(self.names,replay.sample(max(0.,now-started)))):
                        raise RuntimeError('REPLAY_TRACKING_ERROR')
                    if abs((now-started)-(time.monotonic()-replay_steady))>parameters_for(self,'pico')['prepare_command_ttl_s']:
                        raise RuntimeError('REPLAY_CLOCK_CHANGED')
                if (state.instance_id==execution_instance_id and
                        state.command_id.startswith(command_id+'_') and state.state in ('STOPPING','FAILED') and
                        state.code not in ('OK','CANCELED','SHUTDOWN')):
                    raise RuntimeError(state.code)
                if state.instance_id!=execution_instance_id or not state.lease_active or state.lease_epoch!=lease.epoch:
                    raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
                if intent.operation=='ground_recovery':self.monitor_ground_recovery(intent,state,measured,lease)
                for n,(side,best) in tuple(recovery_progress.items()):
                    if side*(measured[n]-best)>self.profile.feedback_tolerances['joint_position']:
                        raise RuntimeError('PREPARE_LIMIT_RECOVERY_MOVED_OUTWARD:'+n)
                    recovery_progress[n]=(side,min(best,measured[n]) if side>0 else max(best,measured[n]))
                receipts=[]
                for future,submitted_at in submissions:
                    if not future.done():
                        if time.monotonic()-submitted_at>=parameters_for(self,'pico')['rpc_timeout_s']:
                            self.event('PICO_RPC_TIMING',json.dumps(dict(elapsed_s=time.monotonic()-submitted_at,
                                timeout_s=parameters_for(self,'pico')['rpc_timeout_s'],outcome='timeout')))
                            raise RuntimeError('PICO_SUBMIT_REPLY_TIMEOUT')
                        receipts.append((future,submitted_at))
                        continue
                    outcome='exception'
                    try:
                        response=future.result();outcome='completed'
                    finally:
                        self.event('PICO_RPC_TIMING',json.dumps(dict(elapsed_s=time.monotonic()-submitted_at,
                            timeout_s=parameters_for(self,'pico')['rpc_timeout_s'],outcome=outcome)))
                    if not response.accepted:raise RuntimeError(response.code)
                    revision=max(revision,response.revision)
                submissions=receipts
                # Acceptance advances revision once; a later hold cannot re-arm the stream.
                if (msg is not None and state.command_id==msg.command_id and
                        state.revision==msg.expected_revision+1):
                    revision=max(revision,state.revision)
                ready=msg is None or revision>msg.expected_revision
                if ready and msg is not None and intent.operation=='ground_recovery':
                    self.ground_recovery_plan.setdefault('stream_started',time.monotonic())
                if renewal is not None:
                    if time.monotonic()-renewal_started>=parameters_for(self,'pico')['renewal_timeout_s']:
                        raise RuntimeError('PICO_LEASE_RENEW_TIMEOUT')
                    if renewal.done():
                        reply=renewal.result()
                        if not reply.ok:raise RuntimeError(reply.code)
                        if (reply.lease_id!=lease.lease_id or reply.epoch!=lease.epoch or
                                reply.profile_hash!=self.profile.digest):
                            raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
                        renewal=None
                arrival=measured
                if nominal_arrival and now>=started+duration:
                    reference=sampled_nominal_reference(state,self.names,lease.epoch,now,self.tool_cfg['feedback_max_age'],
                        wait_until=None if nominal_sample_seen else replay_steady+self.tool_cfg['feedback_max_age'],
                        steady_now=time.monotonic())
                    arrival=None if reference is None else dict(zip(self.names,reference[0]))
                    nominal_sample_seen=nominal_sample_seen or reference is not None
                measured_at_goal = all(abs(measured[n]-v)<arrival_tolerance
                                       for n,v in zip(self.names,end) if n in arrival_names)
                if (now>=started+duration and (replay is None or (replay_tick-1)*.02>=duration) and
                        seconds(state.feedback_stamp)>=started+duration and
                        arrival is not None and all(abs(arrival[n]-v)<arrival_tolerance for n,v in zip(self.names,end) if n in arrival_names) and
                        (intent.operation!='prepare' or measured_at_goal) and
                        (recovery is None or all(self.profile.limits[n][0]<=measured[n]<=self.profile.limits[n][1]
                                                 for n in self.names)) and
                        (not limit_exit or all(
                            self.profile.limits[n][0]+self.profile.feedback_tolerances['joint_position']<=measured[n]<=
                            self.profile.limits[n][1]-self.profile.feedback_tolerances['joint_position']
                            for n in recovery_progress)) and
                        joints_at_rest(state.joints,self.names,parameters_for(self,'execution')['motion_arrival_velocity_tolerance_rad_s'])):
                    self.event('PICO_ACTUATOR_ARRIVED',json.dumps(dict(operation=intent.operation,
                        arrival_basis=('measured_and_sampled_nominal' if nominal_arrival and intent.operation=='prepare'
                                       else 'sampled_nominal' if nominal_arrival else 'measured'),
                        measured_at_goal=all(abs(measured[n]-v)<arrival_tolerance for n,v in zip(self.names,end)),
                        position_tolerance_rad=arrival_tolerance,
                        error_rad={n:float(v-measured[n]) for n,v in zip(self.names,end)},
                        measured_at_rest=True)))
                    return
                if renewal is None and time.monotonic()>=renew_at:
                    # A slow renewal reply must not suspend fresh target supply.
                    # The executor still enforces lease expiry on every submit.
                    renewal=self.leases.call_async(Lease.Request(operation='renew',
                        lease_id=lease.lease_id,epoch=lease.epoch))
                    renewal_started=time.monotonic()
                    renew_at=renewal_started+parameters_for(self,'pico')['renewal_period_s']
                if now>=next_submit and ready:
                    lookahead=parameters_for(self,'pico')['reference_lookahead_s']
                    lookahead_sec,lookahead_ns=divmod(round(lookahead*1e9),1000000000)
                    source=started+replay_tick*.02 if replay is not None else now
                    if replay is not None and now-source>=parameters_for(self,'pico')['prepare_command_ttl_s']:
                        raise RuntimeError('REPLAY_STREAM_LATE')
                    sample=(State.rest(replay.sample(replay_tick*.02)) if replay is not None else
                        curve.sample(min(duration,max(0.,now-started)+(0. if self.position_contract else lookahead))))
                    point=JointTrajectoryPoint(positions=list(sample.q),velocities=list(sample.v),
                        accelerations=list(sample.a),time_from_start=Duration(sec=lookahead_sec,nanosec=lookahead_ns))
                    msg=MotionCommand(schema_version=2,runtime_mode=self.runtime_mode,command_id=command_id+'_'+str(segment),
                        task_id='pico_'+intent.operation,expected_revision=revision,profile_hash=self.profile.digest,lease_id=lease.lease_id,
                        epoch=lease.epoch,mode='joint_target' if self.position_contract else 'joint_reference_segment',resource_groups=list(self.groups),
                        stamp=stamp(source),valid_for=.25 if replay is not None else parameters_for(self,'pico')['prepare_command_ttl_s'],joint_names=list(self.names),
                        positions=list(sample.q) if self.position_contract else [],points=[] if self.position_contract else [point])
                    self.current(intent)
                    future=self.submit.call_async(SubmitMotion.Request(command=msg))
                    submitted_at=time.monotonic()
                    submissions.append((future,submitted_at))
                    segment+=1
                    replay_tick+=1
                    next_submit=started+replay_tick*.02 if replay is not None else now+parameters_for(self,'pico')['prepare_command_period_s']
                await self.pause()
            state,measured=self.reading()
            errors={n:float(v-measured[n]) for n,v in zip(self.names,end)}
            worst=max(errors,key=lambda n:abs(errors[n]))
            self.event('PICO_ACTUATOR_FEEDBACK_TIMEOUT',json.dumps(dict(
                operation=intent.operation,elapsed_s=self.now()-started,
                feedback_stamp=seconds(state.feedback_stamp),
                target=dict(zip(self.names,end)),measured={n:measured[n] for n in self.names},
                reference=dict(zip(state.reference.name,state.reference.position)),
                error_rad=errors,worst_joint=worst,position_tolerance_rad=arrival_tolerance,
                measured_at_rest=joints_at_rest(state.joints,self.names,parameters_for(self,'execution')['motion_arrival_velocity_tolerance_rad_s']),
                velocity_tolerance_rad_s=parameters_for(self,'execution')['motion_arrival_velocity_tolerance_rad_s'],arrival_confirmed=False)))
            raise RuntimeError(f'PICO_ACTUATOR_FEEDBACK_TIMEOUT:{worst}:error_rad={errors[worst]:.6f}')
        finally:
            await self.release_lease()

    async def validate_prepare(self,intent,targets=None,*,allow_recovery=True):
        self.current(intent);s,q=self.reading()
        start_stamp=seconds(s.feedback_stamp) if hasattr(s,'feedback_stamp') else None
        self.prepare_recovery=None
        self.prepare_limit_reference=None
        self.prepare_limit_start=None
        if targets is None and self.prepare_positions is None:
            raise RuntimeError('PICO_PREPARE_PRESET_REQUIRED')
        gripper_move=targets is not None
        if (gripper_move or not self.position_contract) and not joints_at_rest(
                s.joints,self.names,parameters_for(self,'execution')['prepare_start_velocity_tolerance_rad_s'] if self.position_contract else 1e-6):
            raise RuntimeError('PREPARE_REQUIRES_STATIONARY_START')
        start_tolerance=prepare_start_tolerance(self.profile,self.cfg)
        target=targets if gripper_move else {n:self.prepare_positions[n]
                for g in self.tool_cfg['resource_groups'] for n in self.profile.groups[g]}
        await self.wait_prepare_validator(intent,self.validator.startup_timeout)
        names=[n for g in self.tool_cfg['resource_groups'] for n in self.profile.groups[g]]
        reference=q
        # The held-reference recovery contract is only for measured excursions.
        # An ordinary in-bounds A return retains its original measured-start path.
        if (self.position_contract and not gripper_move and getattr(self,'prepare_limit_max',0.) and
                any(not self.profile.limits[n][0]<=q[n]<=self.profile.limits[n][1] for n in names)):
            from bindu_kinematics.bimanual_worker import prepare_limit_reference
            held=await self.prepare_hold_reference(intent)
            reference=prepare_limit_reference(self.profile,names,q,held['positions'],target,
                                             self.prepare_limit_max,self.prepare_position_tolerance)
            from bindu_kinematics.bimanual_worker import prepare_limit_exit_target
            target=prepare_limit_exit_target(self.profile,names,q,reference,target,
                                             self.prepare_position_tolerance)
            self.prepare_limit_reference=held
            self.prepare_limit_start=dict(q)
            self.prepare_limit_start_stamp=start_stamp
        elif self.position_contract and not gripper_move:
            reference=prepare_reference(self.profile,names,q)
        extra={}
        if reference!=q:
            extra['reference']=reference
            self.event('PICO_PREPARE_BOUNDARY_REFERENCE',json.dumps(dict(
                measured={n:q[n] for n in names if q[n]!=reference[n]},
                reference={n:reference[n] for n in names if q[n]!=reference[n]},
                reference_source='confirmed_pause' if self.prepare_limit_reference else 'boundary_roundoff',
                tolerance_rad=(self.prepare_position_tolerance if self.prepare_limit_reference else
                               self.profile.feedback_tolerances['joint_position']))))
        self.validation_result=None
        # Holding A explicitly requests a preset return. Validate the
        # robot path without preserving a previously captured tool grasp.
        tool_present=gripper_move and self.control.teleop_mode=='bimanual_tool'
        operation=('gripper_path' if tool_present else 'gripper_body_path') if gripper_move else 'prepare_path'
        if allow_recovery and operation=='prepare_path' and self.cfg.get('prepare_collision_recovery'):
            operation='prepare_recovery_path'
        if self.prepare_limit_reference is not None:
            if not allow_recovery:
                raise RuntimeError('PREPARE_LIMIT_RECOVERY_NOT_INSIDE')
            operation='prepare_limit_recovery_path'
        self.event('PICO_PREPARE_VALIDATION',json.dumps(dict(operation=operation,load_state=self.control.load,
            load_state_checked=False,tool_present=tool_present,coupling_checked=False,
            measured_grasp_policy='unheld_test' if self.unheld_test else 'enforce')))
        if not self.validator.submit(operation,intent.token,q,
                                     target if gripper_move else [target[n] for n in names],**extra):
            raise RuntimeError('PICO_PREPARE_VALIDATOR_BUSY')
        end=time.monotonic()+30.
        while self.validation_result is None:
            self.current(intent)
            self.check_prepare_validator()
            if time.monotonic()>end:raise RuntimeError('PICO_PREPARE_VALIDATION_TIMEOUT')
            await self.pause()
        kind,token,value=self.validation_result
        if token!=intent.token or kind!='result':raise RuntimeError(str(value))
        current_state,current=self.reading()
        if not joints_at_rest(current_state.joints,self.names,parameters_for(self,'execution')['prepare_start_velocity_tolerance_rad_s'] if self.position_contract else 1e-6):
            raise RuntimeError('PREPARE_REQUIRES_STATIONARY_START')
        checked_names=self.names if gripper_move else names
        changed=max(checked_names,key=lambda n:abs(current[n]-q[n]))
        if abs(current[changed]-q[changed])>start_tolerance:
            self.event('PICO_PREPARE_START_CHANGED',json.dumps(dict(joint=changed,
                before_rad=q[changed],after_rad=current[changed],
                delta_rad=current[changed]-q[changed],tolerance_rad=start_tolerance,
                before_feedback_stamp=start_stamp,
                after_feedback_stamp=seconds(current_state.feedback_stamp) if hasattr(current_state,'feedback_stamp') else None)))
            raise RuntimeError('PREPARE_STATE_CHANGED')
        self.prepare_recovery=value.get('self_collision_recovery') if isinstance(value,dict) else None
        if self.prepare_recovery:
            if self.prepare_recovery['cleared_at_joint_travel_rad']>self.prepare_recovery['max_exit_joint_travel_rad']+1e-10:
                raise RuntimeError('PREPARE_RECOVERY_EXIT_NOT_CLEAR')
            self.event('PICO_PREPARE_RECOVERY',json.dumps(self.prepare_recovery))
        self.prepare_checked_start=q
        return target

    async def confirm_tool(self,intent,mode='bimanual_tool'):
        f=self.feedback()
        if not f.healthy:raise RuntimeError('PICO_FEEDBACK_UNAVAILABLE')
        if mode=='bimanual_tool' and self.position_contract and self.operator_grasp:
            self.operator_grasp_positions={}
            self.control.virtual=False
        elif mode=='bimanual_tool' and self.unheld_test:
            if self.control.load=='held':raise RuntimeError('PICO_UNHELD_TEST_WITH_HELD_LOAD')
            self.operator_grasp_positions={}
            self.control.virtual=False
            self.event('PICO_UNHELD_TEST_READY',json.dumps(dict(operation=intent.operation,
                measured_grasp_policy='unheld_test',physical_grasp_confirmed=False,
                grasp_sensor_confirmed=False,reference_source='measured_relative')))
        elif mode=='bimanual_tool' and self.operator_grasp:
            # Explicit tool-mode selection / two-hand engagement confirms the
            # physical grip. Keep raw modes unknown; never invent calibration.
            states={side:self.position_ops.reading(side) for side in ('left','right')}
            self.operator_grasp_positions={side:s.measured_position for side,s in states.items()}
            self.control.virtual=False
            self.event('PICO_TOOL_GRASP_OPERATOR',json.dumps(dict(operation=intent.operation,
                gripper_positions=self.operator_grasp_positions,grasp_sensor_confirmed=False,
                reference_source=self.tool_cfg.get('grasp_reference_source','measured_rigid'))))
        elif mode=='bimanual_tool' and self.position_ops and not self.position_ops.config['calibrated']:
            raise RuntimeError('PICO_TOOL_GRASP_UNCONFIRMED_UNCALIBRATED')
        if mode=='bimanual_tool' and not self.position_contract and not getattr(self,'independent_grippers',False) and not self.unheld_test and not self.operator_grasp and (f.modes[0]!='closed' or f.modes[1] not in ('closed','virtual')):
            raise RuntimeError('PICO_GRIPPER_CONFIRMATION_REQUIRED')
        client=self.arms_ready_client if mode=='independent_arms' else self.ready_client
        end=time.monotonic()+self.tool_cfg.get('worker_startup_timeout',30.)
        while time.monotonic()<end:
            self.current(intent)
            if client.service_is_ready():
                reply=await self.wait(client.call_async(Trigger.Request()))
                if reply.success:
                    self.current(intent)
                    if not self.position_contract and mode=='bimanual_tool' and self.operator_grasp and not self.unheld_test and self.control.load!='held':
                        # Invalidate older context declarations. The in-flight
                        # operation remains fenced by its unchanged pending token,
                        # independently of this context generation.
                        self.control.load,self.control.load_source='held','operator_tool_confirmation'
                        self.control.context_at=self.now()
                        self.control.generation+=1
                        self.event('PICO_LOAD_OPERATOR_CONFIRMED',json.dumps(dict(
                            load_state='held',load_source=self.control.load_source,
                            generation=self.control.generation,operation=intent.operation,
                            physical_grasp_confirmed_by='operator',grasp_sensor_confirmed=False)))
                    return
                if reply.message not in ('BIMANUAL_WORKER_NOT_READY','BIMANUAL_PREFLIGHT_PENDING'):
                    raise RuntimeError(reply.message)
            await self.pause()
        raise RuntimeError('PICO_TOOL_CONFIRM_TIMEOUT')

    async def select_tool_mode(self,intent,mode=None):
        self.current(intent)
        if self.mode is None:raise RuntimeError('PICO_MODE_AUTHORITY_UNAVAILABLE')
        self.release_until=float('inf')  # Mode selection requires released projected hands.
        if (mode is None and self.position_contract and self.mode.phase=='READY' and
                self.mode.mode==self.control.teleop_mode):
            return  # The follow Action still checks the current mode and admits fresh input.
        mode=mode or self.control.teleop_mode
        goal=SelectTeleopMode.Goal(mode=mode,side='',expected_generation=self.mode.generation,timeout=5.)
        handle=await self.wait(self.modes.send_goal_async(goal))
        if not handle.accepted:raise RuntimeError('PICO_MODE_REJECTED')
        self.current(intent)
        selected=(await self.wait(handle.get_result_async(),6.)).result
        if not selected.success:raise RuntimeError(selected.code)
        self.current(intent)
        # Deliver real fresh input events with a released projected clutch before
        # the new session observes held hands. Never fabricate/refresh an input stamp.
        end=time.monotonic()+1.
        while not (self.mode and self.mode.phase=='READY' and self.mode.mode==mode and
                   self.mode.generation==selected.generation and self.now()-seconds(self.mode.changed_at)>.06):
            self.current(intent)
            if time.monotonic()>end:raise RuntimeError('PICO_MODE_FEEDBACK_TIMEOUT')
            await self.pause()

    async def follow(self,intent,*,confirmed_pause=None,retry_nonce=None):
        self.current(intent)
        state,_=self.reading()
        if confirmed_pause is None:
            if not self.feedback().stopped:raise RuntimeError('PICO_MOTION_REQUIRES_STOP')
        elif (self.confirmed_stop is not confirmed_pause or self.stop_request is not None or
              state.state!='CANCELED' or state.code!='PAUSE_CONFIRMED' or state.reference.name or
              seconds(state.feedback_stamp)<=confirmed_pause['requested'] or
              (state.instance_id,state.lease_epoch)!=(confirmed_pause['instance_id'],confirmed_pause['epoch'])):
            raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
        if state.lease_active:raise RuntimeError('PICO_EXECUTION_AUTHORITY_CHANGED')
        context=dict(instance_id=state.instance_id,epoch=state.lease_epoch+1,
                     token=intent.token,canceling=False,future=None)
        self.tool_request=context
        self.release_until=self.now()+.1
        task_id='pico_'+self.instance_id if retry_nonce is None else 'pico_retry_'+self.instance_id+'_'+retry_nonce
        future=self.tools.send_goal_async(TeleopSession.Goal(task_id=task_id,
            resource_group=self.control.teleop_mode,duration=3600. if retry_nonce is None else 10.),
            feedback_callback=lambda msg:self.tool_feedback(msg,context))
        context['future']=future
        def fence(f):
            handle=f.result()
            if handle.accepted and (self.tool_request is not context or context['canceling'] or
                    not self.control.pending or self.control.pending.token!=intent.token):
                handle.cancel_goal_async()
        future.add_done_callback(fence)
        handle=await self.wait(future)
        if self.tool_request is not context or context['canceling']:
            raise Superseded('PICO_OPERATION_SUPERSEDED')
        self.tool_goal=handle
        if not self.tool_goal.accepted:self.tool_goal=None;raise RuntimeError('PICO_TOOL_SESSION_REJECTED')
        self.tool_result=self.tool_goal.get_result_async()
        self.current(intent)
        if retry_nonce is not None:
            while not self.tool_result.done():
                self.current(intent)
                _,_,at_retreat=self.base_retreat.update(self.base.odom_pose(),
                    self.base.core.stopped(self.now(),time.monotonic()),self.base.core.command[0])
                if self.base.core.target!=(0.,0.) or not at_retreat:
                    raise RuntimeError('SHOVEL_LIFT_RETRY_BASE_NOT_STOPPED')
                await self.pause()
            code=self.tool_result.result().result.code
            if code!=LIFT_RETRIED:raise RuntimeError(code)
            await self.cancel_tool()
            self.current(intent)
            return
        end=time.monotonic()+5.
        while time.monotonic()<end:
            self.current(intent)
            if self.tool_result.done():raise RuntimeError(self.tool_result.result().result.code)
            if self.tool_phase in ('follow',RETRACTING) or self.tool_phase.startswith('follow:'):return
            await self.pause()
        raise RuntimeError('PICO_FOLLOW_CAPTURE_TIMEOUT')

    def tool_feedback(self,msg,context):
        if context is self.tool_request and not context['canceling']:
            self.tool_phase=msg.feedback.mode
            if self.tool_phase==RETRACTING and self.control.phase in ('engaging','following'):
                self.control.begin_hard_contact(self.now())

    async def retry_overloaded_lift(self, intent):
        base=self.base
        if (not base or not base.writable or not base.cfg['require_feedback']
                or base.cfg['driver_watchdog_s'] is None):
            raise RuntimeError('SHOVEL_LIFT_RETREAT_BASE_UNVERIFIED')
        origin=base.odom_pose()
        if origin is None or base.core.target!=(0.,0.) or not base.core.stopped(self.now(),time.monotonic()):
            raise RuntimeError('SHOVEL_LIFT_RETREAT_REQUIRES_STOPPED_BASE')
        hold=await self.prepare_hold_reference(intent)
        origin=base.odom_pose()
        if origin is None or not self.feedback().stopped:
            raise RuntimeError('SHOVEL_LIFT_RETREAT_REQUIRES_STOPPED_BASE')
        retreat=BaseRetreat(origin,base.cfg['max_linear_m_s'],base.cfg['linear_acceleration_m_s2'])
        retreat.hold=hold['positions']
        self.base_retreat=retreat
        retreat.result=None
        deadline=time.monotonic()+6.
        try:
            while retreat.result is None:
                self.current(intent)
                if time.monotonic()>=deadline:
                    raise RuntimeError('SHOVEL_LIFT_RETREAT_TIMEOUT')
                await self.pause()
            if isinstance(retreat.result,RuntimeError):
                raise retreat.result
            self.event('SHOVEL_LIFT_RETREAT_COMPLETE',json.dumps(dict(distance_m=retreat.result,
                odometry_frame=origin[0],stop_confirmed=True)))
            self.lift_retrying=True
            await self.follow(intent,retry_nonce=intent.value)
        finally:
            self.base_retreat=None
            self.lift_retrying=False

    def tick_base_retreat(self, feedback):
        retreat=getattr(self,'base_retreat',None)
        if retreat is None or not self.control.pending or self.control.pending.operation!='lift_overload':
            return None
        if retreat.result is not None:
            return 0.
        base=self.base
        try:
            if (not feedback.healthy or not self.handoff_complete or self.state.lease_active
                    or base.core.target!=(0.,0.) or not base.core.input_fresh(self.now(),time.monotonic())):
                raise RuntimeError('SHOVEL_LIFT_RETREAT_AUTHORITY_LOST')
            state,measured=self.reading()
            if (not joints_at_rest(state.joints,self.names,self.profile.feedback_tolerances['joint_velocity'])
                    or any(abs(measured[n]-q)>self.profile.feedback_tolerances['joint_position']
                           for n,q in retreat.hold.items())):
                raise RuntimeError('SHOVEL_LIFT_RETREAT_ARM_HOLD_LOST')
            command, distance, arrived=retreat.update(base.odom_pose(),base.core.stopped(self.now(),time.monotonic()),
                                                      base.core.command[0])
            if arrived:retreat.result=distance
            return command
        except RuntimeError as exc:
            retreat.result=exc
            return None

    async def recover(self,intent):
        """B rechecks current stop evidence; it never retries motion or enable."""
        self.current(intent)
        scope=None
        uncertain_tool=False
        context=self.tool_request
        if context is not None:
            goal=self.tool_goal
            if goal is None:
                if not context['future'].done():raise RuntimeError('PICO_RECOVERY_OWNERSHIP_UNRESOLVED:TOOL_REQUEST')
                goal=context['future'].result()
            epoch=context['epoch']-1
            if goal.accepted:
                result=self.tool_result or goal.get_result_async()
                if not result.done():raise RuntimeError('PICO_RECOVERY_OWNERSHIP_UNRESOLVED:TOOL_RESULT')
                code=result.result().result.code
                uncertain_tool='STOP_UNCONFIRMED' in code
                epoch=context['epoch']+1
                prefix='BIMANUAL_LEASE_NOT_ACQUIRED:'
                if code.startswith(prefix):
                    proof=json.loads(code[len(prefix):])
                    if (proof['instance_id']!=context['instance_id'] or proof['profile_hash']!=self.profile.digest or
                            proof['epoch']!=context['epoch']-1):
                        raise RuntimeError('PICO_RECOVERY_OWNERSHIP_UNRESOLVED:NO_GRANT')
                    epoch=proof['epoch']
            scope=(context['instance_id'],epoch)
        elif self.tool_goal is not None:
            raise RuntimeError('PICO_RECOVERY_OWNERSHIP_UNRESOLVED:TOOL_CONTEXT')
        if self.lease is not None:
            lease,instance=self.lease
            if hasattr(lease,'done'):
                if not lease.done():raise RuntimeError('PICO_RECOVERY_OWNERSHIP_UNRESOLVED:LEASE_REQUEST')
                lease=lease.result()
            if lease.profile_hash!=self.profile.digest or not lease.ok and lease.lease_id:
                raise RuntimeError('PICO_RECOVERY_OWNERSHIP_UNRESOLVED:LEASE_REPLY')
            if lease.ok and self.stop_request is None:
                raise RuntimeError('PICO_RECOVERY_OWNERSHIP_UNRESOLVED:LEASE_STOP')
            scope=(instance,lease.epoch+int(lease.ok))
        s,_=self.reading()
        if uncertain_tool and s.lease_epoch in (context['epoch']-1,context['epoch']+1):
            # The tool service settles its exact acquisition future below.
            # A historical timeout result alone cannot attest grant vs rejection.
            scope=(context['instance_id'],s.lease_epoch)
        if scope is not None and (s.instance_id,s.lease_epoch)!=scope:
            raise RuntimeError('PICO_RECOVERY_OWNERSHIP_UNRESOLVED:SCOPE')
        pending=self.stop_request
        request=pending or getattr(self,'confirmed_stop',None)
        if uncertain_tool and request is not None:
            request=dict(request,epoch=scope[1])
        feedback_fault=s.state=='FAILED' and s.code=='DEVICE_FEEDBACK_ERROR'
        settled_state=s.state in ('READY','CANCELED','SUCCEEDED')
        standby_recovery=(intent.value is None and pending is None and not uncertain_tool and settled_state)
        velocity_tolerance=(parameters_for(self,'pico')['recovery_velocity_tolerance_rad_s'] if standby_recovery
                            else self.profile.feedback_tolerances.get('joint_velocity',.01))
        # An independent gripper stop can leave the arm executor in its initial IDLE state.
        confirmed_idle=(s.state=='IDLE' and s.code=='OK' and self.position_ops is not None and
                        scope is None and pending is None and request is not None and not request['failed'])
        if request is not None:
            matches=not request['lease_active'] and stop_feedback_matches(s,instance_id=request['instance_id'],epoch=request['epoch'],
                lease_active=False,profile_hash=self.profile.digest,
                simulated=self.simulation,requested=request['requested'],now=self.now(),
                max_age=self.tool_cfg['feedback_max_age'],
                at_rest=lambda joints:joints_at_rest(joints,self.names,velocity_tolerance))
        else:
            matches=(not s.lease_active and settled_state and not s.reference.name and
                     joints_at_rest(s.joints,self.names,velocity_tolerance))
        # Only a completed stop can recover a transient feedback failure. A
        # fresh idle display alone cannot authorize FAILED or erase a barrier.
        if (not matches or not settled_state and
                not confirmed_idle and
                not (feedback_fault and request is not None and not request['failed'] and pending is None)):
            raise RuntimeError('PICO_RECOVERY_STOP_NOT_CONFIRMED:'+s.code)
        hold=None
        if feedback_fault:
            hold=await self.prepare_hold_reference(intent,allow_feedback_fault=True)
        if self.position_ops:await self.position_ops.recover(intent)
        if hold is not None:
            await self.prepare_hold_reference(intent,previous=hold,allow_feedback_fault=True)
        reply=await self.wait(self.tool_recover_client.call_async(ResetToolReference.Request(
            execution_instance_id=s.instance_id,epoch=s.lease_epoch)),
            self.tool_cfg.get('worker_startup_timeout',30.)+parameters_for(self,'pico')['rpc_timeout_s'])
        if not reply.ok:raise RuntimeError(reply.code)
        if self.validator.failure:
            self.validator.close()
            self.validator=self.make_validator(grasp_checkpoint=self.validator.grasp_checkpoint)
            self.validation_result=None
            self.ground_recovery_plan=None
            while not self.validator.ready:
                self.current(intent)
                if self.validator.failure:raise RuntimeError(self.validator.failure)
                await self.pause()
        self.current(intent)
        # Recheck after the service await; a changed owner or fault invalidates recovery.
        current,_=self.reading()
        if (self.stop_request is not pending or
                current.instance_id!=s.instance_id or current.lease_epoch!=s.lease_epoch or
                current.lease_active or current.state!=s.state or current.code!=s.code or
                current.stop_failures or current.reference.name or
                not joints_at_rest(current.joints,self.names,velocity_tolerance)):
            raise RuntimeError('PICO_RECOVERY_STATE_CHANGED')
        self.stop_request=None
        self.control.update_feedback(self.feedback(for_recovery=standby_recovery),self.now())
        ready = self.control.ready_to_recover if standby_recovery else self.control.rest
        if not ready(self.now()):
            self.stop_request=pending
            raise RuntimeError('PICO_RECOVERY_FEEDBACK_NOT_READY')
        self.lease=None
        self.tool_request=self.tool_goal=self.tool_result=None
        self.tool_phase='inactive'
        self.handoff_complete=True

    async def perform(self,intent):
        ok=False;reason='';read_only=False;rejected=False;canceled=False;stopped_failure=False
        rest_stop=intent.operation=='stop' and intent.value in ('lift_overload','follow_pause')
        idle_stop_check=intent.operation=='stop' and intent.value is not None and not rest_stop
        try:
            if intent.operation=='recover':await self.recover(intent)
            elif (intent.operation not in FLIP_STAGES or not self.handoff_complete or
                    self.stop_request is not None or self.tool_request is not None or self.lease is not None):
                await self.cancel_tool()
            self.current(intent)
            read_only=intent.operation in ('prepare','confirm_tool','follow','select_mode',*FLIP_STAGES)
            flip_return=(self.flip_paths.get(FLIP_STAGES[1]) if intent.operation=='prepare'
                         and getattr(self,'flip_paths',None) else None)
            if intent.operation not in FLIP_STAGES[1:]:
                self.flip_paths=None
            if intent.operation in FLIP_STAGES:
                early_flip=intent.operation==FLIP_STAGES[0] and self.control.early_flip_prepare
                if not early_flip and self.control.reason=='FLIP_WAIT_HOLD':
                    await self.wait_flip_start(intent)
                    self.control.reason=intent.operation.upper()
                state,measured=self.reading()
                identity=(state.instance_id,state.lease_epoch)
                if intent.operation==FLIP_STAGES[0]:
                    self.flip_identity=identity
                elif self.flip_identity!=identity:
                    raise RuntimeError('FLIP_EXECUTION_CHANGED')
                if self.execution_mode=='impedance':
                    from snowbot_teleop.replay import replay_follow_limits
                    self.primitive_nominal_hold=await self.prepare_hold_reference(intent,require_rest=not early_flip)
                    anchor=self.primitive_nominal_hold['positions']
                    if not early_flip:
                        limits=replay_follow_limits(self.tool_cfg,'impedance')
                        if any(abs(measured[name]-anchor[name])>limits[name] for name in self.names):
                            raise RuntimeError('REPLAY_TRACKING_ERROR')
                    measured=measured | anchor
                if intent.operation==FLIP_STAGES[0]:
                    if early_flip:self.control.reason='FLIP_PLANNING'
                    await self.plan_compact_flip(intent,measured)
                flip_start=measured if early_flip else None
                if early_flip:
                    await self.wait_flip_start(intent)
                    self.control.reason='FLIP_DUMP'
                self.current(intent)
                state,_=self.reading()
                if self.flip_identity!=(state.instance_id,state.lease_epoch):
                    raise RuntimeError('FLIP_EXECUTION_CHANGED')
                plan=self.flip_paths[intent.operation]
                read_only=False
                await self.move(intent,dict(zip(plan.names,plan.points[-1])),plan.duration,replay=plan,flip_start=flip_start)
                if intent.operation==FLIP_STAGES[0] and getattr(self,'dump_recipe',None):
                    from snowbot_teleop.compact_flip import dump_ground_projection
                    self.dump_ground=dump_ground_projection(self.dump_recipe,self.tool_cfg['input_frame'],
                        self.base.odom_pose() if self.base else None)
                    self.event('PICO_DUMP_GROUND_POINT',json.dumps(self.dump_ground))
                self.flip_identity=(self.state.instance_id,self.state.lease_epoch)
                if intent.operation==FLIP_STAGES[1]:self.flip_paths=None
            elif (intent.operation=='prepare' and self.position_contract and not self.simulation and
                    (getattr(self.control,'load',None)=='held' or
                     getattr(self.control,'teleop_mode',None)=='bimanual_tool')):
                prepared=await self.prepare_held_tool(intent,flip_return)
                read_only=False
                await self.execute_held_prepare(intent,*prepared)
            elif intent.operation=='prepare':
                # An explicit A target takes precedence over the library home.
                if not self.position_contract and self.control.load!='empty':raise RuntimeError('PICO_PREPARE_REQUIRES_EMPTY')
                if getattr(self,'primitive_library',None) and not self.cfg.get('prepare_positions_rad'):
                    read_only=False
                    primitive_done=await self.prepare_primitive(intent)
                else:
                    primitive_done=False
                if not primitive_done:
                    target=await self.validate_prepare(intent)
                    if getattr(self,'prepare_limit_reference',None) is not None:
                        read_only=False
                        self.event('PICO_PREPARE_LIMIT_EXIT',json.dumps(dict(target=target)))
                        await self.move(intent,target,min(3.,self.cfg['prepare_duration']),limit_exit=True)
                        self.current(intent)
                        target=await self.validate_prepare(intent)
                        if self.prepare_limit_reference is not None:
                            raise RuntimeError('PREPARE_LIMIT_RECOVERY_NOT_INSIDE')
                    _,measured=self.reading()
                    ready=measured
                    if getattr(self,'execution_mode','position')=='impedance':
                        ready=(await self.prepare_hold_reference(intent))['positions']
                    error=max(max(abs(ready[n]-q), abs(measured[n]-q)) for n,q in target.items())
                    if (self.position_contract and error<self.prepare_position_tolerance and not self.prepare_recovery and
                            (not getattr(self,'prepare_limit_reference',None) or
                             all(self.profile.limits[n][0]<=measured[n]<=self.profile.limits[n][1] for n in target))):
                        self.event('PICO_PREPARE_ALREADY_REACHED',json.dumps(dict(max_joint_error_rad=error,
                            position_tolerance_rad=self.prepare_position_tolerance)))
                        await self.reset_grasp_reference(intent)
                    else:
                        read_only=False
                        recovery=self.prepare_recovery
                        if recovery:
                            escape=recovery['exit_waypoint']
                            distance=max(abs(measured[n]-v) for n,v in escape.items())
                            # Rest-to-rest quintic peak speed is 1.875 * travel / time.
                            duration=max(1.,2.5*distance/recovery['max_joint_speed_rad_s'])
                            await self.move(intent,escape,duration,checked_start=self.prepare_checked_start)
                            self.current(intent)
                            target=await self.validate_prepare(intent,allow_recovery=False)
                        await self.move(intent,target,self.cfg['prepare_duration'],fit_duration=self.simulation_demo,
                                        checked_start=self.prepare_checked_start if recovery else None)
                    if getattr(self,'automatic_close_grippers',False) and not getattr(self,'independent_grippers',False) and not self.unheld_test:
                        read_only=False
                        await self.position_ops.close_grippers(intent)
                        self.current(intent)
            elif intent.operation=='ground_recovery':
                await self.ground_recovery(intent)
            elif intent.operation=='lift_overload':
                await self.retry_overloaded_lift(intent)
            elif rest_stop:
                await self.wait_operation_rest(intent)
            elif intent.operation=='manual_grippers':
                if (not self.position_ops or self.control.phase!='gripper_control' or
                        not self.control.frames or any(f.grip>=parameters_for(self,'pico')['grip_release_threshold'] for f in self.control.frames)):
                    raise RuntimeError('GRIPPER_REQUIRES_STOP_AND_RELEASED_SQUEEZE')
                await self.position_ops.move_grippers(intent,direct=True)
            elif intent.operation=='grippers':
                if not self.control.supported or self.control.phase!='loading':raise RuntimeError('PICO_LOADING_REQUIRED')
                if self.position_ops:
                    await self.position_ops.move_grippers(intent)
                else:
                    target={self.cfg['grippers'][side]['joint']:self.cfg['grippers'][side][mode]
                            for side,mode in zip(('left','right'),intent.value)}
                    await self.move(intent,target,self.cfg['gripper_duration'])
            elif intent.operation=='confirm_tool':await self.confirm_tool(intent)
            elif intent.operation=='select_mode':
                self.event('PICO_MODE_CHECK',json.dumps(dict(token=intent.token,
                    current_mode=self.control.teleop_mode,target_mode=intent.value,
                    source_id=self.control.source,seq=self.control.seq)))
                await self.confirm_tool(intent,intent.value)
                await self.select_tool_mode(intent,intent.value)
            elif intent.operation=='switch_grasp':
                if self.position_contract:
                    raise RuntimeError('PICO_AXIAL_GRASP_UNAVAILABLE')
                if self.control.load!='held' or self.feedback().modes[0]!='closed':raise RuntimeError('PICO_LEFT_SUPPORT_REQUIRED')
                cfg=self.cfg['grippers']['right']
                target={cfg['joint']:cfg['virtual' if intent.value else 'closed']}
                await self.validate_prepare(intent,target)
                await self.move(intent,target,self.cfg['gripper_duration'],fit_duration=True)
            elif intent.operation=='follow':
                confirmed_pause=None
                if self.position_contract:
                    feedback=self.feedback()
                    self.event('PICO_ENGAGE_CHECK',json.dumps(dict(token=intent.token,
                        source_id=self.control.source,seq=self.control.seq,load_state=self.control.load,
                        feedback_stamp=feedback.stamp,requested_mode=self.control.teleop_mode,
                        mode=self.mode.mode if self.mode else None)))
                    if (self.mode and self.mode.phase=='READY' and
                            self.mode.mode==self.control.teleop_mode and self.state and
                            self.state.state=='CANCELED' and self.state.code=='PAUSE_CONFIRMED'):
                        confirmed_pause=self.confirmed_stop
                    await self.confirm_tool(intent,self.control.teleop_mode)
                    self.current(intent)
                await self.select_tool_mode(intent)
                read_only=False
                await self.follow(intent,confirmed_pause=confirmed_pause)
            elif idle_stop_check:
                # cancel_tool() above has already waited for a new stop receipt.
                # Keep every projection inhibited until the same idle owner and
                # the auxiliary stop checks agree on fresh feedback.
                deadline=self.confirmed_stop['deadline']
                while True:
                    self.current(intent)
                    feedback=self.feedback()
                    if (not feedback.healthy or feedback.idle_pause_scope!=intent.value[1] or
                            self.control.fault_active):
                        raise RuntimeError(feedback.fault or 'PICO_IDLE_STOP_AUTHORITY_CHANGED')
                    now=self.now()
                    self.control.update_feedback(feedback,now)
                    if time.monotonic()>=deadline:raise RuntimeError('PICO_STOP_UNCONFIRMED:IDLE_REST')
                    if self.control.rest(now) or self.control.pause_ready(now):
                        break
                    await self.pause()
            elif intent.operation not in ('stop','recover'):raise RuntimeError('PICO_OPERATION_UNSUPPORTED')
            ok=True
        except Superseded:
            # A newer fenced intent owns the workflow. Keep the same measured
            # stop barrier; a cleanup failure remains a real operation error.
            reason='PICO_OPERATION_SUPERSEDED'
            if intent.operation in FLIP_STAGES:self.flip_paths=None
            try:
                await self.cancel_tool()
                canceled=True
            except Exception as stop_error:
                reason+=':'+type(stop_error).__name__+':'+str(stop_error)
        except Exception as exc:
            reason=type(exc).__name__+':'+str(exc)
            if intent.operation in FLIP_STAGES:
                self.flip_paths=None
                if read_only:reason='FLIP_PRECHECK:'+reason
            capture_not_ready=(intent.operation=='follow' and
                self.tool_result is not None and self.tool_result.done() and
                str(exc)==self.tool_result.result().result.code and
                temporary_capture_refusal(self.tool_result.result().result.code,
                    self.tool_result.result().result.accepted_commands))
            try:
                if (intent.operation!='recover' and not (idle_stop_check or rest_stop) and
                        not (read_only and intent.operation in FLIP_STAGES)):
                    await self.cancel_tool()
                if recoverable_motion_failure(intent.operation,reason):
                    await self.wait_operation_rest(intent)
                    stopped_failure=True
                else:
                    stopped_failure=capture_not_ready
                rejected=read_only
            except Exception as stop_error:reason+=':'+type(stop_error).__name__+':'+str(stop_error)
        if ok and intent.operation=='manual_grippers':
            # The release barrier has just observed fresh device hold. Read it
            # now rather than depending on the coordinator timer's previous
            # feedback sample when handing a held A request back to standby.
            self.control.update_feedback(self.feedback(),self.now())
        if rejected or stopped_failure:self.control.update_feedback(self.feedback(),self.now())
        self.control.complete(intent.token,ok,reason,self.now(),rejected=rejected,stopped_failure=stopped_failure)
        if canceled:
            self.event('PICO_OPERATION_CANCELED',json.dumps(dict(token=intent.token,operation=intent.operation,
                outcome='superseded',reason=reason,simulated_actuator=self.simulation)))
        else:
            self.event('PICO_OPERATION_RESULT',json.dumps(dict(token=intent.token,operation=intent.operation,
                success=ok,reason=reason,read_only_rejection=rejected,simulated_actuator=self.simulation)))

    def tick(self):
        tick_at=time.monotonic()
        if self.last_tick_at is not None and tick_at-self.last_tick_at>.1:
            self.event('PICO_COORDINATOR_TICK_GAP',json.dumps(dict(
                interval_s=tick_at-self.last_tick_at,
                previous_tick_work=getattr(self,'tick_work',{}),
                projected_publish_s=getattr(self,'projected_publish_s',None),
                input_age_s=self.now()-self.control.stamp if math.isfinite(self.control.stamp) else None,
                phase=self.control.phase,seq=self.control.seq)))
        if self.projection_timings and tick_at-self.projection_timings[0][3]>=.3:
            self.flush_projection_timings()
        self.last_tick_at=tick_at
        self.tick_work={}
        for f in tuple(self.waiters):
            if not f.done():f.set_result(None)
        try:
            item=self.validator.poll()
            if item is not None:self.validation_result=item
        except RuntimeError as exc:
            # A's own validation coroutine stops the return if its worker fails.
            # Ground recovery keeps the existing protection until explicitly checked.
            if self.control.pending and self.control.pending.operation=='ground_recovery':self.control.lock(str(exc),self.now())
        feedback=self.feedback()
        if not self.compute_command:
            self.poll_flip_prewarm(feedback.healthy)
        if self.state and not self.state.lease_active and feedback.healthy and feedback.stopped:
            self.handoff_complete=True
        self.control.update_feedback(feedback,self.now());self.control.tick(self.now())
        if self.control.context_at!=self.last_context_at:
            self.last_context_at=self.control.context_at
            self.event('PICO_CONTEXT',json.dumps(self.control.snapshot(self.now())))
        if (self.tool_result and self.tool_result.done() and
                self.control.phase in ('engaging','following','contact_retracting')):
            ended=self.tool_result.result().result
            # The pending follow operation owns cancellation and exact stop proof.
            # Do not let this timer latch its transient pre-target refusal first.
            finishing_follow=(self.control.pending and self.control.pending.operation=='follow' and
                (temporary_capture_refusal(ended.code,ended.accepted_commands) or ended.code in FOLLOW_PAUSE_CODES))
            if (self.control.phase=='following' and not self.control.pending and
                    (nonce:=lift_retry_nonce(ended.code)) is not None):
                self.control.phase,self.control.reason='lift_overload','SHOVEL_LIFT_RETREAT'
                self.control.emit('lift_overload',nonce)
            elif self.control.phase=='contact_retracting' or ended.code.startswith('SHOVEL_HARD_CONTACT_'):
                self.control.finish_hard_contact(ended.code,self.now())
            elif not finishing_follow:
                prefix=('PICO_ARMS_SESSION_ENDED:' if self.control.teleop_mode=='independent_arms'
                        else 'PICO_TOOL_SESSION_ENDED:')
                if (ended.code.startswith('SELF_COLLISION_NEAR_HOLD:') and
                        'STOP_UNCONFIRMED' not in ended.code and not self.control.fault_active):
                    self.control.pause_following(ended.code,self.now())
                elif ended.code in FOLLOW_PAUSE_CODES and not self.control.fault_active:
                    self.control.pause_following(prefix+ended.code,self.now(),require_rest=True)
                else:
                    self.control.lock(prefix+ended.code,self.now())
        for intent in self.control.drain():
            if intent.operation=='record':
                if not self.recording_enabled:
                    self.event('PICO_RECORDING','RECORDING_DISABLED')
                elif self.record_future is None and self.record_client.service_is_ready():
                    self.record_future=self.record_client.call_async(SetBool.Request(data=not self.recording))
                continue
            self.pending_intent=intent
        if self.record_future and self.record_future.done():
            reply=self.record_future.result()
            if reply.success:self.recording=reply.message=='RECORDING_ENABLED'
            self.event('PICO_RECORDING',reply.message);self.record_future=None
        if self.running is not None and self.running.done():self.running=None
        if self.running is None and self.pending_intent is not None:
            intent,self.pending_intent=self.pending_intent,None
            self.running=self.executor.create_task(self.perform(intent))
        if self.base:
            base_started=time.monotonic()
            automatic=self.tick_base_retreat(feedback)
            if automatic is None:
                self.base.tick(self.control, feedback.healthy)
            else:
                self.base.tick(self.control, feedback.healthy, automatic_linear=automatic)
            self.tick_work['base_s']=time.monotonic()-base_started
            self.tick_work['base_detail']=getattr(self.base,'tick_work',{})
        if self.head:
            self.head.tick(self.control, feedback.healthy)
        if self.now()-self.last_status>=.1:
            self.last_status=self.now()
            if self.simulation_demo:
                try:
                    _,q=self.reading()
                    ready=self.prepare_positions
                    prepared=all(abs(q[n]-ready[n])<.003 for g in self.tool_cfg['resource_groups'] for n in self.profile.groups[g])
                    self.control.simulation_fixture(prepared,self.now())
                except RuntimeError:
                    pass
            feedback=self.feedback()
            view=dict(self.control.snapshot(self.now()),run_id=self.run_id,profile_hash=self.profile.digest,vr_source_id=self.control.source,
                source_id=(self.control.source+':'+self.instance_id) if self.control.source else None,
                schema=1,device_backend=self.backend,coordinator_id=self.instance_id,stamp=self.now(),simulated=self.simulation,runtime_mode=self.runtime_mode,
                handoff_complete=self.handoff_complete,gripper_modes=list(feedback.modes),tool_phase=self.tool_phase,recording=self.recording,recording_enabled=self.recording_enabled,
                motion_limit=self.motion_limit if self.control.phase=='following' and 0<=self.now()-self.motion_limit_stamp<=.25 else None,
                physical_gripper_confirmed=None,actuator_feedback='joint_position',
                capabilities=dict(prepare=self.prepare_positions is not None,
                    independent_arms=self.position_contract,mode_switch=self.position_contract,
                    grippers=bool(self.position_ops.config['calibrated'] or self.position_ops.config.get('allow_uncalibrated_direct', False)) if self.position_ops else True,
                    continuous_axial_grasp=self.position_contract,
                    axial_grasp=not self.position_contract and not self.unheld_test),
                measured_grasp_policy='unheld_test' if self.unheld_test else 'enforce',
                tool_grasp_confirmation='unheld_test' if self.unheld_test else 'operator' if self.operator_grasp else 'calibrated',
                direction_reference=getattr(self,'tool_cfg',{}).get('direction_reference','fixed'),
                execution_state=self.state.state if self.state is not None else 'unavailable',
                feedback_age_s=self.now()-seconds(self.state.feedback_stamp) if self.state is not None else None)
            view.update(motion_stopped=feedback.healthy and feedback.stopped,
                tool_ground_policy=self.tool_cfg['demo']['acceptance'].get('ground_policy','required'),
                tool_variant='short_rod' if self.simulation_demo else 'shovel',
                position_scale=self.tool_cfg['position_scale'],rotation_scale=1.,
                mapping_frame='robot_base',control_point='individual_flange' if self.control.teleop_mode=='independent_arms' else
                    'grip_midpoint' if self.simulation_demo or self.tool_cfg.get('vr_tool_mapping')=='hand_line_midpoint' else 'tool_origin',
                orientation_source='individual_wrist' if self.control.teleop_mode=='independent_arms' else
                    'hand_line' if self.simulation_demo or self.tool_cfg.get('vr_tool_mapping')=='hand_line_midpoint' else 'left_wrist',
                model_joints=dict(zip(self.state.joints.name,self.state.joints.position)) if feedback.healthy else None,
                input_max_age_s=self.control.max_age,
                stop_confirmed=((feedback.pause_confirmed or self.control.rest(self.now())) and self.control.pending is None and
                                self.running is None and self.handoff_complete),
                grasp_applied=None if self.control.teleop_mode=='independent_arms' else
                    'right_axial' if self.control.continuous_axial or self.control.virtual else 'rigid')
            if feedback.healthy and self.prepare_positions is not None:
                measured=view['model_joints']
                tolerance=float(self.tool_cfg.get('measured_joint_limit_tolerance_rad',0.))
                view['measured_limit_joints']=[n for n in self.names
                    if n in measured and not self.profile.limits[n][0]-tolerance<=measured[n]<=self.profile.limits[n][1]+tolerance]
                if view['measured_limit_joints']:
                    from snowbot_teleop.control import loading_guide
                    view['operator_guide']=loading_guide(view,feedback.modes)
            view.update(self.input_status(self.now()))
            view['stop_diagnostic']=getattr(self,'stop_diagnostic',None)
            view['ground_recovery']=self.ground_recovery_observation
            view['dump_ground']=getattr(self,'dump_ground',None)
            if self.base:
                view['base'] = self.base.snapshot()
            if self.head:
                view['head'] = self.head.snapshot()
            publish_started=time.monotonic()
            self.display.publish(String(data=json.dumps(view)))
            self.operator_state.publish(String(data=json.dumps(view)))
            self.tick_work['state_publish_s']=time.monotonic()-publish_started
            if self.last_phase!=(self.control.phase,self.control.reason):
                self.last_phase=(self.control.phase,self.control.reason)
                self.event('PICO_STATE',json.dumps(view))
        self.tick_work['total_s']=time.monotonic()-tick_at

    def input_status(self, now):
        """Display the coordinated pair without hiding raw tracking loss."""
        raw = tuple(self.frames.values())
        pair = self.control.frames or ()
        ages = [now-seconds(f.stamp) for f in raw]
        tracking = {f.side: bool(f.valid and 0 <= age <= self.control.max_age)
                    for f, age in zip(raw, ages)}
        same_source = bool(len(raw) == len(pair) == 2 and
                           all(f.source_id == pair[0].source_id for f in raw))
        valid = bool(same_source and all(tracking.values()) and
                     all(f.valid and 0 <= now-f.stamp <= self.control.max_age for f in pair) and
                     all(f.seq >= pair[0].seq for f in raw))
        return dict(tracking_valid=tracking,
                    raw_input_age_s=max(ages, default=None), raw_input_valid=valid,
                    input_pair_pending=bool(valid and any(f.seq != pair[0].seq for f in raw)))

    def destroy_node(self):
        if self.head:
            self.head.stop()
        if self.base:
            self.base.close()
        self.validator.close()
        if self.flip_pool is not None:self.flip_pool.shutdown(wait=False,cancel_futures=True)
        if self.flip_stream is not None:self.flip_stream.close()
        return super().destroy_node()


def main():
    # Configure this process before rclpy.init(); honor an explicit site override.
    # Fast DDS otherwise sends synchronously on the control callback thread.
    os.environ.setdefault('RMW_FASTRTPS_PUBLICATION_MODE','ASYNCHRONOUS')
    spin(PicoNode,threaded=False)
