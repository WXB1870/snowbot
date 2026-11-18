"""The live viewport must reject stale, mixed-mode or malformed feedback."""
from importlib.util import find_spec
from bindu_contracts.resources import package_share
from tests.support.paths import BINDU_ROOT as ROOT
import copy
import importlib.util
from io import StringIO
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
import subprocess
import signal
import shutil
from types import SimpleNamespace as S
from unittest.mock import patch, Mock, MagicMock
from collections import defaultdict

spec = importlib.util.spec_from_file_location('snowbot_live', Path(find_spec('snowbot_bringup.visualization.snowbot_live').origin))
helper = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helper)
webspec = importlib.util.spec_from_file_location('snowbot_web', Path(find_spec('snowbot_bringup.visualization.snowbot_web').origin))
web = importlib.util.module_from_spec(webspec)
webspec.loader.exec_module(web)
entryspec = importlib.util.spec_from_file_location('run_vr_sim', Path(find_spec('snowbot_bringup.runtime.run_vr').origin))
entry = importlib.util.module_from_spec(entryspec)
entryspec.loader.exec_module(entry)


class BrowserControlFailureTests(unittest.TestCase):
    def test_manual_lift_prompts_do_not_claim_ground_contact_or_mode_switching(self):
        html=(package_share('snowbot_bringup')/'web/snowbot.html').read_text()
        js=html[html.index('function explainReason('):html.index('for(const [side,name,keys]')]
        js+=html[html.index('function controlMode('):html.index('function renderControlMode(')]
        code="const phases={},reasons={};\n"+js+"""
const assert=require('node:assert/strict');
const locked={phase:'locked',teleop_mode:'bimanual_tool',reason:'BIMANUAL_MEASURED_GRASP_ERROR',
  stop_confirmed:true,ground_recovery_candidate:true,dual_modes:true};
let s=operatorState(locked,true,true,true,true);
assert.equal(s.key,'X');assert.match(s.status,/人工/);
assert.equal(s.reason,'双手相对误差过大，进入保护。');
assert.match(s.next,/左手 X/);assert.match(s.next,/右手 B 仅复核/);assert.doesNotMatch(s.next,/接近地面|2厘米/);
const active={...locked,phase:'ground_recovery',stop_confirmed:false,ground_recovery:{height_m:.3}};
s=operatorState(active,true,true,true,true);
assert.match(s.reason,/30.0.*仅作参考/);assert.match(s.next,/A\\/B\\/Y 停止/);
let mode=controlMode(active,true);
assert.match(mode.description,/腰部固定/);assert.match(mode.hint,/B 只停止.*不切换模式/);
assert.equal(operatorState({...locked,recovery_required:'device_inspection'},true,true,true,true).key,'B');
assert.equal(operatorState({...locked,stop_failure:{code:'STOP_UNCONFIRMED'}},true,true,true,true).key,'B');
const following={...locked,phase:'following',ground_recovery_candidate:false,reason:'FOLLOWING'};
assert.equal(operatorState(following,true,true,true,true).status,'跟随中');
"""
        result=subprocess.run([shutil.which('node'),'-e',code],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)

    def test_model_waits_for_applied_feedback_and_marks_held_frames(self):
        node=shutil.which('node')
        self.assertIsNotNone(node, 'Node is required for this browser logic check')
        html=(package_share('snowbot_bringup')/'web/snowbot.html').read_text()
        js=html[html.index('function modelViewState('):html.index('function render(data,online)')]
        code="const finite=Number.isFinite;\n"+js+"""
const assert=require('node:assert/strict');
const state={valid:true,server_time:10,model:{updated_at:10,applied_frames:0,pose_source:'model_preview'}};
assert.equal(modelViewState(state,true,true,10),'waiting');
state.model.pose_source='measured';
assert.equal(modelViewState(state,true,true,10),'waiting');
state.model.applied_frames=1;
assert.equal(modelViewState(state,true,true,10),'live');
state.model.pose_source='last_measured';
assert.equal(modelViewState(state,true,true,10),'held');
state.model.pose_source='measured';state.valid=false;
assert.equal(modelViewState(state,true,true,10),'held');
state.valid=true;state.model.updated_at=7;
assert.equal(modelViewState(state,true,true,10),'held');
state.model.updated_at=11;
assert.equal(modelViewState(state,true,true,10),'held');
state.model.updated_at=10;
assert.equal(modelViewState(state,false,true,10),'held');
assert.equal(modelViewState(state,true,false,10),'disconnected');
assert.equal(modelViewState(state,true,true,0),'loading');
assert.equal(modelViewState({valid:true,server_time:10},true,true,10),'waiting');
"""
        result=subprocess.run([node,'-e',code],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)

    def test_startup_failure_feedback_loss_and_web_disconnect_have_separate_status(self):
        node=shutil.which('node')
        self.assertIsNotNone(node, 'Node is required for this browser logic check')
        html=(package_share('snowbot_bringup')/'web/snowbot.html').read_text()
        js=html[html.index('function operatorState('):html.index('for(const [side,name,keys]')]
        js+=html[html.index('function controlMode('):html.index('function renderControlMode(')]
        code="const phases={};const explainReason=r=>r;\n"+js+"""
const assert=require('node:assert/strict');
const p={phase:'locked',reason:'PICO_STOP_UNCONFIRMED',stop_confirmed:false};
const e={execution:'FAILED',task_id:'startup_hold'};
let s=operatorState(p,true,true,true,true,e);
assert.equal(s.status,'启动接管失败');assert.match(s.reason,/关节反馈正常/);assert.equal(s.key,'');
assert.match(s.next,/不能进入准备/);
assert.equal(operatorState(p,true,false,true,true,e).status,'关节反馈不可用');
assert.equal(operatorState(p,false,true,true,true,e).status,'网页连接中断');
assert.equal(operatorState(p,true,true,false,true,e).status,'遥操作状态未知');
assert.equal(operatorState(p,true,true,true,true,{}).status,'停止未确认');
const stream={...p,stop_confirmed:true,fault_active:true,first_fault:{code:'COMMAND_TIMEOUT'}};
assert.equal(operatorState(stream,true,true,true,true).reason,'COMMAND_TIMEOUT');
assert.equal(operatorState(stream,true,true,true,true).key,'B');
const device={...stream,recovery_required:'device_inspection'};
assert.equal(operatorState(device,true,true,true,true).key,'B');
assert.match(operatorState(device,true,true,true,true).next,/排除.*异常.*按 B.*复核/);
assert.match(operatorState(device,true,true,true,true).next,/仅恢复待命/);
const failed={...stream,stop_failure:{code:'STOP_UNCONFIRMED'}};
assert.equal(operatorState(failed,true,true,true,true).key,'B');
assert.match(operatorState(failed,true,true,true,true).next,/未确认时保持锁定/);
assert.equal(operatorState(failed,true,true,true,true).reason,'COMMAND_TIMEOUT');
for(const mode of ['independent_arms','bimanual_tool']){
  for(const fault of [device,failed,{...device,stop_confirmed:false},
      {...failed,stop_confirmed:false},{...stream,stop_confirmed:false,reason:'RECOVERY_BLOCKED:PICO_RECOVERY_STOP_NOT_CONFIRMED'}]){
    const view=controlMode({...fault,teleop_mode:mode},true);
    assert.equal(view.key,true);assert.match(view.hint,/按 B.*复核/);
    assert.equal(controlMode({...fault,teleop_mode:mode},false).key,false);
  }
  const waiting=controlMode({phase:'locked',teleop_mode:mode,stop_confirmed:false},true);
  assert.equal(waiting.key,false);
  assert.match(waiting.hint,/等待停稳确认/);
}
"""
        result=subprocess.run([node,'-e',code],capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)


class ModelVisibilityTests(unittest.TestCase):
    def test_waiting_first_feedback_loss_and_recovery_keep_measured_pose_semantics(self, geometry_kind='rod', load_failure=None):
        import hashlib
        import threading
        import numpy as np
        stop=threading.Event();clock={'now':10.};frames=[];published=[]
        nodes=defaultdict(Mock);viewer=MagicMock();viewer.__getitem__.side_effect=nodes.__getitem__
        model=S(names=['universe','joint'],nq=1,joints=[None,S(idx_q=0)],getJointId=lambda n:1,
                getFrameId=lambda n:0)
        vis=Mock();vis.data=S(oMf=[S(homogeneous=np.eye(4))])
        class Again(Exception):pass
        if load_failure:
            def fail_load(**kwargs):
                if load_failure=='cancel':stop.set()
                raise Again('no bridge reply')
            vis.loadViewerModel.side_effect=fail_load
        vis.display.side_effect=lambda q:frames.append(q.copy())
        pin=S(buildModelsFromUrdf=lambda *a,**kw:(model,None,None),neutral=lambda m:np.zeros(1),
              updateFramePlacements=Mock())
        geom=Mock();meshcat=S(Visualizer=lambda **kw:viewer,geometry=geom)
        config=dict(left_to_tool=np.eye(4).ravel().tolist(),left_frame='left',right_frame='right',
            demo=dict(ground={'z_in_base_m':0.},shaft_axis_in_tool=[0,0,1],grip_offset_m=[0,0,0],
                      shaft_from_left_grip_m=[-.1,.1],shaft_radius_m=.01,geometry_kind=geometry_kind))
        def server(*args):
            args[4].put(('local','http://local/'))
            args[8].publish=lambda state:published.append(state)
            if geometry_kind=='none':args[5].put(dict(action='tool',enabled=True))
        fake_thread=lambda target,**kw:S(start=target,is_alive=lambda:not stop.is_set(),join=Mock())
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'model.urdf';path.write_text('<robot name="test"/>')
            meta=dict(schema=1,run_id='run',profile_hash='profile',runtime_mode='simulation',
                device_backend='kinematic',valid=True,written_at=10.,feedback_stamp=10.,q={'joint':.2},
                display_urdf=str(path),display_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                joint_names=['joint'],pico={'run_id':'run','stamp':10.,'teleop_mode':'bimanual_tool'},instance_id='executor')
            calls=[]
            def read():
                index=len(calls);calls.append(index)
                if index==0:return dict(meta)  # Metadata before scene construction.
                if index in (1,2):
                    nodes['snowbot'].set_property.assert_called_with('visible',False)
                    for side in ('left','right'):
                        nodes[side+'_tip'].set_property.assert_called_with('visible',False)
                else:nodes['snowbot'].set_property.assert_called_with('visible',True)
                if index==1:return dict(meta,valid=False,q={})
                if index==2:return dict(meta)
                if index==3:return dict(meta,feedback_stamp=9.)
                clock['now']=10.1;stop.set()
                return dict(meta,written_at=10.1,feedback_stamp=10.1,q={'joint':.3})
            args=S(run_id='run',runtime_mode='simulation',device_backend='kinematic',startup_timeout=1.,
                   output=directory,trace_file=None,port=0,duration=0.)
            modules={'pinocchio':pin,'pinocchio.visualize':S(MeshcatVisualizer=lambda *a:vis),
                     'meshcat':meshcat,'meshcat.geometry':geom,'zmq':S(RCVTIMEO=1,SNDTIMEO=2,Again=Again)}
            with patch.dict(sys.modules,modules),patch.object(web,'meshcat_urdf',return_value=path), \
                    patch('snowbot_bringup.visualization.snowbot_live.display_tool_config',return_value=config), \
                    patch.object(web,'_server',side_effect=server), \
                    patch.object(web.threading,'Thread',side_effect=fake_thread), \
                    patch.object(web.time,'time',side_effect=lambda:clock['now']), \
                    patch.object(web.time,'monotonic',side_effect=lambda:clock['now']), \
                    patch.object(web.time,'sleep'):
                if load_failure=='timeout':
                    with self.assertRaises(Again):web.serve(args,read_state=read,stop=stop)
                else:web.serve(args,read_state=read,stop=stop)
        if load_failure:
            viewer.window.zmq_socket.close.assert_called_once_with(linger=0)
            self.assertTrue(stop.is_set())
            return
        self.assertEqual([float(q[0]) for q in frames],[0.,.2,.3])
        self.assertEqual([s['pose_source'] for s in published],
                         ['waiting_for_feedback','measured','last_measured','measured'])
        self.assertEqual([s['applied_frames'] for s in published],[0,1,1,2])
        self.assertTrue(all(s['robot_commands_published']==0 for s in published))
        if geometry_kind=='none':
            geom.Cylinder.assert_not_called()
            geom.Box.assert_not_called()
            nodes['shovel'].delete.assert_called_once()
            self.assertTrue(all(not s['tool_visible'] for s in published))

    def test_unconfigured_tool_has_no_mesh_and_cannot_be_toggled_visible(self):
        self.test_waiting_first_feedback_loss_and_recovery_keep_measured_pose_semantics('none')

    def test_cancel_during_model_load_closes_without_timeout_traceback(self):
        self.test_waiting_first_feedback_loss_and_recovery_keep_measured_pose_semantics(load_failure='cancel')

    def test_model_load_timeout_without_cancel_is_reported(self):
        self.test_waiting_first_feedback_loss_and_recovery_keep_measured_pose_semantics(load_failure='timeout')


class LiveFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.data = dict(schema=1, run_id='run', profile_hash='profile', runtime_mode='simulation',
                         device_backend='kinematic', valid=True, written_at=10., feedback_stamp=10., q={'joint':.2})

    def validate(self, value, now=10.1):
        return helper.validate_state(value, now, 'run', 'profile', ('joint',))

    def test_fresh_complete_feedback_is_displayable(self):
        self.assertEqual(self.validate(self.data), {'joint':.2})

    def test_real_feedback_requires_explicit_matching_backend(self):
        real=dict(self.data,runtime_mode='real',device_backend='snowbot_vendor')
        self.assertEqual(helper.validate_state(real,10.1,'run','profile',('joint',),'real','snowbot_vendor'),{'joint':.2})
        with self.assertRaises(ValueError):self.validate(real)
        with self.assertRaises(ValueError):
            helper.validate_state(self.data,10.1,'run','profile',('joint',),'real','snowbot_vendor')

    def test_recent_file_does_not_refresh_old_device_feedback(self):
        for field in ('feedback_stamp', 'written_at'):
            for value in (9., 11., float('nan')):
                changed = dict(self.data, **{field:value})
                with self.subTest(field=field,value=value), self.assertRaisesRegex(ValueError,'STALE'):
                    self.validate(changed)

    def test_identity_and_real_or_external_feedback_are_rejected(self):
        for field,value in (('schema',2),('run_id','old'),('profile_hash','other'),
                            ('runtime_mode','real'),('device_backend','external_simulation'),('valid',False)):
            with self.subTest(field=field), self.assertRaisesRegex(ValueError,'IDENTITY'):
                self.validate(dict(self.data, **{field:value}))

    def test_missing_extra_or_nonfinite_joints_are_rejected(self):
        for q in ({}, {'joint':.2,'extra':0.}, {'joint':float('nan')}, {'joint':True}):
            with self.subTest(q=q), self.assertRaisesRegex(ValueError,'LAYOUT'):
                self.validate(dict(self.data,q=q))


class WebFeedbackTests(unittest.TestCase):
    def test_joint_targets_stay_separate_from_measured_feedback_and_stale_views(self):
        data=dict(self.data,joint_targets={'joint':.3})
        view=self.project(data)
        self.assertEqual(view['joint_comparison'][0]['measured'],.2)
        self.assertEqual(view['joint_comparison'][0]['target'],.3)
        self.assertNotIn('joint_comparison',self.project(data,10.7))
        self.assertFalse(self.project(dict(data,joint_targets={'joint':float('nan')}))['joint_comparison'])

    def test_pdo_faults_are_visible_independently_and_old_views_are_marked_stale(self):
        pdo=dict(available=True,pdo_valid=True,checked_at=10.,fault_mask=1,fault_axes=['L1'],
                 fault_mask_complete=True,reasons=['DRIVE_FAULT'])
        data=dict(self.data,runtime_mode='real',device_backend='snowbot_vendor',pdo=pdo)
        view=web.project_state(data,10.1,dict(data))
        self.assertTrue(view['pdo']['pdo_valid'])
        self.assertEqual(view['pdo']['fault_axes'],['L1'])
        stale=web.project_state(data,10.3,dict(data))
        self.assertFalse(stale['pdo']['pdo_valid'])
        self.assertIn('PDO_VIEW_STALE',stale['pdo']['reasons'])
        self.assertEqual(data['pdo']['reasons'],['DRIVE_FAULT'])
        self.assertNotIn('pdo',self.project(dict(self.data,pdo=pdo)))

    def test_fresh_measured_pose_keeps_execution_fault_visible(self):
        p=dict(self.data['pico'],phase='locked',reason='PICO_STOP_UNCONFIRMED:vendor_hold',
               motion_stopped=False,stop_confirmed=False)
        data=dict(self.data,execution='FAILED',task_id='startup_hold',stop_failures=['vendor_hold'],code='STOP_UNCONFIRMED:vendor_hold',pico=p)
        view=self.project(data)
        self.assertTrue(view['valid'])
        self.assertEqual(view['code'],'STOP_UNCONFIRMED:vendor_hold')
        self.assertEqual(view['task_id'],'startup_hold')
        self.assertEqual(view['stop_failures'],['vendor_hold'])
        self.assertEqual(view['pico']['reason'],p['reason'])
        self.assertFalse(view['pico']['stop_confirmed'])
        self.assertFalse(self.project(data,10.7)['valid'])

    def test_error_samples_require_fresh_matching_feedback_and_pico_identity(self):
        metric=dict(valid=True,stamp=10.,coupled=[2.,.1])
        data=dict(self.data,end_effector_errors=metric)
        self.assertEqual(self.project(data)['end_effector_errors'],metric)
        self.assertNotIn('end_effector_errors',self.project(data,10.3))
        self.assertNotIn('end_effector_errors',self.project(dict(data,valid=False)))
        self.assertNotIn('end_effector_errors',self.project(dict(data,pico=dict(data['pico'],run_id='old'))))
        self.assertNotIn('end_effector_errors',self.project(dict(data,end_effector_errors=dict(metric,stamp=9.7))))

    def setUp(self):
        LiveFeedbackTests.setUp(self)
        self.data.update(joint_names=['joint'],instance_id='executor',pico=dict(
            run_id='run',profile_hash='profile',runtime_mode='simulation',stamp=10.,
            input_age_s=.02,raw_input_age_s=.02,input_fresh=True,
            controller_states={'left':dict(valid=True,buttons=1,squeeze=1.,trigger=0.)}))

    def project(self,data,now=10.1):
        with patch.dict(sys.modules,{'snowbot_bringup.visualization.snowbot_live':helper}):
            return web.project_state(data,now,self.data)

    def test_executor_restart_is_not_silently_displayed(self):
        view=self.project(dict(self.data,instance_id='new-executor'))
        self.assertFalse(view['valid'])
        self.assertEqual(view['code'],'LIVE_EXECUTOR_CHANGED')

    def test_browser_refresh_does_not_refresh_input_values(self):
        view=self.project(self.data,10.3)
        self.assertTrue(view['valid'])
        self.assertFalse(view['pico']['input_fresh'])
        self.assertIsNone(view['pico']['controller_states']['left']['buttons'])
        self.assertEqual(self.data['pico']['controller_states']['left']['buttons'],1)

    def test_stale_or_mixed_session_pico_is_hidden(self):
        for value in (dict(self.data['pico'],stamp=9.),dict(self.data['pico'],run_id='another')):
            view=self.project(dict(self.data,pico=value))
            self.assertTrue(view['valid'])
            self.assertFalse(view['pico_fresh'])
            self.assertEqual(view['pico'],{})

    def test_coalesced_button_click_is_logged_once(self):
        with tempfile.TemporaryDirectory() as directory:
            log=web.EventLog(Path(directory)/'events.jsonl')
            s=self.project(self.data)
            p=s['pico'];p.update(phase='tool_standby',reason='READY',source_id='controller',raw_input_valid=True)
            p['controller_states']['left']['button_edges']=[0]*8
            log.sample(s)
            before=len(log.events)
            s=copy.deepcopy(s);s['pico']['controller_states']['left']['button_edges']=[1,1,0,0,0,0,0,0]
            log.sample(s);log.sample(s)
            self.assertEqual(len(log.events)-before,2)
            self.assertEqual([e['message'] for e in log.events[-2:]],['左 X 按下','左 X 松开'])
            log.close()
            saved=[json.loads(line) for line in log.path.read_text().splitlines()]
            self.assertEqual(saved,log.events)

    def test_web_events_queue_without_disk_wait_and_keep_the_existing_jsonl_format(self):
        from snowbot_bringup.visualization import snowbot_diagnostics as diagnostics
        import threading
        gate=threading.Event();original=diagnostics.DiagnosticWriter.run
        def delayed(writer):gate.wait(2.);original(writer)
        with tempfile.TemporaryDirectory() as directory,patch.object(diagnostics.DiagnosticWriter,'run',delayed):
            log=web.EventLog(Path(directory)/'events.jsonl')
            try:
                for i in range(10):
                    s=self.project(self.data);s['pico']['reason']=str(i);log.sample(s)
                self.assertEqual(log.writer.status()['written'],0)
                self.assertGreater(log.writer.status()['queued'],0)
            finally:gate.set();log.close()
            saved=[json.loads(line) for line in log.path.read_text().splitlines()]
            self.assertEqual(saved,log.events)
            self.assertEqual(log.writer.status()['dropped'],0)
            self.assertFalse(json.loads((log.path.parent/'web-log-health.json').read_text())['active'])

    def test_empty_cad_mesh_is_omitted_without_removing_its_link(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'urdf').mkdir()
            (root/'empty.STL').write_bytes(b'0'*80+b'\x00'*4)
            source=root/'urdf'/'model.urdf'
            source.write_text(f'<robot name="r"><link name="head"><visual><geometry><mesh filename="{root}/empty.STL"/></geometry></visual></link></robot>')
            target=web.meshcat_urdf(source,root)
            self.assertIn('name="head"',target.read_text())
            self.assertNotIn('<visual>',target.read_text())

    def test_memory_events_are_bounded_and_exportable_without_disk(self):
        log = web.EventLog()
        for i in range(400):
            state = self.project(self.data)
            state['pico']['reason'] = str(i)
            log.sample(state)
        self.assertIsNone(log.path)
        self.assertEqual(len(log.events), 300)
        self.assertEqual(log.events[-1]['reason'], '399')

    def test_shared_snapshot_is_detached_and_never_refreshes_feedback(self):
        store = helper.LatestState()
        store.publish(self.data)
        self.data['q']['joint'] = 9.
        first = store.read()
        self.assertEqual(first['q']['joint'], .2)
        first['q']['joint'] = 8.
        self.assertEqual(store.read()['q']['joint'], .2)
        self.assertFalse(self.project(store.read(), now=11.)['valid'])


class ToolDisplayPoseTests(unittest.TestCase):
    def setUp(self):
        import numpy as np
        self.np = np
        self.left = np.eye(4)
        self.left[:3, :3] = [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]
        self.left[:3, 3] = [.2, .3, .4]
        self.mount = np.eye(4)
        self.mount[0, 3] = .1
        self.data = dict(device_backend='external_simulation', run_id='run', profile_hash='profile',
                         pico=dict(load_state='empty', teleop_mode='bimanual_tool'),
                         physics=dict(stamp=10., run_id='run', profile_hash='profile', tool_present=False))

    def test_tool_is_hidden_outside_coupled_mode_even_when_physically_present(self):
        for backend in ('external_simulation', 'kinematic', 'snowbot_vendor'):
            for mode in ('independent_arms', None):
                data = dict(self.data, device_backend=backend, pico=dict(teleop_mode=mode),
                            physics=dict(self.data['physics'], tool_present=True))
                with self.subTest(backend=backend, mode=mode):
                    self.assertEqual(web.tool_display_pose(data, self.left, self.mount, 10.1),
                                     (None, 'inactive'))

    def test_unloaded_tool_has_measured_left_frame_preview_in_all_backends(self):
        before = copy.deepcopy(self.data)
        for backend in ('external_simulation', 'kinematic', 'snowbot_vendor'):
            with self.subTest(backend=backend):
                pose, source = web.tool_display_pose(dict(self.data, device_backend=backend),
                                                    self.left, self.mount, 10.1)
                self.np.testing.assert_allclose(pose[:3, 3], [.2, .4, .4])
                self.np.testing.assert_allclose(pose[:3, :3], self.left[:3, :3])
                self.assertEqual(source, 'preview')
        self.assertEqual(self.data, before)

    def test_installed_physical_tool_uses_its_measured_pose_instead_of_fk(self):
        actual = self.np.eye(4)
        actual[:3, 3] = [.9, .8, .7]
        self.data['physics'].update(tool_present=True, tool_pose=actual.ravel().tolist())
        pose, source = web.tool_display_pose(self.data, self.left, self.mount, 10.1)
        self.np.testing.assert_allclose(pose, actual)
        self.assertEqual(source, 'measured')

    def test_stale_missing_or_other_session_physics_does_not_become_a_preview(self):
        for change in (dict(stamp=9.), dict(stamp=11.), dict(run_id='other'),
                       dict(profile_hash='other')):
            data = dict(self.data, physics=dict(self.data['physics'], **change))
            self.assertEqual(web.tool_display_pose(data, self.left, self.mount, 10.1),
                             (None, 'unavailable'))
        self.assertEqual(web.tool_display_pose(dict(self.data, physics={}),
                                              self.left, self.mount, 10.1),
                         (None, 'unavailable'))

    def test_invalid_measured_tool_pose_cannot_fall_back_to_fk(self):
        self.data['physics'].update(tool_present=True, tool_pose=[0.] * 16)
        with self.assertRaisesRegex(ValueError, 'DISPLAY_ERROR_TRANSFORM'):
            web.tool_display_pose(self.data, self.left, self.mount, 10.1)


class SimulationEntryTests(unittest.TestCase):
    def test_execution_override_validates_the_effective_backend_before_launch(self):
        simulation=package_share('snowbot_bringup')/'config/deployments/snowbot_vr_sim.json'
        for extra in ([],['--physics']):
            with self.subTest(extra=extra),self.assertRaisesRegex(ValueError,'BACKEND_NOT_IMPLEMENTED'):
                entry.parse_args(['--config',str(simulation),'--execution-mode','impedance',*extra])

    def test_startup_lock_is_shared_and_released(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(entry.tempfile,'gettempdir',return_value=directory):
            with entry.startup_lock('42','/snowbot/',inherit=True) as lock:
                self.assertTrue(entry.os.get_inheritable(lock.fileno()))
                with self.assertRaisesRegex(RuntimeError,'已有启动器运行'):
                    entry.startup_lock(42,'snowbot')
            with entry.startup_lock(42,'snowbot') as lock:
                self.assertFalse(entry.os.get_inheritable(lock.fileno()))

    def setUp(self):
        environment = patch.dict(entry.os.environ)
        environment.start()
        self.addCleanup(environment.stop)
        entry.os.environ.pop('BINDU_VR_CONFIG', None)
        entry.os.environ.pop('BINDU_VR_ENV', None)
        # Only the package index is replaced; configuration/model validation is real.
        shares={name:str(package_share(name)) for name in ('snowbot_bringup','snowbot_description')}
        packages=S(get_package_share_directory=lambda name: str(ROOT/'src/integration/bindu_runtime')
                   if name=='bindu_runtime' else shares[name])
        index=patch.dict(sys.modules,{'ament_index_python':S(packages=packages),
                                     'ament_index_python.packages':packages})
        index.start();self.addCleanup(index.stop)
        revision=patch.object(entry.subprocess,'check_output',return_value='fixture_tool_revision\n')
        revision.start();self.addCleanup(revision.stop)

    def test_incompatible_pico_timing_is_rejected_before_launch(self):
        template=package_share('snowbot_bringup')/'config/deployments/snowbot_vr_real.json'
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);parameters=root/'parameters.json';site=root/'site.json'
            recipe=json.loads(template.read_text());recipe['arguments']['parameters_config']=str(parameters)
            site.write_text(json.dumps(recipe))
            for values,code in (({'prepare_command_period_s':.2},'SNOWBOT_PREPARE_TIMING'),
                                ({'renewal_period_s':3.},'SNOWBOT_PICO_RENEWAL_TIMING')):
                parameters.write_text(json.dumps({'pico':values}))
                with self.subTest(values=values),self.assertRaisesRegex(ValueError,code):
                    entry.parse_args(['--config',str(site)])
            parameters.write_text(json.dumps({'pico':{'prepare_command_period_s':.2}}))
            parameters.write_text(json.dumps({'pico':{'prepare_command_period_s':.2},
                                               'execution':{'target_stream_brake_lead_s':.04}}))
            parsed=entry.parse_args(['--config',str(site)])
            self.assertNotIn('target_stream_brake_lead_s',parsed.deployment)
            self.assertEqual(parsed.runtime_parameters['execution']['target_stream_brake_lead_s'],.04)
            recipe['arguments']['target_stream_brake_lead_s']=.12;site.write_text(json.dumps(recipe))
            with self.assertRaisesRegex(ValueError,'SNOWBOT_BRAKE_LEAD_MOVED'):
                entry.parse_args(['--config',str(site)])

    def test_missing_or_invalid_grasp_confirmation_is_rejected_before_start(self):
        from snowbot_hardware.parameters import load_mode_config
        share=package_share('snowbot_bringup')
        for suffix,mode in (('real','real'),('sim','simulation')):
            recipe=json.loads((share/f'config/deployments/snowbot_vr_{suffix}.json').read_text())
            selected=load_mode_config(share/'config/robots/snowbot/control/teleop.json',mode)
            with tempfile.TemporaryDirectory() as directory:
                root=Path(directory);pico=root/'teleop.json';site=root/'site.json'
                recipe['arguments']['pico_config']=str(pico);site.write_text(json.dumps(recipe))
                for policy in (None,'unsupported'):
                    bad=dict(selected)
                    if policy is None:bad.pop('tool_grasp_confirmation')
                    else:bad['tool_grasp_confirmation']=policy
                    pico.write_text(json.dumps(bad))
                    with self.subTest(mode=mode,policy=policy),self.assertRaisesRegex(ValueError,'PICO_TOOL_GRASP_CONFIRMATION_CONFIG'):
                        entry.parse_args(['--config',str(site)])

    def test_local_default_recipe_and_explicit_override(self):
        fallback=package_share("snowbot_bringup")/'config/deployments/snowbot_vr_sim.json'
        with tempfile.TemporaryDirectory() as directory:
            base=Path(directory)
            recipe=json.loads(fallback.read_text())
            recipe['arguments'].pop('parameters_config',None)
            recipe['arguments'].update(host='0.0.0.0',cert_file='server.crt',key_file='server.key')
            for name in ('server.crt','server.key'):
                (base/name).touch()
            config=base/'site.json'
            config.write_text(json.dumps(recipe))
            with patch.dict(entry.os.environ,{'BINDU_VR_CONFIG':str(config)}):
                args=entry.parse_args([])
                control,display=entry.commands(args)
                self.assertEqual(args.config,config)
                self.assertEqual(args.host,'0.0.0.0')
                self.assertEqual(Path(args.cert_file),(base/'server.crt').resolve())
                self.assertEqual(Path(args.key_file),(base/'server.key').resolve())
                self.assertIn('host:=0.0.0.0',control)
                selected=str(package_share('snowbot_bringup')/'config/robots/snowbot/control/runtime_parameters.json')
                self.assertEqual(args.deployment['parameters_config'],selected)
                self.assertIn('parameters_config:='+selected,control)
                self.assertEqual(display[display.index('--parameters-config')+1],selected)
                explicit=entry.parse_args(['--config',str(fallback)])
                self.assertEqual(explicit.host,'127.0.0.1')
                self.assertEqual(explicit.cert_file,'')

    def test_physics_selects_external_feedback_and_keeps_browser(self):
        args=entry.parse_args(['--physics','--run-id','physics_test'])
        physics,control,display=entry.commands(args)
        self.assertIn('--vr',physics)
        self.assertEqual(Path(physics[1]),package_share('snowbot_bringup')/'launch/run_vr_physics.sh')
        self.assertIn('device_backend:=external_simulation',control)
        self.assertEqual(display[display.index('--device-backend')+1],'external_simulation')
        self.assertIn('--dashboard',display)

    def test_runtime_helpers_import_without_repository_tools_or_source_selection(self):
        code='''
import importlib.abc,sys
class BlockTools(importlib.abc.MetaPathFinder):
    def find_spec(self,fullname,path=None,target=None):
        if fullname.split('.')[0]=='tools':raise ModuleNotFoundError('source tools import: '+fullname)
sys.meta_path.insert(0,BlockTools())
from snowbot_bringup.runtime import runtime_check
from snowbot_bringup.simulation import scene,physics,kinematic_scene
'''
        env=dict(os.environ,PYTHONPATH=os.pathsep.join(sys.path))
        env.pop('BINDU_FRAMEWORK_SOURCE',None);env.pop('BINDU_APPLICATION_SOURCE',None)
        with tempfile.TemporaryDirectory() as directory:
            result=subprocess.run([sys.executable,'-c',code],cwd=directory,env=env,capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)

    def test_real_recipe_cannot_enable_isaac(self):
        root=ROOT
        with self.assertRaises(SystemExit):
            entry.parse_args(['--physics','--config',str(package_share('snowbot_bringup')/'config/deployments/snowbot_vr_real.json')])

    def test_device_selection_propagates_to_control_and_display(self):
        root=ROOT
        args=entry.parse_args(['--config',str(package_share('snowbot_bringup')/'config/deployments/snowbot_vr_real.json'),'--execution-mode','impedance'])
        control,display=entry.commands(args)
        self.assertIn('runtime_mode:=real',control)
        self.assertIn('device_backend:=snowbot_vendor',control)
        self.assertIn('command_enabled:=false',control)
        self.assertFalse(any(value.startswith('position_contract:=') for value in control))
        self.assertIn('execution_mode:=impedance',control)
        self.assertNotIn('pico_simulation_demo:=true',control)
        self.assertEqual(display[display.index('--runtime-mode')+1],'real')
        self.assertEqual(display[display.index('--device-backend')+1],'snowbot_vendor')

    def test_explicit_real_write_enable_initializes_components_without_preflight(self):
        recipe=package_share("snowbot_bringup")/'config/deployments/snowbot_vr_real.json'
        before=recipe.read_bytes()
        args=entry.parse_args(['--config',str(recipe),'--enable-commands'])
        self.assertEqual(args.deployment['command_enabled'],'true')
        self.assertIn('command_enabled:=true',entry.commands(args)[0])
        with tempfile.TemporaryDirectory() as directory:
            args.output=Path(directory)/'rejected'
            with patch.object(entry,'check',side_effect=AssertionError('unexpected preflight')) as preflight, \
                    patch.object(entry.subprocess,'Popen',side_effect=RuntimeError('component initialization')) as start:
                with self.assertRaisesRegex(RuntimeError,'component initialization'):entry.run(args)
                preflight.assert_not_called()
                start.assert_called_once()
            record=json.loads((args.output/'session.json').read_text())
            self.assertEqual(record['failed_phase'],'starting_processes')
            self.assertEqual(record['error']['message'],'component initialization')
            self.assertEqual(record['effective_arguments']['command_enabled'],'true')
            self.assertEqual(record['vr_ground_limit'], {'min_clearance_m':.1, 'path':str(recipe.resolve())})
            self.assertIn('vr_min_ground_clearance_m:=0.1', start.call_args.args[0])
        self.assertEqual(recipe.read_bytes(),before)

    def test_write_enable_rejects_simulation_physics_and_load_declaration(self):
        recipe=package_share("snowbot_bringup")/'config/deployments/snowbot_vr_real.json'
        for argv in (['--enable-commands'],
                     ['--config',str(recipe),'--enable-commands','--physics'],
                     ['--config',str(recipe),'--enable-commands','--declare-load','empty']):
            with self.subTest(argv=argv),patch('sys.stderr'),self.assertRaises(SystemExit):
                entry.parse_args(argv)

    def test_partial_start_failure_stops_already_started_control(self):
        with tempfile.TemporaryDirectory() as directory:
            args = entry.parse_args(['--output', str(Path(directory)/'run'), '--no-diagnostics',
                                     '--namespace', 'test_'+Path(directory).name])
            control = object()
            with patch.object(entry, 'check'), patch.object(entry.subprocess, 'Popen',
                    side_effect=[control, OSError('display could not start')]), \
                    patch.object(entry, 'stop_group', return_value=True) as stop:
                with self.assertRaisesRegex(OSError, 'display could not start'):
                    entry.run(args)
                stop.assert_called_once_with(control)

    def test_session_freezes_build_identity_and_effective_configuration(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);build=root/'build.json'
            installed=dict(ready=True,native_process_exit_success=True,source_sha256='installed',
                           source_revisions={'bindu':{'commit':'built_revision','dirty':False}})
            build.write_text(json.dumps(installed))
            template=package_share('snowbot_bringup')/'config/deployments/snowbot_vr_real.json'
            parameters=root/'parameters.json';parameters.write_text(json.dumps({'diagnostics':{'chunk_bytes':1024}}))
            selected=json.loads(template.read_text());selected['arguments']['parameters_config']=str(parameters)
            recipe=root/'site.json';recipe.write_text(json.dumps(selected))
            args=entry.parse_args(['--config',str(recipe),'--enable-commands','--namespace','cli_namespace',
                                  '--output',str(root/'run'),'--duration','.001','--no-diagnostics'])
            with patch.dict(entry.os.environ,BINDU_VR_ENV=str(root/'env.sh')), \
                    patch.object(entry,'check',return_value={}), \
                    patch.object(entry.subprocess,'Popen',return_value=S(poll=lambda:None)), \
                    patch.object(entry,'stop_group',return_value=True):
                self.assertEqual(entry.run(args),0)
            build.write_text('{"source_sha256":"next_build"}')
            record=json.loads((args.output/'session.json').read_text())
            self.assertEqual(record['installed_build']['record'],installed)
            self.assertEqual(record['configuration']['arguments']['namespace'],'cli_namespace')
            self.assertEqual(record['configuration']['arguments']['command_enabled'],'true')
            self.assertEqual(record['configs']['deployment']['content']['arguments']['command_enabled'],False)
            self.assertIn('display_urdf',record['configuration']['sources'])
            self.assertEqual(record['diagnostic_chunk_bytes'],1024)
            self.assertEqual(record['runtime_parameters']['diagnostics']['chunk_bytes'],1024)
            self.assertEqual(record['runtime_parameters']['pico']['prepare_button_hold_s'],1.)
            self.assertEqual(record['phase'],'finished')

    def test_check_leaves_no_run_directory_and_existing_output_is_preserved(self):
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)/'run'
            args=entry.parse_args(['--check','--output',str(output)])
            with patch.object(entry,'check',return_value={}),patch.object(entry.subprocess,'Popen') as start:
                self.assertEqual(entry.run(args),0)
                start.assert_not_called()
            self.assertFalse(output.exists())
            output.mkdir();marker=output/'session.json';marker.write_text('previous session')
            args.check=False
            with self.assertRaises(FileExistsError):entry.run(args)
            self.assertEqual(marker.read_text(),'previous session')

    def test_managed_run_records_the_machine_clearance_source(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            output = root/'vr-run'
            output.mkdir()
            recipe = output/'site.json'
            template = package_share('snowbot_bringup')/'config/deployments/snowbot_vr_real.json'
            selected = json.loads(template.read_text())
            selected['arguments']['vr_min_ground_clearance_m'] = 0.0
            recipe.write_text(json.dumps(selected))
            source = root/'orin.json'
            args = entry.parse_args(['--config', str(recipe), '--ground-clearance-source', str(source),
                                     '--machine-config-source', str(source),
                                     '--output', str(output), '--duration', '.001', '--no-diagnostics'])
            with patch('snowbot_bringup.visualization.snowbot_diagnostics.access_host', return_value='127.0.0.1'), \
                    patch.object(entry.subprocess, 'Popen', return_value=S(poll=lambda: None)), \
                    patch.object(entry, 'stop_group', return_value=True):
                self.assertEqual(entry.run(args), 0)
                with self.assertRaises(FileExistsError):
                    entry.run(args)
            record = json.loads((output/'session.json').read_text())
            self.assertEqual(record['vr_ground_limit'], dict(min_clearance_m=0.0, path=str(source)))
            self.assertEqual(record['machine_config'], str(source))
            self.assertEqual(record['configuration']['sources']['deployment']['path'], str(recipe))

    def test_partial_start_failure_drains_and_closes_the_shared_process_log_writer(self):
        with tempfile.TemporaryDirectory() as directory:
            args=entry.parse_args(['--output',str(Path(directory)/'run'),
                                   '--namespace','test_'+Path(directory).name])
            child=S(stdout=StringIO('[WARN] [10.0] [servo_node]: observed warning\n'))
            with patch.object(entry,'check'),patch.object(entry.subprocess,'Popen',
                    side_effect=[child,OSError('display could not start')]), \
                    patch.object(entry,'stop_group',return_value=True) as stop:
                with self.assertRaisesRegex(OSError,'display could not start'):entry.run(args)
                stop.assert_called_once_with(child)
            health=json.loads((args.output/'process-log-health.json').read_text())
            self.assertFalse(health['active'])
            self.assertEqual(health['error'],'')
            self.assertTrue(child.stdout.closed)
            self.assertIn('observed warning',(args.output/'control.log').read_text())

    def test_shared_identity_and_fixed_simulation_flags(self):
        args = entry.parse_args(['--run-id', 'test', '--namespace', '/test_ns/'])
        control, display = entry.commands(args)
        self.assertIn('runtime_mode:=simulation', control)
        self.assertIn('device_backend:=kinematic', control)
        self.assertIn('run_id:=test', control)
        self.assertIn('namespace:=test_ns', control)
        self.assertEqual(display[display.index('--run-id')+1], 'test')
        self.assertEqual(display[display.index('--namespace')+1], 'test_ns')
        self.assertIn('--dashboard', display)
        self.assertFalse(any(value.endswith(':=') for value in control))
        self.assertNotIn('--state-file', display)
        self.assertIn('--trace-file', display)
        args.diagnostics = False
        self.assertNotIn('--trace-file', entry.commands(args)[1])

    def test_bad_parameters_fail_before_processes_start(self):
        for argv in (['--run-id', '../escape'], ['--namespace', 'bad:ns'],
                     ['--port', '8012'], ['--duration', 'nan'], ['--domain-id', '233'],
                     ['--check','--declare-load','empty'], ['--external-support']):
            with self.subTest(argv=argv), patch('sys.stderr'), self.assertRaises(SystemExit):
                entry.parse_args(argv)

    def test_process_group_stops_gracefully(self):
        child = subprocess.Popen([sys.executable, '-u', '-c',
            'import signal,time; signal.signal(signal.SIGINT, lambda *_: exit(0)); print("ready",flush=True); time.sleep(30)'],
            stdout=subprocess.PIPE, text=True, start_new_session=True)
        try:
            self.assertEqual(child.stdout.readline().strip(), 'ready')
            self.assertTrue(entry.stop_group(child, grace=1.))
            self.assertEqual(child.returncode, 0)
        finally:
            if child.poll() is None:
                child.kill(); child.wait()
            child.stdout.close()

    def test_forced_shutdown_is_not_reported_as_graceful(self):
        child = subprocess.Popen([sys.executable, '-u', '-c',
            'import signal,time; signal.signal(signal.SIGINT, signal.SIG_IGN); print("ready",flush=True); time.sleep(30)'],
            stdout=subprocess.PIPE, text=True, start_new_session=True)
        try:
            self.assertEqual(child.stdout.readline().strip(), 'ready')
            self.assertFalse(entry.stop_group(child, grace=.05))
            self.assertEqual(child.returncode, -signal.SIGTERM)
        finally:
            if child.poll() is None:
                child.kill(); child.wait()
            child.stdout.close()
