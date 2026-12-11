"""Unified position-only release preparation; no device or network access."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from tools.deployment import prepare_position_session as vendor
ROOT=Path(__file__).resolve().parents[2]

class PositionReleaseTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.baseline=Path(os.environ.get('SNOWBOT_POSITION_BASELINE',ROOT/'vendor/snowbot/original'))
        if not cls.baseline.is_dir():raise RuntimeError('Reviewed vendor baseline is missing')
        cls.tmp=tempfile.TemporaryDirectory();cls.work=Path(cls.tmp.name)
        cls.release=vendor.prepare(cls.baseline,cls.work/'release')
    @classmethod
    def tearDownClass(cls):cls.tmp.cleanup()
    def test_named_release_outputs_reject_ambiguous_or_escaping_names(self):
        self.assertEqual(vendor.release_output('20261026-encoder-6dc74af'),
                         ROOT/'releases/20261026-encoder-6dc74af')
        for name in ('', '.', '..', '../escape', '/tmp/escape', 'a/b', 'latest', 'CURRENT', 'final', 'x'*97):
            with self.subTest(name=name),self.assertRaisesRegex(ValueError,'RELEASE_ID_INVALID'):
                vendor.release_output(name)

    def test_legacy_abi_components_and_shared_sources(self):
        m=json.loads((self.release/'position_release.json').read_text())
        self.assertEqual(set(m['components']),{*vendor.COMPONENTS,'drive_maintenance','runtime_timing','waist_feedback','deployed_vendor','shutdown'})
        self.assertFalse(m['driver_started']);self.assertFalse(m['hardware_commands_sent'])
        self.assertEqual(m['preparation']['artifact_role'],'generated_candidate')
        self.assertFalse(m['preparation']['deployment_verified'])
        self.assertFalse(m['preparation']['physical_acceptance'])
        self.assertEqual(m['preparation']['tool_sha256'],vendor.digest(Path(vendor.__file__)))
        self.assertEqual(m['preparation']['snowbot']['repository'],str(ROOT))
        self.assertEqual(m['feedback_publication']['mode'],'latest_only_worker')
        self.assertEqual(m['feedback_publication']['max_sample_age_ms'],20)
        self.assertEqual(m['feedback_publication']['timestamp'],'acquisition_start')
        self.assertFalse(m['latest_colleague_source_verified']);self.assertEqual(m['stop_policy'],'unconfirmed')
        for name in ('RetInformation','JointPositionCommand','MidNodeCtlMsgSend','CtlInformation'):
            rel='ctl_msgs/msg/'+name+'.msg';self.assertEqual((self.baseline/rel).read_bytes(),(self.release/'src'/rel).read_bytes())
        for name in m['shared_helpers']:
            for package in ('robot_control','dual_arm_control','servo_control'):
                if name=='position_session_ros.h' and package=='servo_control':continue
                self.assertEqual((vendor.ASSETS/name).read_bytes(),(self.release/'src'/package/'include'/name).read_bytes())
    def test_committed_source_pair_and_generated_build_dependencies(self):
        paired=json.loads((ROOT/'dependencies.repos').read_text())['repositories']['bindu']
        self.assertEqual(paired['type'],'git')
        self.assertEqual(paired['url'],'https://github.com/WXB1870/bindu.git')
        self.assertRegex(paired['version'],r'^[0-9a-f]{40}$')
        manifest=json.loads((self.release/'position_release.json').read_text())
        self.assertEqual(manifest['preparation']['recommended_bindu_source'],paired)
        self.assertEqual(manifest['preparation']['source_pairing_sha256'],vendor.digest(ROOT/'dependencies.repos'))
        self.assertEqual(manifest['preparation']['deployment_reference']['following_guard_rad'],.25)
        self.assertEqual(manifest['preparation']['default_policy']['following_guard_rad'],.5)
        self.assertFalse(manifest['waist_units']['enabled'])
        self.assertEqual(manifest['csp_encoder']['position_counts_per_rev'],262144)
        # The preserved original requires this external message; the generated
        # full session already removes its unused include and build dependency.
        for name in ('CMakeLists.txt','package.xml','include/ros_controller/rosLoop.h'):
            self.assertIn('kinematic_pose_msgs',(self.baseline/'servo_control'/name).read_text())
            self.assertNotIn('kinematic_pose_msgs',(self.release/'src/servo_control'/name).read_text())
        for name in vendor.NATIVE_FILES:
            folder='include' if name.endswith('.hpp') else 'src'
            copied=self.release/'src/servo_control'/folder/'bindu_execution_native'/name
            self.assertEqual(vendor.digest(copied),manifest['native_execution'][name])

    def test_optional_impedance_is_explicit_and_stays_disabled(self):
        output=vendor.prepare(self.baseline,self.work/'with-impedance',with_impedance=True)
        manifest=json.loads((output/'position_release.json').read_text())
        self.assertEqual(set(manifest['components']),{*vendor.COMPONENTS,'drive_maintenance','runtime_timing','waist_feedback','deployed_vendor','joint_impedance_118','impedance','shutdown','shutdown_impedance'})
        self.assertTrue(manifest['target_stream_available'])
        self.assertTrue(manifest['feedback_publication']['isolated'])
        self.assertEqual(manifest['feedback_publication']['mode'],'latest_only_worker')
        identity=json.loads((ROOT/'vendor/snowbot/impedance_118.json').read_text())
        self.assertEqual(manifest['impedance_source'],identity)
        self.assertEqual(vendor.digest(output/'src/ctl_msgs/config/impedance_params.yaml'),
                         identity['files']['ctl_msgs/config/impedance_params.yaml']['source_sha256'])
        self.assertEqual(manifest['execution_mode'],'position')
        self.assertTrue(manifest['impedance_available'])
        self.assertNotIn('impedance_calibration_confirmed',manifest)
        servo=(output/'src/servo_control/src/ros_controller/rosLoop.cpp').read_text()
        self.assertNotIn('impedance_calibration_confirmed',servo)
        self.assertEqual(manifest['stop_policy'],'unconfirmed')
        default=json.loads((self.release/'position_release.json').read_text())
        self.assertFalse(default['impedance_available'])
        self.assertTrue(default['target_stream_available'])
        self.assertEqual((default['target_wire_version'],default['target_reference_mode']),(5,2))
        self.assertEqual(default['session_wire_version'],5)
        self.assertEqual(default['target_prepare_ms'],10.)
        for rel,hashes in identity['files'].items():
            self.assertEqual(vendor.digest(self.release/'src'/rel),hashes['input_sha256'])
        for name in ('RetInformation','JointPositionCommand','MidNodeCtlMsgSend','CtlInformation'):
            rel='ctl_msgs/msg/'+name+'.msg'
            self.assertEqual((self.baseline/rel).read_bytes(),(output/'src'/rel).read_bytes())
        with self.assertRaisesRegex(ValueError,'IMPEDANCE_REQUIRES_FULL_SESSION'):
            vendor.prepare(self.baseline,self.work/'invalid-impedance',with_impedance=True,observation_only=True)

    def test_rigid_model_is_explicit_hashed_and_incompatible_modes_rejected(self):
        urdf=ROOT/'src/snowbot_description/urdf/snowbot_control.urdf'
        tool=ROOT/'src/snowbot_bringup/config/robots/snowbot/model/bimanual_snowbot_real.json'
        output=vendor.prepare(self.baseline,self.work/'rigid',prediction_urdf=urdf,prediction_tool=tool)
        manifest=json.loads((output/'position_release.json').read_text())
        self.assertTrue(manifest['rigid_prediction']['enabled'])
        self.assertEqual(manifest['rigid_prediction']['recipe_version'],3)
        self.assertEqual(manifest['rigid_prediction']['urdf_sha256'],vendor.digest(urdf))
        self.assertEqual(len(manifest['rigid_prediction']['names']),16)
        self.assertIn('prediction',manifest['components'])
        self.assertTrue((output/'src/servo_control/include/bindu_execution_native/prediction_model.hpp').is_file())
        self.assertIn('TARGET_PREDICTION ',(output/'src/servo_control/src/ros_controller/rosLoop.cpp').read_text())
        self.assertFalse(list((output/'src').rglob('*.orig')))
        self.assertFalse(json.loads((self.release/'position_release.json').read_text())['rigid_prediction']['enabled'])
        for options in ({'observation_only':True},{'with_impedance':True}):
            with self.assertRaisesRegex(ValueError,'REQUIRES_TARGET_STREAM'):
                vendor.prepare(self.baseline,self.work/'bad-rigid',prediction_urdf=urdf,prediction_tool=tool,**options)
        with self.assertRaisesRegex(ValueError,'MODEL_AND_TOOL_REQUIRED'):
            vendor.prepare(self.baseline,self.work/'bad-model',prediction_urdf=urdf)

    def test_feedback_ratio_read_and_actual_pdo_writer(self):
        from tests.integration.validate_position_native import write_pdo_check, write_drive_cycle_check
        compiler=shutil.which('c++')
        if not compiler:self.skipTest('C++ compiler unavailable')
        output=self.release;include=output/'src/servo_control/include'
        manifest=json.loads((output/'position_release.json').read_text())
        self.assertTrue(manifest['waist_feedback']['enabled'])
        self.assertFalse(manifest['waist_feedback']['velocity_command_scaled'])
        self.assertEqual(manifest['waist_feedback']['provisional_ratio'],[101,101])
        driver=(output/'src/servo_control/src/servo_control/ethercat_driver.cpp').read_text()
        self.assertLess(driver.index('ec_SDOread(slave,0x200E,2,'),driver.index('// === 2. 电机 PDO 配置 (PREOP) ==='))
        cpp=write_pdo_check(output/'src',output)
        cpp.write_text(cpp.read_text()+'\nint main(){check_position_pdo_output();}\n')
        for name,source in (('pdo',cpp),('cycle',write_drive_cycle_check(output/'src',output,ROOT/'tests/native'))):
            binary=output/('feedback-'+name)
            subprocess.run([compiler,'-std=c++17','-Wall','-Wextra','-Werror','-Wno-unused-variable','-pthread','-I',str(include),
                '-I',str(output),str(source),'-o',str(binary)],check=True,capture_output=True,text=True)
            subprocess.run([str(binary)],check=True,capture_output=True,text=True)

    def test_first_pdo_loss_keeps_bounded_history_and_publishes_after_freeze(self):
        compiler=shutil.which('c++')
        if not compiler:self.skipTest('C++ compiler unavailable')
        source=self.work/'pdo-fault-trace.cpp'
        source.write_text(r'''
#include "servo_control/position_observation.h"
#include <cassert>
#include <thread>
using position_session::PdoCycleTiming;
using position_session::PdoFaultTrace;
PdoCycleTiming cycle(unsigned seq,bool good) {
 PdoCycleTiming s;s.sequence=seq;s.wkc=good ? 67 : 27;s.expected_wkc=67;
 s.wake_ns=seq*1000000LL;s.deadline_ns=s.wake_ns-1000;
 s.send_ns=s.wake_ns+2000;s.receive_ns=s.send_ns+150000;s.io_cpu_ns=12345;
 s.dc_time_ns=seq*1000000LL+50000;return s;
}
const PdoCycleTiming& at(const PdoFaultTrace::Snapshot& s,unsigned i) {
 return s.cycles[(s.next+PdoFaultTrace::capacity-s.count+i)%PdoFaultTrace::capacity];
}
int main() {
 PdoFaultTrace trace;PdoFaultTrace::Snapshot out;
 trace.record(cycle(1,false));trace.finish();assert(!trace.read_once(out));
 for(unsigned i=2;i<=50;++i)trace.record(cycle(i,true));
 trace.record(cycle(51,false));assert(!trace.read_once(out));
 for(unsigned i=52;i<=58;++i)trace.record(cycle(i,true));
 assert(!trace.read_once(out));trace.record(cycle(59,true));
 assert(trace.read_once(out));assert(out.count==32 && out.trigger_sequence==51);
 assert(at(out,0).sequence==28 && at(out,31).sequence==59);
 assert(at(out,23).wkc==27 && at(out,23).io_cpu_ns==12345);
 trace.record(cycle(60,false));trace.finish();assert(!trace.read_once(out));
 assert(at(out,31).sequence==59);
 PdoFaultTrace partial;partial.record(cycle(1,true));partial.record(cycle(2,false));
 partial.finish();assert(partial.read_once(out));assert(out.count==2 && out.trigger_sequence==2);
 PdoFaultTrace concurrent;
 std::thread writer([&]{for(unsigned i=1;i<=2000;++i)concurrent.record(cycle(i,i<61));});
 while(!concurrent.read_once(out))std::this_thread::yield();
 writer.join();assert(out.trigger_sequence==61 && out.count==32);
 for(unsigned i=0;i<32;++i){
  const auto& s=at(out,i);assert(s.sequence==38+i);
  assert(s.receive_ns-s.send_ns==150000 && s.wake_ns-s.deadline_ns==1000);
 }
}
''')
        binary=self.work/'pdo-fault-trace'
        subprocess.run([compiler,'-std=c++17','-O2','-Wall','-Wextra','-Werror','-pthread',
            '-I',str(self.release/'src/servo_control/include'),str(source),'-o',str(binary)],
            check=True,capture_output=True,text=True)
        subprocess.run([str(binary)],check=True,capture_output=True,text=True,timeout=5)

    def test_waist_units_are_explicit_and_use_actual_pdo_writer(self):
        from tests.integration.validate_position_native import write_pdo_check, write_drive_cycle_check
        compiler=shutil.which('c++')
        if not compiler:self.skipTest('C++ compiler unavailable')
        for index,gain in enumerate((0.,.05)):
            output=vendor.prepare(self.baseline,self.work/f'waist-{index}',
                waist_velocity_ratio=(25.25,25.25),waist_feedforward_gain=gain)
            manifest=json.loads((output/'position_release.json').read_text())
            self.assertIn('waist_units',manifest['components'])
            self.assertTrue(manifest['waist_units']['position_scale_changed'])
            self.assertEqual(manifest['csp_encoder']['position_counts_per_rev'],262144)
            self.assertEqual(manifest['csp_encoder']['speed_counts_per_rev'],65536)
            self.assertFalse(manifest['waist_units']['physical_units_verified'])
            self.assertEqual(manifest['waist_units']['motor_per_position_velocity'],[25.25,25.25])
            self.assertTrue(manifest['waist_units']['velocity_command_scaled'])
            self.assertEqual(manifest['waist_units']['velocity_object'],'0x60B1' if gain else '0x60FF')
            cpp=write_pdo_check(output/'src',output)
            driver=(output/'src/servo_control/src/servo_control/ethercat_driver.cpp').read_text()
            mapping=driver[driver.index('void EtherCATDriver::cspPDOConfig('):driver.index('// ========== 传感器 EEPROM')]
            mapping=mapping.replace('EtherCATDriver::cspPDOConfig','MappingProbe::cspPDOConfig')
            mock=r'''
#include <cstdio>
#include <cstring>
constexpr bool FALSE=false; constexpr int EC_TIMEOUTSAFE=1;
struct Slave {uint16_t aliasadr=0;}; Slave ec_slave[32];
uint32_t velocity_mapping[32]{};
int ec_SDOwrite(int slave,unsigned index,unsigned sub,bool,int size,void* value,int){
 if(index==0x1600 && sub==3){assert(size==4);std::memcpy(&velocity_mapping[slave],value,4);}return 1;
}
struct MappingProbe {void cspPDOConfig(int);};
'''
            main=r'''
int main(){check_position_pdo_output();MappingProbe probe;
 for(unsigned alias=17;alias<=20;++alias){ec_slave[alias].aliasadr=alias;probe.cspPDOConfig(alias);
  const unsigned expected=alias>=19 && position_session::waist_units::feedforward_gain>0 ? 0x60b1 : 0x60ff;
  assert(velocity_mapping[alias]==(expected<<16|0x20));}
}
'''
            cpp.write_text(cpp.read_text()+mock+mapping+main)
            include=output/'src/servo_control/include'
            binary=output/'pdo-memory-check'
            subprocess.run([compiler,'-std=c++17','-Wall','-Wextra','-Werror','-I',str(include),
                str(cpp),'-o',str(binary)],check=True,capture_output=True,text=True)
            subprocess.run([str(binary)],check=True,capture_output=True,text=True)
            cpp=write_drive_cycle_check(output/'src',output,ROOT/'tests/native')
            binary=output/'drive-memory-check'
            subprocess.run([compiler,'-std=c++17','-Wall','-Wextra','-Werror','-Wno-unused-variable','-I',str(include),
                '-I',str(output),str(cpp),'-o',str(binary)],check=True,capture_output=True,text=True)
            subprocess.run([str(binary)],check=True,capture_output=True,text=True)

    def test_waist_units_reject_unknown_ratios_or_incompatible_modes(self):
        invalid=({'waist_feedforward_gain':.05}, {'waist_velocity_ratio':(25.25,)},
            {'waist_velocity_ratio':(float('nan'),25.25)},
            {'waist_velocity_ratio':(25.25,25.25),'waist_feedforward_gain':.2},
            {'waist_velocity_ratio':(25.25,25.25),'observation_only':True},
            {'waist_velocity_ratio':(25.25,25.25),'with_impedance':True})
        for options in invalid:
            with self.subTest(options=options),self.assertRaisesRegex(ValueError,'WAIST_'):
                vendor.prepare(self.baseline,self.work/'invalid-waist',**options)

    def test_output_overlap_existing_and_missing_rejected(self):
        for source,output,error in ((self.baseline,self.baseline/'bad','OVERLAP'),(self.baseline,self.release,'EXISTS'),(self.work/'absent',self.work/'bad','MISSING')):
            with self.assertRaisesRegex(ValueError,error):vendor.prepare(source,output)
    def test_changed_baseline_rejected_without_output(self):
        copy=self.work/'changed';shutil.copytree(self.baseline,copy)
        (copy/'robot_control/src/robot_control/msgPublisher.cpp').write_text('colleague modification\n')
        output=self.work/'bad-baseline'
        with self.assertRaisesRegex(ValueError,'BASELINE_MISMATCH'):vendor.prepare(copy,output)
        self.assertFalse(output.exists())
    def test_symlink_rejected(self):
        copy=self.work/'links';shutil.copytree(self.baseline,copy);(copy/'link').symlink_to('robot_control')
        with self.assertRaisesRegex(ValueError,'SYMLINK'):vendor.prepare(copy,self.work/'bad-link')
    def test_unlisted_colleague_assets_preserved(self):
        copy=self.work/'extra';shutil.copytree(self.baseline,copy);(copy/'colleague.cfg').write_text('preserve this\n')
        output=vendor.prepare(copy,self.work/'with-extra',observation_only=True)
        self.assertEqual((output/'src/colleague.cfg').read_text(),'preserve this\n')
        self.assertEqual(set(json.loads((output/'position_release.json').read_text())['components']),{'observation'})
        self.assertFalse((output/'src/robot_control/include/position_session_contract.h').exists())
    def test_original_paths_and_buses_invariant(self):
        subprocess.run(['python3',str(ROOT/'tests/integration/validate_position_invariants.py'),'--baseline',str(self.baseline),'--source',str(self.release/'src')],check=True,capture_output=True,text=True)
    def test_actual_gripper_elapsed_clock_matches_command_interval(self):
        compiler=shutil.which('c++')
        if not compiler:self.skipTest('C++ compiler unavailable')
        def method(source,name):
            start=source.index('void ServoNode::'+name+'(')
            opening=source.index('{',start);depth=1;end=opening+1
            while depth:
                depth+=(source[end]=='{')-(source[end]=='}');end+=1
            return source[start:end]
        prefix=r'''#include <cmath>
#include <cstdio>
#include <cstdint>
#include <memory>
#include <vector>
namespace std_msgs {namespace msg {struct Float64MultiArray {
 using SharedPtr=std::shared_ptr<Float64MultiArray>;std::vector<double> data;
};}}
static bool EtherCAT_driveResetBusy(){return false;}
static void EtherCAT_setMotorEnable(bool){}
static void EtherCAT_setSingleMotorEnable(int,bool){}
static double getGripperFbPos(int){return 0.;}
static void setLeftGripperCmd(double,double,double,double,double){}
static void setRightGripperCmd(double,double,double,double,double){}
struct Clock {int64_t ns;double seconds()const{return ns*1e-9;}int64_t nanoseconds()const{return ns;}};
struct ServoNode {bool shutdown_mode_=false;int64_t clock_ns=1000000000;
 Clock now()const{return {clock_ns};}
 void gripper_cmd_apply(const std_msgs::msg::Float64MultiArray::SharedPtr,bool);
 void gripper_runin();
'''
        for side in ('left','right'):
            prefix+=f' bool g_{side}_inited=false,g_{side}_ifRunin=false;int g_{side}_winlen=0,g_{side}_step=0;\n'
            prefix+=' double '+','.join('g_'+side+'_'+name+'=0' for name in
                ('pos_target','pos_start','pos_curr','time_last','spd','tor','kp','kd'))+';\n'
        prefix+='};\n'
        checks=r'''
int main(){for(bool left:{false,true}){
 ServoNode n;auto msg=std::make_shared<std_msgs::msg::Float64MultiArray>();
 msg->data={.1,0.,0.,100.,30.};n.gripper_cmd_apply(msg,left);
 for(int i=0;i<20;++i)n.gripper_runin();
 n.clock_ns+=20000000;msg->data[0]=.2;n.gripper_cmd_apply(msg,left);
 if((left?n.g_left_winlen:n.g_right_winlen)!=20)return 1;
 for(int i=0;i<10;++i)n.gripper_runin();
 if(std::abs((left?n.g_left_pos_curr:n.g_right_pos_curr)-.15)>1e-9)return 2;
 for(int i=0;i<10;++i)n.gripper_runin();
 if(std::abs((left?n.g_left_pos_curr:n.g_right_pos_curr)-.2)>1e-9)return 3;
 n.clock_ns+=2000000000;msg->data[0]=.3;n.gripper_cmd_apply(msg,left);
 if((left?n.g_left_winlen:n.g_right_winlen)!=500)return 4;
 }return 0;}
'''
        for label,folder,expected in [('baseline',self.baseline,1),('candidate',self.release/'src',0)]:
            source=(folder/'servo_control/src/ros_controller/rosLoop.cpp').read_text()
            cpp=self.work/(label+'-gripper-clock.cpp');binary=self.work/(label+'-gripper-clock')
            cpp.write_text(prefix+method(source,'gripper_cmd_apply')+'\n'+method(source,'gripper_runin')+checks)
            subprocess.run([compiler,'-std=c++17',str(cpp),'-o',str(binary)],check=True,capture_output=True,text=True)
            result=subprocess.run([str(binary)],capture_output=True,text=True)
            self.assertEqual(result.returncode,expected,result.stdout+result.stderr)

    def test_actual_production_native_contracts(self):
        subprocess.run(['python3',str(ROOT/'tests/integration/validate_position_native.py'),'--source',str(self.release/'src')],check=True,capture_output=True,text=True)
        subprocess.run(['python3',str(ROOT/'tests/integration/validate_position_model.py'),'--source',str(self.release/'src')],check=True,capture_output=True,text=True)



class DeploymentEntryTests(unittest.TestCase):
    def test_orin_napi_restores_mode_and_affinities_after_eof_or_partial_setup(self):
        from contextlib import ExitStack, redirect_stdout
        import io
        from unittest.mock import Mock, patch
        from tools.deployment import deploy

        for initial_mode, fail in [('0', False), ('1', False), ('0', True)]:
            with self.subTest(initial_mode=initial_mode, fail=fail), ExitStack() as stack:
                root = Path(stack.enter_context(tempfile.TemporaryDirectory()))
                threaded = root/deploy.ORIN_MANAGEMENT_INTERFACE/'threaded'
                threaded.parent.mkdir()
                threaded.write_text(initial_mode)
                original = {tid: {tid % 3, 5} for tid in (10, 11, 12, 13)}
                masks = original.copy()
                def set_affinity(tid, mask):
                    if fail and tid == 12 and mask == {4}:
                        raise PermissionError('pin failed')
                    masks[tid] = mask
                def on_ready():
                    self.assertEqual(threaded.read_text().strip(), '1')
                    self.assertEqual(list(masks.values()), [{4}]*4)
                    return b''
                stream = Mock()
                stream.buffer.read.side_effect = on_ready
                stack.enter_context(patch.object(deploy, 'Path', return_value=root))
                stack.enter_context(patch.object(deploy.subprocess, 'check_output', return_value='10 11 12 13'))
                stack.enter_context(patch.object(deploy.os, 'sched_getaffinity', masks.__getitem__, create=True))
                stack.enter_context(patch.object(deploy.os, 'sched_setaffinity', set_affinity, create=True))
                stack.enter_context(patch.object(deploy.sys, 'stdin', stream))
                output = stack.enter_context(redirect_stdout(io.StringIO()))
                if fail:
                    with self.assertRaises(PermissionError):
                        deploy.hold_orin_napi()
                    self.assertEqual(output.getvalue(), '')
                else:
                    deploy.hold_orin_napi()
                    self.assertIn('NAPI_READY enP5p6s0 cpu=4', output.getvalue())
                    stream.buffer.read.assert_called_once()
                self.assertEqual(masks, original)
                self.assertEqual(threaded.read_text().strip(), initial_mode)

    def test_machine_recipe_replaces_generated_clearance_on_rebuild(self):
        from tools.deployment import deploy
        with tempfile.TemporaryDirectory() as tmp:
            workspace = Path(tmp)
            upper = workspace/'upper'
            upper.mkdir()
            (upper/'deployment.json').write_text('{}')
            site_path = upper/'site.json'
            site_path.write_text('{"arguments": {}}')
            key = 'vr_min_ground_clearance_m'
            machine = {'arguments': {}, 'ethercat_interface': 'fixture'}
            deploy.configure_machine(workspace, 'orin', machine)
            site = json.loads(site_path.read_text())
            self.assertEqual(site['arguments'][key], .1)
            site['arguments'][key] = 0
            site_path.write_text(json.dumps(site))
            deploy.configure_machine(workspace, 'orin', machine)
            self.assertEqual(json.loads(site_path.read_text())['arguments'][key], .1)
            machine['arguments'][key] = .05
            deploy.configure_machine(workspace, 'orin', machine)
            self.assertEqual(json.loads(site_path.read_text())['arguments'][key], .05)

    def test_orin_profile_generates_versioned_site_and_vendor_defaults(self):
        import yaml
        from tools.deployment import deploy
        with tempfile.TemporaryDirectory() as tmp:
            workspace=Path(tmp);upper=workspace/'upper';upper.mkdir()
            (upper/'deployment.json').write_text(json.dumps(dict(ros='humble',python=[3,10])))
            (upper/'site.json').write_text(json.dumps(dict(arguments={
                'port':9999,'command_enabled':True})))
            (workspace/'vendor-position.yaml').write_text('old local parameters')
            name,config=deploy.machine_config(workspace,'orin')
            deploy.configure_machine(workspace,name,config)
            selected,saved=deploy.machine_config(workspace)
            self.assertEqual((selected,saved['ros_domain_id']),('orin',88))
            args=json.loads((upper/'site.json').read_text())['arguments']
            self.assertEqual((args['execution_mode'],args['host'],args['port']),
                             ('impedance','127.0.0.1',8014))
            self.assertFalse(args['command_enabled'])
            self.assertEqual(args['trajectory_max_velocity'],1.0)
            self.assertEqual(args['key_file'],str(Path.home()/'.local/share/snowbot-vr/tls/server.key'))
            common = yaml.safe_load(deploy.SERVO_DEFAULTS.read_text())
            common['/servo_node']['ros__parameters'].update(
                ethercat_interface='enP5p3s0', position_control_fifo=True)
            self.assertEqual(yaml.safe_load((workspace/'vendor-position.yaml').read_text()), common)
            self.assertEqual(args['vr_min_ground_clearance_m'], -0.1)

    def test_managed_vr_uses_source_value_for_preflight_and_next_launch(self):
        from snowbot_hardware.parameters import apply_tool_timing, load_parameters
        from unittest.mock import patch
        from tools.deployment import deploy
        with tempfile.TemporaryDirectory() as tmp:
            workspace = Path(tmp).resolve()
            upper = workspace/'upper'
            upper.mkdir()
            site = upper/'site.json'
            site.write_text('{"arguments": {"vr_min_ground_clearance_m": 0.1}}')
            defaults = deploy.MACHINES.parent/'snowbot_vr_real.json'
            machines = workspace/'config/deployments/machines'
            machines.mkdir(parents=True)
            (machines.parent/defaults.name).write_bytes(defaults.read_bytes())
            profile = machines/'orin.json'
            profile.write_bytes((deploy.MACHINES/'orin.json').read_bytes())
            (upper/'deployment.json').write_text('{"machine_profile": "orin"}')
            records = []

            def launch(bindu, selected_workspace, recipe, runtime_sources, args, **kwargs):
                selected = json.loads(recipe.read_text())['arguments']
                base = json.loads(Path(selected['base_config']).read_text())
                tool = apply_tool_timing({'position_scale': 1.0}, load_parameters(selected['parameters_config']))
                records.append((recipe, selected, args, base['max_linear_m_s'], tool['position_scale']))
                self.assertIn(profile, runtime_sources)
                self.assertIn(deploy.ROBOT_CONFIG/'control/runtime_parameters.json', runtime_sources)

            with patch.object(deploy, 'MACHINES', machines), patch.object(deploy, 'run_managed_vr', side_effect=launch):
                name, machine = deploy.machine_config(workspace)
                deploy.start_vr(Path('/paired'), workspace, name, machine, '--check')
                self.assertFalse(records[-1][0].exists())
                machine['arguments']['vr_min_ground_clearance_m'] = -0.02
                machine['arguments']['trajectory_max_velocity'] = 0.8
                machine['base_overrides']['max_linear_m_s'] = 0.35
                machine['tool_overrides']['position_scale'] = 0.7
                profile.write_text(json.dumps(machine))
                name, machine = deploy.machine_config(workspace)
                deploy.start_vr(Path('/paired'), workspace, name, machine, '--run-id', 'fixture')
            self.assertEqual([record[1]['vr_min_ground_clearance_m'] for record in records], [-0.1, -0.02])
            self.assertEqual([record[1]['trajectory_max_velocity'] for record in records], [1.0, 0.8])
            self.assertEqual([record[3:] for record in records], [(0.5, 1.0), (0.35, 0.7)])
            self.assertEqual(records[-1][0], workspace/'runs/vr/fixture/site.json')
            self.assertEqual(json.loads(site.read_text())['arguments']['vr_min_ground_clearance_m'], .1)
            self.assertIn(str(profile), records[-1][2])

    def test_replay_and_servo_take_their_own_machine_limits(self):
        import yaml
        from snowbot_hardware.parameters import load_parameters
        from tools.deployment import deploy

        _, machine = deploy.machine_config(deploy.ROOT, 'orin')
        machine['replay_overrides'].update(
            trajectory_max_velocity=0.8, trajectory_max_acceleration=2, trajectory_max_jerk=120)
        machine['servo_overrides'].update(
            trajectory_max_velocity=1, trajectory_max_acceleration=3, trajectory_max_jerk=150)
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'runtime_parameters.json'
            source = deploy.ROBOT_CONFIG/'control/runtime_parameters.json'
            limits = deploy.machine_overrides(machine, 'replay_overrides', deploy.TRAJECTORY_LIMITS)
            selected = deploy.write_runtime_overrides(source, output, 'replay', limits)
            settings = load_parameters(selected)['replay']
            files = dict(profile=Path('profile.json'), parameters_config=selected, gripper_config=Path('grippers.json'))
            argv = deploy.executor_command(files, settings, Path(tmp), 'impedance', 'bindu_snowbot')
        self.assertTrue({'trajectory_max_velocity:=0.8', 'trajectory_max_acceleration:=2.0',
                         'trajectory_max_jerk:=120.0'} <= set(argv))
        servo = yaml.safe_load(deploy.servo_parameters(machine))['/servo_node']['ros__parameters']
        self.assertEqual([servo[key] for key in deploy.TRAJECTORY_LIMITS], [1.0, 3.0, 150.0])
        self.assertTrue(all(type(servo[key]) is float for key in deploy.TRAJECTORY_LIMITS))
        self.assertEqual(deploy.machine_site(machine)['arguments']['trajectory_max_velocity'], 1.0)
        machine['servo_overrides']['trajectory_max_acceleration'] = 0
        with self.assertRaisesRegex(ValueError, 'servo_overrides.trajectory_max_acceleration'):
            deploy.servo_parameters(machine)

    def test_managed_preflight_accepts_runtime_changes_and_rejects_model_changes(self):
        from types import SimpleNamespace
        from unittest.mock import Mock, patch
        from tools.deployment import deploy
        with tempfile.TemporaryDirectory() as tmp:
            upper = Path(tmp)
            (upper/'install').mkdir()
            (upper/'install/local_setup.bash').touch()
            selected = upper/'runtime-site.json'
            selected.write_text(json.dumps(deploy.machine_site({'arguments': {}})))
            timing = 'snowbot/'+(deploy.ROBOT_CONFIG/'control/runtime_parameters.json').relative_to(deploy.ROOT).as_posix()
            model = 'snowbot/'+(deploy.ROBOT_CONFIG/'model/bimanual_snowbot_real.json').relative_to(deploy.ROOT).as_posix()
            x86_real = SimpleNamespace(
                ROOT=Path('/paired'), read_profile=Mock(return_value=dict(ready=True, application_source=str(deploy.ROOT))),
                require_current_build=Mock(return_value={'source_files': {timing: 'old', model: 'old'}}),
                source_files=Mock(return_value={timing: 'new', model: 'old'}), in_environment=Mock())
            with patch.dict('sys.modules', {'tools.deployment.x86_real': x86_real}):
                deploy.launch_managed_vr(str(upper), str(selected), 'false', json.dumps([timing]), '--check')
                self.assertEqual(x86_real.in_environment.call_args.args[1][-2:], ['--config', selected])
                x86_real.source_files.return_value[model] = 'new'
                with self.assertRaisesRegex(ValueError, 'model/bimanual_snowbot_real.json'):
                    deploy.launch_managed_vr(str(upper), str(selected), 'false', json.dumps([timing]), '--check')
                self.assertEqual(x86_real.in_environment.call_count, 1)

    def test_unmanaged_site_relocation_preserves_other_overrides(self):
        from tools.deployment import deploy
        with tempfile.TemporaryDirectory() as tmp:
            workspace = Path(tmp)
            upper = workspace/'upper'
            upper.mkdir()
            source = upper/'site.json'
            arguments = dict(robot_config=deploy.PACKAGE_CONFIG+'robots/snowbot/robot_snowbot_real.json',
                             parameters_config='@runtime/config/robots/snowbot/runtime_parameters.json',
                             gripper_config='/site/custom-grippers.json', vr_min_ground_clearance_m=0.0)
            source.write_text(json.dumps({'arguments': arguments}))
            deploy.migrate_legacy_site_paths(workspace)
            after = json.loads(source.read_text())['arguments']
            self.assertEqual(after, dict(arguments,
                robot_config=deploy.PACKAGE_CONFIG+'robots/snowbot/model/robot_snowbot_real.json',
                parameters_config='@runtime/config/robots/snowbot/control/runtime_parameters.json'))

    def test_unselected_machine_preserves_site_and_runtime_domain_overrides(self):
        import contextlib,io
        from unittest.mock import patch
        from tools.deployment import deploy
        with tempfile.TemporaryDirectory() as tmp:
            workspace=Path(tmp);upper=workspace/'upper';upper.mkdir()
            profile=upper/'deployment.json';profile.write_text('{}')
            site=upper/'site.json';site.write_text('existing 118 site')
            parameters=workspace/'vendor-position.yaml';parameters.write_text('existing 118 parameters')
            name,config=deploy.machine_config(workspace)
            deploy.configure_machine(workspace,name,config)
            self.assertEqual(site.read_text(),'existing 118 site')
            self.assertEqual(parameters.read_text(),'existing 118 parameters')
            for selected,explicit,expected in ((None,None,'0'),('orin',None,'88'),('orin','42','42')):
                profile.write_text(json.dumps({'machine_profile':selected}))
                environment={} if explicit is None else {'ROS_DOMAIN_ID':explicit}
                with patch.dict(os.environ,environment,clear=True), \
                        patch.object(deploy,'locked_bindu',return_value=Path('/paired')), \
                        patch.object(deploy,'git',return_value='revision'), \
                        contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(deploy.main(['plan','--workspace',str(workspace)]),0)
                    self.assertEqual(os.environ['ROS_DOMAIN_ID'],expected)

    def test_python310_process_group_preserves_session_and_accepts_sigint(self):
        import select
        import signal
        import sys
        from unittest.mock import patch
        from tools.deployment import deploy
        probe = (
            'import json,os,signal,sys; '
            'signal.signal(signal.SIGINT,lambda *_:sys.exit(0)); '
            'print(json.dumps([os.getpid(),os.getpgrp(),os.getsid(0),'
            'os.getcwd(),os.environ["SNOWBOT_GROUP_TEST"],sys.argv[1]]),flush=True); '
            'signal.pause()')
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(deploy.sys, 'version_info', (3, 10)):
            child = deploy.popen_group([sys.executable, '-c', probe, 'argument with spaces'],
                cwd=tmp, env={**os.environ, 'SNOWBOT_GROUP_TEST': 'inherited'},
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                self.assertTrue(select.select([child.stdout], [], [], 5.)[0])
                pid, group, session, cwd, env, arg = json.loads(child.stdout.readline())
                self.assertEqual((pid, group, session), (child.pid, child.pid, os.getsid(0)))
                self.assertEqual(Path(cwd).resolve(), Path(tmp).resolve())
                self.assertEqual((env, arg), ('inherited', 'argument with spaces'))
                os.killpg(group, signal.SIGINT)
                _, errors = child.communicate(timeout=5.)
                self.assertEqual(child.returncode, 0, errors)
            finally:
                if child.poll() is None:
                    child.kill()
                    child.wait()
                child.stdout.close(); child.stderr.close()

    def test_home_is_opt_in_and_terminal_two_only(self):
        from unittest.mock import patch
        from tools.deployment import deploy
        with patch.object(deploy, 'locked_bindu', return_value=Path('/bindu')), \
                patch.object(deploy, 'operator', return_value=0) as operator:
            for extra, enabled in (([], False), (['--home'], True)):
                self.assertEqual(deploy.main(['operator', '--frontend', 'vr', *extra]), 0)
                self.assertEqual(operator.call_args.kwargs, {'home': enabled})
            self.assertEqual(deploy.main(['services', '--home']), 2)

    def test_home_waist_speed_cap_preserves_arm_and_business_limits(self):
        import ast
        from types import SimpleNamespace as S
        from bindu_contracts.profile import Profile
        from bindu_contracts.resources import package_share
        from bindu_runtime.teleop_deployment import TARGET_STREAM_LIMIT_DEFAULTS
        from snowbot_hardware.parameters import load_parameters, parameters_for
        from snowbot_hardware.protocol import GROUPS
        from snowbot_hardware.session import CONTROL_NAMES
        path = ROOT/'src/snowbot_hardware/snowbot_hardware/position_session.py'
        cls = next(n for n in ast.parse(path.read_text()).body
                   if isinstance(n, ast.ClassDef) and n.name == 'PositionSessionDevices')
        method = next(n for n in cls.body if getattr(n, 'name', '') == '_send_packet')
        limits = next(n for n in method.body if isinstance(n, ast.For) and 'max_velocity' in ast.unparse(n.iter))
        code = compile(ast.Module(body=[limits], type_ignores=[]), str(path), 'exec')
        profile = Profile.load(package_share('snowbot_bringup')/'config/robots/snowbot/model/snowbot_real_position.json')
        parameters = load_parameters()
        self.assertEqual(parameters['execution']['startup_home_waist_max_velocity_rad_s'], .05)
        device = S(io=S(profile=profile), runtime_parameters=parameters,
                   trajectory_limits=dict(trajectory_max_velocity=1.25, trajectory_max_acceleration=4.5,
                                          trajectory_max_jerk=259.2))
        for state in ('homing', 'ready', 'stopping'):
            device.startup_hold_state = state
            msg = S(trajectory=S())
            exec(code, dict(self=device, msg=msg, CONTROL_NAMES=CONTROL_NAMES, GROUPS=GROUPS,
                            TARGET_STREAM_LIMIT_DEFAULTS=TARGET_STREAM_LIMIT_DEFAULTS, parameters_for=parameters_for))
            expected = [min(profile.speed(n), .05 if n in GROUPS['waist'] else .25)
                        if state == 'homing' else min(profile.speed(n), 1.25) for n in CONTROL_NAMES]
            self.assertEqual(msg.trajectory.max_velocity, expected)
            self.assertEqual(msg.trajectory.max_acceleration,
                             [min(profile.acceleration(n), .5 if state == 'homing' else 4.5) for n in CONTROL_NAMES])

    def test_home_waits_for_powered_hold_and_measured_and_nominal_arrival(self):
        from types import SimpleNamespace as S
        from unittest.mock import Mock
        from bindu_contracts.contracts import Motion
        from snowbot_hardware.position_session import PositionSessionDevices
        from snowbot_hardware.protocol import GROUPS
        names = tuple(n for g in ('waist', 'left_arm', 'right_arm') for n in GROUPS[g])
        devices = PositionSessionDevices.__new__(PositionSessionDevices)
        devices.node = S(now=Mock(return_value=10.), closing=False, event=Mock(), get_logger=Mock())
        devices.io = S(stop_failures=(), profile=S(max_transition_duration=30.,
            feedback_tolerances={'joint_position': .01}, stop_position_tolerances={names[0]: .02}),
            stop_arrival_joints=GROUPS['waist'], replay_position_tolerances=dict.fromkeys(names, .035),
            sampled_reference=Mock(return_value=(10., {}, {}, {})))
        devices.startup_home = True
        devices.startup_hold_state = 'holding'; devices.target_fault = ''; devices.takeover_pending = None
        devices.startup_motion = Motion('hold', 'lease', 7, 'profile', 'startup_hold', '', 'joint_target', '',
            10., .2, names=names, positions=(.2,)*16, schema_version=2,
            resource_groups=('waist', 'left_arm', 'right_arm'), runtime_mode='real')
        engine = Mock(stop_fault='', stopping=True)
        devices.advance_startup_hold(engine)
        engine.submit.assert_not_called()
        engine.stopping = None
        devices.advance_startup_hold(engine)
        self.assertEqual(devices.startup_hold_state, 'homing')
        engine.references_arrived.return_value = False
        devices.advance_startup_hold(engine)
        motion = engine.submit.call_args.args[0]
        self.assertEqual((motion.lease_id, motion.epoch, motion.positions), ('lease', 7, (0.,)*16))
        self.assertEqual(motion.names, names)
        arrival = engine.references_arrived.call_args.kwargs['position_tolerances']
        self.assertEqual((arrival[names[0]], arrival[names[1]], arrival[names[2]]), (.02, .01, .035))
        engine.references_arrived.return_value = True
        devices.node.now.return_value = 10.02
        devices.advance_startup_hold(engine)
        engine.halt.assert_not_called()  # A measured zero alone cannot finish an unfinished reference.
        devices.io.sampled_reference.return_value = (10.04, dict.fromkeys(names, 0.), {}, {})
        devices.node.now.return_value = 10.04
        devices.advance_startup_hold(engine)
        self.assertEqual(devices.startup_hold_state, 'stopping')
        engine.halt.assert_called_once_with(10.04, revoke=True)
        engine.stopping = True
        devices.advance_startup_hold(engine)
        self.assertEqual(devices.startup_hold_state, 'stopping')
        engine.stopping = None
        devices.advance_startup_hold(engine)
        self.assertEqual(devices.startup_hold_state, 'ready')
        devices.startup_hold_state = 'homing'; devices.node.now.return_value = 41.
        devices.advance_startup_hold(engine)
        self.assertEqual(devices.startup_hold_state, 'failed')
        engine.halt.assert_called_with(41., 'STARTUP_HOME_FAILED', revoke=True)
        devices.startup_hold_state = 'homing'; devices.node.closing = True
        count = engine.submit.call_count
        devices.advance_startup_hold(engine)
        self.assertEqual(engine.submit.call_count, count)

    def test_vendor_build_uses_selected_ros_without_starting_nodes(self):
        from unittest.mock import patch
        from tools.deployment import deploy
        with tempfile.TemporaryDirectory() as tmp:
            workspace = Path(tmp); vendor = workspace/'vendor'
            for package, executable in zip(deploy.TARGETS, ('servo_node', 'dual_arm_control_node', 'robot_control_node')):
                binary = vendor/'install'/package/'lib'/package/executable
                binary.parent.mkdir(parents=True); binary.touch()
            with patch.object(deploy.subprocess, 'run') as run:
                deploy.vendor_build(vendor, workspace, 'humble')
                command = run.call_args.args[0]
                self.assertIn('source /opt/ros/humble/setup.bash', command[4])
                self.assertIn('build', command)
                self.assertNotIn('ros2', command)


    def test_native_platforms_select_matching_ros_and_pinocchio(self):
        from unittest.mock import patch
        from tools.deployment import deploy
        for machine, release, distro, pinocchio in (
                ('x86_64', '24.04', 'jazzy', '4.1.0'),
                ('aarch64', '22.04', 'humble', '3.9.0')):
            with self.subTest(machine=machine), \
                    patch('platform.system', return_value='Linux'), \
                    patch('platform.machine', return_value=machine), \
                    patch('platform.freedesktop_os_release', return_value=dict(ID='ubuntu', VERSION_ID=release), create=True), \
                    patch.object(Path, 'is_file', autospec=True, return_value=True) as exists:
                self.assertEqual(deploy.require_platform(), distro)
                checked = [str(call.args[0]) for call in exists.call_args_list]
                self.assertIn(f'/opt/ros/{distro}/setup.bash', checked)
                self.assertIn(f'/opt/openrobots/lib/libpinocchio_default.so.{pinocchio}', checked)
                for missing in ('/usr/include/nlohmann/json.hpp',
                                '/usr/lib/python3/dist-packages/colcon_ros/task/ament_python/build.py'):
                    exists.side_effect = lambda path: str(path) != missing
                    with self.assertRaisesRegex(ValueError, 'prerequisites'):
                        deploy.require_platform()
        with patch('platform.system', return_value='Linux'), \
                patch('platform.machine', return_value='aarch64'), \
                patch('platform.freedesktop_os_release', return_value=dict(ID='ubuntu', VERSION_ID='24.04'), create=True):
            with self.assertRaisesRegex(ValueError, 'requires'):
                deploy.require_platform()


    def primitive_menu(self, choices, replay, library_name='primitive-library'):
        from unittest.mock import patch
        from contextlib import redirect_stdout
        from io import StringIO
        from types import SimpleNamespace as S
        import snowbot_bringup.runtime.snowbot_primitive_replay as module
        library = ROOT/'src/snowbot_bringup/config/robots/snowbot'/library_name/'manifest.json'
        args = S(library=library, tool_id=json.loads(library.read_text())['tool_id'],
                 from_node=None, output_dir=Path('/unused'), execution_mode='impedance', robot_config=None,
                 skip_collision_checks=False)
        with patch('builtins.input', side_effect=choices) as choose, \
                patch.object(module, 'load_replay_robot', return_value=(object(), {})), \
                patch.object(module, 'replay_collision_checker'), \
                patch.object(module, 'replay_action', side_effect=lambda args, parser, **_: replay(args, parser)) as run, \
                redirect_stdout(StringIO()):
            module.interactive_replay(args, None)
        return choose, run

    def test_primitive_menu_requires_explicit_returns_and_blocks_wrong_stage_keys(self):
        calls = []
        self.primitive_menu(['3','1','2','3','','3','2','1','3','1','2','','q'],
                            lambda args, _:calls.append((args.action, args.from_node, args.execution_mode, args.transition_hold_s)))
        self.assertEqual([(action, node) for action,node,_,_ in calls], [
            ('Push','Push:start'), ('PushReverse','Push:end'), ('SideScoop','Push:start'),
            ('Flip','Flip:start'), ('Home','Dump:end')])
        self.assertTrue(all(mode=='impedance' and hold==0. for _,_,mode,hold in calls))

    def test_primitive_menu_scoop_can_return_without_flip_and_failure_never_advances(self):
        calls = []
        self.primitive_menu(['2','','5','1','','q'], lambda args, _:calls.append(args.action))
        self.assertEqual(calls, ['SideScoop','Home','Push','PushReverse'])
        def fail(args, parser):
            raise RuntimeError('STOP_UNCONFIRMED')
        with self.assertRaisesRegex(RuntimeError, 'STOP_UNCONFIRMED'):
            self.primitive_menu(['1','2'], fail)

    def test_primitive_menu_returns_to_prepare_with_the_selected_shovel(self):
        for library, push, prepare in (('primitive-library', '1', 'Push:start'),
                                       ('primitive-library-1450', '4', 'A:ready')):
            calls = []
            self.primitive_menu([push, '5', push, '', '5', push, 'q'],
                                lambda args, _: calls.append((args.action, args.from_node)), library)
            expected = [('Push', prepare), ('ReturnToPrepare', 'Push:end'),
                        ('Push', prepare), ('PushReverse', 'Push:end')]
            if prepare != 'Push:start':
                expected.append(('ReturnToPrepare', 'Push:start'))
            self.assertEqual(calls, expected + [('Push', prepare)])

    def test_short_push_has_one_coupled_return_to_prepare_from_either_endpoint(self):
        from snowbot_teleop.replay import NAMES, plan_from_current
        library = ROOT/'src/snowbot_bringup/config/robots/snowbot/primitive-library-1450/manifest.json'
        nodes = json.loads(library.read_text())['nodes']
        for source in ('Push:start', 'Push:end'):
            with self.subTest(source=source):
                plan = plan_from_current(library, 'ReturnToPrepare', dict(zip(NAMES, nodes[source])), hold_s=0.)
                self.assertEqual(plan.route, ('DirectToPrepare',))
                knots = plan.trajectory_knots()
                self.assertEqual(knots[0][1:], (tuple(nodes[source]), (0.,)*16, (0.,)*16))
                self.assertEqual(knots[-1][1:], (tuple(nodes['A:ready']), (0.,)*16, (0.,)*16))
                self.assertTrue(all(a[0] < b[0] for a,b in zip(knots, knots[1:])))

    def test_short_push_without_direct_curve_retraces_the_approach(self):
        from unittest.mock import patch
        from snowbot_teleop.replay import NAMES, load_replay, plan_from_current
        library = ROOT/'src/snowbot_bringup/config/robots/snowbot/primitive-library-1450/manifest.json'
        nodes = json.loads(library.read_text())['nodes']
        with patch('snowbot_teleop.replay.load_direct_prepare_returns', return_value={}):
            plan = plan_from_current(library, 'ReturnToPrepare', dict(zip(NAMES, nodes['Push:end'])), hold_s=0.)
        self.assertEqual(plan.route, ('PushReverse', 'BridgeReverse:reverse', 'ReadyToSide:reverse'))
        knots = plan.trajectory_knots()
        for a, b in zip(knots, knots[1:]):
            self.assertLess(a[0], b[0])
        for actual, expected in zip(knots[-1][1], nodes['A:ready']):
            self.assertAlmostEqual(actual, expected)
        for back, name in zip(plan.segments[1:], ('BridgeReverse', 'ReadyToSide')):
            forward = load_replay(library, name)
            for u in (0., .25, .5, .75, 1.):
                q, v, a = forward.state((1-u)*forward.duration)
                for actual, expected in zip(back.state(u*back.duration), (q, tuple(-x for x in v), a)):
                    for x, y in zip(actual, expected):
                        self.assertAlmostEqual(x, y)

    def test_primitive_menu_routes_reuse_exact_segments_with_no_artificial_pause(self):
        from snowbot_teleop.replay import NAMES, plan_from_current
        library = ROOT/'src/snowbot_bringup/config/robots/snowbot/primitive-library/manifest.json'
        m = json.loads(library.read_text())
        self.assertEqual(m['preparation']['goal_node'], 'Push:start')
        self.assertEqual(m['actions']['SideScoop']['end_node'], 'Flip:start')
        cases = [
            ('Push:start','Push',('Push',),7.8),
            ('Push:end','PushReverse',('PushReverse',),7.82),
            ('Push:start','SideScoop',('BridgeForward','SideScoop'),12.5),
            ('Flip:start','Flip',('Flip',),8.12),
            ('Flip:start','Home',('ScoopReturn',),4.),
            ('Dump:end','Home',('DumpReturn',),7.08),
        ]
        for start, action, route, duration in cases:
            with self.subTest(start=start, action=action):
                plan = plan_from_current(library, action, dict(zip(NAMES, m['nodes'][start])), hold_s=0.)
                self.assertEqual(plan.route, route)
                self.assertEqual(plan.hold_s, 0.)
                self.assertAlmostEqual(plan.duration, duration)
                for a,b in zip(plan.segments,plan.segments[1:]):
                    self.assertLess(max(abs(x-y) for x,y in zip(a.points[-1], b.points[0])), 1e-12)
                if len(plan.segments)>1:
                    boundary=plan.segments[0].duration
                    actual=plan.sample(boundary+.02);following=plan.segments[1].sample(.02)
                    self.assertLess(max(abs(a-b) for a,b in zip(actual,following)), 1e-12)
                    self.assertNotEqual(actual, plan.segments[0].points[-1])

    def test_base_has_three_native_layers_and_mode_override(self):
        from unittest.mock import patch
        from tools.deployment.deploy import base_commands
        with patch.dict(os.environ, {'VIRTUAL_ENV':'upper', 'LD_LIBRARY_PATH':'upper-pin'}):
            for mode in ('impedance', 'position'):
                plan = base_commands(Path('/deployment/artifacts/robot'), mode)
                self.assertEqual([name for name, _, _ in plan], ['servo','middle','upper'])
                self.assertEqual(plan[0][1][-2:], ['-p', 'execution_mode:='+mode])
                self.assertEqual(plan[1][1][:3], ['sudo', '-n', 'env'])
                self.assertNotEqual(plan[2][1][0], 'sudo')
                for _, _, env in plan:
                    self.assertNotIn('VIRTUAL_ENV', env)
                    self.assertNotIn('LD_LIBRARY_PATH', env)
            self.assertEqual(base_commands(Path('/deployment'))[0][1][-1], 'execution_mode:=impedance')

    def test_upper_inherits_actual_base_mode_after_startup(self):
        from types import SimpleNamespace as State
        from tools.deployment.deploy import base_mode
        states = {name:State(startup_complete=False,control_source='position') for name in ('servo','middle','upper')}
        self.assertIsNone(base_mode(states))
        for state in states.values():state.startup_complete=True
        self.assertEqual(base_mode(states), 'position')
        states['servo'].control_source='impedance'
        self.assertEqual(base_mode(states), 'impedance')
        states.pop('middle')
        self.assertIsNone(base_mode(states))

    def test_base_wait_reports_fault_and_missing_layer_without_changing_readiness(self):
        from types import SimpleNamespace as State
        from tools.deployment.deploy import base_wait_status, base_mode, failure_banner
        states = dict(servo=State(startup_complete=True,feedback_ready=False,
            state='waiting_feedback_or_fault',reason='drive_fault',control_source='impedance'))
        detail, fault = base_wait_status(states)
        self.assertTrue(fault);self.assertIn('drive_fault',detail)
        self.assertIn('middle: 未收到状态',detail);self.assertIn('upper: 未收到状态',detail)
        self.assertIsNone(base_mode(states))
        self.assertIn('!!!',failure_banner(detail))
        states['servo'].reason='publisher_found_no_message'
        self.assertFalse(base_wait_status(states)[1])

    def test_scheduler_filters_follow_wakeup_target_and_switch_both_sides(self):
        from tools.deployment.deploy import sched_event_filters
        filters=sched_event_filters([42,41,42])
        self.assertEqual(filters['sched_wakeup'],'pid == 41 || pid == 42')
        for field in ('prev_pid == 41','next_pid == 41','prev_pid == 42','next_pid == 42'):
            self.assertIn(field,filters['sched_switch'])
        self.assertNotIn('common_pid',filters['sched_wakeup'])
        early=sched_event_filters([],startup_window=True)
        self.assertIn('prev_comm == "snowbot_adapter"',early['sched_switch'])
        self.assertIn('next_comm == "snowbot_adapter"',early['sched_switch'])
        self.assertIn('comm == "snowbot_adapter"',early['sched_wakeup'])
        discovered=sched_event_filters([41],startup_window=True)
        self.assertIn('prev_pid == 41',discovered['sched_switch'])
        self.assertIn('prev_comm == "snowbot_adapter"',discovered['sched_switch'])

    def test_passive_capture_matches_fault_period_with_reused_ethercat_index(self):
        import io
        import socket
        import struct
        from tools.deployment import capture_ethercat as capture

        # The monotonic timestamps are from the 22:19:54 trace, packet stamps are synthetic.
        line = (b'[ECAT-FAULT-CYCLE] tid=15308 sequence=832850 first_bad=1 '
                b'send_ns=15278475874851 receive_ns=15278476889552 '
                b'recv_begin_ns=15278475888867 recv_end_ns=15278476889552')
        log = io.BytesIO(b'[ECAT-FAULT] first_bad_sequence=832850\n' + line)
        self.assertIsNone(capture.new_fault(log))
        position = log.tell()
        log.seek(0, 2)
        log.write(b' WKC=-1/67 tx_index=4\n')
        log.seek(position)
        fault = capture.new_fault(log)
        self.assertEqual((fault['sequence'], fault['wkc'], fault['expected_wkc']), (832850, -1, 67))
        old = capture.new_fault(io.BytesIO(b'[ECAT-FAULT-CYCLE] sequence=228630 first_bad=1 '
            b'send_ns=1477225329952 receive_ns=1477225597545 WKC=40/67\n'))
        self.assertEqual(old['wkc'], 40)
        self.assertEqual(capture.fault_frames([], {'fault':old})['status'], 'missing_receive_call_timestamps')
        start, end = fault['send_ns'], fault['recv_end_ns']
        def pair(mono):
            return ((mono-5, mono+2_000_000, mono+5), (mono-8, mono+3_000_000, mono+8))
        info = dict(fault=fault, clocks=[pair(start-100_000_000), pair(end+100_000_000)])
        def record(direction, index, sw, hw=None):
            frame = bytearray.fromhex('ffffffffffff 010101010101 88a4 0e10 0c00'
                                      ' 34120000 0200 0000 aabb 4300')
            frame[17] = index
            stamps = struct.pack('=6q', *divmod(sw+2_000_000, 10**9), 0, 0,
                                 *divmod(hw+3_000_000 if hw else 0, 10**9))
            return capture.frame_record(frame, direction, [(socket.SOL_SOCKET, 37, stamps)], sw+100_000)
        tx = record('TX', 4, start+1500)
        rx = record('RX', 4, end+40_000, start+120_000)
        frames = [tx, record('RX', 7, start+80_000), rx,
                  record('TX', 4, end+15_000_000), record('RX', 4, end+15_120_000)]
        result = capture.fault_frames(frames, info)
        self.assertEqual(result['matching_rx'], [dict(record=2, first_wkc=67,
            hw_mono_estimate_ns=[start+119_992,start+120_008],
            sw_mono_estimate_ns=[end+39_995,end+40_005])])
        self.assertEqual(fault['tx_index'], 4)
        other = record('TX', 7, start+1500)
        self.assertEqual(capture.fault_frames([other, tx, rx], info)['tx_record'], 1)
        self.assertEqual(capture.fault_frames([other, rx], info)['candidate_count'], 0)
        self.assertEqual(capture.fault_frames([tx, tx], info)['status'], 'ambiguous_tx')
        self.assertEqual(capture.fault_frames([tx], info)['matching_rx'], [])
        sw_only = capture.fault_frames([tx, record('RX', 4, end)], info)
        self.assertIsNone(sw_only['matching_rx'][0]['hw_mono_estimate_ns'])
        self.assertIsNone(capture.frame_record(bytes(60), 'RX', [], end))

    def test_passive_capture_freezes_bounded_ring_and_restores_timestamp_filter(self):
        import ctypes
        import io
        import socket
        import struct
        from unittest.mock import Mock, patch
        from tools.deployment import capture_ethercat as capture

        sock = Mock()
        configs = []
        def ioctl(_, request, arg):
            pointer = struct.unpack_from('@16sP', arg)[1]
            config = (ctypes.c_int*3).from_address(pointer)
            if request == 0x89b1:
                config[:] = [0, 1, 0]
            else:
                configs.append(tuple(config))
        with patch.object(capture.fcntl, 'ioctl', side_effect=ioctl):
            with self.assertRaises(InterruptedError), capture.rx_hardware_filter(sock, 'enP5p5s0', True):
                raise InterruptedError()
        self.assertEqual(configs, [(0,1,1), (0,1,0)])
        frame = bytes.fromhex('ffffffffffff 010101010101 88a4 0c10 0c01 00000000 0000 0000 4300')
        sock.recvmsg.return_value = (frame, [], 0, ('test',0,0))
        sock.getsockopt.return_value = struct.pack('=II', 20, 2)
        log = io.BytesIO(b'[ECAT-FAULT-CYCLE] sequence=6 first_bad=1 send_ns=101 '
                         b'recv_begin_ns=110 recv_end_ns=1000110\n')
        from itertools import count
        with patch.object(capture, 'FRAME_LIMIT', 2), patch.object(capture.select, 'select', return_value=([sock],[],[])), \
             patch.object(capture.time, 'monotonic_ns', side_effect=count(0, 5_000_000)):
            frames, info = capture.collect(sock, log, None, lambda: False)
        self.assertEqual((len(frames), info['stop'], info['kernel_socket_drops']), (2,'fault',2))
        self.assertGreater(info['ring_overwrites'], 0)
        self.assertEqual(info['hardware_stamped_rx'], 0)

    def test_passive_capture_preserves_rx_trace_and_records_monotonic_coverage(self):
        from tools.deployment import capture_ethercat as capture

        trace = (b'# entries-in-buffer/entries-written: 2/48\n'
                 b' <idle>-0 [000] dN.h1.. 4834.155908: irq_handler_entry: irq=308\n'
                 b' <idle>-0 [000] .N.s1.. 4834.158072: napi_poll: work 2\n')
        with tempfile.TemporaryDirectory() as directory:
            instance = Path(directory)
            (instance/'trace').write_bytes(trace)
            output = instance/'irq-napi.log'
            result = capture.save_rx_trace(instance, output)
            self.assertEqual(output.read_bytes(), trace)
        self.assertEqual(result, dict(file='irq-napi.log', first_event_mono_ns=4834155908000,
                                      last_event_mono_ns=4834158072000))

    def test_scheduler_trace_uses_monotonic_fault_window(self):
        from tools.deployment.deploy import sched_trace_window
        text='# tracer: nop\nworker-41 [000] 2.900000: sched_switch: prev_pid=41 prev_state=S\n'
        text+='irq-7 [000] 3.100000: sched_wakeup: pid=41\n'
        text+='idle-0 [000] 5.200000: sched_switch: next_pid=41\n'
        selected,coverage=sched_trace_window(text,5000000000)
        self.assertNotIn('2.900000',selected);self.assertIn('3.100000',selected)
        self.assertIn('5.200000',selected);self.assertEqual(coverage['events'],2)

    def test_collision_override_is_consumed_by_one_full_replay_only(self):
        from tools.deployment.deploy import ROBOT_CONFIG, replay_commands
        with tempfile.TemporaryDirectory() as directory:
            runs = Path(directory)
            marker = runs/'skip-once'
            marker.touch()
            for frontend in ('menu', 'prepare', 'replay', 'replay'):
                skip = frontend == 'replay' and marker.exists()
                commands = replay_commands(frontend, ROBOT_CONFIG, runs, 'impedance', 'test', skip_once=marker)
                self.assertTrue(commands)
                for command in commands:
                    self.assertEqual('--skip-collision-checks' in command, skip)
                self.assertEqual(marker.exists(), frontend != 'replay')

    def test_replay_sequence_and_executor_use_same_observed_mode(self):
        from snowbot_hardware.parameters import load_parameters
        from tools.deployment.deploy import ROBOT_CONFIG, executor_command, operator_config, replay_commands
        cfg,runs=ROBOT_CONFIG,Path('/runs')
        with tempfile.TemporaryDirectory() as tmp:
            workspace=Path(tmp)
            (workspace/'upper').mkdir()
            (workspace/'upper/site.json').write_text('{"arguments": {}}')
            _,files=operator_config(workspace,cfg,None)
        settings=load_parameters(files['parameters_config'])['replay']
        for mode in ('position','impedance'):
            executor=executor_command(files,settings,runs,mode,'bindu_snowbot')
            self.assertIn('execution_mode:='+mode,executor)
            self.assertIn('trajectory_max_velocity:=1.25',executor)
            commands=replay_commands('replay',cfg,runs,mode,'run',files=files,namespace='bindu_snowbot')
            self.assertEqual(len(commands),2)
            self.assertEqual(commands[0][commands[0].index('--action')+1],'Prepare')
            self.assertIn('--interactive',commands[1])
            for command in commands:
                self.assertEqual(command[command.index('--execution-mode')+1],mode)
                self.assertEqual(command[command.index('--parameters-config')+1],
                                 str(files['parameters_config']))
            menu=replay_commands('menu',cfg,runs,mode,'run')
            self.assertEqual(len(menu),1)
            self.assertNotIn('Prepare',menu[0])
            prepare=replay_commands('prepare',cfg,runs,mode,'run')
            for command in [*commands,*menu,*prepare]:
                self.assertEqual(float(command[command.index('--speed')+1]),.5 if 'Prepare' in command else 1.)

    def test_vr_replay_share_upper_lock_and_release_it(self):
        from unittest.mock import patch
        from snowbot_bringup.runtime.run_vr import startup_lock
        with tempfile.TemporaryDirectory() as tmp,patch('tempfile.gettempdir',return_value=tmp):
            with startup_lock(7,'test_upper'):
                with self.assertRaisesRegex(RuntimeError,'ROS'):
                    startup_lock(7,'test_upper')
            with startup_lock(7,'test_upper'):
                pass

    def test_service_log_keeps_wkc_changes_and_faults_without_healthy_spam(self):
        from tools.deployment.deploy import keep_service_log
        previous = []
        healthy = '[ECAT-MON] pdo=100 WKC=67/67 bad_wkc=0 good_age_ms=0.2\n'
        self.assertTrue(keep_service_log(healthy, previous, 0.))
        self.assertFalse(keep_service_log(healthy.replace('100', '101'), previous, 1.))
        self.assertFalse(keep_service_log(healthy, previous, 5.))
        self.assertTrue(keep_service_log(healthy, previous, 10.))
        self.assertTrue(keep_service_log(healthy.replace('67/67', '45/67'), previous, 10.1))
        self.assertTrue(keep_service_log(healthy, previous, 10.2))
        self.assertTrue(keep_service_log(healthy.replace('bad_wkc=0', 'bad_wkc=1'), previous, 10.3))
        self.assertFalse(keep_service_log('TARGET_PREDICTION accepted=1 error=\n', previous, 11.))
        self.assertTrue(keep_service_log('TARGET_PREDICTION accepted=0 error=joint_limit\n', previous, 11.))
        self.assertTrue(keep_service_log('TARGET_PREDICTION accepted=1 error=admission_failed\n', previous, 11.))
        self.assertTrue(keep_service_log('[ERROR] drive fault\n', previous, 11.))

    def test_service_console_coalesces_fault_snapshots_and_shows_changed_faults(self):
        from unittest.mock import patch
        from tools.deployment.deploy import ServiceConsole
        console = ServiceConsole()
        warning = '[servo] [WARN] [1.0] [servo_node]: Position session: impedance_joint_feedback_invalid; pdo_sample=1 ft_valid=0x0\n'
        # Keep the fake clock local to deploy; lazy imports must see real time.
        from types import SimpleNamespace
        from unittest.mock import Mock
        with patch('tools.deployment.deploy.time',
                   SimpleNamespace(monotonic=Mock(side_effect=[0., 1., 10., 10.1]))):
            self.assertIn('ft_valid=0x0', console('servo', warning))
            self.assertIsNone(console('servo', warning.replace('pdo_sample=1', 'pdo_sample=2')))
            summary = console('servo', warning.replace('pdo_sample=1', 'pdo_sample=3'))
            self.assertIn('impedance_joint_feedback_invalid', summary)
            self.assertIn('repeat +2', summary)
            self.assertNotIn('pdo_sample', summary)
            self.assertIn('drive_fault', console('servo', warning.replace('impedance_joint_feedback_invalid', 'drive_fault')))

    def test_session_only_notice_prints_once_without_hiding_real_faults(self):
        from tools.deployment.deploy import ServiceConsole
        console = ServiceConsole()
        notice = '[servo] [WARN] [1.0] [servo_node]: Position session: legacy_source_disabled_for_target_stream\n'
        self.assertIn('INFO target_stream: legacy input ignored', console('servo', notice))
        for _ in range(5):
            self.assertIsNone(console('servo', notice))
        self.assertIn('ERROR drive fault', console('servo', '[servo] [ERROR] [1.1] [servo_node]: drive fault\n'))
        self.assertIsNone(console('servo', notice))
        self.assertIn('ERROR', console('servo', notice.replace('[WARN]', '[ERROR]')))

    def test_startup_discovery_is_grouped_but_stale_feedback_and_errors_remain_visible(self):
        from tools.deployment.deploy import ServiceConsole
        console = ServiceConsole(initializing=True)
        def warning(message):
            return f'[upper] [WARN] [1.0] [robot_upperMonitor]: Position session: {message}\n'
        self.assertIn('INFO 正在建立反馈链', console('upper', warning('initializing')))
        for reason in ('publisher_missing', 'publisher_discovering',
                       'publisher_found_no_message', 'middle_instance_or_state_unavailable'):
            self.assertIsNone(console('upper', warning(reason)))
        repeat = '[LOG_REPEAT] '+json.dumps(dict(level=30, message='Position session: publisher_missing',
                                                suppressed_repeats=3))+'\n'
        self.assertIsNone(console('upper', repeat))
        self.assertIn('WARN Position session: pdo_stale_or_not_advancing',
                      console('upper', warning('pdo_stale_or_not_advancing')))
        self.assertIn('ERROR', console('upper', warning('publisher_missing').replace('[WARN]', '[ERROR]')))
        console.initializing = False
        self.assertIn('WARN Position session: publisher_missing', console('upper', warning('publisher_missing')))
        self.assertIsNotNone(console('upper', repeat))

    def test_service_output_saves_all_lines_and_only_echoes_key_events(self):
        from io import StringIO
        from types import SimpleNamespace
        from unittest.mock import patch
        from tools.deployment.deploy import ServiceConsole, copy_service_output
        from snowbot_bringup.visualization.snowbot_diagnostics import DiagnosticWriter
        lines = ['  joint_name Kp Kd\n', '  shoulder_joint 1200 600\n',
                 '[INFO] [1.0] [servo_node]: pinocchio joint idx_q=1 idx_v=1\n',
                 '[EtherCAT] 7 slaves found\n',
                 '[ECAT-MON] pdo=1 WKC=13/13 bad_wkc=0 good_age_ms=0.2 L4{cw=0x0000}\n',
                 '[ECAT-MON] pdo=2 WKC=13/13 bad_wkc=0 good_age_ms=0.3 L4{cw=0x0000}\n',
                 'TARGET_PREDICTION accepted=1 error=\n',
                 '[WARN] [1.0] [servo_node]: impedance_joint_feedback_invalid\n',
                 '[WARN] [2.0] [servo_node]: impedance_joint_feedback_invalid\n',
                 '[ERROR] [2.0] [servo_node]: drive fault\n',
                 '警告：所有电机反馈为0，跳过回零控制。\n',
                 '收到中断信号，进入关机回零模式...\n',
                 'Traceback (most recent call last):\n', '  File "a.py", line 2\n',
                 'ValueError: invalid target\n']
        output = StringIO()
        with tempfile.TemporaryDirectory() as tmp, patch('sys.stdout', output):
            writer = DiagnosticWriter(Path(tmp)/'process-output.jsonl', echo=ServiceConsole())
            child = SimpleNamespace(stdout=StringIO(''.join(lines)))
            copy_service_output('servo', child, writer)
            writer.close()
            saved = (Path(tmp)/'servo.log').read_text()
            self.assertEqual(saved, ''.join('[servo] '+line for line in lines))
            self.assertTrue(child.stdout.closed)
            self.assertEqual(writer.dropped, 0)
        visible = output.getvalue()
        self.assertNotIn('Kp Kd', visible)
        self.assertNotIn('idx_q', visible)
        self.assertNotIn('TARGET_PREDICTION', visible)
        self.assertNotIn('L4{', visible)
        self.assertNotIn('LOG_REPEAT', visible)
        self.assertEqual(visible.count('WKC='), 1)
        self.assertEqual(visible.count('impedance_joint_feedback_invalid'), 1)
        for text in ('7 slaves found', 'drive fault', '警告', '关机回零', 'Traceback', 'ValueError'):
            self.assertIn(text, visible)

    def test_service_wait_uses_readiness_and_never_advances_after_exit(self):
        import threading
        from unittest.mock import Mock
        from tools.deployment.deploy import wait_service
        stopped = threading.Event(); state = []
        child = Mock(); child.poll.return_value = None
        spin = Mock(side_effect=lambda:state.append('ready'))
        self.assertTrue(wait_service([('servo', child)], lambda:bool(state), spin, stopped))
        spin.assert_called_once()
        child.poll.return_value = 3
        with self.assertRaisesRegex(RuntimeError, 'servo exited: code=3'):
            wait_service([('servo', child)], lambda:True, spin, stopped)
        stopped.set()
        self.assertFalse(wait_service([], lambda:False, spin, stopped))
        stopped.clear()
        with self.assertRaisesRegex(RuntimeError, 'STARTUP_TIMEOUT'):
            wait_service([], lambda:False, spin, stopped, timeout=0.)

    def test_base_exit_waits_for_servo_then_reverses_other_children_without_force_kill(self):
        import signal
        from unittest.mock import Mock, patch
        from tools.deployment import deploy
        children = []
        for index, name in enumerate(('servo', 'middle', 'upper', 'executor'), 1):
            child = Mock(pid=index); child.poll.return_value = None; child.wait.return_value = 0
            children.append((name, child))
        children[-1][1].wait.side_effect = [subprocess.TimeoutExpired('executor', 60.), 0]
        with patch.object(deploy.os, 'killpg') as send:
            self.assertTrue(deploy.stop_services(children))
        self.assertEqual(send.call_args_list, [unittest.mock.call(i, signal.SIGINT) for i in (1,4,3,2)])
        self.assertEqual(children[-1][1].wait.call_count, 2)
        children[0][1].wait.return_value = 2
        with patch.object(deploy.os, 'killpg'):
            self.assertFalse(deploy.stop_services(children[:1]))

    def test_lock_fetches_exact_revision_and_preserves_existing_checkouts(self):
        from unittest.mock import patch
        from tools.deployment import deploy
        def run(root,*args):
            return subprocess.check_output(['git','-C',str(root),*args],text=True).strip()
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);remote=root/'origin';remote.mkdir()
            run(remote,'init','-q');run(remote,'config','user.name','fixture');run(remote,'config','user.email','fixture@example.invalid')
            (remote/'src').mkdir();(remote/'src/value').write_text('locked')
            run(remote,'add','.');run(remote,'commit','-qm','locked');locked=run(remote,'rev-parse','HEAD')
            (remote/'src/value').write_text('newer');run(remote,'commit','-qam','newer');newer=run(remote,'rev-parse','HEAD')
            (root/'dependencies.repos').write_text(json.dumps({'repositories':{'bindu':dict(type='git',url=str(remote),version=locked)}}))
            with patch.object(deploy,'ROOT',root):
                source=deploy.locked_bindu(None,acquire=True)
                self.assertEqual(run(source,'rev-parse','HEAD'),locked)
                self.assertEqual((source/'src/value').read_text(),'locked')
                (source/'src/value').write_text('local edits')
                with self.assertRaisesRegex(ValueError,'local changes'):
                    deploy.locked_bindu(None,acquire=True)
                self.assertEqual((source/'src/value').read_text(),'local edits')
                with self.assertRaisesRegex(ValueError,'left unchanged'):
                    deploy.locked_bindu(remote,acquire=True)
                self.assertEqual(run(remote,'rev-parse','HEAD'),newer)
                (source/'src/value').write_text('locked')
                data=json.loads((root/'dependencies.repos').read_text());data['repositories']['bindu']['version']=newer
                (root/'dependencies.repos').write_text(json.dumps(data))
                with self.assertRaisesRegex(ValueError,'left unchanged'):
                    deploy.locked_bindu(None)  # Daily start must not update source.
                self.assertEqual(run(source,'rev-parse','HEAD'),locked)
                self.assertEqual(run(deploy.locked_bindu(None,acquire=True),'rev-parse','HEAD'),newer)

    def test_generated_vendor_reuses_cache_preserves_site_and_rejects_local_edits(self):
        from unittest.mock import patch
        from tools.deployment import deploy
        from bindu_contracts.resources import package_share
        bindu=package_share('bindu_execution').parents[2]
        with tempfile.TemporaryDirectory() as tmp:
            workspace=Path(tmp)
            site=workspace/'vendor-position.yaml';site.write_text('site-owned parameters')
            output=deploy.assemble(bindu,workspace)
            self.assertTrue((output/'src/servo_control/package.xml').is_file())
            self.assertEqual(deploy.assemble(bindu,workspace),output)
            self.assertEqual(site.read_text(),'site-owned parameters')
            digest=deploy.digest
            with patch.object(deploy,'digest',side_effect=lambda p:'changed-lock' if p==deploy.ROOT/'dependencies.repos' else digest(p)), \
                    patch.object(deploy.subprocess,'run') as generate:
                self.assertEqual(deploy.assemble(bindu,workspace),output)
                self.assertEqual(generate.call_count,0)
            native=bindu/'src/control/bindu_execution/native/interpolation.hpp'
            unchanged=output/'src/servo_control/src/main.cpp'
            modified_ns=unchanged.stat().st_mtime_ns
            installed=output/'install/reused';installed.parent.mkdir();installed.write_text('cached install')
            with patch.object(deploy,'digest',side_effect=lambda p:'changed-native' if p==native else digest(p)):
                self.assertEqual(deploy.assemble(bindu,workspace),output)
            self.assertEqual(unchanged.stat().st_mtime_ns,modified_ns)
            self.assertEqual(installed.read_text(),'cached install')
            self.assertEqual(len(list(workspace.glob('vendor-before-*'))),1)
            self.assertEqual(site.read_text(),'site-owned parameters')
            changed=output/'src/servo_control/src/main.cpp';changed.write_text('local maintenance')
            with self.assertRaisesRegex(ValueError,'Generated vendor changed'):
                deploy.assemble(bindu,workspace)
            self.assertEqual(changed.read_text(),'local maintenance')

    def test_impedance_backend_selection_is_preserved_on_rebuild(self):
        from tools.deployment import deploy
        from bindu_contracts.resources import package_share
        bindu=package_share('bindu_execution').parents[2]
        with tempfile.TemporaryDirectory() as tmp:
            workspace=Path(tmp)
            output=deploy.assemble(bindu,workspace)
            self.assertFalse(json.loads((output/'position_release.json').read_text())['impedance_available'])
            output=deploy.assemble(bindu,workspace,with_impedance=True)
            self.assertTrue(json.loads((output/'position_release.json').read_text())['impedance_available'])
            self.assertEqual(deploy.assemble(bindu,workspace),output)
            self.assertTrue(json.loads((output/'position_release.json').read_text())['impedance_available'])
            self.assertEqual(len(list(workspace.glob('vendor-before-*'))),1)

    def test_prepare_build_and_start_have_separate_side_effects(self):
        from unittest.mock import Mock, patch
        from tools.deployment import deploy
        with tempfile.TemporaryDirectory() as tmp:
            workspace=Path(tmp);(workspace/'upper').mkdir();(workspace/'upper/deployment.json').write_text('{}')
            calls=Mock();bindu=workspace/'bindu';vendor=workspace/'vendor'
            with patch.object(deploy,'require_platform'),patch.object(deploy,'require_stopped'), \
                 patch.object(deploy,'locked_bindu',return_value=bindu), \
                 patch.object(deploy,'assemble',side_effect=lambda *a,**kw:(calls.assemble(),vendor)[1]), \
                 patch.object(deploy,'vendor_build',side_effect=lambda *a:calls.vendor()), \
                 patch.object(deploy,'prepare_ros_dependencies',side_effect=lambda *a:calls.rosdep()), \
                 patch.object(deploy,'x86',side_effect=lambda b,w,c,*a:calls.upper(c)), \
                 patch.object(deploy,'receipt',side_effect=lambda *a:calls.receipt()):
                self.assertEqual(deploy.main(['prepare','--workspace',str(workspace),'--with-impedance']),0)
                self.assertTrue(deploy.assemble.call_args.kwargs['with_impedance'])
                self.assertEqual([c[0] for c in calls.mock_calls],['assemble','rosdep','vendor','upper','upper','receipt'])
                self.assertEqual([c.args for c in calls.mock_calls if c[0]=='upper'],[('prepare',),('build',)])
                calls.reset_mock();self.assertEqual(deploy.main(['build','--workspace',str(workspace)]),0)
                self.assertEqual([c[0] for c in calls.mock_calls],['assemble','vendor','upper','receipt'])
                calls.reset_mock()
                with patch.object(deploy.subprocess,'run',side_effect=lambda *a,**kw:calls.validate()) as validate:
                    self.assertEqual(deploy.main(['build','--workspace',str(workspace),'--validate','session']),0)
                    self.assertIn('--build-dir',validate.call_args.args[0])
                self.assertEqual([c[0] for c in calls.mock_calls],['assemble','validate','vendor','upper','receipt'])
                calls.reset_mock()
                with patch.object(deploy.subprocess,'run',side_effect=subprocess.CalledProcessError(1,['validation'])):
                    self.assertEqual(deploy.main(['build','--workspace',str(workspace),'--validate','session']),2)
                self.assertEqual([c[0] for c in calls.mock_calls],['assemble'])
                calls.reset_mock();self.assertEqual(deploy.main(['start','--workspace',str(workspace),'--enable-commands']),0)
                self.assertEqual(calls.mock_calls,[unittest.mock.call.upper('start')])
                calls.reset_mock()
                with patch.dict(os.environ,{},clear=True):
                    self.assertEqual(deploy.main(['build','--workspace',str(workspace),'--machine','orin']),0)
                    self.assertEqual(os.environ['ROS_DOMAIN_ID'],'88')
                self.assertEqual([c[0] for c in calls.mock_calls],['assemble','vendor','upper','receipt'])
                self.assertEqual(json.loads((workspace/'upper/deployment.json').read_text())['machine_profile'],'orin')

class ImpedanceWorkflowTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import importlib
        import sys
        from unittest.mock import patch
        with patch.object(sys,'path',[str(ROOT/'tests/integration'),*sys.path]):
            cls.validator=importlib.import_module('validate_session_impedance')

    def test_missing_model_fails_before_compile(self):
        import sys
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);source=root/'src'
            with patch.object(sys,'argv',['validate','--source',str(source),'--prefix',str(root)]), \
                 patch.object(self.validator.subprocess,'run') as compile_command:
                with self.assertRaisesRegex(FileNotFoundError,'snowbot.urdf'):
                    self.validator.main()
                compile_command.assert_not_called()

    def test_native_build_reuses_objects_and_rebuilds_changed_inputs(self):
        import time
        compiler=shutil.which('c++')
        self.assertIsNotNone(compiler,'C++ compiler required for incremental-build regression')
        identity=subprocess.check_output([compiler,'--version'],text=True)
        with tempfile.TemporaryDirectory(prefix='impedance cache ') as tmp:
            work=Path(tmp);source=work/'main.cpp';header=work/'value.h';binary=work/'check'
            source.write_text('#include "value.h"\nint main(){return VALUE+EXTRA;}\n')
            header.write_text('#define VALUE 3\n')
            command=[compiler,'-DEXTRA=0',str(source),'-o',str(binary)]
            self.validator.compile_cached(command,work,identity)
            first=binary.stat().st_mtime_ns
            self.validator.compile_cached(command,work,identity)
            self.assertEqual(binary.stat().st_mtime_ns,first)
            # macOS ships make 3.81, whose timestamp comparison has second precision.
            time.sleep(1.05)
            command[1]='-DEXTRA=1'
            self.validator.compile_cached(command,work,identity)
            self.assertEqual(subprocess.run([str(binary)]).returncode,4)
            time.sleep(1.05)
            header.write_text('#define VALUE 7\n')
            self.validator.compile_cached(command,work,identity)
            self.assertEqual(subprocess.run([str(binary)]).returncode,8)
            time.sleep(1.05)
            source.write_text('invalid C++')
            with self.assertRaises(RuntimeError):self.validator.compile_cached(command,work,identity)
            source.write_text('int main(){return 0;}\n')
            self.validator.compile_cached(command,work,identity)
            self.assertEqual(subprocess.run([str(binary)]).returncode,0)


if __name__=='__main__':unittest.main()
