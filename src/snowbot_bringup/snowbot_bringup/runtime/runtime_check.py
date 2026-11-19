"""Software checks and read-only robot interface checks; never send a target."""
import importlib
import hashlib
import json
import math
import time
import uuid
from pathlib import Path

import re

CSP_DIAGNOSTIC_FIELDS = {
    'csp_diagnostics_version': ('uint8', 'octet'), 'csp_send_attempt_ns': ('int64',),
    'csp_command_mask': ('uint32',), 'csp_feedback_mask': ('uint32',),
    'csp_controlword': ('uint16[4]',), 'csp_mode_command': ('int8[4]',),
    'csp_mode_display': ('int8[4]',), 'csp_target_position_raw': ('int32[4]',),
    'csp_target_velocity_raw': ('int32[4]',), 'csp_target_torque_raw': ('int16[4]',),
    'csp_actual_position_raw': ('int32[4]',), 'csp_actual_velocity_raw': ('int32[4]',),
}


def inspect_csp_schema(fields):
    """Inspect the loaded generated type, including signedness and array lengths."""
    errors = [name+':expected='+types[0]+',actual='+str(fields.get(name))
              for name, types in CSP_DIAGNOSTIC_FIELDS.items() if fields.get(name) not in types]
    return dict(compatible=not errors, diagnostics_version=1, errors=errors)


def verify_vendor_install(workspace, fields, prefixes, generated_module, expected=None):
    """Local files/types only. No node, discovery, bus access or build is started."""
    workspace = Path(workspace).resolve()
    schema = inspect_csp_schema(fields)
    if not schema['compatible']:
        raise ValueError('CSP_DIAGNOSTICS_SCHEMA_REBUILD_REQUIRED:'+','.join(schema['errors']))
    packages = ('snowbot_ctl_msgs', 'snowbot_servo_control', 'snowbot_dual_arm_control', 'robot_control')
    selected = {}
    for name in packages:
        prefix = Path(prefixes[name]).resolve()
        if not prefix.is_relative_to(workspace/'install'):
            raise ValueError('VENDOR_OVERLAY_MISMATCH:'+name+':'+str(prefix))
        selected[name] = prefix
    generated_module = Path(generated_module).resolve()
    # rosidl --symlink-install can load the generated Python file from build/.
    if not (generated_module.is_relative_to(selected['snowbot_ctl_msgs']) or
            generated_module.is_relative_to(workspace/'build/snowbot_ctl_msgs')):
        raise ValueError('VENDOR_GENERATED_MODULE_MISMATCH:'+str(generated_module))

    def sha(path):
        digest = hashlib.sha256()
        with path.open('rb') as stream:
            for block in iter(lambda: stream.read(1024*1024), b''):
                digest.update(block)
        return digest.hexdigest()

    sources = ('ctl_msgs/msg/PositionObservation.msg',
               'servo_control/include/servo_control/position_observation.h',
               'servo_control/src/servo_control/ethercat_driver.cpp',
               'servo_control/src/ros_controller/rosLoop.cpp')
    source_hashes = {rel: sha(workspace/'src'/rel) for rel in sources}
    source_fields = {}
    for line in (workspace/'src'/sources[0]).read_text().splitlines():
        parts = line.split('#', 1)[0].split()
        if len(parts) == 2:
            source_fields[parts[1]] = parts[0]
    if not inspect_csp_schema(source_fields)['compatible']:
        raise ValueError('VENDOR_SOURCE_CSP_SCHEMA_MISMATCH:'+sources[0])
    installed = {
        sources[0]: selected['snowbot_ctl_msgs']/'share/snowbot_ctl_msgs/msg/PositionObservation.msg',
        sources[1]: selected['snowbot_servo_control']/'include/servo_control/position_observation.h',
    }
    installed_hashes = {rel: sha(path) for rel, path in installed.items()}
    for rel, digest in installed_hashes.items():
        if digest != source_hashes[rel]:
            raise ValueError('VENDOR_SOURCE_INSTALL_MISMATCH:'+rel)
    binary = selected['snowbot_servo_control']/'lib/snowbot_servo_control/servo_node'
    binary_hash = sha(binary)
    if expected is not None:
        # Reuse the existing deployment-receipt shape, never execute its paths.
        files = expected.get('files', {})
        for rel, actual in source_hashes.items():
            frozen = files.get('src/'+rel, files.get(rel))
            if isinstance(frozen, dict): frozen = frozen.get('after')
            if not isinstance(frozen, str) or frozen != actual:
                raise ValueError('VENDOR_EXPECTED_SOURCE_SHA256_MISMATCH:'+rel)
        if expected.get('binary_sha256') != binary_hash:
            raise ValueError('VENDOR_EXPECTED_BINARY_SHA256_MISMATCH')
    return dict(installation_checks_passed=True, schema=schema,
        package_prefixes={k: str(v) for k, v in selected.items()},
        generated_module=str(generated_module), generated_module_sha256=sha(generated_module),
        source_sha256=source_hashes, installed_sha256=installed_hashes,
        binary=str(binary), binary_sha256=binary_hash,
        exact_servo_version_verified=expected is not None,
        consumer_binary_versions_verified=False, robot_interface='not_checked', hardware_accessed=False,
        verification_scope='local loaded schema, prefixes, source/install pairs and binary digest')


def check_runtime(args, robot):
    """Load native libraries/typesupport and construct QP; no targets or device IO."""
    if args['runtime_mode'] == 'real':
        from snowbot_hardware.protocol import SnowbotIO
        from snowbot_hardware.parameters import load_prepare_position_tolerance
        # Match the adapter's profile guard before launching any control node.
        # Construction is passive; no device or ROS publisher is created.
        SnowbotIO(robot.profile, lambda *_: None, lambda: 0., command_enabled=False)
        for directory in {robot.profile_path.parent, robot.tool_config.parent}:
            load_prepare_position_tolerance(directory)
    from rclpy.type_support import check_for_type_support
    from bindu_kinematics.bimanual import BimanualQP

    modules = [
        ('bindu_interfaces.msg', ('ExecutionState', 'VRInput', 'TeleopModeState', 'GripperState')),
        ('bindu_interfaces.action', ('SelectTeleopMode', 'TeleopSession')),
        ('bindu_interfaces.srv', ('GripperControl',)),
    ]
    base = None
    if args.get('base_config'):
        from bindu_teleoperation.base import validate_base_config
        base = validate_base_config(json.loads(Path(args['base_config']).read_text()))
        modules += [('geometry_msgs.msg', ('Twist',)), ('nav_msgs.msg', ('Odometry',))]
    if args['runtime_mode'] == 'real':
        modules.append(('snowbot_ctl_msgs.msg', ('PositionObservation', 'PositionSessionMeta',
            'PositionSessionCommand', 'PositionSessionUpper', 'PositionSessionServo',
            'PositionSessionState', 'PositionTrajectory')))
    for module, names in modules:
        package = importlib.import_module(module)
        for name in names:
            check_for_type_support(getattr(package, name))
    from bindu_interfaces.msg import VRInput
    if 'stick' not in VRInput.get_fields_and_field_types():
        raise ValueError('VR_INPUT_STICK_SCHEMA_REBUILD_REQUIRED')
    from bindu_contracts.teleoperation import VRFrame, apply_vr_ground_clearance, load_tool_config
    head_fields={'head_pose','head_stamp','head_age_s','head_source_id','head_seq'}
    if (not head_fields<=set(VRInput.get_fields_and_field_types()) or
            not head_fields<=set(VRFrame.__dataclass_fields__)):
        raise ValueError('VR_INPUT_HEADSET_SCHEMA_REBUILD_REQUIRED')
    for module in ('pinocchio', 'casadi', 'vuer', 'bindu_execution.interpolation'):
        importlib.import_module(module)
    tool = load_tool_config(robot.tool_config)
    if 'vr_min_ground_clearance_m' in args:
        tool = apply_vr_ground_clearance(tool, args['vr_min_ground_clearance_m'])
    from bindu_runtime.teleop_deployment import apply_execution_tracking, position_contract_for
    position_contract = position_contract_for(tool)
    if position_contract:
        from snowbot_hardware.parameters import load_parameters, apply_tool_timing
        tool = apply_tool_timing(tool,load_parameters(args.get('parameters_config') or None))
    tool = apply_execution_tracking(tool, args.get('execution_mode','position'),
                                    trajectory_reference=position_contract and args['runtime_mode']=='real')
    tool['urdf'] = str(robot.urdf)
    solver = BimanualQP(tool, robot.profile)
    solver.close()
    report = dict(software_dependencies='passed', robot_interface='not_checked')
    if base is not None:
        report['base_config'] = dict(path=args['base_config'], values=base)
    if 'position_scale' in tool:
        report['position_scale'] = tool['position_scale']
    limits = {key:float(args[key]) for key in
              ('trajectory_max_velocity', 'trajectory_max_acceleration', 'trajectory_max_jerk') if key in args}
    if limits:
        report['trajectory_limits'] = limits
    if args['runtime_mode'] == 'real':
        report['vendor_messages'] = dict(protocol='session_v3', typesupport='loaded')
    return report


def vendor_endpoints(args):
    """Expected native interfaces plus the existing, separate safety contract."""
    value = args.get('vendor_namespace', '/')
    if (not isinstance(value, str) or not value.startswith('/') or '//' in value or
            value != '/' and value.endswith('/')):
        raise ValueError('SNOWBOT_VENDOR_NAMESPACE')
    prefix = value.rstrip('/')
    topic = lambda name: prefix+'/'+name
    arm = args.get('arm_receiver_node') or topic('robot_upperMonitor')
    servo = args.get('servo_receiver_node') or topic('servo_node')
    middle = args.get('mid_receiver_node') or topic('dual_arm_control_node')
    result = []
    def add(name, kind, role, node):
        result.append(dict(topic=topic(name), type=kind, role=role, node=node))
    if value != '/':
        raise ValueError('SNOWBOT_POSITION_SESSION_ROOT_NAMESPACE_REQUIRED')
    add('bindu/position/observation', 'snowbot_ctl_msgs/msg/PositionObservation', 'publisher', servo)
    for layer, owner in (('upper', arm), ('middle', middle), ('servo', servo)):
        add('bindu/position/'+layer+'_state', 'snowbot_ctl_msgs/msg/PositionSessionState', 'publisher', owner)
    add('bindu/position/command', 'snowbot_ctl_msgs/msg/PositionSessionCommand', 'subscription', arm)
    for name, kind, sender, receiver in (
        ('upper', 'PositionSessionUpper', arm, middle), ('servo', 'PositionSessionServo', middle, servo)):
        add('bindu/position/'+name, 'snowbot_ctl_msgs/msg/'+kind, 'publisher', sender)
        add('bindu/position/'+name, 'snowbot_ctl_msgs/msg/'+kind, 'subscription', receiver)
    return result


def inspect_vendor_endpoints(args, node):
    """Read graph metadata only; a topic name without its receiver is insufficient."""
    errors = []
    for endpoint in vendor_endpoints(args):
        method = (node.get_publishers_info_by_topic if endpoint['role'] == 'publisher'
                  else node.get_subscriptions_info_by_topic)
        infos = method(endpoint['topic'])
        matched = [info for info in infos
            if info.node_namespace.rstrip('/')+'/'+info.node_name == endpoint['node']]
        if (len(matched) != 1 or endpoint['role'] == 'publisher' and len(infos) != 1):
            errors.append('SNOWBOT_ENDPOINT_IDENTITY:'+endpoint['topic']+':'+endpoint['role']+':'+endpoint['node'])
        elif matched[0].topic_type != endpoint['type']:
            errors.append('SNOWBOT_ENDPOINT_TYPE:'+endpoint['topic']+':'+endpoint['type'])
        if endpoint['role'] == 'subscription':
            # A preflight observer never adds a command publisher of its own.
            writers = node.get_publishers_info_by_topic(endpoint['topic'])
            if endpoint['type'] in ('snowbot_ctl_msgs/msg/JointPositionCommand',
                                    'snowbot_ctl_msgs/msg/PositionSessionCommand',
                                    'std_msgs/msg/Float64MultiArray', 'std_msgs/msg/UInt64MultiArray'):
                execution = '/'+args['namespace'].strip('/')+'/execution'
                if any(i.node_namespace.rstrip('/')+'/'+i.node_name != execution for i in writers) or len(writers) > 1:
                    errors.append('SNOWBOT_COMMAND_PUBLISHER_CONFLICT:'+endpoint['topic'])
    return errors



def inspect_position_routes(args, node):
    """Check discovered routes and offered/requested QoS, without publishing."""
    from rclpy.qos import QoSCompatibility, qos_check_compatible
    endpoints = vendor_endpoints(args)
    own = node.get_namespace().rstrip('/')+'/'+node.get_name()
    errors, graph = [], {}

    def infos(topic, role):
        key = topic, role
        if key not in graph:
            read = node.get_publishers_info_by_topic if role == 'publisher' else node.get_subscriptions_info_by_topic
            graph[key] = read(topic)
        return graph[key]

    def find(topic, role, name):
        found = [i for i in infos(topic, role) if i.node_namespace.rstrip('/')+'/'+i.node_name == name]
        return found[0] if len(found) == 1 else None

    for endpoint in endpoints:
        topic, role = endpoint['topic'], endpoint['role']
        local, peer = find(topic, 'subscription', own), find(topic, role, endpoint['node'])
        if local is None or peer is None:
            errors.append('SNOWBOT_SESSION_ROUTE_UNVERIFIED:'+topic)
            continue
        # Relays compare their actual publisher and receiver. The passive local
        # reader only establishes local discovery on those command topics.
        publisher = next((e for e in endpoints if e['topic'] == topic and e['role'] == 'publisher'), None)
        receiver = next((e for e in endpoints if e['topic'] == topic and e['role'] == 'subscription'), None)
        if role == 'publisher' and receiver:
            continue
        offered = find(topic, 'publisher', publisher['node']) if publisher else local
        requested = peer if role == 'subscription' else local
        if offered is None:
            errors.append('SNOWBOT_SESSION_ROUTE_UNVERIFIED:'+topic)
            continue
        try:
            compatibility, _ = qos_check_compatible(offered.qos_profile, requested.qos_profile)
        except (AttributeError, TypeError, ValueError):
            compatibility = QoSCompatibility.WARNING
        if compatibility != QoSCompatibility.OK:
            label = 'INCOMPATIBLE' if compatibility == QoSCompatibility.ERROR else 'UNVERIFIED'
            errors.append('SNOWBOT_ENDPOINT_QOS_'+label+':'+topic)
    return list(dict.fromkeys(errors))




def check_robot_interface(args, timeout=2.):
    """Subscribe/read only. Never launch a driver, publish a target or call a service."""
    if not math.isfinite(timeout) or not 0 < timeout <= 30:
        raise ValueError('SNOWBOT_INTERFACE_CHECK_TIMEOUT')
    return check_position_session(args, timeout)


def check_position_session(args, timeout):
    """Observe typed metadata and PDO progress; no command publisher is created."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from snowbot_ctl_msgs.msg import (PositionObservation, PositionSessionState,
        PositionSessionCommand, PositionSessionUpper, PositionSessionServo)
    from snowbot_hardware.session import SessionHealth, CONTROL_GROUPS, decode_observation
    from snowbot_hardware.protocol import GROUPS
    rclpy.init(args=[])
    node = rclpy.create_node('bindu_position_check_'+uuid.uuid4().hex[:8])
    health = SessionHealth(lambda: node.get_clock().now().nanoseconds*1e-9,
                           execution_mode=args.get('execution_mode','position'))
    failures = {}
    def observe(msg):
        try:
            health.observe(msg)
            failures.pop('observation', None)
        except ValueError as exc:
            failures['observation'] = str(exc)
    def state(layer, msg):
        try:
            health.state(layer, msg)
            failures.pop(layer, None)
        except ValueError as exc:
            failures[layer] = str(exc)
    try:
        node.create_subscription(PositionObservation, '/bindu/position/observation', observe, qos_profile_sensor_data)
        for layer in ('upper', 'middle', 'servo'):
            node.create_subscription(PositionSessionState, '/bindu/position/'+layer+'_state',
                lambda msg, l=layer: state(l, msg), 1)
        # Passive readers establish discovery. Their default QoS also
        # describes the future command publisher's QoS.
        for topic, kind in (('command', PositionSessionCommand), ('upper', PositionSessionUpper),
                            ('servo', PositionSessionServo)):
            node.create_subscription(kind, '/bindu/position/'+topic, lambda msg: None, 1)
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(.01, max(0., deadline-time.monotonic())))
        errors = inspect_vendor_endpoints(args, node) + inspect_position_routes(args, node) + list(failures.values())
        if any(node.count_publishers(t) for t in ('/joint_position_cmd', '/body/motor_cmd')):
            errors.append('SNOWBOT_LEGACY_SOURCE_CONFLICT')
        try:
            health.require(CONTROL_GROUPS, acquiring=True)
        except (RuntimeError, ValueError) as exc:
            errors.append(str(exc))
        q = {}
        try:
            q, _, _ = decode_observation(health.observation, health.now())
        except (ValueError, AttributeError):
            pass
        return dict(robot_interface='available' if not errors else 'unavailable',
            position_protocol='session_v3', feedback_usable=bool(q), errors=errors,
            missing_feedback_groups=[g for g, names in GROUPS.items() if not set(names) <= q.keys()],
            required_control_groups=sorted(CONTROL_GROUPS), deferred_resources=['grippers', 'head'],
            scope='read-only session endpoints, measured PDO progress and faults; no motion acceptance')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None):
    """Explicit local CSP installation audit, usable without starting the stack."""
    import argparse
    import sys
    parser = argparse.ArgumentParser(description='Read-only CSP schema, overlay and installed-file audit; no ROS nodes.')
    parser.add_argument('--vendor-workspace', type=Path, required=True)
    parser.add_argument('--expected', type=Path,
                        help='optional deployment receipt with four source files and binary_sha256')
    args = parser.parse_args(argv)
    try:
        from ament_index_python.packages import get_package_prefix
        from rclpy.type_support import check_for_type_support
        from snowbot_ctl_msgs.msg import PositionObservation
        check_for_type_support(PositionObservation)
        generated = importlib.import_module(PositionObservation.__module__)
        prefixes = {name: get_package_prefix(name) for name in
                    ('snowbot_ctl_msgs', 'snowbot_servo_control', 'snowbot_dual_arm_control', 'robot_control')}
        expected = json.loads(args.expected.read_text()) if args.expected else None
        report = verify_vendor_install(args.vendor_workspace, PositionObservation.get_fields_and_field_types(),
                                       prefixes, generated.__file__, expected)
        print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
        return 0
    except (OSError, ImportError, ValueError, KeyError, AttributeError, TypeError) as exc:
        print(json.dumps(dict(installation_checks_passed=False, error=str(exc), hardware_accessed=False),
                         ensure_ascii=False), file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())


def namespace(value):
    if value != '/' and not re.fullmatch(r'/?[A-Za-z_][A-Za-z_0-9]*(/[A-Za-z_][A-Za-z_0-9]*)*', value):
        raise ValueError('命名空间格式无效：'+str(value))
    return '/'+value.strip('/') if value != '/' else '/'
