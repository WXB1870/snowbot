"""Small held-shovel paths generated from the current two-hand grasp."""
from functools import lru_cache
import json
from pathlib import Path
import math

import numpy as np


def dump_ground_projection(recipe, urdf_frame, odometry=None):
    """Nominal pan-center projection on the URDF's level support plane."""
    x, y, z = recipe['dump_center_in_base_m']
    ground_z = recipe['ground']['z_in_base_m']
    result = dict(urdf_frame=urdf_frame, point_in_urdf_m=[x,y,z],
                  ground_origin_in_urdf_m=[0.,0.,ground_z],
                  point_in_ground_m=[x,y,0.], height_above_ground_m=z-ground_z,
                  odometry_projection=None)
    if odometry is not None and odometry[1] == urdf_frame:
        frame, _, stamp, base_x, base_y, yaw = odometry
        c,s = math.cos(yaw),math.sin(yaw)
        result['odometry_projection'] = dict(frame=frame, stamp=stamp,
            xy_m=[base_x+c*x-s*y,base_y+s*x+c*y])
    return result


@lru_cache(maxsize=1)
def geometry(settings_path, urdf):
    import pinocchio as pin
    from bindu_kinematics.tool_geometry import make_collision_checker

    settings_path = Path(settings_path)
    recipe = json.loads(settings_path.read_text())
    mount = np.asarray(recipe.pop('left_to_tool')).reshape(4, 4)
    recipe['d_handle_urdf'] = str(settings_path.with_name(recipe['d_handle_urdf']))
    display = Path(urdf).with_name('snowbot_display.urdf')
    checker = make_collision_checker(display, recipe, conservative_convex=True, validation_only=True)
    model = pin.buildModelFromUrdf(str(display))
    data = model.createData()
    neutral = pin.neutral(model)
    names = tuple(str(name) for name in model.names[1:])
    frame_ids = {str(frame.name): index for index, frame in enumerate(model.frames)}
    indices = [model.joints[model.getJointId(name)].idx_q for name in names]

    def fk(joints, frames):
        positions = neutral.copy()
        positions[indices] = joints
        pin.framesForwardKinematics(model, data, positions)
        return [data.oMf[frame_ids[frame]].homogeneous.copy() for frame in frames]

    return mount, recipe, checker, fk, names


def plan_flip(settings_path, config, profile, measured, names):
    from bindu_kinematics.bimanual import dual_grip_basis
    from scipy.integrate import cumulative_trapezoid
    from scipy.interpolate import CubicSpline, make_interp_spline
    from scipy.ndimage import gaussian_filter1d, maximum_filter1d
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation

    mount, recipe, check, fk, model_names = geometry(settings_path, config['urdf'])
    ref_names = recipe['reference_joint_names']
    indices = [names.index(name) for name in ref_names]
    proximal = [names.index(name) for name in ref_names if name.startswith('body_') or int(name.rsplit('_', 1)[1]) <= 4]
    start = np.array([measured[name] for name in names])
    lower, upper = np.array([profile.limits[name] for name in names]).T
    frames = (config['left_frame'], config['right_frame'])
    fixed = {name: measured[name] for name in model_names}
    model_positions = np.array([fixed[name] for name in model_names], dtype=float)
    controlled_slots = [model_names.index(name) for name in names]
    right_grasp = config['right_axial_grasp']
    right_axis = np.asarray(config['right_to_tool']).reshape(4, 4)[:3, :3] @ right_grasp['axis_in_tool']
    right_point = np.r_[right_grasp['grip_in_right_flange_m'], 1.]
    left_grasp = config.get('left_axial_grasp', {})
    left_point = np.r_[left_grasp.get('grip_in_left_flange_m', recipe['grip_offset_m']), 1.]
    # The D crossbar is the CAD tool's Y axis, including for older captures.
    left_axis = np.asarray(left_grasp.get('axis_in_left_flange', mount[:3, 1]))
    tool_basis = dual_grip_basis(np.asarray(recipe['shaft_axis_in_tool']), np.array([0., 1., 0.]))
    left_grip_in_tool = np.asarray(recipe['left_grip_in_tool_m'])
    center = np.r_[recipe['dump_pan_center_in_tool_m'], 1.]
    dump_center = np.asarray(recipe['dump_center_in_base_m'])
    center_tolerance = recipe['dump_center_tolerance_m']
    vr_mount = np.asarray(config['left_to_tool']).reshape(4, 4)
    ground = config['vr_ground_limit']
    points = (np.c_[ground['points_in_tool_m'], np.ones(len(ground['points_in_tool_m']))]
              @ (np.linalg.inv(mount) @ vr_mount).T)[:, :3]
    pan_transform = recipe['dump_pan_from_ground_hull']
    pan_rotation = Rotation.from_euler('xyz', pan_transform['rpy_rad']).as_matrix()
    pan_points = points @ pan_rotation.T + pan_transform['xyz_m']
    physical_floor = recipe['ground']['z_in_base_m'] + recipe['acceptance']['min_ground_clearance_m']
    floor = recipe['ground']['z_in_base_m'] + max(0., -ground['max_penetration_m'])
    caps = np.array([[getattr(profile, field)(name) for name in names]
                     for field in ('speed', 'acceleration', 'jerk')])

    def state(values):
        model_positions[controlled_slots] = values
        left, right = fk(model_positions, frames)
        handle = left[:3, :3] @ left_axis
        shaft = right[:3, :3] @ right_axis
        rotation = dual_grip_basis(shaft, handle) @ tool_basis.T
        origin = (left @ left_point)[:3] - rotation @ left_grip_in_tool
        tool = np.eye(4)
        tool[:3, :3], tool[:3, 3] = rotation, origin
        # In tool coordinates, these retain the grip spacing and included axis angle.
        return tool, rotation.T @ ((right @ right_point)[:3] - origin), rotation.T @ handle

    if np.any(start < lower) or np.any(start > upper):
        raise ValueError('FLIP_START_JOINT_LIMIT')
    initial, grasp_point, grasp_axis = state(start)

    def height(tool):
        return min(points @ tool[2, :3] + tool[2, 3])

    def check_pan_height(tool):
        if np.min(pan_points @ tool[2, :3]) + tool[2, 3] < physical_floor - 1e-6:
            raise ValueError('FLIP_PAN_BELOW_GROUND')

    check_pan_height(initial)

    def solve(previous, target, posture, limit_weight):
        values = previous.copy()
        seed = previous[indices]
        lo, hi = lower[indices], upper[indices]
        moving_posture = posture[indices]
        proximal_posture = posture[proximal]
        target_rotation = target[:3, :3].T
        target_center = (target @ center)[:3]
        limit_margin = np.deg2rad(8)

        def residual(moving):
            values[indices] = moving
            tool, point, axis = state(values)
            return np.concatenate((
                210 * (point - grasp_point), 55 * (axis - grasp_axis),
                55 * Rotation.from_matrix(target_rotation @ tool[:3, :3]).as_rotvec(),
                210 * ((tool @ center)[:3] - target_center),
                .75 * (values[proximal] - proximal_posture), .55 * (moving - seed),
                .16 * (moving - moving_posture),
                limit_weight * np.maximum(0., limit_margin - np.minimum(moving - lo, hi - moving)),
            ))

        values[indices] = least_squares(residual, seed, bounds=(lo, hi),
                                        max_nfev=45, ftol=2e-6, xtol=2e-6).x
        return values

    def sample(knots, pivot_knot):
        spacing = np.max(np.abs(np.diff(knots, axis=0)) / caps[0], axis=1)
        progress = np.r_[0., np.cumsum(spacing + max(.5 * spacing.mean(), 1e-9))]
        progress /= progress[-1]
        spline = make_interp_spline(progress, knots, k=3)

        # One rest-to-rest clock for the whole tip, including both wrists and the waist.
        def clock(t):
            return t**3 * (10. - 15.*t + 6.*t**2)

        def derivatives(t):
            u = clock(t)
            du = (30.*t**2*(1.-t)**2)[:, None]
            ddu = (60.*t*(1.-t)*(1.-2.*t))[:, None]
            dddu = (60. - 360.*t + 360.*t**2)[:, None]
            first, second, third = (spline(u, order) for order in (1, 2, 3))
            return (first*du, second*du**2 + first*ddu,
                    third*du**3 + 3.*second*du*ddu + first*dddu)

        # Allocate time locally: a tight wrist or waist turn slows its neighbourhood.
        grid = np.linspace(0., 1., 1001)
        demand = np.maximum.reduce([np.max(abs(d) / cap, axis=1)**(1. / order)
                                    for order, (d, cap) in enumerate(zip(derivatives(grid), caps), 1)])
        density = np.maximum(demand, max(.23 * demand.max(), 1e-9))
        width = 45  # 4.5% of the normalized motion on either side of a peak.
        density = gaussian_filter1d(maximum_filter1d(density, 2*width+1, mode='nearest'),
                                    width, mode='nearest')
        elapsed = cumulative_trapezoid(density, grid, initial=0.)
        phase = CubicSpline(elapsed / elapsed[-1], grid)

        # Check the composite clock against the same velocity, acceleration and jerk caps.
        first, second, third = derivatives(phase(grid))
        rate, accel, jerk = (phase(grid, order)[:, None] for order in (1, 2, 3))
        timed = (first*rate, second*rate**2 + first*accel,
                 third*rate**3 + 3.*second*rate*accel + first*jerk)
        duration = max(recipe['dump_seconds'], 1.23 * max(np.max(abs(d) / cap)**(1. / order)
                       for order, (d, cap) in enumerate(zip(timed, caps), 1)))
        count = int(np.ceil(duration / .01))
        times = np.linspace(0., duration, count + 1)
        progress_samples = clock(phase(times / duration))
        positions = spline(progress_samples)
        positions[0], positions[-1] = knots[0], knots[-1]
        if np.any(positions < lower - 1e-12) or np.any(positions > upper + 1e-12):
            raise ValueError('FLIP_JOINT_LIMIT')
        positions = np.clip(positions, lower, upper)
        samples = []
        minimum_height = min(height(initial), floor)
        for stamp, values, u in zip(times, positions, progress_samples):
            tool, point, axis = state(values)
            if (np.linalg.norm(point - grasp_point) > config['grasp_position_tolerance_m'] or
                    np.arccos(np.clip(axis @ grasp_axis, -1., 1.)) > config['grasp_rotation_tolerance_rad']):
                raise ValueError('FLIP_GRASP_CHANGED')
            if u >= progress[pivot_knot] and np.linalg.norm((tool @ center)[:3] - dump_center) > center_tolerance:
                raise ValueError('FLIP_DUMP_CENTER_UNREACHABLE')
            check_pan_height(tool)
            clearance = height(tool)
            if clearance < minimum_height - 1e-6:
                raise ValueError('FLIP_GROUND_CLEARANCE')
            minimum_height = max(minimum_height, min(floor, clearance))
            samples.append(dict(t=float(stamp), q=fixed | dict(zip(names, values)), tool=tool))
        if height(samples[-1]['tool']) < floor - 1e-6:
            raise ValueError('FLIP_GROUND_CLEARANCE')
        check(samples)
        return times.tolist(), positions.tolist()

    # Adapt the demonstrated sweep to the measured grasp. Fade the start offset
    # while moving sideways, then rotate about a fixed pan center for discharge.
    examples = np.asarray(recipe['dump_reference_rad'])
    example_progress = np.linspace(0., 1., len(examples))
    reference = start.copy()
    reference[indices] = examples[0]
    first = state(reference)[0]
    reference[indices] = examples[-1]
    dump = state(reference)[0]
    dump[:3, 3] = dump_center - dump[:3, :3] @ center[:3]
    start_offset = ((initial - first) @ center)[:3]
    rotation_offset = Rotation.from_matrix(initial[:3, :3] @ first[:3, :3].T).as_rotvec()
    start_height, dump_height = height(initial), height(dump)
    fractions = np.linspace(0., 1., 25)
    blend_start, pivot_start = .35, .69
    def plan(offset_span, offset_power, limit_weight):
        knots = [start]
        for fraction in fractions[1:]:
            example = np.array([np.interp(fraction, example_progress, joint) for joint in examples.T])
            reference[indices] = example
            nominal = state(reference)[0]
            offset_weight = max(0., 1. - fraction / offset_span)**offset_power
            target = nominal.copy()
            target[:3, :3] = Rotation.from_rotvec(offset_weight * rotation_offset).as_matrix() @ nominal[:3, :3]
            pan = (nominal @ center)[:3] + offset_weight * start_offset
            u = np.clip((fraction - blend_start) / (pivot_start - blend_start), 0., 1.)
            blend = u*u*(3. - 2.*u)
            pan = (1. - blend) * pan + blend * dump_center
            target[:3, 3] = pan - target[:3, :3] @ center[:3]
            if fraction < pivot_start:
                clearance = min(floor, (1. - fraction)*start_height + fraction*dump_height)
                target[2, 3] += max(0., clearance - height(target))
            posture = start.copy()
            posture[indices] = example + (1. - fraction) * (start[indices] - examples[0])
            knots.append(solve(knots[-1], target, posture, limit_weight))

        arrived = state(knots[-1])[0]
        if (np.linalg.norm((arrived @ center)[:3] - dump_center) > center_tolerance
                or Rotation.from_matrix(dump[:3, :3].T @ arrived[:3, :3]).magnitude() > config['grasp_rotation_tolerance_rad']):
            raise ValueError('FLIP_POSE_UNREACHABLE')
        return sample(knots, np.searchsorted(fractions, pivot_start))

    try:
        return plan(.72, 2, 1.)
    except ValueError as error:
        # Keep the tool path for spline overshoot and give IK more joint-limit margin.
        if str(error) == 'FLIP_JOINT_LIMIT':
            return plan(.72, 2, 2.)
        # A quicker blend out of the starting pose can route the elbow around the torso.
        if str(error).startswith('SELF_COLLISION:'):
            return plan(.55, 3, 2.)
        raise
