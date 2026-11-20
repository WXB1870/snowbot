"""Small held-shovel paths generated from the current two-hand grasp."""
from functools import lru_cache
import json
from pathlib import Path

import numpy as np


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
    from scipy.interpolate import make_interp_spline
    from scipy.optimize import least_squares
    from scipy.spatial.transform import Rotation, Slerp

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
    center = np.r_[recipe['pan_center_m'], 1.]
    vr_mount = np.asarray(config['left_to_tool']).reshape(4, 4)
    ground = config['vr_ground_limit']
    points = (np.c_[ground['points_in_tool_m'], np.ones(len(ground['points_in_tool_m']))]
              @ (np.linalg.inv(mount) @ vr_mount).T)[:, :3]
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

    def solve(previous, target, posture):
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
                .75 * (values[proximal] - proximal_posture), .25 * (moving - seed),
                .16 * (moving - moving_posture),
                np.maximum(0., limit_margin - np.minimum(moving - lo, hi - moving)),
            ))

        values[indices] = least_squares(residual, seed, bounds=(lo, hi),
                                        max_nfev=45, ftol=2e-6, xtol=2e-6).x
        return values

    def sample(knots, dump_start):
        # Give larger joint moves more time and keep nearby knots from clustering.
        spacing = np.max(np.abs(np.diff(knots, axis=0)) / caps[0], axis=1)
        path_progress = np.r_[0., np.cumsum(spacing + np.mean(spacing))]
        path_progress /= path_progress[-1]
        # Impose rest only at the outer endpoints of the full motion.
        boundary = [(1, np.zeros(len(names))), (2, np.zeros(len(names)))]
        spline = make_interp_spline(path_progress, knots, k=5, bc_type=(boundary, boundary))
        join = path_progress[dump_start]
        minimum_seconds = max(1. / join, recipe['dump_seconds'] / (1. - join))
        progress = np.union1d(np.linspace(0., 1., 501), path_progress)
        derivatives = [spline(progress, order) for order in (1, 2, 3)]
        duration = max(minimum_seconds, 1.23 * max(np.max(abs(data) / limit)**(1 / order)
                                      for order, (data, limit) in enumerate(zip(derivatives, caps), 1)))
        count = int(np.ceil(duration / .01))
        join_time = join * duration
        times = np.union1d(np.linspace(0., duration, count + 1), [join_time])
        positions = spline(times / duration)
        positions[0], positions[-1] = knots[0], knots[-1]
        if np.any(positions < lower - 1e-12) or np.any(positions > upper + 1e-12):
            raise ValueError('FLIP_JOINT_LIMIT')
        positions = np.clip(positions, lower, upper)
        samples = []
        initial_floor = min(height(initial), floor)
        for stamp, values in zip(times, positions):
            tool, point, axis = state(values)
            if (np.linalg.norm(point - grasp_point) > config['grasp_position_tolerance_m'] or
                    np.arccos(np.clip(axis @ grasp_axis, -1., 1.)) > config['grasp_rotation_tolerance_rad']):
                raise ValueError('FLIP_GRASP_CHANGED')
            minimum_height = floor if stamp >= join_time else initial_floor
            if height(tool) < minimum_height - 1e-6:
                raise ValueError('FLIP_GROUND_CLEARANCE')
            samples.append(dict(t=float(stamp), q=fixed | dict(zip(names, values)), tool=tool))
        check(samples)
        return times.tolist(), positions.tolist()

    # The moderate demonstration supplies a tool path and soft posture preferences.
    # Every waypoint is solved against the grip measured when the operator presses X.
    references = np.tile(start, (len(recipe['dump_reference_rad']), 1))
    references[:, indices] = recipe['dump_reference_rad']
    targets = [state(reference)[0] for reference in references]
    ready = targets[0]
    ready_tilt = np.arccos(np.clip(ready[2, 2], -1., 1.))
    target_tilt = min(np.deg2rad(recipe['preparation_tilt_deg']),
                      np.arccos(np.clip(initial[2, 2], -1., 1.)))
    if ready_tilt > target_tilt:
        # Level around the pan center, then blend back into the recorded dump.
        axis = np.cross(ready[:3, 2], [0., 0., 1.])
        correction = axis * ((ready_tilt - target_tilt) / np.linalg.norm(axis))
        for fraction, target in zip(np.linspace(0., 1., len(targets)), targets):
            rotation = target[:3, :3].copy()
            target[:3, :3] = Rotation.from_rotvec(max(0., 1. - 2. * fraction)**2 * correction).as_matrix() @ rotation
            target[:3, 3] += (rotation - target[:3, :3]) @ center[:3]
    orientations = Slerp([0., 1.], Rotation.from_matrix([initial[:3, :3], ready[:3, :3]]))
    start_center, ready_center = (initial @ center)[:3], (ready @ center)[:3]
    knots = [start]
    for fraction in np.linspace(0., 1., 15)[1:]:
        target = np.eye(4)
        target[:3, :3] = orientations(fraction).as_matrix()
        pan = (1 - fraction) * start_center + fraction * ready_center
        target[:3, 3] = pan - target[:3, :3] @ center[:3]
        posture = (1 - fraction) * start + fraction * references[0]
        knots.append(solve(knots[-1], target, posture))

    def require_arrival(values, target):
        tool = state(values)[0]
        if (np.linalg.norm((tool @ center)[:3] - (target @ center)[:3]) > config['grasp_position_tolerance_m']
                or Rotation.from_matrix(target[:3, :3].T @ tool[:3, :3]).magnitude() > config['grasp_rotation_tolerance_rad']):
            raise ValueError('FLIP_POSE_UNREACHABLE')

    require_arrival(knots[-1], ready)
    dump_start = len(knots) - 1
    for target, posture in zip(targets[1:], references[1:]):
        knots.append(solve(knots[-1], target, posture))
    require_arrival(knots[-1], targets[-1])
    return sample(knots, dump_start)
