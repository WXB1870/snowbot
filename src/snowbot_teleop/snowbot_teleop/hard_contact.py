"""Snowbot wrist-force interlock for a captured bimanual shovel session."""
import math
from collections import deque
import numpy as np


RETRACT_DISTANCE_M = .05
RETRACTED = 'SHOVEL_HARD_CONTACT_RETRACTED'
RETRACTING = 'shovel_contact_retracting'


class HardContact:
    def __init__(self, config, model):
        if config.get('trip_force_n') is None:
            raise ValueError('SHOVEL_HARD_CONTACT_TRIP_FORCE_REQUIRED')
        (self.trip_n, self.release_n, self.max_age, self.takeover_s, self.timeout_s,
         self.arrival_m, self.max_retract_speed) = (float(config[key]) for key in (
            'trip_force_n', 'release_force_n', 'feedback_max_age_s', 'takeover_timeout_s',
            'retract_timeout_s', 'arrival_tolerance_m', 'max_retract_speed_m_s'))
        if not (all(math.isfinite(v) and v > 0 for v in (
                self.trip_n, self.release_n, self.max_age, self.takeover_s, self.timeout_s,
                self.arrival_m, self.max_retract_speed)) and self.release_n < self.trip_n
                and self.takeover_s < self.timeout_s and self.arrival_m < RETRACT_DISTANCE_M):
            raise ValueError('SHOVEL_HARD_CONTACT_CONFIG')
        self.blade = np.asarray(config['blade_point_in_tool_m'], dtype=float)
        offsets = np.asarray(config['wrist_force_offsets_raw'], dtype=float)
        scales = np.asarray(config['wrist_force_scales_n_per_raw'], dtype=float)
        if (self.blade.shape != (3,) or offsets.shape != (2, 3) or scales.shape != (2,) or
                not np.isfinite(self.blade).all() or not np.isfinite(offsets[1]).all() or
                not math.isfinite(scales[1]) or scales[1] == 0):
            raise ValueError('SHOVEL_HARD_CONTACT_CALIBRATION')
        self.right_offset, self.right_scale = offsets[1], scales[1]
        self.model = model
        self.clear()

    def clear(self):
        self.anchor = self.direction = self.force_direction = self.contact = None
        self.trip_at = self.trip_load = None
        self.history = deque()

    def blade_at(self, pose):
        return pose[:3, 3] + pose[:3, :3] @ self.blade

    def observe(self, q, right_force, anchor=None):
        (_, right), pose = self.model(q, anchor)
        force = right[:3, :3] @ ((np.asarray(right_force) - self.right_offset) * self.right_scale)
        return pose, force

    def push_axis(self, start, end, control_point):
        turn = end[:3, :3] - start[:3, :3]
        advance = end[:3, 3] - start[:3, 3] + turn @ control_point
        horizontal = np.linalg.norm(advance[:2])
        # Tilting about the tracked point moves the blade even without a push.
        blade_rotation = np.linalg.norm(turn @ (self.blade - control_point))
        if horizontal <= max(self.arrival_m, abs(advance[2]), blade_rotation):
            return None
        return np.array([*advance[:2], 0.]) / horizontal

    def scan(self, q, right_force, anchor, target, now, sampled_at, control_point):
        pose, force = self.observe(q, right_force, anchor)
        if self.anchor is not anchor:
            self.history.clear()
        self.anchor = anchor
        if not self.history or sampled_at > self.history[-1][0]:
            self.history.append((sampled_at, pose))
        while self.history and self.history[0][0] < sampled_at - self.max_age:
            self.history.popleft()
        detection = self.push_axis(pose, target, control_point)
        if detection is None:
            return False
        load = float(-force @ detection)
        if load < self.trip_n:
            return False
        # A push request can justify stopping. Only recent travel can justify
        # the direction of a powered retract.
        measured_direction = self.push_axis(self.history[0][1], pose, control_point)
        self.direction = (measured_direction if measured_direction is not None and
                          measured_direction @ detection > 0 else None)
        self.force_direction = detection
        self.contact, self.trip_at, self.trip_load = pose.copy(), now, load
        return True

    def target(self, pose, force, now):
        if self.direction is None:
            raise RuntimeError('SHOVEL_HARD_CONTACT_DIRECTION_UNKNOWN')
        if now - self.trip_at >= self.timeout_s:
            raise RuntimeError('SHOVEL_HARD_CONTACT_RETRACT_TIMEOUT')
        if -force @ self.force_direction >= self.trip_load + (self.trip_n - self.release_n):
            raise RuntimeError('SHOVEL_HARD_CONTACT_LOAD_RISING')
        progress = float((self.blade_at(self.contact) - self.blade_at(pose)) @ self.direction)
        if progress > RETRACT_DISTANCE_M + self.arrival_m:
            raise RuntimeError('SHOVEL_HARD_CONTACT_RETRACT_OVERSHOOT')
        # Advance a Cartesian ramp from the trigger pose. The normal coupled
        # solver and device segment generator still enforce their own limits.
        distance = min((now - self.trip_at) * self.max_retract_speed, RETRACT_DISTANCE_M)
        target = self.contact.copy()
        target[:3, 3] -= distance * self.direction
        travel = self.blade_at(self.contact) - self.blade_at(pose)
        arrived = np.linalg.norm(travel - RETRACT_DISTANCE_M * self.direction) <= self.arrival_m
        return target, progress, arrived

    def candidate(self, measured, reference, positions):
        before = dict(zip(self.model.names, reference))
        after = dict(zip(self.model.names, positions))
        _, start = self.model(dict(measured, **before), self.anchor)
        _, end = self.model(dict(measured, **after), self.anchor)
        if (self.blade_at(end) - self.blade_at(start)) @ self.direction > 1e-6:
            raise RuntimeError('SHOVEL_HARD_CONTACT_CANDIDATE_PUSHES_FORWARD')

    def released(self, force):
        return self.force_direction is None or -force @ self.force_direction <= self.release_n


class ShovelKinematics:
    """Reconstruct the held tool about the left grip, freeing both palm rolls."""
    def __init__(self, config, names):
        from bindu_kinematics.model import ArmModel
        self.links = config['left_frame'], config['right_frame']
        self.names = tuple(names)
        # The model's controlled chain contains both arms and the shared waist.
        # Context, including any head joints, comes from the same PDO.
        import pinocchio as pin
        full = pin.buildModelFromUrdf(config['urdf'])
        locked = dict.fromkeys(full.names[1:], 0.)
        self.arm = ArmModel(dict(urdf=config['urdf'], joint_names=self.names,
                                 locked_joints=locked, ee_link=self.links[0],
                                 tool_transform=np.eye(4)))
        left, right = config['left_axial_grasp'], config['right_axial_grasp']
        self.left_axis = np.asarray(left['axis_in_left_flange'])
        self.left_point = np.asarray(left['grip_in_left_flange_m'])
        right_rotation = np.asarray(config['right_to_tool']).reshape(4, 4)[:3, :3]
        self.right_axis = right_rotation @ np.asarray(right['axis_in_tool'])
        self.anchor = None

    def __call__(self, q, anchor):
        from bindu_kinematics.bimanual import dual_grip_basis
        frames = self.arm.frames([q[n] for n in self.names],
            [q[n] for n in self.arm.context_names], self.links)
        left, right = (frames[link] for link in self.links)
        if anchor is None:
            return tuple(frames.values()), None
        grip = left[:3, 3] + left[:3, :3] @ self.left_point
        basis = dual_grip_basis(right[:3, :3] @ self.right_axis, left[:3, :3] @ self.left_axis)
        if anchor is not self.anchor:
            self.anchor = anchor
            self.tool_basis = basis.T @ anchor[:3, :3]
            self.grip_in_tool = anchor[:3, :3].T @ (grip - anchor[:3, 3])
        pose = np.eye(4)
        pose[:3, :3] = basis @ self.tool_basis
        pose[:3, 3] = grip - pose[:3, :3] @ self.grip_in_tool
        return (left, right), pose
