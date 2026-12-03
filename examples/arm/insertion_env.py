"""Headless, goal-conditioned MuJoCo environment for the supplied horizontal pin."""

from dataclasses import dataclass
from math import acos, cos, degrees, hypot, radians, sin
from pathlib import Path

import gymnasium as gym
import mujoco
import numpy as np
from gymnasium import spaces

from verify_scene import PlanarMotion, direction, reset_home, verify_joint_layout


@dataclass(frozen=True)
class Settings:
    """Distances in metres, angles in radians, time in seconds and force in newtons."""
    substeps: int = 25
    increment: tuple = (0.0006, 0.005, 0.005, 0.008)
    start_depth_range: tuple = (-0.007, -0.002)
    start_y: float = 0.0030
    start_z: float = 0.0025
    start_yaw: float = radians(2)
    align_depth: float = -0.003
    feed_speed: float = 0.006
    max_reference_lead: float = 0.002
    inward_command_limit: float = 0.0004  # Jacobian-predicted displacement per control tick
    depth_tolerance: float = 0.00075
    lateral_tolerance: float = 0.00070
    angle_tolerance: float = radians(0.8)
    linear_still: float = 0.0025
    angular_still: float = radians(2.0)
    hold_time: float = 0.20
    force_limit: float = 10.0
    jam_time: float = 0.50
    jam_progress: float = 0.00020
    jam_intent: float = 0.00005
    align_timeout: float = 5.0
    insert_timeout: float = 12.0


class PinEnv(gym.Env):
    """One real position-servo command per action. MuJoCo performs all motion."""
    metadata = {"render_modes": []}

    def __init__(self, stage="insert", settings=Settings()):
        super().__init__()
        if stage not in ("align", "insert"):
            raise ValueError("stage must be align or insert")
        self.stage, self.cfg = stage, settings
        self.model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
        self.data = mujoco.MjData(self.model)
        verify_joint_layout(self.model)
        reset_home(self.model, self.data)
        self.motion = PlanarMotion(self.model, self.data)
        self.active = np.array([0, 2, 3, 4])
        self.increment = np.asarray(settings.increment)
        self.dt = self.model.opt.timestep * settings.substeps
        self.timeout = settings.align_timeout if stage == "align" else settings.insert_timeout
        self.tip_id = self.model.site("peg_tip").id
        # These are live views into MjData. The fixture and the home reference are fixed.
        self._tip = self.data.site_xpos[self.tip_id]
        self._peg_axis = self.data.site_xmat[self.tip_id].reshape(3, 3)[:, 2]
        self.home_tip = self._tip.copy()
        self.entry = self.data.site("hole_entry").xpos.copy()
        self.axis = direction(self.data, "hole_entry").copy()
        self.depth_goal = float((self.data.site("hole_target").xpos - self.entry) @ self.axis)
        np.testing.assert_allclose(self.axis, [-1, 0, 0], atol=1e-6)
        self.home_wrist_to_tip = self.home_tip[:2] - self.motion.wrist
        self._pin = self.model.geom("test_pin").id
        self._walls = {i for i in range(self.model.ngeom)
                       if self.model.geom(i).name.startswith("hole_wall_")}
        self._wrench = np.zeros(6)
        self._velocity = np.zeros(6)
        self._jac = np.zeros((3, self.model.nv))
        self._ang_cos = cos(settings.angle_tolerance)
        self._qscale = np.max(np.abs(self.model.jnt_range), axis=1)
        self._vscale = np.array([0.025, 0.4, 0.4, 0.4, 0.4, 0.4])
        self._ctrl_lo, self._ctrl_hi = self.model.actuator_ctrlrange[self.active].T
        self.action_space = spaces.Box(-1.0, 1.0, (4,), np.float32)
        self.observation_space = spaces.Box(-np.inf, np.inf, (25,), np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        reset_home(self.model, self.data)
        cfg = self.cfg
        depth = self.np_random.uniform(*cfg.start_depth_range)
        y, z, yaw = self.np_random.uniform(-1.0, 1.0, 3) * [cfg.start_y, cfg.start_z, cfg.start_yaw]
        desired_tip = self.entry + depth * self.axis + [0, y, z]
        # PlanarMotion assumes zero yaw. Remove the tip displacement caused
        # by the desired wrist rotation before solving for shoulder and elbow.
        rotation = np.array([[cos(yaw), -sin(yaw)], [sin(yaw), cos(yaw)]])
        wrist_delta = desired_tip[:2] - self.home_tip[:2] - (rotation @ self.home_wrist_to_tip
                                                             - self.home_wrist_to_tip)
        angles = self.motion.command(wrist_delta)
        angles[2] += yaw
        self.data.qpos[0] = desired_tip[2] - self.home_tip[2]
        self.data.qpos[2:5] = angles
        self.data.ctrl[:] = self.data.qpos
        mujoco.mj_forward(self.model, self.data)
        self.phase = "align"
        self.reference_depth = cfg.align_depth
        self.hold_steps = 0
        self.jam_steps = 0
        self.jam_anchor = 0.0
        self.peak_force = 0.0
        self.contact_substeps = 0
        self.wall_contact_substeps = 0
        self.peak_inward_speed = 0.0
        self.insert_peak_inward_speed = 0.0
        self.outcome = "running"
        return self._observation(), self._info()

    def _depth(self):
        return float((self._tip - self.entry) @ self.axis)

    def _speed(self):
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_SITE,
                                 self.tip_id, self._velocity, 0)
        return np.linalg.norm(self._velocity[3:]), np.linalg.norm(self._velocity[:3])

    def _observation(self):
        difference = self._tip - self.entry
        depth = float(difference @ self.axis)
        # Signed Y/Z are the two radial coordinates of this fixed horizontal hole.
        # Including the axis direction accounts for yaw/tilt; roll is immaterial to a round pin.
        return np.concatenate((
            [(depth - self.reference_depth) / 0.002],
            difference[1:] / 0.002,
            (self._peg_axis - self.axis) / sin(radians(2)),
            [depth / 0.1],
            self.data.qpos / self._qscale,
            self.data.qvel / self._vscale,
            (self.data.ctrl[self.active] - self.data.qpos[self.active]) / self.increment,
            [float(self.phase == "insert"), self.hold_steps * self.model.opt.timestep / self.cfg.hold_time],
        )).astype(np.float32)

    def _cost(self, reference):
        error = self._tip - self.entry
        axial = (error @ self.axis - reference) / 0.002
        radial = hypot(error[1], error[2]) / 0.0015
        angle = acos(float(np.clip(self._peg_axis @ self.axis, -1, 1))) / radians(1.5)
        return hypot(axial, radial, angle)

    def _stable(self, depth):
        cfg = self.cfg
        goal = cfg.align_depth if self.phase == "align" else self.depth_goal
        if (abs(depth - goal) > cfg.depth_tolerance
                or hypot(self._tip[1] - self.entry[1], self._tip[2] - self.entry[2]) > cfg.lateral_tolerance
                or self._peg_axis @ self.axis < self._ang_cos):
            return False
        linear, angular = self._speed()
        return linear <= cfg.linear_still and angular <= cfg.angular_still

    def _contact(self):
        """Sum magnitudes, so opposite contact points cannot cancel each other."""
        force = 0.0
        wall = False
        active = False
        for index, contact in enumerate(self.data.contact):
            if contact.efc_address < 0:
                continue
            active = True
            i, j = contact.geom1, contact.geom2
            wall |= (i == self._pin and j in self._walls) or (j == self._pin and i in self._walls)
            mujoco.mj_contactForce(self.model, self.data, index, self._wrench)
            force += float(np.linalg.norm(self._wrench[:3]))
        return active, wall, force

    def _check_contact(self, depth):
        if not self.data.ncon:
            self.jam_steps = 0
            return 0.0
        contact, wall, force = self._contact()
        self.contact_substeps += int(contact)
        self.wall_contact_substeps += int(wall)
        self.peak_force = max(self.peak_force, force)
        if force > self.cfg.force_limit:
            self.outcome = "overforce"
            return force
        # Project the displacement requested by the tracking servos, at the
        # current configuration, onto the insertion axis to identify inward pushes.
        mujoco.mj_jacSite(self.model, self.data, self._jac, None, self.tip_id)
        requested = self.data.ctrl - self.data.qpos
        inward = float(self.axis @ self._jac @ requested)
        if not wall or inward <= self.cfg.jam_intent:
            self.jam_steps = 0
        else:
            if not self.jam_steps or depth - self.jam_anchor >= self.cfg.jam_progress:
                self.jam_anchor = depth
                self.jam_steps = 0
            self.jam_steps += 1
            if self.jam_steps * self.model.opt.timestep >= self.cfg.jam_time:
                self.outcome = "jam"
        return force

    def _info(self):
        depth = self._depth()
        offset = self._tip - self.entry - self.axis * depth
        linear, angular = self._speed()
        return dict(
            depth_mm=depth * 1000, lateral_mm=float(np.linalg.norm(offset)) * 1000,
            angle_deg=degrees(acos(float(np.clip(self._peg_axis @ self.axis, -1, 1)))),
            tip_speed_mm_s=float(linear) * 1000, angular_speed_deg_s=degrees(angular),
            hold_s=self.hold_steps * self.model.opt.timestep, peak_force_n=self.peak_force,
            contact_substeps=self.contact_substeps, wall_contact_substeps=self.wall_contact_substeps,
            peak_inward_speed_mm_s=self.peak_inward_speed * 1000,
            insert_peak_inward_speed_mm_s=self.insert_peak_inward_speed * 1000,
            sim_time_s=self.data.time, phase=self.phase, outcome=self.outcome,
            is_success=self.outcome == "success",
        )

    def step(self, action):
        if self.outcome != "running":
            raise RuntimeError("reset the environment before taking another action")
        action = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        if action.shape != (4,) or not np.isfinite(action).all():
            raise ValueError("expected four finite normalized joint increments")
        cfg = self.cfg
        before = self._depth()
        old_reference = self.reference_depth
        old_cost = self._cost(old_reference)
        target = self.data.qpos[self.active] + action * self.increment
        previous = self.data.ctrl[self.active]
        target = np.clip(target, previous - self.increment, previous + self.increment)
        target = np.clip(target, self._ctrl_lo, self._ctrl_hi)
        # Apply identical rate limits to both controllers. Uniform scaling
        # preserves the proposed joint-space direction; a zero action stays zero.
        if self.phase == "insert" or (self.stage == "insert" and before >= -0.001):
            mujoco.mj_jacSite(self.model, self.data, self._jac, None, self.tip_id)
            q = self.data.qpos[self.active]
            dq = target - q
            inward = float((self.axis @ self._jac)[self.active] @ dq)
            if inward > cfg.inward_command_limit:
                target = q + dq * (cfg.inward_command_limit / inward)
        self.data.ctrl[self.active] = target
        local_peak = 0.0
        fastest = 0.0
        for _ in range(cfg.substeps):
            mujoco.mj_step(self.model, self.data)
            # mj_step leaves the solved contact wrench and the kinematics at
            # the beginning of the integrated interval. Inspect every physics tick.
            mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_SITE,
                                     self.tip_id, self._velocity, 0)
            fastest = max(fastest, float(self.axis @ self._velocity[3:]))
            depth = self._depth()
            local_peak = max(local_peak, self._check_contact(depth))
            self.hold_steps = self.hold_steps + 1 if self._stable(depth) else 0
            if self.outcome != "running":
                break
        mujoco.mj_forward(self.model, self.data)  # synchronize post-integration site pose
        depth = self._depth()
        if not self._stable(depth):
            self.hold_steps = 0
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_SITE,
                                 self.tip_id, self._velocity, 0)
        fastest = max(fastest, float(self.axis @ self._velocity[3:]))
        self.peak_inward_speed = max(self.peak_inward_speed, fastest)
        if self.phase == "insert":
            self.insert_peak_inward_speed = max(self.insert_peak_inward_speed, fastest)
        cost = self._cost(old_reference)
        reward = (1.5 * (old_cost - cost) - 0.06 - 0.12 * min(cost, 15)
                  - 0.008 * float(action @ action) - 0.02 * local_peak)
        if self.phase == "insert":
            reward += 0.35 * (depth - before) * 1000
        if self.outcome in ("overforce", "jam"):
            reward -= 25
        elif self.hold_steps * self.model.opt.timestep >= cfg.hold_time:
            if self.stage == "insert" and self.phase == "align":
                self.phase = "insert"
                self.hold_steps = 0
                reward += 6
            else:
                self.outcome = "success"
                reward += 18
        if self.phase == "insert":
            self.reference_depth = min(self.depth_goal, self.reference_depth + cfg.feed_speed * self.dt,
                                       max(self.reference_depth, depth + cfg.max_reference_lead))
        if self.outcome == "running" and self.data.time >= self.timeout - 1e-9:
            self.outcome = "timeout"
        terminated = self.outcome in ("success", "overforce", "jam")
        return self._observation(), float(reward), terminated, self.outcome == "timeout", self._info()
