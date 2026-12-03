"""Verify horizontal insertion and all six actuators in the neutral test scene."""

from pathlib import Path

import mujoco
import numpy as np


JOINT_ACTUATORS = (
    ("slide_z", "z_target"),
    ("base_pitch", "base_pitch_target"),
    ("shoulder_yaw", "shoulder_target"),
    ("elbow_yaw", "elbow_target"),
    ("wrist_yaw", "wrist_yaw_target"),
    ("tool_roll", "tool_roll_target"),
)
PLANAR_JOINTS = ("shoulder_yaw", "elbow_yaw", "wrist_yaw")
PLANAR_SERVOS = ("shoulder_target", "elbow_target", "wrist_yaw_target")


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def reset_home(model, data):
    mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
    mujoco.mj_forward(model, data)


def direction(data, site):
    return data.site(site).xmat.reshape(3, 3)[:, 2]


def verify_joint_layout(model):
    require((model.nq, model.nv, model.nu) == (6, 6, 6), "Expected six scalar controlled joints")
    for index, (joint_name, actuator_name) in enumerate(JOINT_ACTUATORS):
        joint = model.joint(joint_name)
        servo = model.actuator(actuator_name)
        kind = mujoco.mjtJoint.mjJNT_SLIDE if index == 0 else mujoco.mjtJoint.mjJNT_HINGE
        require(joint.id == index and joint.type.item() == kind, f"Unexpected joint {joint_name}")
        require(model.actuator_trnid[servo.id, 0] == joint.id, f"Wrong actuator for {joint_name}")


def verify_actuators(model, data):
    for index, (joint_name, actuator_name) in enumerate(JOINT_ACTUATORS):
        reset_home(model, data)
        joint = model.joint(joint_name)
        servo = model.actuator(actuator_name)
        qpos_index = joint.qposadr.item()
        orientation = data.site("peg_tip").xmat.copy()
        tip_before = data.site("peg_tip").xpos.copy()
        command = 0.012 if index == 0 else 0.04
        data.ctrl[servo.id] = command
        for _ in range(700):
            mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)
        require(abs(data.qpos[qpos_index] - command) < 0.005, f"{joint_name} failed to track")
        require(np.max(np.abs(np.delete(data.qpos, qpos_index))) < 0.008,
                f"Other axes drifted while moving {joint_name}")
        if index == 0:
            require(abs(data.site("peg_tip").xpos[2] - tip_before[2] - command) < 0.005,
                    "slide_z must move the peg vertically")
        else:
            require(np.linalg.norm(data.site("peg_tip").xmat - orientation) > 0.025,
                    f"{joint_name} did not change tool orientation")
        if joint_name == "tool_roll":
            require(np.linalg.norm(data.site("peg_tip").xpos - tip_before) < 0.001,
                    "tool_roll must rotate around the centerline of the pin")


def pose_error(data, axis):
    displacement = data.site("peg_tip").xpos - data.site("hole_entry").xpos
    depth = float(displacement @ axis)
    lateral = float(np.linalg.norm(displacement - depth * axis))
    axial_alignment = float(direction(data, "peg_tip") @ axis)
    return depth, lateral, axial_alignment


class PlanarMotion:
    """Solve the two parallel arm hinges and counter-rotate the wrist."""

    def __init__(self, model, data):
        joints = [model.joint(name) for name in PLANAR_JOINTS]
        anchors = data.xanchor[[joint.id for joint in joints], :2]
        self.shoulder, self.elbow, self.wrist = anchors.copy()
        shoulder_to_elbow = self.elbow - self.shoulder
        elbow_to_wrist = self.wrist - self.elbow
        self.link_1 = np.linalg.norm(shoulder_to_elbow)
        self.link_2 = np.linalg.norm(elbow_to_wrist)
        self.angle_1 = np.arctan2(shoulder_to_elbow[1], shoulder_to_elbow[0])
        link_2_angle = np.arctan2(elbow_to_wrist[1], elbow_to_wrist[0])
        self.angle_2 = link_2_angle - self.angle_1
        self.elbow_sign = np.sign(np.sin(self.angle_2))
        np.testing.assert_allclose(
            data.xaxis[[joint.id for joint in joints]], np.tile([0, 0, 1], (3, 1)), atol=1e-6
        )
        self.servo_ids = [model.actuator(name).id for name in PLANAR_SERVOS]
        self.bounds = model.actuator_ctrlrange[self.servo_ids].copy()

    def command(self, displacement):
        dx, dy = self.wrist + displacement - self.shoulder
        elbow_cosine = (dx * dx + dy * dy - self.link_1**2 - self.link_2**2) / (
            2 * self.link_1 * self.link_2
        )
        require(abs(elbow_cosine) <= 1 + 1e-8, "Insertion waypoint is outside planar reach")
        relative_elbow = self.elbow_sign * np.arccos(np.clip(elbow_cosine, -1.0, 1.0))
        relative_shoulder = np.arctan2(dy, dx) - np.arctan2(
            self.link_2 * np.sin(relative_elbow), self.link_1 + self.link_2 * np.cos(relative_elbow)
        )
        angles = np.array([relative_shoulder - self.angle_1, relative_elbow - self.angle_2])
        angles = (angles + np.pi) % (2 * np.pi) - np.pi
        full_command = np.r_[angles, -angles.sum()]
        require(np.all(full_command >= self.bounds[:, 0]) and np.all(full_command <= self.bounds[:, 1]),
                "Insertion waypoint is outside the servo range")
        return full_command

    def follow(self, model, data, start, finish):
        contacts = set()
        path = np.linspace(start, finish, 1000)
        commands = [self.command(displacement) for displacement in path]
        commands.extend([commands[-1]] * 500)
        for command in commands:
            data.ctrl[self.servo_ids] = command
            mujoco.mj_step(model, data)
            for contact in data.contact:
                one, two = model.geom(contact.geom1).name, model.geom(contact.geom2).name
                contacts.add(frozenset((one, two)))
        mujoco.mj_forward(model, data)
        return contacts


def peg_wall_contact(contacts):
    return any("test_pin" in pair and any(name.startswith("hole_wall_") for name in pair)
               for pair in contacts)


def verify_insertion(model, data):
    reset_home(model, data)
    require(np.allclose(data.qpos, 0) and np.allclose(data.ctrl, 0), "Unexpected home coordinates")
    require(data.ncon == 0, "Home contacts the fixture")
    axis = direction(data, "hole_entry").copy()
    require(np.allclose(axis, (-1, 0, 0), atol=1e-6), "Insertion must point horizontally along -X")
    clearance_depth, lateral, alignment = pose_error(data, axis)
    require(clearance_depth < 0 and lateral < 1e-5 and alignment > 0.999999,
            "Home must have a clear, coaxial approach to the hole")

    roll_axis = data.xaxis[model.joint("tool_roll").id]
    roll_origin = data.xanchor[model.joint("tool_roll").id]
    require(abs(roll_axis @ axis) > 0.999999, "Tool-roll axis must be horizontal and parallel to the hole")
    for name in ("neutral_output_shaft", "pin_mount", "pin_carrier_flange", "test_pin"):
        geometry = data.geom(name)
        geom_axis = geometry.xmat.reshape(3, 3)[:, 2]
        require(abs(geom_axis @ axis) > 0.999999
                and np.linalg.norm(np.cross(geometry.xpos - roll_origin, axis)) < 1e-5,
                f"{name} is not coaxial with the tool-roll shaft")
    tip_error = data.site("peg_tip").xpos - roll_origin
    require(np.linalg.norm(np.cross(tip_error, axis)) < 1e-5, "Tip site is off the pin centerline")

    zero_delta = np.zeros(2)
    hole_entry = data.site("hole_entry").xpos
    target = data.site("hole_target").xpos - hole_entry
    target_depth = float(target @ axis)
    require(abs(target_depth - 0.022) < 1e-5 and np.linalg.norm(target - target_depth * axis) < 1e-5,
            "Expected a 22 mm horizontal fixture target")

    jacobian = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacobian, None, model.site("peg_tip").id)
    require(np.linalg.matrix_rank(jacobian) == 3, "Singular position Jacobian at home")

    motion = PlanarMotion(model, data)
    target_delta = (target_depth - clearance_depth) * axis[:2]
    contacts = motion.follow(model, data, zero_delta, target_delta)
    depth, lateral, alignment = pose_error(data, axis)
    require(abs(depth - target_depth) < 0.001 and lateral < 0.001 and alignment > 0.999,
            f"Aligned path failed: depth {depth:.6f} m, lateral error {lateral:.6f} m, alignment {alignment:.6f}")
    require(not peg_wall_contact(contacts) and data.ncon == 0, "Aligned pin contacted the fixture")
    slide = model.joint("slide_z").qposadr.item()
    require(abs(data.qpos[slide]) < 5e-4, "Horizontal insertion unexpectedly used the Z slide")
    contacts = motion.follow(model, data, target_delta, zero_delta)
    retracted_depth, lateral, _ = pose_error(data, axis)
    require(abs(retracted_depth - clearance_depth) < 0.001 and lateral < 0.001,
            "Test pin failed to retract")
    require(not peg_wall_contact(contacts), "Aligned retraction contacted the fixture")

    reset_home(model, data)
    offset = np.array([0.0, 0.006])
    motion.follow(model, data, zero_delta, offset)
    contacts = motion.follow(model, data, offset, target_delta + offset)
    require(peg_wall_contact(contacts), "Offset test did not contact the physical hole wall")
    return depth


def main():
    scene = Path(__file__).resolve().with_name("scene.xml")
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    verify_joint_layout(model)
    verify_actuators(model, data)
    depth = verify_insertion(model, data)
    print(f"MuJoCo {mujoco.__version__}: {model.nq} joints, {model.nu} actuators, {model.nmesh} meshes")
    print("PASS: all axes moved, the horizontal pin follows the tool-roll centerline.")
    print(f"PASS: inserted horizontally by {depth * 1000:.2f} mm, retracted, and detected offset wall contact.")


if __name__ == "__main__":
    main()
