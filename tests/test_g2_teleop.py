import types
import unittest
from unittest.mock import patch

import numpy as np

from galaxis_pico_g2_teleop.hardware.g2_teleop_controller import (
    DEFAULT_CONFIG,
    G2GDKDriver,
    GripperArmInterlock,
    RelativeArmMapper,
    TeleopSafetyError,
    TriggerGripperMapper,
    load_config,
)
from galaxis_pico_g2_teleop.utils.geometry import Pose, quaternion_to_matrix


def pose_object(x=0.0, y=0.0, z=0.0):
    return types.SimpleNamespace(
        position=types.SimpleNamespace(x=x, y=y, z=z),
        orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )


class FakeEndEffectorPose:
    def __init__(self):
        self.life_time = 0.0
        self.group = 0
        self.left_end_effector_pose = pose_object()
        self.right_end_effector_pose = pose_object()


class FakeJointState:
    def __init__(self):
        self.position = 0.0


class FakeJointStates:
    def __init__(self):
        self.group = ""
        self.target_type = ""
        self.states = []
        self.nums = 0


class FakeRobot:
    def __init__(self, mode=5):
        self.sent = []
        self.gripper_sent = []
        self.status = types.SimpleNamespace(
            mode=mode,
            error_code=0,
            error_msg="",
            frame_names=["arm_l_end_link", "arm_r_end_link"],
            frame_poses=[pose_object(0.5, 0.4, 1.0), pose_object(0.5, -0.4, 1.0)],
        )

    def get_motion_control_status(self):
        return self.status

    def get_whole_body_status(self):
        return {
            "left_arm_error": 0,
            "right_arm_error": 0,
            "left_arm_estop": False,
            "right_arm_estop": False,
        }

    def end_effector_pose_control(self, request):
        self.sent.append(request)

    def move_ee_pos(self, request):
        self.gripper_sent.append(request)
        return 0


def fake_gdk(robot):
    return types.SimpleNamespace(
        GDKRes=types.SimpleNamespace(kSuccess=0),
        EndEffectorControlGroup=types.SimpleNamespace(kLeftArm=4, kRightArm=8, kBothArms=12),
        EndEffectorPose=FakeEndEffectorPose,
        JointState=FakeJointState,
        JointStates=FakeJointStates,
        gdk_init=lambda: 0,
        gdk_release=lambda: 0,
        Robot=lambda: robot,
    )


class RelativeMappingTest(unittest.TestCase):
    def test_pico_position_axes_follow_configured_profile(self) -> None:
        config = load_config(DEFAULT_CONFIG)
        mapper = RelativeArmMapper(config)
        identity = np.array([0.0, 0.0, 0.0, 1.0])
        mapper.arm(Pose(np.zeros(3), identity), Pose(np.array([0.5, 0.2, 1.0]), identity))
        target = mapper.update(Pose(np.array([0.0, 0.0, 0.1]), identity), 1.0)
        # The configured PICO source profile maps SDK +z to G2 -x.
        # The profile maps PICO +z to G2 -x.  The final amount is bounded by
        # whichever is smaller: the requested 10 cm and the configured rate.
        expected_x = 0.5 - min(0.1, config.max_linear_speed)
        self.assertTrue(np.allclose(target.position, [expected_x, 0.2, 1.0]))
        self.assertTrue(np.allclose(config.position_matrix @ [1.0, 0.0, 0.0], [0.0, -1.0, 0.0]))
        self.assertTrue(np.allclose(config.position_matrix @ [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]))
        self.assertTrue(np.allclose(config.position_matrix @ [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]))

    def test_pico_rotation_axes_use_the_same_right_handed_matrix(self) -> None:
        config = load_config(DEFAULT_CONFIG)
        mapper = RelativeArmMapper(config)
        identity = np.array([0.0, 0.0, 0.0, 1.0])
        mapper.arm(Pose(np.zeros(3), identity), Pose(np.zeros(3), identity))
        angle = np.deg2rad(5.0)
        expected_axes = (
            np.array([0.0, -1.0, 0.0]),
            np.array([0.0, 0.0, 1.0]),
            np.array([-1.0, 0.0, 0.0]),
        )
        for source_axis, expected_axis in zip(np.eye(3), expected_axes):
            mapper.arm(Pose(np.zeros(3), identity), Pose(np.zeros(3), identity))
            source_rotation = np.r_[source_axis * np.sin(angle / 2.0), np.cos(angle / 2.0)]
            target = mapper.update(Pose(np.zeros(3), source_rotation), 1.0)
            rotation = quaternion_to_matrix(target.orientation)
            axis = np.array(
                [
                    rotation[2, 1] - rotation[1, 2],
                    rotation[0, 2] - rotation[2, 0],
                    rotation[1, 0] - rotation[0, 1],
                ]
            )
            axis /= np.linalg.norm(axis)
            self.assertTrue(np.allclose(axis, expected_axis, atol=1e-6))

    def test_tracking_noise_inside_deadband_does_not_move_target(self) -> None:
        config = load_config(DEFAULT_CONFIG)
        mapper = RelativeArmMapper(config)
        identity = np.array([0.0, 0.0, 0.0, 1.0])
        reference = Pose(np.array([0.5, 0.2, 1.0]), identity)
        mapper.arm(Pose(np.zeros(3), identity), reference)
        target = mapper.update(Pose(np.array([0.003, 0.0, 0.0]), identity), 1.0)
        self.assertTrue(np.allclose(target.position, reference.position))


class GripperMappingTest(unittest.TestCase):
    def test_trigger_maps_open_to_closed_only_when_value_changes(self) -> None:
        mapper = TriggerGripperMapper(load_config(DEFAULT_CONFIG).gripper)
        mapper.prime(0.0)
        self.assertIsNone(mapper.update(0.0))
        self.assertIsNone(mapper.update(0.001))
        self.assertAlmostEqual(mapper.update(1.0), -0.785)
        self.assertIsNone(mapper.update(1.0))

    def test_interlock_waits_for_arm_lifetime_before_gripper_and_resume_delay(self) -> None:
        interlock = GripperArmInterlock(load_config(DEFAULT_CONFIG).gripper)
        interlock.queue(-0.5, None, now=10.0, arm_stream_active=True)
        self.assertTrue(interlock.arm_stream_blocked(10.05))
        self.assertIsNone(interlock.take_ready(10.05))
        self.assertEqual(interlock.take_ready(10.10), (-0.5, None))
        self.assertTrue(interlock.arm_stream_blocked(10.30))
        self.assertFalse(interlock.arm_stream_blocked(10.36))


class GdkDriverTest(unittest.TestCase):
    @patch("galaxis_pico_g2_teleop.hardware.g2_teleop_controller.time.sleep", return_value=None)
    def test_uses_independent_and_dual_arm_groups(self, _sleep) -> None:
        config = load_config(DEFAULT_CONFIG)
        robot = FakeRobot()
        driver = G2GDKDriver(config, fake_gdk(robot))
        driver.open()
        left = Pose(np.array([1.0, 2.0, 3.0]), np.array([0.0, 0.0, 0.0, 1.0]))
        right = Pose(np.array([4.0, 5.0, 6.0]), np.array([0.0, 0.0, 0.0, 1.0]))
        driver.send(left, None)
        driver.send(None, right)
        driver.send(left, right)
        self.assertEqual([request.group for request in robot.sent], [4, 8, 12])
        self.assertEqual(robot.sent[-1].life_time, 0.06)
        self.assertEqual(robot.sent[-1].right_end_effector_pose.position.z, 6.0)
        driver.close()

    @patch("galaxis_pico_g2_teleop.hardware.g2_teleop_controller.time.sleep", return_value=None)
    def test_rejects_unsafe_motion_mode(self, _sleep) -> None:
        config = load_config(DEFAULT_CONFIG)
        driver = G2GDKDriver(config, fake_gdk(FakeRobot(mode=2)))
        with self.assertRaisesRegex(TeleopSafetyError, "motion mode 2"):
            driver.open()

    @patch("galaxis_pico_g2_teleop.hardware.g2_teleop_controller.time.sleep", return_value=None)
    def test_sends_one_omnipicker_joint_per_enabled_side(self, _sleep) -> None:
        config = load_config(DEFAULT_CONFIG)
        robot = FakeRobot()
        driver = G2GDKDriver(config, fake_gdk(robot))
        driver.open()
        driver.send_grippers(0.0, -0.785)
        self.assertEqual(len(robot.gripper_sent), 2)
        self.assertEqual([request.group for request in robot.gripper_sent], ["left_tool", "right_tool"])
        self.assertTrue(all(request.target_type == "omnipicker" for request in robot.gripper_sent))
        self.assertEqual([request.nums for request in robot.gripper_sent], [1, 1])
        self.assertEqual([request.states[0].position for request in robot.gripper_sent], [0.0, -0.785])
        driver.close()

    @patch("galaxis_pico_g2_teleop.hardware.g2_teleop_controller.time.sleep", return_value=None)
    def test_open_grippers_sends_one_open_command_per_side(self, _sleep) -> None:
        config = load_config(DEFAULT_CONFIG)
        robot = FakeRobot()
        driver = G2GDKDriver(config, fake_gdk(robot))
        driver.open()
        driver.open_grippers()
        self.assertEqual([request.states[0].position for request in robot.gripper_sent], [0.0, 0.0])
        driver.close()


if __name__ == "__main__":
    unittest.main()
