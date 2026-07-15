import unittest

from galaxis_pico_g2_teleop.common.pico_client import PicoClient


class FakeSdk:
    def __init__(self) -> None:
        self.initialized = False
        self.closed = False

    def init(self):
        self.initialized = True

    def close(self):
        self.closed = True

    def get_time_stamp_ns(self): return 123
    def get_headset_pose(self): return [0, 1, 2, 0, 0, 0, 1]
    def get_left_controller_pose(self): return [1, 2, 3, 0, 0, 0, 1]
    def get_right_controller_pose(self): return [4, 5, 6, 0, 0, 0, 1]
    def get_left_grip(self): return 0.9
    def get_right_grip(self): return 0.8
    def get_left_trigger(self): return 0.7
    def get_right_trigger(self): return 0.6
    def get_left_axis(self): return [0.1, -0.1]
    def get_right_axis(self): return [0.2, -0.2]
    def get_A_button(self): return True
    def get_B_button(self): return False
    def get_X_button(self): return True
    def get_Y_button(self): return False
    def get_left_menu_button(self): return False
    def get_right_menu_button(self): return False
    def get_left_axis_click(self): return False
    def get_right_axis_click(self): return True


class PicoClientTest(unittest.TestCase):
    def test_reads_pico_sdk_snapshot_and_closes_once(self) -> None:
        sdk = FakeSdk()
        client = PicoClient(sdk)
        frame = client.read_frame()
        self.assertTrue(sdk.initialized)
        self.assertEqual(frame.timestamp_ns, 123)
        self.assertEqual(frame.left_controller_pose.tolist(), [1, 2, 3, 0, 0, 0, 1])
        self.assertAlmostEqual(frame.right_grip, 0.8)
        self.assertTrue(frame.buttons["A"])
        client.close()
        client.close()
        self.assertTrue(sdk.closed)


if __name__ == "__main__":
    unittest.main()
