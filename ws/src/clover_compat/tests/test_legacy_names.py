"""Compatibility checks for graph names and the historical service module."""

import unittest
from unittest.mock import patch

import rospy


class LegacyNameTests(unittest.TestCase):
    def test_camera_imports_and_projection(self):
        from cv_bridge import CvBridge
        from image_geometry import PinholeCameraModel
        from sensor_msgs.msg import CameraInfo, Image

        data = Image(width=2, height=1, encoding="mono8", step=2, data=bytes([7, 91]))
        self.assertEqual(CvBridge().imgmsg_to_cv2(data, "mono8").tolist(), [[7, 91]])
        info = CameraInfo(width=320, height=200, distortion_model="plumb_bob")
        info.d = [0.0] * 5
        info.k = [200.0, 0.0, 160.0, 0.0, 200.0, 100.0, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [200.0, 0.0, 160.0, 0.0, 0.0, 200.0, 100.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        model = PinholeCameraModel()
        model.fromCameraInfo(info)
        x, y, z = model.projectPixelTo3dRay(model.rectifyPoint((180.0, 100.0)))
        self.assertAlmostEqual(x / z, 0.1, places=5)
        self.assertAlmostEqual(y / z, 0.0, places=5)

    def test_private_names_follow_current_node(self):
        with patch.object(rospy.RUNTIME, "ensure_node") as current:
            for prefix in ("/image_test", "/demo/image_test_2345"):
                current.return_value.get_fully_qualified_name.return_value = prefix
                for resolve in (rospy._normalize_topic, rospy._normalize_service):
                    self.assertEqual(resolve("~output"), prefix + "/output")
                    self.assertEqual(resolve("~/preview/output"), prefix + "/preview/output")
                    self.assertEqual(resolve("~"), prefix)
                self.assertEqual(rospy._normalize_topic("~mavlink/from"), prefix + "/mavlink/from")

    def test_public_names_keep_existing_mapping(self):
        with patch.object(rospy.RUNTIME, "ensure_node") as current:
            self.assertEqual(rospy._normalize_service("/get_telemetry"), "/get_telemetry")
            self.assertEqual(rospy._normalize_service("led/set_effect"), "/led/set_effect")
            self.assertEqual(rospy._normalize_topic("/main_camera/image_raw"), "/main_camera/image_raw")
            self.assertEqual(rospy._normalize_topic("mavlink/from"), "/uas1/mavlink_source")
            current.assert_not_called()

    def test_legacy_service_identity(self):
        from clever import srv as historical
        from clover import srv as current

        self.assertIn("GetTelemetry", historical.__all__)
        self.assertIn("SetLEDEffect", historical.__all__)
        self.assertEqual(set(historical.__all__), set(current.__all__))
        for name in current.__all__:
            with self.subTest(service=name):
                self.assertIs(getattr(historical, name), getattr(current, name))
