from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import yaml

from scripts.pi5_room_nav_params import build


class TestRoomNavParams(unittest.TestCase):
    def test_collision_output_and_unknown_cells(self):
        from ament_index_python.packages import get_package_share_directory

        source = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
        with TemporaryDirectory() as directory:
            target = Path(directory) / "nav.yaml"
            build(source, target, .30, .45)
            params = yaml.safe_load(target.read_text())
        monitor = params["collision_monitor"]["ros__parameters"]
        self.assertEqual(monitor["cmd_vel_out_topic"], "/kenny/drive/cmd_vel")
        self.assertEqual(monitor["polygons"], ["KennyStop"])
        self.assertEqual(monitor["KennyStop"]["action_type"], "stop")
        self.assertEqual(monitor["KennyStop"]["radius"], .45)
        self.assertTrue(monitor["enable_stamped_cmd_vel"])
        self.assertFalse(params["planner_server"]["ros__parameters"]["GridBased"]["allow_unknown"])
        self.assertEqual(params["behavior_server"]["ros__parameters"]["behavior_plugins"], ["wait"])
        navigator = params["bt_navigator"]["ros__parameters"]
        self.assertEqual(navigator["navigators"], ["navigate_to_pose"])
        tree = Path(navigator["default_nav_to_pose_bt_xml"]).read_text()
        self.assertIn("<ComputePathToPose", tree)
        self.assertIn("<FollowPath", tree)
        self.assertNotIn("<Spin ", tree)
        self.assertNotIn("<BackUp ", tree)
        for name in ("global_costmap", "local_costmap"):
            costmap = params[name][name]["ros__parameters"]
            self.assertEqual(costmap["robot_radius"], .30)
            self.assertTrue(costmap["track_unknown_space"])

    def test_radius_outside_body_required(self):
        with self.assertRaises(ValueError):
            build(Path("unused"), Path("unused"), .30, .35)


if __name__ == "__main__":
    unittest.main()
