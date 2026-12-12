"""检查 mode 0 不会随定时器反复刷新同一组 CAN 时间。"""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "piper_ws/src/piper/scripts"))
from piper_start_leader_follower_node import PiperNode
from piper_x import PiperX


class SnapshotTest(unittest.TestCase):
    def test_source_time_and_duplicate(self):
        arm = PiperX.__new__(PiperX)
        arm.max_age, arm.max_skew, arm.snapshot_ns = .15, .05, {}
        groups = arm.leader_groups
        arm._group_stamps = lambda _: (10.002, 10., 10.001)
        with patch("piper_x.time.time", return_value=10.010):
            self.assertEqual(arm._snapshot(groups, lambda: SimpleNamespace(msg=[0.] * 6)), [0.] * 6)
        node = SimpleNamespace(mode=0, arm=arm, published_ns={})
        node._joint_state = lambda: SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace()))
        publisher = Mock()
        for _ in range(2):
            PiperNode._publish_snapshot(node, publisher, groups)
        publisher.publish.assert_called_once()
        stamp = publisher.publish.call_args.args[0].header.stamp
        self.assertEqual((stamp.sec, stamp.nanosec), (10, 0))
