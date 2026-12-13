"""加载工位 ROS 环境后用 unittest 运行；不需要连接设备。"""
import threading
import unittest
from types import SimpleNamespace

from sensor_msgs.msg import Image, JointState
from ros_operator import RosOperator


class CollectionSyncTest(unittest.TestCase):
    def setUp(self):
        # 绕过节点创建，复用录制器的真实入队、时间匹配和出队路径。
        self.op = RosOperator.__new__(RosOperator)
        self.op.args = SimpleNamespace(frame_rate=30)
        self.op.mode = "collection"
        self.op.collection_ready = threading.Condition()
        self.op.collection_streams = {
            "img_front": ("front_image_queue", Image),
            "img_right": ("right_image_queue", Image),
            "leader_arm_right": ("leader_right_arm_queue", JointState),
        }
        self.op.bridge = SimpleNamespace(imgmsg_to_cv2=lambda msg, enc: msg)
        self.op.reset()

    def send(self, name, sec, ns=0):
        queue, cls = self.op.collection_streams[name]
        msg = cls()
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = ns
        self.op._make_queue_callback(queue)(msg)

    def test_idle_leader_does_not_restart_wait_for_backlog(self):
        from unittest.mock import patch
        self.op.args.frame_rate = 60
        with patch("ros_operator.time.monotonic", return_value=1.0):
            for i in range(8):
                for stream in ("img_front", "img_right"):
                    self.send(stream, 1, i * 16_666_667)
            self.assertFalse(self.op.get_collection_frame()[0])
        with patch("ros_operator.time.monotonic", return_value=1.021):
            for i in range(8):
                self.assertTrue(self.op.get_collection_frame()[0])
                self.assertEqual(self.op.last_collection_ns["img_front"], 10**9 + i*16_666_667)
                self.assertEqual(self.op.collection_errors, {"leader_arm_right": "missing"})

    def test_late_wrist_wakes_consumer(self):
        self.send("img_front", 1)
        self.send("leader_arm_right", 1)
        self.assertIn("missing=img_right", self.op.get_collection_frame()[1])
        wrist = threading.Timer(.02, self.send, args=("img_right", 1, 5000000))
        wrist.start()
        try:
            self.assertTrue(self.op.get_collection_frame(timeout=.5)[0])
            self.assertFalse(self.op.get_collection_frame()[0])
        finally:
            wrist.join()

    def test_resume_drops_obsolete_frames(self):
        self.send("img_front", 1)
        self.send("img_right", 2)
        self.send("leader_arm_right", 2)
        self.assertFalse(self.op.get_collection_frame()[0])
        self.send("img_front", 2)
        ok, frame = self.op.get_collection_frame()
        self.assertTrue(ok)
        self.assertEqual(frame[0].header.stamp.sec, 2)
        self.assertEqual(frame[2].header.stamp.sec, 2)


if __name__ == "__main__":
    unittest.main()
