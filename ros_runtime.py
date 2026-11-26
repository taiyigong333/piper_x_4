"""ROS 2 进程中需要在键盘线程之外执行的订阅和服务。"""

import threading
import time

from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor


class WallRate:
    def __init__(self, hz):
        if hz <= 0:
            raise ValueError("频率必须大于零")
        self.period = 1.0 / hz
        self.next_tick = time.monotonic() + self.period

    def sleep(self):
        # 保持采集周期，并在处理超时后重新计时，避免连续补跑。
        now = time.monotonic()
        time.sleep(max(0.0, self.next_tick - now))
        self.next_tick = max(now, self.next_tick) + self.period


class BackgroundExecutor:
    def __init__(self, node):
        self.executor = SingleThreadedExecutor(context=node.context)
        self.executor.add_node(node)
        self.thread = threading.Thread(target=self._spin, name="ros-subscriptions")
        self.thread.start()

    def _spin(self):
        try:
            self.executor.spin()
        except ExternalShutdownException:
            pass

    def close(self):
        self.executor.shutdown()
        self.thread.join()
