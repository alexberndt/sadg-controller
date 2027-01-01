"""Send lost start poses again (workaround outside the authors' files).

The controller publishes each start pose once, at once after creating the publisher. The agent's subscription is volatile, so
an agent that is not yet connected at this moment never gets it and drives from (0, 0). This helper keeps the published poses and
repeats them for the agents that are not seen at their start.
"""
import time

from geometry_msgs.msg import Pose
from rclpy.qos import QoSDurabilityPolicy, QoSProfile


class StartPoses:
    def __init__(self, node, count, placed):
        self.placed, self.sent, self.resent, self.next = placed, {}, set(), 0.0
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pubs = [node.create_publisher(Pose, f"/agent{i}/initial", latched) for i in range(count)]
        self.subs = [node.create_subscription(Pose, f"/agent{i}/initial", self.store(i), latched) for i in range(count)]

    def store(self, i):
        def callback(msg):
            if i not in self.sent:
                self.sent[i] = (time.time(), msg)
        return callback

    def check(self):
        """Call it often: 0.5 s after the controller's message, repeat it to agents that are not at their start."""
        now = time.time()
        if now < self.next:
            return
        self.next = now + 0.2
        for i, (since, msg) in self.sent.items():
            if i not in self.placed and now - since > 0.5:
                self.pubs[i].publish(msg)
                self.resent.add(i)
