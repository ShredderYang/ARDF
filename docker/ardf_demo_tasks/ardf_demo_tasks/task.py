"""Synthetic chain first -> second -> third -> fourth -> fifth -> end.

The application nodes that ARDF manages are not in the upstream repository, only
their names are (controller/yaml).  These stand-ins follow the reporting protocol
of master_local: virtual node i publishes its execution time on et<i>, and the
receiver of edge (u, v) publishes size and transfer time on from_<u>_to_<v>.
Execution is a busy loop of WORK_MS[i] / ARDF_SPEED milliseconds; ARDF_SPEED is
set to a larger value for the processes started by master_edge.
"""
import os
import time

from controller_api.msg import MsgTrans
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String

WORK_MS = [2.0, 40.0, 60.0, 30.0, 50.0, 2.0]
PAYLOAD_BYTES = int(os.environ.get('ARDF_PAYLOAD', '20000'))
PERIOD_S = float(os.environ.get('ARDF_PERIOD', '0.5'))


class Task(Node):

    def __init__(self, name, idx):
        super().__init__(name)
        self.idx = idx
        self.host = os.environ.get('ARDF_HOST', 'local')
        self.speed = float(os.environ.get('ARDF_SPEED', '1.0'))
        self.et_pub = self.create_publisher(Float64, f'et{idx}', 10)
        if idx < len(WORK_MS) - 1:
            self.out = self.create_publisher(String, f'chain_{idx}', 10)
        if idx == 0:
            self.create_timer(PERIOD_S, self.source)
        else:
            self.ct_pub = self.create_publisher(
                MsgTrans, f'from_{idx - 1}_to_{idx}', 10)
            self.create_subscription(
                String, f'chain_{idx - 1}', self.receive, 10)

    def work(self):
        begin = time.monotonic()
        while time.monotonic() - begin < WORK_MS[self.idx] / 1000 / self.speed:
            pass
        self.et_pub.publish(Float64(data=time.monotonic() - begin))

    def send(self, origin, hosts):
        header = f'{time.time()!r};{origin!r};{hosts}{self.host[0]};'
        self.out.publish(String(data=header.ljust(PAYLOAD_BYTES, 'x')))

    def source(self):
        origin = time.time()
        self.work()
        self.send(origin, '')

    def receive(self, msg):
        now = time.time()
        sent, origin, hosts, _ = msg.data.split(';', 3)
        self.ct_pub.publish(
            MsgTrans(size=len(msg.data), time=now - float(sent)))
        self.work()
        if self.idx < len(WORK_MS) - 1:
            self.send(float(origin), hosts)
        else:
            total = time.time() - float(origin)
            self.get_logger().info(
                f'RESPONSE hosts={hosts}{self.host[0]} ms={total * 1000:.1f}')


def run(name, idx):
    rclpy.init()
    node = Task(name, idx)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()


def first():
    run('first', 0)


def second():
    run('second', 1)


def third():
    run('third', 2)


def fourth():
    run('fourth', 3)


def fifth():
    run('fifth', 4)


def end():
    run('end', 5)
