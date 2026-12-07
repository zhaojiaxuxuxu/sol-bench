import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from ankle_interfaces.msg import AnkleSensorState, GaitComparison, MotorState


class AnkleViewer(Node):
    def __init__(self, plt):
        super().__init__('ankle_data_viewer')
        self.plt = plt
        self.start = time.monotonic()
        self.times = deque(maxlen=200)
        self.methods = ('baseline', 'single_imu', 'dual_encoder', 'dual_imu')
        self.labels = ['Baseline', 'Single IMU X', 'Dual encoder', 'Dual IMU X',
                       'Encoder', 'Motor 1', 'Motor 2', 'Motor 3']
        self.latest = [float('nan')] * len(self.labels)
        self.history = [deque(maxlen=self.times.maxlen) for _ in self.labels]
        self.create_subscription(
            GaitComparison, '/ankle/gait_comparison', self.on_gait, qos_profile_sensor_data)
        self.create_subscription(
            AnkleSensorState, '/ankle/sensor_state',
            lambda msg: self.set_value(4, msg.encoder), qos_profile_sensor_data)
        for index in range(1, 4):
            topic = self.declare_parameter(
                f'motor_{index}_topic', f'/ankle/motor_{index}/state').value
            self.create_subscription(
                MotorState, topic, lambda msg, i=index: self.set_value(i + 4, msg.position),
                qos_profile_sensor_data)

        plt.ion()
        self.fig, self.axes = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
        self.lines = []
        for label, axis in zip(self.labels, [self.axes[0]] * 4 + [self.axes[1]] + [self.axes[2]] * 3):
            line, = axis.plot([], [], label=label)
            self.lines.append(line)
        for axis, label in zip(self.axes, ['Gait phase', 'Encoder', 'Motor position']):
            axis.set_ylabel(label)
            axis.grid(True)
        self.axes[0].set_ylim(0, 1)
        self.axes[2].set_xlabel('Viewer time (s)')
        self.axes[0].legend(loc='upper right', ncol=2)
        self.axes[2].legend(loc='upper right')
        self.fig.show()
        self.create_timer(0.05, self.draw)

    def on_gait(self, msg):
        for index, method in enumerate(self.methods):
            result = getattr(msg, method)
            self.set_value(index, result.phase if result.valid else float('nan'))

    def set_value(self, index, value):
        self.latest[index] = value

    def draw(self):
        if not self.plt.fignum_exists(self.fig.number):
            return
        self.times.append(time.monotonic() - self.start)
        times = list(self.times)
        for line, history, value in zip(self.lines, self.history, self.latest):
            history.append(value)
            line.set_data(times, list(history))
        for index, axis in enumerate(self.axes):
            axis.relim()
            axis.autoscale_view(scaley=index != 0)
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()


def main(args=None):
    import matplotlib.pyplot as plt

    rclpy.init(args=args)
    node = None
    try:
        node = AnkleViewer(plt)
        while rclpy.ok() and plt.fignum_exists(node.fig.number):
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        plt.close('all')
        rclpy.try_shutdown()
