import csv
import math
import queue
import threading
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from ankle_interfaces.msg import AnkleSensorState, GaitComparison, GaitState, MotorState


SENSOR_FIELDS = [
    'sequence', 'timestamp_us', 'encoder', 'tension', 'tension1', 'tension2',
    'imu1_roll', 'imu1_pitch', 'imu1_yaw', 'imu1_acc_x', 'imu1_acc_y',
    'imu1_acc_z', 'imu1_gyro_x', 'imu1_gyro_y', 'imu1_gyro_z',
    'imu2_roll', 'imu2_pitch', 'imu2_yaw', 'imu2_acc_x', 'imu2_acc_y',
    'imu2_acc_z', 'imu2_gyro_x', 'imu2_gyro_y', 'imu2_gyro_z',
    'imu1_parse_count', 'imu2_parse_count', 'encoder_parse_count',
    'force_parse_count', 'force1_parse_count', 'force2_parse_count', 'usb_fifo_drop_count',
    'usb_submit_ok_count', 'usb_submit_busy_count', 'usb_complete_count',
    'usb_fifo_depth', 'usb_fifo_max_depth',
]
GAIT_FIELDS = [
    'source_sequence', 'source_timestamp_us', 'sample_time_s', 'model_id',
    'phase_time', 'phase_state', 'phase_fused', 'phase_future', 'period_s',
    'confidence', 'correction', 'time_to_next_hs_s', 'hs_candidate',
    'hs_accepted', 'ready', 'valid', 'status',
]
METHODS = ('baseline', 'single_imu', 'dual_encoder', 'dual_imu')
METHOD_FIELDS = ('phase', 'period_s', 'phase_before_hs', 'fit_ms', 'valid', 'status')
COMPARISON_FIELDS = [
    'comparison_sequence', 'source_sequence', 'source_timestamp_us',
    'sample_time_s', 'update_rate_hz', 'model_id', 'input_status',
    'hs_candidate', 'hs_accepted', 'hs_anchor', 'encoder',
    'imu1_gyro_x_rad_s', 'imu1_neg_gyro_x_deg_s',
    *(f'{method}.{field}' for method in METHODS for field in METHOD_FIELDS),
]


def message_value(msg, field):
    parent, separator, child = field.partition('.')
    value = getattr(msg, parent)
    return getattr(value, child) if separator else value


MOTOR_FIELDS = [
    'position', 'velocity', 'torque', 'temperature', 'error_code', 'pattern', 'enabled',
]


class CsvWriter:
    """Buffer rows without blocking ROS callbacks on disk writes."""

    def __init__(self, files):
        self.files = files
        self.pending = queue.Queue(maxsize=8192)
        self.stop = threading.Event()
        self.error = None
        self.dropped = {name: 0 for name in files}
        self.thread = threading.Thread(target=self.write, name='ankle-csv')
        self.thread.start()

    def submit(self, stream, row):
        try:
            self.pending.put_nowait((stream, row))
        except queue.Full:
            self.dropped[stream] += 1

    def write(self):
        try:
            with ExitStack() as stack:
                writers = {}
                handles = []
                for name, (path, columns) in self.files.items():
                    handle = stack.enter_context(
                        open(path, 'x', encoding='utf-8-sig', newline=''))
                    writer = csv.writer(handle)
                    writer.writerow(columns)
                    handle.flush()
                    handles.append(handle)
                    writers[name] = writer

                next_flush = time.monotonic() + 1.0
                while not self.stop.is_set() or not self.pending.empty():
                    try:
                        stream, row = self.pending.get(timeout=0.1)
                    except queue.Empty:
                        pass
                    else:
                        writers[stream].writerow(row)
                    if time.monotonic() >= next_flush:
                        for handle in handles:
                            handle.flush()
                        next_flush = time.monotonic() + 1.0
        except Exception as exc:
            self.error = exc

    def close(self):
        self.stop.set()
        self.thread.join()


class AnkleLogger(Node):
    def __init__(self):
        super().__init__('ankle_data_logger')
        self.declare_parameter('output_csv', '')
        self.declare_parameter('rate_hz', 200.0)
        self.declare_parameter('record_raw', True)
        rate = self.get_parameter('rate_hz').value
        if not math.isfinite(rate) or rate <= 0:
            raise ValueError('rate_hz must be positive')

        path = self.get_parameter('output_csv').value
        if not path:
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            path = str(Path.home() / f'ankle_log_{stamp}.csv')
        path = Path(path).expanduser().resolve()
        self.record_raw = self.get_parameter('record_raw').value
        self.start_ns = time.monotonic_ns()
        self.wall_start_ns = time.time_ns()
        self.groups = [
            ('sensor', SENSOR_FIELDS, AnkleSensorState, '/ankle/sensor_state',
             QoSProfile(depth=512, reliability=ReliabilityPolicy.BEST_EFFORT)),
            ('gait', GAIT_FIELDS, GaitState, '/ankle/gait_state', 100),
            ('comparison', COMPARISON_FIELDS, GaitComparison, '/ankle/gait_comparison', 256),
        ]
        for index in range(1, 4):
            topic = self.declare_parameter(
                f'motor_{index}_topic', f'/ankle/motor_{index}/state').value
            self.groups.append((f'motor{index}', MOTOR_FIELDS, MotorState, topic, 100))
        self.latest = {}
        self.sensor_frames = 0
        self.fused_rows = 0
        self.comparison_rows = 0

        columns = ['record_time_monotonic_s', 'record_time_unix_s', 'record_timestamp_ns']
        for name, fields, msg_type, topic, qos in self.groups:
            columns.extend([f'{name}_age_ms', *(f"{name}_{field.replace('.', '_')}" for field in fields)])
            self.create_subscription(
                msg_type, topic,
                lambda msg, group=name, keys=fields: self.receive(group, keys, msg),
                qos)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self.record_tick, clock=self.steady_clock)
        self.create_timer(5.0, self.report, clock=self.steady_clock)

        comparison_path = path.with_name(f'{path.stem}_gait_comparison.csv')
        files = {
            'fused': (path, columns),
            'comparison': (
                comparison_path, ['receive_time_monotonic_s', 'header_stamp_ns',
                                  *(field.replace('.', '_') for field in COMPARISON_FIELDS)]),
        }
        self.get_logger().info(f'Gait comparison CSV: {comparison_path}')
        if self.record_raw:
            raw_path = path.with_name(f'{path.stem}_raw_stm32.csv')
            files['raw'] = (
                raw_path, ['receive_time_monotonic_s', 'header_stamp_ns',
                           *(f'sensor_{field}' for field in SENSOR_FIELDS)])
            self.get_logger().info(f'Raw STM32 CSV: {raw_path}')
        self.get_logger().info(f'Fused CSV ({rate:g} Hz target): {path}')
        self.csv = CsvWriter(files)

    def receive(self, group, fields, msg):
        now = time.monotonic_ns()
        values = tuple(message_value(msg, field) for field in fields)
        self.latest[group] = (now, values)
        if group == 'comparison':
            self.comparison_rows += 1
            stamp = msg.header.stamp
            self.csv.submit('comparison', ((now - self.start_ns) / 1e9,
                                           stamp.sec * 1_000_000_000 + stamp.nanosec,
                                           *values))
        if group == 'sensor':
            self.sensor_frames += 1
            if self.record_raw:
                stamp = msg.header.stamp
                self.csv.submit('raw', ((now - self.start_ns) / 1e9,
                                        stamp.sec * 1_000_000_000 + stamp.nanosec,
                                        *values))

    def record_tick(self):
        if self.csv.error is not None:
            raise RuntimeError(f'CSV writer failed: {self.csv.error}') from self.csv.error
        now = time.monotonic_ns()
        elapsed = now - self.start_ns
        row = [elapsed / 1e9, (self.wall_start_ns + elapsed) / 1e9, elapsed]
        for name, fields, *_ in self.groups:
            snapshot = self.latest.get(name)
            if snapshot is None:
                row.extend([None] * (len(fields) + 1))
            else:
                received, values = snapshot
                row.extend(((now - received) / 1e6, *values))
        self.csv.submit('fused', row)
        self.fused_rows += 1

    def report(self):
        elapsed_s = (time.monotonic_ns() - self.start_ns) / 1e9
        self.get_logger().info(
            f'Elapsed {elapsed_s:.1f}s | STM32 received={self.sensor_frames} | '
            f'fused ticks={self.fused_rows} | comparison received={self.comparison_rows} | '
            f'writer queue drops={self.csv.dropped}')

    def close(self):
        self.csv.close()
        if self.csv.error is not None:
            self.get_logger().error(str(self.csv.error))
        self.report()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AnkleLogger()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
