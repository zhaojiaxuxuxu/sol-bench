"""Read-only acquisition and setup before the control process starts."""
import configparser
import math
import os
import socket
import struct
import time
import tkinter as tk
from dataclasses import fields
from pathlib import Path
from tempfile import NamedTemporaryFile
from tkinter import ttk

from .model import Rig


def observe(root, path):
    import rclpy
    from ankle_interfaces.msg import AnkleSensorState
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    ini = configparser.ConfigParser(interpolation=None)
    ini.read(path, encoding='utf-8-sig')
    if not ini.has_section('sol'):
        ini.add_section('sol')
    frame = ttk.Frame(root, padding=12)
    frame.pack(fill='both', expand=True)
    root.title('SOL · 实时观察与配置')
    readings = tk.StringVar(value='等待实测反馈')
    status = tk.StringVar()
    ttk.Label(frame, textvariable=readings, font=('', 13)).grid(row=0, columnspan=4, sticky='w')
    labels = ('ROS 速度通道', '电机 CAN ID', 'CAN 接口', '主机 CAN ID', '拉力字段',
              '空载原始值', '牛顿 / 原始单位', '收绳方向', '角度下限 (°)', '角度上限 (°)',
              '拉力上限 (N)', '速度上限 (rad/s)', '反馈超时 (ms)', '基线容差 (N)')
    values = {}
    for i, (field, label) in enumerate(zip(fields(Rig), labels)):
        key = field.name
        var = tk.StringVar(value=ini['sol'].get(key, ''))
        row, col = 1 + i % 7, 2 * (i // 7)
        ttk.Label(frame, text=label).grid(row=row, column=col, sticky='w', padx=4)
        ttk.Entry(frame, textvariable=var, width=14).grid(row=row, column=col+1, pady=3)
        values[key] = var

    samples = {}
    counters = {}
    def sensor(msg):
        for i in (1, 2):
            count = getattr(msg, f'force{i}_parse_count')
            if i in counters and count != counters[i]:
                samples[i] = (time.monotonic(), getattr(msg, f'tension{i}'))
            counters[i] = count

    rclpy.init(args=[])
    node = rclpy.create_node('sol_bench_observer')
    node.create_subscription(AnkleSensorState, '/ankle/sensor_state', sensor,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    sock = None
    selection = None
    retry = 0.
    can_status = ''
    accepted = None

    def tick():
        nonlocal sock, selection, retry, can_status
        rclpy.spin_once(node, timeout_sec=0.)
        now = time.monotonic()
        selected = tuple(values[k].get().strip() for k in ('can_interface','motor_id','master_id'))
        if selected != selection:
            if sock:
                sock.close()
            sock, selection, retry = None, selected, 0.
            samples.pop('angle', None)
        if sock is None and now >= retry:
            retry = now + 1
            try:
                interface, motor, master = selected
                motor, master = int(motor), int(master)
                if not interface or not 1 <= motor <= 255 or not 0 <= master <= 255:
                    raise ValueError
                sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                struct.pack('=II', 0x82000000 | motor << 8 | master, 0xFF00FFFF))
                sock.setblocking(False)
                sock.bind((interface,))
                can_status = '等待 CAN 回帧'
            except (OSError, ValueError) as exc:
                if sock:
                    sock.close()
                sock = None
                can_status = str(exc) or '请填写 CAN 接口和 ID'
        if sock:
            try:
                for _ in range(256):
                    packet = sock.recv(16)
                    if len(packet)==16 and packet[4]==8:
                        pos = struct.unpack_from('>H', packet, 8)[0]
                        samples['angle'] = (now, (pos / 32767. - 1) * 720.)
                samples.pop('angle', None)
            except BlockingIOError:
                pass
            except OSError as exc:
                sock.close()
                sock = None
                samples.pop('angle', None)
                can_status = str(exc)
        def show(key, fallback):
            stamp, value = samples.get(key, (-math.inf, math.nan))
            return f'{value:.3f}' if now-stamp < .5 and math.isfinite(value) else fallback
        readings.set(f"电机绝对角度 (°)   {show('angle', can_status)}\n"
                     f"tension1 原始值   {show(1, '等待更新')}     tension2 原始值   {show(2, '等待更新')}")
        root.after(50, tick)

    def save():
        nonlocal accepted
        temp = None
        try:
            for key, var in values.items():
                ini['sol'][key] = var.get().strip()
            path.parent.mkdir(parents=True, exist_ok=True)
            with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as f:
                temp = Path(f.name)
                ini.write(f)
                f.flush()
                os.fsync(f.fileno())
            rig = Rig.read(temp)
            os.replace(temp, path)
            accepted = rig
            root.quit()
        except (ValueError, OSError, KeyError) as exc:
            status.set(str(exc))
        finally:
            if temp is not None:
                temp.unlink(missing_ok=True)

    ttk.Button(frame, text='保存配置并进入调试', command=save).grid(row=8, columnspan=4, pady=8)
    ttk.Label(frame, textvariable=status).grid(row=9, columnspan=4)
    root.protocol('WM_DELETE_WINDOW', root.quit)
    try:
        tick()
        root.mainloop()
    finally:
        if sock:
            sock.close()
        node.destroy_node()
        rclpy.shutdown()
        frame.destroy()
    return accepted
