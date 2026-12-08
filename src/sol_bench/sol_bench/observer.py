"""Read-only acquisition and setup before the control process starts."""
from collections import deque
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


CAN_FRAME = struct.Struct('=IB3x8s')
MECH_POS = bytes.fromhex('19 70 00 00 00 00 00 00')


def angle_degrees(packet):
    if len(packet) != CAN_FRAME.size:
        return None
    ident, size, data = CAN_FRAME.unpack(packet)
    if size != 8:
        return None
    kind = (ident >> 24) & 0x1f
    if kind == 0x11 and data[:2] == MECH_POS[:2]:
        radians = struct.unpack_from('<f', data, 4)[0]
        return math.degrees(radians) if math.isfinite(radians) else None
    if kind == 2:
        position = struct.unpack_from('>H', data)[0]
        return (position / 32767. - 1) * 720.
    return None


def observe(root, path, start_debug=False):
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

    debug = ttk.Frame(root, padding=12)
    ttk.Label(debug, text='未标定 · 角度与拉力原始值', font=('', 14)).pack(anchor='w')
    ttk.Label(debug, textvariable=readings).pack(anchor='w')
    chart = tk.Canvas(debug, width=640, height=300, background='white')
    chart.pack(fill='both', expand=True)
    history = deque(maxlen=200)
    channels = (('angle', '电机角度 (°)'), (1, 'tension1 原始值'), (2, 'tension2 原始值'))

    def show_debug():
        frame.pack_forget()
        root.title('SOL 电机调试 · 实时数据')
        debug.pack(fill='both', expand=True)

    def configure():
        debug.pack_forget()
        root.title('SOL · 实时观察与配置')
        frame.pack(fill='both', expand=True)

    ttk.Button(debug, text='现场配置与电机控制', command=configure).pack(anchor='w')

    def draw_history(now):
        width, height = chart.winfo_width(), chart.winfo_height()
        chart.delete('all')
        for i, (key, label) in enumerate(channels):
            top, bottom = i * height / 3, (i + 1) * height / 3 - 5
            series = [(stamp, row[key]) for stamp, row in history if key in row]
            chart.create_text(4, top+2, text=label, anchor='nw')
            if not series:
                continue
            low = min(v for _, v in series)
            high = max(v for _, v in series)
            chart.create_text(width-4, top+2, text=f'{low:.3f} ～ {high:.3f}', anchor='ne')
            points = []
            for stamp, row in history:
                if key not in row:
                    if len(points) >= 4:
                        chart.create_line(*points, fill='#167874')
                    points = []
                    continue
                fraction = (row[key]-low)/(high-low) if high > low else .5
                points.extend((width * (1 + (stamp-now)/10),
                               bottom - fraction * max(1, bottom-top-23)))
            if len(points) >= 4:
                chart.create_line(*points, fill='#167874')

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
    next_query = 0.
    query = None
    timer = None
    can_status = ''
    accepted = None

    def tick():
        nonlocal sock, selection, retry, can_status, next_query, query, timer
        rclpy.spin_once(node, timeout_sec=0.)
        now = time.monotonic()
        selected = tuple(values[k].get().strip() for k in ('can_interface','motor_id','master_id'))
        if selected != selection:
            if sock:
                sock.close()
            sock, selection, retry = None, selected, 0.
            samples.pop('angle', None)
            history.clear()
        if sock is None and now >= retry:
            retry = now + 1
            try:
                interface, motor, master = selected
                motor, master = int(motor), int(master)
                if not interface or not 1 <= motor <= 255 or not 0 <= master <= 255:
                    raise ValueError
                sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                address = motor << 8 | master
                filters = (struct.pack('=II', 0x82000000 | address, 0xdf00ffff)
                           + struct.pack('=II', 0x91000000 | address, 0xdfffffff))
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
                sock.setblocking(False)
                sock.bind((interface,))
                query = CAN_FRAME.pack(0x91000000 | master << 8 | motor, 8, MECH_POS)
                next_query = now
                can_status = '等待电机位置回复'
            except (OSError, ValueError) as exc:
                if sock:
                    sock.close()
                sock = None
                can_status = str(exc) or '请填写 CAN 接口和 ID'
        if sock:
            try:
                if now >= next_query:
                    next_query = now + .2
                    sock.send(query)
                for _ in range(256):
                    angle = angle_degrees(sock.recv(CAN_FRAME.size))
                    if angle is not None:
                        samples['angle'] = (now, angle)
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
        history.append((now, {k: v for k, (stamp, v) in samples.items()
                              if now-stamp < .5 and math.isfinite(v)}))
        if debug.winfo_ismapped():
            draw_history(now)
        timer = root.after(50, tick)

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
    ttk.Button(frame, text='直接进入实时调试（无需标定）', command=show_debug).grid(row=10, columnspan=4)
    if start_debug:
        show_debug()
    root.protocol('WM_DELETE_WINDOW', root.quit)
    try:
        tick()
        root.mainloop()
    finally:
        if timer is not None:
            root.after_cancel(timer)
        if sock:
            sock.close()
        node.destroy_node()
        rclpy.shutdown()
        frame.destroy()
        debug.destroy()
    return accepted
