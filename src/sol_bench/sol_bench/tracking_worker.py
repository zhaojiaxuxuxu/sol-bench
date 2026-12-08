"""Motor writes run outside Tk's event loop. Only the configured ROS driver can actuate."""
import csv
import math
import os
import subprocess
import tempfile
from contextlib import ExitStack
import socket
import struct
import time
from dataclasses import replace
from datetime import datetime
from pathlib import Path
from queue import Empty, Full
from .transport import Transport
from .tracking_model import FORCE, POSITION, save, select_device
from .record import write_meta

class TrackingBus(Transport):
    def __init__(self, cfg):
        super().__init__(cfg, publish_commands=False)
        self.names.extend((f'motor_{cfg.channel}_configured', 'control_rate_hz', 'bench_channel'))
        self.last_query = self.position_time = -math.inf
        self.position = math.nan
        self.pos_socket = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        reply = 0x91000000 | (cfg.motor_id << 8) | cfg.master_id
        self.pos_socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                   struct.pack('=II', reply, 0xDFFFFFFF))
        self.pos_socket.bind((cfg.can_interface,))
        self.pos_socket.setblocking(False)
        request = 0x91000000 | (cfg.master_id << 8) | cfg.motor_id
        self.frame = struct.Struct('=IB3x8s')
        self.request = self.frame.pack(request, 8, bytes.fromhex('19 70 00 00 00 00 00 00'))

    def poll(self):
        super().poll()
        now = time.monotonic()
        self.force = self.convert_force(self.raw)
        try:
            for _ in range(32):
                try:
                    packet = self.pos_socket.recv(self.frame.size)
                except BlockingIOError:
                    break
                _, size, data = self.frame.unpack(packet)
                if size == 8 and data[:2] == b'\x19\x70':
                    self.position = struct.unpack_from('<f', data, 4)[0]
                    self.position_time = now
            else:
                self.position_time = -math.inf
            if now - self.last_query >= .04:
                self.last_query = now
                self.pos_socket.send(self.request)
        except OSError:
            self.position_time = -math.inf
        # All control and travel checks use the same mechanical position parameter.
        self.angle = self.position

    def health(self, now):
        if (self.rig.angle_min_deg >= self.rig.angle_max_deg or self.rig.max_force_n <= 0
                or self.rig.min_force_n >= self.rig.max_force_n):
            return '请保存有效的位置范围和拉力上下限'
        if not self.rig.newton_per_raw:
            return '请填写已确认的拉力换算系数 k'
        if now - self.position_time > self.rig.feedback_timeout_ms * .001:
            return '等待电机机械角度 0x7019'
        return super().health(now)

    def force_limit_problem(self):
        return self.rig.force_limit_problem(self.force)

    def convert_force(self, raw):
        return self.rig.force(raw)

    def close(self):
        self.pos_socket.close()
        super().close()


def read_plot(table, trial):
    """Keep endpoints and extrema from the exported table for each screen bin."""
    unit = '角度(°)' if trial.mode == POSITION else '拉力(N)'
    buckets = {}
    count = 0
    first = last = max_ms = 0.
    with table.open(encoding='utf-8-sig', newline='') as stream:
        for row in csv.DictReader(stream):
            t = float(row['时间(s)'])
            point = (t, float(row['目标'+unit]), float(row['实测'+unit]))
            if count == 0:
                first = t
            last = t
            count += 1
            max_ms = max(max_ms, float(row['控制周期(ms)']))
            key = int(t / trial.seconds * 500)
            if key not in buckets:
                buckets[key] = [point]*6
            b = buckets[key]
            b[1] = point
            for col, idx in ((1,2), (2,4)):
                if point[col] < b[idx][col]:
                    b[idx] = point
                if point[col] > b[idx+1][col]:
                    b[idx+1] = point
    points = [p for b in buckets.values() for p in sorted(set(b))]
    hz = (count-1)/(last-first) if count > 1 and last > first else 0.
    return points, count, hz, max_ms


def perform_trial(bus, cfg, trial, folder, events, stop, closing, heartbeat):
    binary = os.environ.get('SOL_TRACKING_BINARY')
    if not binary:
        from ament_index_python.packages import get_package_prefix
        binary = str(Path(get_package_prefix('robstride_driver'))/'lib/robstride_driver/sol_tracking_1khz')
    with ExitStack() as stack:
        opened = datetime.now()
        if cfg.record_csv:
            dest = Path(folder)/opened.strftime('%Y%m%d_%H%M%S_%f')
            dest.mkdir(parents=True)
        else:
            dest = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix='sol-trial-')))
        values = (cfg.channel, cfg.motor_id, cfg.master_id, int(cfg.sensor[-1]), cfg.wind_sign,
                  int(trial.mode==POSITION), int(trial.shape=='单峰'), cfg.angle_min_deg, cfg.angle_max_deg,
                  cfg.min_force_n, cfg.max_force_n, cfg.newton_per_raw, cfg.max_velocity_rad_s,
                  cfg.feedback_timeout_ms*.001, trial.target, trial.seconds, *cfg.gains(trial.mode))
        (dest/'trial.cfg').write_text(' '.join(map(str, values)), encoding='ascii')
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        stack.callback(parent.close)
        stack.callback(child.close)
        parent.setblocking(False)
        log = stack.enter_context((dest/'控制器.log').open('w',encoding='utf-8'))
        proc = subprocess.Popen([binary,str(child.fileno()),str(dest),cfg.can_interface],
                                pass_fds=(child.fileno(),), stdout=log, stderr=subprocess.STDOUT)
        child.close()
        bus.expected_publishers = 1
        bus.last_check = -math.inf
        permitted = False
        reason = ''
        try:
            while proc.poll() is None:
                now = time.monotonic()
                if stop.is_set() or closing.is_set() or now-heartbeat.value > .45:
                    reason = '已停止或界面心跳超时'
                if not reason:
                    bus.poll()
                    now = time.monotonic()
                    problem = bus.health(now)
                    if stop.is_set() or closing.is_set() or now-heartbeat.value > .45:
                        reason = '已停止或界面心跳超时'
                    elif problem and permitted:
                        reason = problem
                    elif not problem:
                        try:
                            parent.send(struct.pack('=d',now))
                            permitted = True
                        except BlockingIOError:
                            pass
                        except (BrokenPipeError,ConnectionResetError):
                            parent.close()
                if reason or parent.fileno()<0:
                    parent.close()
                    break
                time.sleep(.01)
        finally:
            parent.close()  # EOF withdraws enable permission, including on exceptions.
            proc.wait()
            bus.expected_publishers = 0
            bus.last_check = -math.inf
            bus.link_ok = False
        report = dest/'result.txt'
        if proc.returncode or not report.is_file():
            log.flush()
            detail = (dest/'控制器.log').read_text(encoding='utf-8',errors='replace').splitlines()
            raise ValueError('C++ 控制器退出：'+(detail[-1] if detail else str(proc.returncode)))
        lines = report.read_text(encoding='utf-8').splitlines()
        outcome = lines[0]
        if reason and outcome.startswith('上位机已请求停止'):
            outcome = outcome.replace('上位机已请求停止',reason,1)
        points, count, hz, max_ms = read_plot(dest/'跟踪.csv', trial)
        if cfg.record_csv:
            meta = {'试验编号':dest.name, '开始时间':opened.isoformat(), '试验类型':trial.mode,
                    '曲线':trial.shape if trial.mode == FORCE else '', '目标':trial.target,
                    '时长(s)':trial.seconds, '参考起点':lines[1] if count else '',
                    '结果':outcome, '采样行数':count, '平均控制频率(Hz)':hz,
                    '最大实测周期(ms)':max_ms, **vars(cfg)}
            write_meta(dest,meta)
            if points:
                save_plot(dest/'跟踪曲线.svg',trial.mode,points)
        if not closing.is_set():
            events.put(('plot',(trial.mode,points)))
        summary = f'{outcome} · {count} 点，平均 {hz:.1f} Hz，最大周期 {max_ms:.2f} ms'
        if cfg.record_csv:
            summary += f' · 已保存 {dest.name}/跟踪.csv'
        return summary


def save_plot(path, mode, points):
    duration = max(.001,points[-1][0])
    low = min(min(ref,y) for _,ref,y in points)
    high = max(max(ref,y) for _,ref,y in points)
    pad = max(.1,(high-low)*.08)
    low,high = low-pad,high+pad
    unit = '°' if mode == POSITION else 'N'
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 800 400">',
           '<rect width="800" height="400" fill="white"/>',
           f'<text x="18" y="26">{mode} ({unit})</text>',
           '<text x="520" y="26" fill="#a35312">目标（虚线）</text>',
           '<text x="660" y="26" fill="#006b65">实测（实线）</text>']
    for i in range(5):
        y = 330-i*69
        svg.extend((f'<path d="M70 {y}H760" stroke="#dce5df"/>',
                    f'<text x="65" y="{y+4}" text-anchor="end">{low+(high-low)*i/4:.3g}</text>',
                    f'<text x="{70+i*172.5}" y="355" text-anchor="middle">{duration*i/4:.3g}</text>'))
    for col,color,dash in ((1,'#a35312','6 4'),(2,'#006b65','none')):
        coords = ' '.join(f'{70+p[0]/duration*690:.2f},{330-(p[col]-low)/(high-low)*276:.2f}'
                          for p in points)
        svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="2" stroke-dasharray="{dash}"/>')
    svg.extend(('<text x="385" y="386">时间 (s)</text>','</svg>'))
    path.write_text('\n'.join(svg),encoding='utf-8')


def run(cfg, path, folder, commands, updates, events, stop, closing, heartbeat):
    bus = None
    result = ''
    last_update = 0.
    last_trial_end = -math.inf
    try:
        bus = TrackingBus(cfg)
        while not closing.is_set() and time.monotonic()-heartbeat.value < 2:
            bus.poll()
            now = time.monotonic()
            problem = bus.health(now)
            if bus.enabled or bus.pattern != 0:
                problem = problem or '等待驱动确认失能'
            try:
                action, issued, value = commands.get_nowait()
            except Empty:
                action = None
            if action:
                try:
                    if bus.enabled:
                        raise ValueError('请等待驱动失能')
                    if action == 'device':
                        select_device(path, cfg, *value)
                        events.put(('device',None))
                        break
                    if action == 'settings':
                        save(path,value)
                        cfg = bus.rig = value
                        events.put(('settings',cfg))
                    elif action == 'start':
                        if problem or stop.is_set() or issued<=last_trial_end or now-issued >= .4 or now-heartbeat.value>.45:
                            raise ValueError(problem or '启动请求已取消或过期')
                        trial,gains,record = value
                        trial.validate(cfg, bus.force if trial.mode==FORCE else math.degrees(bus.angle))
                        candidate = replace(cfg.with_gains(trial.mode,gains),record_csv=int(record))
                        if candidate != cfg:
                            save(path,candidate)
                            cfg = bus.rig = candidate
                            events.put(('settings',cfg))
                        events.put(('native_start',None))
                        try:
                            result = perform_trial(bus,cfg,trial,folder,events,stop,closing,heartbeat)
                        finally:
                            last_trial_end = time.monotonic()
                            events.put(('native_end',None))
                        last_update = 0.
                        continue
                except (OSError, ValueError) as exc:
                    result = str(exc)
                    events.put(('info',result))
            stop.clear()
            if now-last_update>=.05:
                age = cfg.feedback_timeout_ms*.001
                angle = math.degrees(bus.angle) if now-bus.position_time <= age else math.nan
                raw = bus.raw if now-bus.ft<=age else math.nan
                try:
                    updates.put_nowait(('观察',problem,result,angle,raw,cfg.force(raw),None,'',now,bus.sequence))
                except Full:
                    pass
                last_update=now
            time.sleep(.005)
    except Exception as exc:
        events.put(('fatal',str(exc)))
    finally:
        if bus:
            bus.close()

