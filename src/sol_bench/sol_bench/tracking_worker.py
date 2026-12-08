"""Motor writes run outside Tk's event loop. Only the configured ROS driver can actuate."""
import math
import socket
import struct
import time
from dataclasses import replace
from datetime import datetime
from pathlib import Path
from queue import Empty, Full
from .transport import Transport
from .tracking_model import FORCE, POSITION, VelocityPID, save, select_device
from .tracking_csv import TrialCsv

class TrackingBus(Transport):
    def __init__(self, cfg):
        super().__init__(cfg)
        self.names.append(f'motor_{cfg.channel}_configured')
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

def run(cfg, path, folder, commands, updates, events, stop, closing, heartbeat):
    bus = recorder = None
    recording = False
    phase = '观察'
    trial = None
    result = ''
    started = armed = previous = time.monotonic()
    last_update = 0.
    last_angle = None
    start_value = math.nan
    stopped_at = -math.inf
    last_stop = -math.inf

    def disable(reason):
        nonlocal phase, result, recording, stopped_at
        stopped_at = time.monotonic()
        phase = '停止中'
        result = reason
        bus.send(0., False)
        if recording:
            recorder.finish(reason)
            recording = False

    try:
        bus = TrackingBus(cfg)
        recorder = TrialCsv(events)
        deadline = sleep_started = previous = time.monotonic()
        while True:
            poll_started = time.monotonic()
            bus.poll()
            now = time.monotonic()
            health = bus.health(now)
            age = cfg.feedback_timeout_ms / 1000
            active = phase in ('确认使能', '跟踪中')
            interrupted = stop.is_set() or closing.is_set() or now - heartbeat.value > .45
            if active and last_angle is not None and abs(bus.angle - last_angle) > math.pi:
                health = '机械角度发生跳变'
            if now - bus.position_time <= age:
                last_angle = bus.angle
            if stop.is_set():
                last_stop = now
            interval = now - previous
            reason = health or ('已停止' if interrupted else '')
            if active and interval > .05:
                timing = f'控制周期超时：实测 {interval*1000:.1f} ms，阈值 50 ms'
                timing += (f'（上轮处理 {(sleep_started-previous)*1000:.1f}，'
                           f'等待 {(poll_started-sleep_started)*1000:.1f}，'
                           f'本轮读反馈 {(now-poll_started)*1000:.1f} ms）')
                reason = f'{reason} · {timing}' if reason else timing
            if active and (reason or (recording and recorder.error)):
                disable(reason or recorder.error)
            if closing.is_set() or now - heartbeat.value > 2:
                break

            # Discard queued starts on a stop, even when it preceded driver acknowledgement.
            cancel_pending = stop.is_set()
            stop.clear()
            if phase == '准备使能':
                # Settings may have been fsynced while disabled. Revalidate the
                # request and fresh feedback before issuing the first enable.
                try:
                    if interrupted or cancel_pending or now - start_request_time >= .4:
                        raise ValueError('启动已取消或请求过期，请重新开始')
                    if health or bus.enabled or bus.pattern != 0:
                        raise ValueError(health or '请等待驱动失能')
                    start_value = bus.force if trial.mode == FORCE else math.degrees(bus.angle)
                    trial.validate(cfg, start_value)
                    armed = now
                    phase = '确认使能'
                except ValueError as exc:
                    phase = '观察'
                    result = str(exc)
            try:
                action, issued, value = commands.get_nowait()
            except Empty:
                action = None
            if action:
                try:
                    if phase != '观察' or bus.enabled:
                        raise ValueError('请等待驱动失能')
                    if action == 'device':
                        select_device(path, cfg, *value)
                        events.put(('device', None))
                        break
                    if action == 'settings':
                        save(path, value)
                        cfg = bus.rig = value
                        events.put(('settings', cfg))
                        result = '设置已保存'
                    elif (action == 'start' and not cancel_pending and not interrupted
                          and last_stop < issued and now-issued < .4):
                        if health or bus.pattern != 0:
                            raise ValueError(health or '请等待电机进入停止状态')
                        trial, gains, record_csv = value
                        if record_csv and not recorder.ready.is_set():
                            raise ValueError('上一份 CSV 正在后台保存，请稍后开始')
                        start_value = bus.force if trial.mode == FORCE else math.degrees(bus.angle)
                        candidate = replace(cfg.with_gains(trial.mode, gains), record_csv=int(record_csv))
                        trial.validate(candidate, start_value)
                        if candidate != cfg:
                            save(path, candidate)
                            cfg = bus.rig = candidate
                            events.put(('settings', cfg))
                        pid = VelocityPID(gains)
                        start_request_time = issued
                        phase = '准备使能'
                        result = ''
                except (ValueError, OSError) as exc:
                    events.put(('info', str(exc)))

            target = None
            if phase == '停止中':
                bus.send(0., False)
                if (not bus.enabled and bus.pattern == 0 and min(bus.ct, bus.st) > stopped_at
                        and max(now-bus.ct, now-bus.st) <= age):
                    phase = '观察'
            elif phase == '确认使能':
                if stop.is_set() or closing.is_set():
                    disable('已停止')
                elif now - armed > .6:
                    disable(f'驱动未确认使能：已等待 {(now-armed)*1000:.1f} ms，阈值 600 ms')
                else:
                    bus.send(0., True)
                if phase == '确认使能' and bus.enabled and bus.pattern == 2 and min(bus.st, bus.ct) > armed:
                    started = now
                    phase = '跟踪中'
                    events.put(('started', (trial, start_value, started)))
                    if cfg.record_csv:
                        trial_folder = Path(folder) / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
                        meta = {'试验编号': trial_folder.name, '开始时间': datetime.now().isoformat(),
                                '试验类型': trial.mode, '曲线': trial.shape if trial.mode == FORCE else '',
                                '目标': trial.target, '时长(s)': trial.seconds,
                                '参考起点': start_value, '结果': '进行中', **vars(cfg)}
                        recorder.start(trial_folder, meta)
                        recording = True
            elif phase == '跟踪中':
                elapsed = now - started
                if not bus.enabled or bus.pattern != 2:
                    disable('驱动运行状态丢失')
                else:
                    elapsed = min(trial.seconds, elapsed)
                    target = trial.reference(elapsed, start_value)
                    done = elapsed >= trial.seconds
                    speed = 0. if done else trial.command(target, bus.angle, bus.force, cfg, pid, now-previous)
                    command_age = time.monotonic() - now
                    if stop.is_set():
                        disable('已停止')
                    elif command_age > .04:
                        disable(f'指令发送前超时：实测 {command_age*1000:.1f} ms，阈值 40 ms')
                    else:
                        bus.send(speed, not done)
                    if recording:
                        row = (elapsed, target if trial.mode == POSITION else '', math.degrees(bus.angle),
                               target if trial.mode == FORCE else '', bus.force, bus.raw, speed,
                               cfg.motor_id, cfg.sensor, trial.mode, *gains)
                        if not recorder.sample(row):
                            disable('CSV 缓冲区已满，本次记录提前结束')
                    if done and phase == '跟踪中':
                        disable('已完成')
            if now - last_update >= .05:
                angle = math.degrees(bus.angle) if now-bus.position_time <= age else math.nan
                raw = bus.raw if now-bus.ft <= age else math.nan
                sample = (phase, health, result, angle, raw, cfg.force(raw), target,
                          trial.mode if trial else '', now, bus.sequence)
                try:
                    updates.put_nowait(sample)
                except Full:
                    pass
                last_update = now
            previous = now
            sleep_started = time.monotonic()
            deadline += .01
            if deadline < sleep_started:
                # Skip missed ticks. Never replay a backlog of velocity commands.
                missed = math.floor((sleep_started-deadline) / .01) + 1
                deadline += missed * .01
            time.sleep(max(0., deadline-sleep_started))
    except Exception as exc:
        events.put(('fatal', str(exc)))
    finally:
        try:
            if bus is not None:
                if phase != '观察':
                    for _ in range(15):
                        try:
                            bus.send(0., False)
                        except Exception:
                            break
                        time.sleep(.01)
                bus.close()
        finally:
            if recorder is not None:
                if recording:
                    recorder.finish('中断')
                recorder.close()
