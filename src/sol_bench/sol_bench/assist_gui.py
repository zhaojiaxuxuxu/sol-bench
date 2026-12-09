"""Flat-ground, single-channel phase assistance and optional tension hold."""
import argparse
import csv
import math
import time
import tkinter as tk
from collections import deque
from datetime import datetime
from pathlib import Path
from tkinter import ttk

from ankle_interfaces.msg import GaitComparison
from rclpy.qos import QoSProfile, ReliabilityPolicy
from .assist_model import Gate, PRESETS, windows, preload_current
from .tracking_model import Settings, Trial, VelocityPID, FORCE, read_ini
from .tracking_worker import TrackingBus
from .record import desktop, write_meta


class Assist:
    def __init__(self, root, cfg, path, observe):
        self.root, self.cfg, self.observe = root, cfg, observe
        self.current = cfg.channel == 3
        ini = read_ini(path)
        settings = ini['assist'] if 'assist' in ini else {}
        self.limit = float(settings.get('max_current_a', 0))
        self.slew = float(settings.get('preload_slew_a_s', 0))
        self.band = float(settings.get('preload_tolerance_n', 0))
        self.bus = TrackingBus(cfg, publish_commands=not observe)
        if self.current:
            self.bus.names.append('max_current')
            self.bus.expected_current_limit=self.limit
        self.phase = None
        self.phase_at = self.progress_at = -math.inf
        self.phase_seq = None
        self.bus.node.create_subscription(GaitComparison, '/ankle/gait_comparison', self.receive,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.mode = ''
        self.note = tk.StringVar(value='观察中')
        self.live = tk.StringVar()
        self.muscle = tk.StringVar(value='SOL')
        self.fields = {}
        self.entries = []
        self.series = deque(maxlen=250)
        self.file = None
        self.last = self.draw_at = time.monotonic()
        root.title('单电机预紧与相位助力')
        frame = ttk.Frame(root,padding=12)
        frame.pack(fill='both',expand=True)
        ttk.Label(frame,text=f'通道 {cfg.channel} · CAN ID {cfg.motor_id} · {cfg.sensor} · 双 AO-IMU（平地）').pack()
        selector = ttk.Combobox(frame,textvariable=self.muscle,values=list(PRESETS),state='readonly')
        selector.pack()
        self.selector = selector
        for key,label,value in [
            ('interval','助力区间 (%)',PRESETS['SOL']), ('hold','预紧目标 (N)',0),
            ('apex','峰位（区间内 %）',50), ('peak','叠加峰值 ('+('A' if self.current else 'N')+')',0),
            ('duration','独立电流试验时长 (s)',1)]:
            if key == 'duration' and not self.current:
                continue
            row = ttk.Frame(frame)
            row.pack(fill='x')
            ttk.Label(row,text=label,width=26).pack(side='left')
            var = self.fields[key] = tk.StringVar(value=str(value))
            entry = ttk.Entry(row,textvariable=var)
            entry.pack(side='left')
            self.entries.append(entry)
        selector.bind('<<ComboboxSelected>>',lambda _: self.fields['interval'].set(PRESETS[self.muscle.get()]))
        for title,cmd in [('开启预紧',lambda: self.start('hold')),
                          ('开始助力',lambda: self.start('assist')),
                          ('关闭预紧 / 停止并失能',self.stop)]:
            ttk.Button(frame,text=title,command=cmd).pack(fill='x')
        if self.current:
            ttk.Button(frame,text='定时电流试验（峰值栏填 A）',command=lambda:self.start('current')).pack()
        ttk.Label(frame,textvariable=self.live).pack()
        ttk.Label(frame,textvariable=self.note).pack()
        self.canvas=tk.Canvas(frame,width=560,height=140,bg='white')
        self.canvas.pack(fill='x')
        root.bind('<space>',lambda _: self.stop())
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.after(0,self.tick)

    def receive(self,msg):
        value = msg.dual_imu
        now = time.monotonic()
        stamp = msg.header.stamp
        lag = self.bus.node.get_clock().now().nanoseconds*1e-9 - stamp.sec - stamp.nanosec*1e-9
        valid = (msg.model_id.startswith('flat') and msg.input_status=='ok' and value.valid
                 and 0 <= lag <= .1 and 0 <= value.phase < 1)
        if not valid:
            if self.mode=='assist':
                self.stop('相位输入无效，已请求失能')
            self.phase = None
            return
        phase = 100*value.phase
        if msg.source_sequence != self.phase_seq:
            self.phase_at = now-lag
            self.phase_seq = msg.source_sequence
            if phase != self.phase:
                self.progress_at = now-lag
        self.phase = phase

    def fresh_phase(self,now):
        return self.phase is not None and now-min(self.phase_at,self.progress_at) <= .1

    def start(self,mode):
        try:
            if self.observe or (self.mode and not (self.mode=='hold' and mode=='assist')):
                raise ValueError('请先停止；观察模式只能读数')
            cfg = self.cfg
            problem = self.bus.health(time.monotonic())
            if problem or not cfg.wind_sign:
                raise ValueError(problem or '请先确认 wind_sign')
            if not self.mode and (self.bus.enabled or self.bus.pattern!=0):
                raise ValueError('等待电机失能')
            hold = float(self.fields['hold'].get()) if mode=='hold' or self.mode=='hold' else 0.
            peak = float(self.fields['peak'].get()) if mode!='hold' else 0.
            if not math.isfinite(hold+peak) or hold<0 or peak<0 or hold>=cfg.max_force_n:
                raise ValueError('目标超限或无效')
            if (mode=='hold' and hold<=0) or (mode!='hold' and peak<=0):
                raise ValueError('请填写正的预紧力或峰值')
            if self.current:
                if abs(self.bus.velocity)>cfg.max_velocity_rad_s:
                    raise ValueError('实测速度超限')
                if not math.isfinite(self.limit) or not 0<self.limit or peak>self.limit:
                    raise ValueError('请核对 max_current_a 和峰值')
                if hold and not (math.isfinite(self.slew+self.band) and self.slew>0 and self.band>0):
                    raise ValueError('电流预紧需配置正的调节速率和拉力容差')
            elif hold+peak>=cfg.max_force_n:
                raise ValueError('预紧力与峰值之和达到拉力上限')
            gate = Gate(windows(self.fields['interval'].get()),float(self.fields['apex'].get())) if mode=='assist' else None
            if gate and not self.fresh_phase(time.monotonic()):
                raise ValueError('等待有效的平地双 AO-IMU 相位')
            if gate:
                gate.sample(self.phase)
            duration = float(self.fields['duration'].get()) if mode=='current' else math.inf
            if mode=='current' and not .1<=duration<=300:
                raise ValueError('电流试验时长范围 0.1–300 s')
            if not self.mode:
                self.base = 0.
                self.pid = VelocityPID(cfg.gains(FORCE))
                self.arming = time.monotonic()
                self.confirmed = False
                folder=desktop()/'SOL电机调试记录'/datetime.now().strftime('%Y%m%d_%H%M%S_%f_助力')
                folder.mkdir(parents=True)
                self.file=(folder/'助力.csv').open('x',encoding='utf-8-sig',newline='')
                self.folder=folder
                self.flush_at=time.monotonic()
                self.writer=csv.writer(self.file)
                self.writer.writerow(['时间(s)','模式','相位(%)','预紧(N)','峰值(A或N)','区间','峰位(%)','形状系数','拉力(N)','绝对角度(°)','指令(A或rad/s)','电机反馈力矩(N·m)'])
                write_meta(folder,vars(cfg) | {'电流限值(A)':self.limit,'调节速率(A/s)':self.slew,'容差(N)':self.band})
            self.hold,self.peak,self.gate,self.duration = hold,peak,gate,duration
            self.mode=mode
            self.note.set({'assist':'助力已启动，等待或跟随区间','hold':'保持预紧中','current':'定时电流试验'}[mode])
            for key, e in zip(self.fields,self.entries):
                e.configure(state='normal' if mode=='hold' and key in ('peak','interval','apex') else 'disabled')
            self.selector.configure(state='disabled')
        except (ValueError,OSError) as err:
            self.note.set(str(err))

    def stop(self,reason='已请求失能'):
        self.mode=''
        if not self.observe:
            try:
                self.bus.send(0.,False)
            except Exception as err:
                reason=f'{reason} · 失能指令发送失败：{err}'
        if self.file:
            self.file.close()
            self.file=None
            (self.folder/'结果.txt').write_text(reason+'\n',encoding='utf-8')
        for e in self.entries:
            e.configure(state='normal')
        self.selector.configure(state='readonly')
        self.note.set(reason)

    def tick(self):
        try:
            self.bus.poll()
            now=time.monotonic()
            dt=now-self.last
            self.last=now
            if self.mode:
                problem=self.bus.health(now)
                if dt>.05 or problem:
                    raise ValueError(problem or '控制周期超时')
                if self.gate and not self.fresh_phase(now):
                    raise ValueError('相位过期或无效')
                ready=self.bus.enabled and self.bus.pattern==2
                if not ready:
                    if self.confirmed or now-self.arming>.6:
                        raise ValueError('驱动使能未确认或已丢失')
                    self.bus.send(0.,True)
                else:
                    if not self.confirmed:
                        self.started=now
                        if self.gate:
                            self.gate=Gate(self.gate.intervals,self.gate.peak_percent)
                    self.confirmed=True
                    if now-self.started>=self.duration:
                        self.stop('定时试验结束，已请求失能')
                    else:
                        self.control(dt,now)
            if now-self.draw_at>=.05:
                self.draw_at=now
                phase=self.phase if self.fresh_phase(now) else None
                self.series.append((now,phase))
                self.canvas.delete('all')
                self.canvas.create_text(4,3,anchor='nw',text='双 AO-IMU 估计相位  100%')
                self.canvas.create_text(4,134,anchor='sw',text='0%')
                for (t,a),(u,b) in zip(self.series,list(self.series)[1:]):
                    if a is not None and b is not None and abs(b-a)<50 and u-t<.2:
                        self.canvas.create_line(550+(t-now)*42,134-a*1.25,550+(u-now)*42,134-b*1.25,fill='#066d99')
                self.live.set(f'拉力 {self.bus.force:.2f} N   角度 {math.degrees(self.bus.angle):.1f}°   相位 '+(f'{phase:.1f}%' if phase is not None else '等待有效数据'))
        except Exception as err:
            self.stop(str(err))
        self.root.after(5,self.tick)

    def control(self,dt,now):
        weight=self.gate.sample(self.phase) if self.gate else float(self.mode=='current')
        cfg=self.cfg
        if self.current:
            if self.hold and not weight:
                self.base=preload_current(self.base,self.bus.force,self.hold,self.band,self.slew,self.limit,dt)
            value=cfg.wind_sign*min(self.limit,self.base+self.peak*weight)
            if abs(self.bus.velocity)>cfg.max_velocity_rad_s:
                raise ValueError('电流模式实测速度超限')
        elif weight or self.hold:
            target=self.hold+self.peak*weight
            value=Trial(FORCE,'',target,1).command(target,self.bus.angle,self.bus.force,cfg,self.pid,dt)
        else:
            self.pid=VelocityPID(cfg.gains(FORCE))
            value=0.
        self.bus.send(value,True)
        self.writer.writerow([now-self.started,self.mode,self.phase,self.hold,self.peak,self.fields['interval'].get(),self.fields['apex'].get(),weight,self.bus.force,math.degrees(self.bus.angle),value,self.bus.torque])
        if now-self.flush_at>=1.:
            self.file.flush()
            self.flush_at=now

    def close(self):
        try:
            self.stop()
        finally:
            self.bus.close()
            self.root.destroy()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--config',required=True,type=Path)
    parser.add_argument('--observe',action='store_true')
    args=parser.parse_args()
    cfg=Settings.load(args.config,allow_current=True)
    root=tk.Tk()
    app=Assist(root,cfg,args.config,args.observe)
    root.mainloop()
