import argparse
import math
import multiprocessing as mp
import time
import tkinter as tk
from dataclasses import replace
from pathlib import Path
from queue import Empty
from tkinter import ttk, messagebox
from .record import desktop
from .tracking_model import Settings, Trial, POSITION, FORCE, STEP, PEAK
from .tracking_worker import run

def display(value, unit=''):
    return f'{value:.3f}{unit}' if math.isfinite(value) else '等待数据'

def field(parent, label, value, row, column=0):
    ttk.Label(parent, text=label).grid(row=row, column=column, sticky='w', padx=5, pady=4)
    var = tk.StringVar(value=str(value))
    ttk.Entry(parent, textvariable=var, width=12).grid(row=row, column=column+1, sticky='w')
    return var

class Window:
    def __init__(self, root, path, read_only):
        self.root = root
        self.cfg = Settings.load(path)
        self.read_only = read_only
        self.phase = '观察'
        self.raw = math.nan
        self.stamp = -math.inf
        self.points = []
        self.result_curves = {}
        self.plot_mode = FORCE
        self.native_active = False
        self.force = self.angle = math.nan
        self.pending = False
        self.restart = False
        root.title('SOL · 电机跟踪台')
        root.minsize(670, 480)
        width = min(960, root.winfo_screenwidth()-30)
        height = min(660, root.winfo_screenheight()-85)
        root.geometry(f'{max(670,width)}x{max(480,height)}')
        header = tk.Frame(root, bg='#173630')
        header.pack(fill='x')
        tk.Label(header, text='SOL   /   电机跟踪台', fg='white', bg='#173630',
                 font=('', 16, 'bold'), padx=15, pady=8).pack(side='left')
        tk.Label(header, text='只读观察' if read_only else '实机 · ROS 2', fg='#d9eee3',
                 bg='#173630', padx=15).pack(side='right')
        body = ttk.Frame(root, padding=10)
        body.pack(fill='both', expand=True)
        devices = ttk.Frame(body)
        devices.pack(fill='x', pady=(0, 7))
        self.motor_id = tk.StringVar(value=str(self.cfg.motor_id))
        self.sensor = tk.StringVar(value=self.cfg.sensor)
        ttk.Label(devices, text='电机 CAN ID').pack(side='left')
        self.motor_box = ttk.Spinbox(devices, from_=1, to=255, width=5, textvariable=self.motor_id)
        self.motor_box.pack(side='left', padx=(4,12))
        ttk.Label(devices, text='拉力通道').pack(side='left')
        self.sensor_box = ttk.Combobox(devices, values=('tension1','tension2'), width=10,
                                       state='readonly', textvariable=self.sensor)
        self.sensor_box.pack(side='left', padx=4)
        self.switch = ttk.Button(devices, text='应用设备', command=self.apply_device)
        self.switch.pack(side='left')
        self.usb_status = tk.StringVar(value='STM32 · 等待数据')
        self.last_sequence = None
        self.last_usb = -math.inf
        ttk.Label(devices, textvariable=self.usb_status).pack(side='right', padx=4)
        limits = ttk.LabelFrame(body, text='绝对位置限位与拉力换算', padding=3)
        limits.pack(fill='x', pady=(0, 5))
        self.low = field(limits, '位置下限 (°)', self.cfg.angle_min_deg, 0)
        self.high = field(limits, '位置上限 (°)', self.cfg.angle_max_deg, 0, 2)
        ttk.Button(limits, text='保存位置范围', command=self.save_range).grid(row=0,column=4,padx=6)
        self.floor = field(limits, '拉力下限 (N)', self.cfg.min_force_n, 1)
        self.cap = field(limits, '拉力上限 (N)', self.cfg.max_force_n or '', 1, 2)
        self.factor = field(limits, '换算系数 k', self.cfg.newton_per_raw or '', 2)
        ttk.Button(limits, text='保存全部限值', command=self.save_limits).grid(row=1,column=4,padx=6)
        self.conversion = tk.StringVar(value='拉力 (N) = 原始值 × k')
        ttk.Label(limits, textvariable=self.conversion).grid(row=2,column=2,columnspan=3,sticky='w',padx=5)
        readings = ttk.Frame(body)
        readings.pack(fill='x', pady=(0, 7))
        self.readings = []
        for i, title in enumerate(('电机绝对角度 (°)', '当前拉力 (N)', self.cfg.sensor+' 原始值')):
            box = tk.Frame(readings, bg='#e5f2eb' if i==1 else 'white', padx=12, pady=6)
            box.grid(row=0, column=i, sticky='ew', padx=2)
            readings.columnconfigure(i, weight=1, uniform='metric')
            tk.Label(box, text=title, bg=box['bg'], fg='#47645b').pack(anchor='w')
            var = tk.StringVar(value='等待数据')
            tk.Label(box, textvariable=var, font=('', 18, 'bold'), fg='#165d50', bg=box['bg']).pack(anchor='w')
            self.readings.append(var)
        middle = ttk.Frame(body)
        self.chart = tk.Canvas(middle, width=390, height=170, background='white', highlightthickness=0)
        self.chart.pack(side='left', fill='both', expand=True, padx=(0,8))
        controls = ttk.Frame(middle)
        controls.pack(side='right', fill='y')
        viewport = tk.Canvas(controls, width=240, height=1, highlightthickness=0)
        scrollbar = ttk.Scrollbar(controls, orient='vertical', command=viewport.yview)
        scrollbar.pack(side='right', fill='y')
        viewport.pack(side='left', fill='both', expand=True)
        viewport.configure(yscrollcommand=scrollbar.set)
        trial = ttk.LabelFrame(viewport, text='跟踪设置', padding=6)
        viewport.create_window(0, 0, window=trial, anchor='nw')
        trial.bind('<Configure>', lambda _: viewport.configure(
            width=trial.winfo_reqwidth(), scrollregion=viewport.bbox('all')))
        self.mode = tk.StringVar(value=FORCE)
        self.shape = tk.StringVar(value=PEAK)
        self.choices = ttk.Combobox(trial, state='readonly', values=(POSITION, FORCE),
                                    textvariable=self.mode, width=14)
        self.choices.grid(row=0, column=0, sticky='w')
        self.shapes = ttk.Combobox(trial, state='readonly', values=(STEP, PEAK),
                                   textvariable=self.shape, width=8)
        self.shapes.grid(row=0, column=1)
        self.target_label = ttk.Label(trial)
        self.target_label.grid(row=1, column=0, sticky='w', padx=5)
        self.target = tk.StringVar()
        self.target_input = ttk.Entry(trial, textvariable=self.target, width=14)
        self.target_input.grid(row=1, column=1)
        self.duration = field(trial, '持续时间 (s)', 4, 2)
        self.duration_inputs = trial.grid_slaves(row=2, column=1)
        self.start = ttk.Button(trial, text='开始跟踪', command=self.begin, state='disabled')
        self.start.grid(row=3, column=0, sticky='ew', pady=7)
        ttk.Button(trial, text='停止 / 失能', command=self.halt).grid(row=3, column=1, sticky='ew')
        self.record_csv = tk.BooleanVar(value=bool(self.cfg.record_csv))
        self.record_box = ttk.Checkbutton(trial, text='保存本次数据到桌面 (CSV)', variable=self.record_csv)
        self.record_box.grid(row=4, columnspan=2, sticky='w')
        self.ref_note = tk.StringVar()
        ttk.Label(trial, textvariable=self.ref_note, wraplength=200).grid(row=5, columnspan=2, sticky='w')
        self.pid_vars = {mode: [tk.StringVar(value=f'{v:g}') for v in self.cfg.gains(mode)]
                         for mode in (POSITION, FORCE)}
        self.pid_title = ttk.Label(trial)
        self.pid_title.grid(row=6, columnspan=2, sticky='w', pady=(6,2))
        self.pid_inputs = []
        for row, key in enumerate(('Kp','Ki','Kd','速度前馈 (rad/s)'), 7):
            ttk.Label(trial, text=key).grid(row=row,column=0,sticky='w')
            entry = ttk.Entry(trial, width=14)
            entry.grid(row=row,column=1)
            self.pid_inputs.append(entry)
        self.save_pid = ttk.Button(trial, text='保存 PID 和前馈', command=self.store_pid)
        self.save_pid.grid(row=11,columnspan=2,sticky='ew',pady=4)
        self.notice = tk.StringVar()
        self.health = tk.StringVar()
        ttk.Label(body, textvariable=self.health, wraplength=650).pack(anchor='w')
        ttk.Label(body, textvariable=self.notice, wraplength=650).pack(anchor='w')
        middle.pack(fill='both', expand=True)
        menu = tk.Menu(root)
        device = tk.Menu(menu, tearoff=False)
        device.add_command(label='收绳方向…', command=self.confirm_direction)
        menu.add_cascade(label='设备', menu=device)
        curves = tk.Menu(menu, tearoff=False)
        for curve in (FORCE, POSITION):
            curves.add_command(label=curve, command=lambda mode=curve: self.show_curve(mode))
        menu.add_cascade(label='试验曲线', menu=curves)
        root.configure(menu=menu)
        self.chart.bind('<Configure>', lambda _: self.draw() if not self.native_active else None)
        self.choices.bind('<<ComboboxSelected>>', lambda _: self.mode_changed())
        self.shapes.bind('<<ComboboxSelected>>', lambda _: self.mode_changed())
        self.mode_changed()
        ctx = mp.get_context('spawn')
        self.commands, self.updates, self.events = ctx.Queue(), ctx.Queue(4), ctx.Queue()
        self.stop, self.closing = ctx.Event(), ctx.Event()
        self.heartbeat = ctx.Value('d', time.monotonic())
        self.child = ctx.Process(target=run, args=(self.cfg, path, desktop()/'SOL电机调试记录',
                                 self.commands, self.updates, self.events, self.stop, self.closing, self.heartbeat))
        self.child.start()
        # Intercept Space before widget bindings can activate a focused start button.
        root.bind_class('SolStop', '<KeyPress-space>', lambda _: self.halt())
        def bind_stop(widget):
            widget.bindtags(('SolStop',) + widget.bindtags())
            for child in widget.winfo_children():
                bind_stop(child)
        bind_stop(root)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(30, self.tick)

    def mode_changed(self):
        position = self.mode.get() == POSITION
        self.pid_title.config(text='位置 PID · 误差 rad' if position else '拉力 PID · 误差 N')
        for entry, var in zip(self.pid_inputs, self.pid_vars[self.mode.get()]):
            entry.config(textvariable=var)
        self.target.set('')
        self.shapes.grid_remove() if position else self.shapes.grid()
        self.target_label.configure(text='目标绝对位置 (°)' if position else '目标 / 峰值 (N)')
        self.ref_note.set('跟踪编码器绝对角度' if position else
                          ('以当前实测拉力为起点，半程到峰，末端回到起点' if self.shape.get()==PEAK
                           else '切换到指定拉力并保持'))
    def halt(self):
        self.stop.set()
        return 'break'

    def apply_device(self):
        if self.phase != '观察' or self.pending:
            return
        try:
            motor = int(self.motor_id.get())
        except ValueError:
            self.notice.set('电机 CAN ID 需填写整数')
            return
        choice = motor, self.sensor.get()
        if choice == (self.cfg.motor_id, self.cfg.sensor):
            self.notice.set('当前设备已选中')
            return
        self.pending = True
        self.commands.put(('device', time.monotonic(), choice))

    def settings(self, cfg):
        if self.phase != '观察' or self.pending:
            raise ValueError('请在停止后保存设置')
        self.pending = True
        self.commands.put(('settings', time.monotonic(), cfg))

    def tuned(self):
        mode = self.mode.get()
        try:
            gains = tuple(float(var.get()) for var in self.pid_vars[mode])
        except ValueError as exc:
            raise ValueError('Kp、Ki、Kd 和速度前馈都需要填写数字') from exc
        return self.cfg.with_gains(mode, gains)

    def store_pid(self):
        try:
            self.settings(self.tuned())
        except ValueError as exc:
            self.notice.set(str(exc))

    def limits(self):
        try:
            low, high, floor, cap, factor = (float(field.get()) for field in
                (self.low, self.high, self.floor, self.cap, self.factor))
        except ValueError as exc:
            raise ValueError('请填写位置上下限、拉力上下限和换算系数 k') from exc
        return self.cfg.with_limits(low, high, cap, factor, min_force_n=floor)

    def save_limits(self):
        try:
            self.settings(self.limits())
        except ValueError as exc:
            self.notice.set(str(exc))

    def save_range(self):
        try:
            low, high = float(self.low.get()), float(self.high.get())
            if not (math.isfinite(low) and math.isfinite(high) and low < high):
                raise ValueError('位置下限必须小于上限，单位为度')
            self.settings(replace(self.cfg, angle_min_deg=low, angle_max_deg=high))
        except ValueError as exc:
            self.notice.set(str(exc))

    def confirm_direction(self):
        if self.phase != '观察' or self.pending or self.read_only:
            return
        answer = messagebox.askyesnocancel('确认台架方向',
            '电机正向转动时，绳索是收紧的吗？\n是：正转收绳。否：反转收绳。未确认请选取消。', parent=self.root)
        if answer is not None:
            self.settings(replace(self.cfg, wind_sign=1 if answer else -1))

    def begin(self):
        try:
            if self.read_only or self.phase != '观察' or self.pending:
                return
            if (self.motor_id.get(),self.sensor.get()) != (str(self.cfg.motor_id),self.cfg.sensor):
                raise ValueError('请先应用所选设备')
            if self.limits() != self.cfg:
                raise ValueError('保护范围已更改，请先保存限值')
            trial = Trial(self.mode.get(), self.shape.get(), float(self.target.get()), float(self.duration.get()))
            if trial.mode == FORCE and not self.cfg.wind_sign:
                self.confirm_direction()
                return
            trial.validate(self.cfg, self.force if trial.mode == FORCE else self.angle)
            gains = self.tuned().gains(trial.mode)
            self.commands.put(('start', time.monotonic(), (trial, gains, self.record_csv.get())))
            self.pending = True
            self.start.config(state='disabled')
            self.notice.set('')
        except ValueError as exc:
            self.notice.set(str(exc))

    def show_curve(self, mode):
        if not self.native_active and mode in self.result_curves:
            self.plot_mode, self.points = mode, self.result_curves[mode]
            self.draw()

    def draw(self):
        canvas = self.chart
        canvas.delete('all')
        if not self.points:
            canvas.create_text(12, 14, anchor='nw', text='试验结束后显示表格中的目标和实测曲线')
            return
        unit = '°' if self.plot_mode == POSITION else 'N'
        canvas.create_text(8, 8, anchor='nw', text=f'{self.plot_mode} ({unit})     实测 ━' + ('     目标 ┄' if any(r is not None for _,r,_ in self.points) else ''))
        expected = [(t,r) for t,r,_ in self.points if r is not None]
        measured = [(t,y) for t,_,y in self.points]
        duration = max(.001,self.points[-1][0])
        values = [v for _,v in expected]+[v for _,v in measured]
        low, high = min(values), max(values)
        pad = max(.1, (high-low)*.12)
        low, high = low-pad, high+pad
        width, height = canvas.winfo_width(), canvas.winfo_height()
        for i in range(5):
            y = height-27-i*(height-69)/4
            canvas.create_line(54,y,width-14,y,fill='#dce5df')
            canvas.create_text(50,y,anchor='e',text=f'{low+(high-low)*i/4:.2f}')
            x = 54+(width-68)*i/4
            canvas.create_text(x,height-10,text=f'{duration*i/4:g}s')
        for series, color, dash in ((expected,'#a35312',(5,4)), (measured,'#006b65',())):
            line = []
            for t,value in series:
                if math.isfinite(value):
                    line.extend((54+(width-68)*t/duration,
                                 height-27-(height-69)*(value-low)/(high-low)))
            if len(line)>=4:
                canvas.create_line(line,fill=color,width=2,dash=dash)

    def tick(self):
        self.heartbeat.value = time.monotonic()
        try:
            while True:
                event, value = self.events.get_nowait()
                if event == 'record':
                    self.notice.set(value)
                    continue
                self.pending = False
                if event == 'device':
                    self.restart = True
                    self.close()
                    return
                if event == 'native_start':
                    self.native_active = True
                    self.result_curves.clear()
                    self.points = []
                    self.phase = '跟踪中'
                    self.health.set('C++ 试验 · 目标 200 Hz · 按空格停止')
                    self.usb_status.set('试验进行中')
                    self.chart.delete('all')
                    self.chart.create_text(12,14,anchor='nw',text='正在记录，结束后绘图')
                    for widget in (self.start,self.switch,self.motor_box,self.sensor_box,self.choices,
                                   self.shapes,self.save_pid,self.record_box):
                        widget.config(state='disabled')
                elif event == 'plot':
                    self.plot_mode, self.points = value
                    self.result_curves[self.plot_mode] = self.points
                elif event == 'native_end':
                    self.native_active = False
                    self.draw()
                elif event == 'settings':
                    self.cfg = value
                    self.notice.set('设置已保存，下次启动自动加载')
                else:
                    self.notice.set(value)
        except Empty:
            pass
        try:
            while True:
                (phase, problem, result, angle, raw, force,
                 ref, mode, stamp, sequence) = self.updates.get_nowait()
                if (phase == '跟踪中') != self.native_active:
                    continue
                self.phase, self.raw, self.stamp = phase, raw, stamp
                if sequence is not None and sequence != self.last_sequence:
                    self.last_sequence = sequence
                    self.last_usb = self.stamp
                # The settings acknowledgement and samples arrive on separate queues.
                # Render the reading and its formula with the same confirmed coefficient.
                force = self.cfg.force(self.raw)
                force_text = display(force) if self.cfg.newton_per_raw else '待标定'
                self.angle, self.force = angle, force
                if not self.read_only:
                    self.conversion.set(f'{self.cfg.sensor} · 拉力 (N) = 原始值 × {self.cfg.newton_per_raw:g}')
                elif math.isfinite(self.raw) and math.isfinite(force):
                    self.conversion.set(f'{self.cfg.sensor} 原始值 {self.raw:.3f} × k ({self.cfg.newton_per_raw:g}) = {force:.3f} N')
                else:
                    self.conversion.set(f'拉力 (N) = {self.cfg.sensor} 原始值 × k　' +
                                        ('等待新的拉力数据' if self.cfg.newton_per_raw else '请填写已确认的换算系数'))
                for var, text in zip(self.readings,(display(angle),force_text,display(self.raw))):
                    var.set(text)
                self.health.set(' · '.join(filter(None, [self.phase, problem, result])))
                ready = self.phase == '观察'
                editable = ready and not self.pending
                selected = (self.motor_id.get(), self.sensor.get()) == (str(self.cfg.motor_id), self.cfg.sensor)
                self.start.config(state='normal' if editable and selected and not problem and not self.read_only else 'disabled')
                self.switch.config(state='normal' if editable else 'disabled')
                self.motor_box.config(state='normal' if editable else 'disabled')
                self.sensor_box.config(state='readonly' if editable else 'disabled')
                self.choices.config(state='readonly' if ready else 'disabled')
                self.shapes.config(state='readonly' if ready else 'disabled')
                self.save_pid.config(state='normal' if editable and not self.read_only else 'disabled')
                self.record_box.config(state='normal' if editable and not self.read_only else 'disabled')
                for widget in (self.target_input, *self.duration_inputs, *self.pid_inputs):
                    widget.config(state='normal' if ready else 'disabled')
        except Empty:
            pass
        receiving = time.monotonic() - self.last_usb < .5
        self.usb_status.set('STM32 · 正在收包' if receiving else 'STM32 · 等待数据')
        if time.monotonic() - self.stamp > .4:
            self.conversion.set(f'拉力 (N) = {self.cfg.sensor} 原始值 × k　等待新数据')
            self.start.config(state='disabled')
            for var in self.readings:
                var.set('等待实时反馈')
        if not self.child.is_alive():
            self.start.config(state='disabled')
            self.health.set('采集进程已退出')
        self.root.after(50, self.tick)

    def close(self):
        self.closing.set()
        self.stop.set()
        self.root.withdraw()
        def finish():
            if self.child.is_alive():
                self.root.after(50, finish)
            else:
                self.child.join()
                self.root.destroy()
        finish()

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=Path.home()/'.config/sol_bench/sol.ini')
    parser.add_argument('--observe', action='store_true', help='只读观察，禁用跟踪')
    args = parser.parse_args()
    root = tk.Tk()
    try:
        window = Window(root, args.config.expanduser(), args.observe)
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    root.mainloop()
    if window.restart:
        print('已保存设备选择，正在等待启动脚本重连。', flush=True)
        return 75
