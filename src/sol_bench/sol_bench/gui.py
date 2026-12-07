import argparse
import configparser
import math
import multiprocessing as mp
from pathlib import Path
from dataclasses import replace
from collections import deque
from queue import Empty
import time
import tkinter as tk
from tkinter import ttk,messagebox
from .model import Rig,FIELDS,DEFAULTS,validate
from .plot import Traces,PALETTE,TEAL
from .record import desktop,history,read_curve,update_index
from .engine import run

def fmt(v,d=3):
    return f'{v:.{d}f}' if v is not None and math.isfinite(v) else '—'

class Window:
    def __init__(self,root,rig,folder,config_path):
        self.root,self.rig,self.folder=root,rig,folder
        self.state='观察'
        self.base=None
        self.points=[]
        self.observed=deque(maxlen=150)
        self.observe=tk.BooleanVar(value=True)
        self.current_id=''
        self.preview=True
        self.overlays={}
        self.params=dict(DEFAULTS)
        self.params['jog']=min(self.params['jog'],rig.max_velocity_rad_s)
        self.params['delta']=min(self.params['delta'],rig.max_force_n/4)
        self.variables={}
        self.entries=[]
        self.pressed={}
        self.ended=False
        self.redraw=True
        self.last_health='正在连接 ROS 2'
        self.applied=False
        self.mode=tk.StringVar(value='速度点动')
        root.title('SOL 电机调试 · ROS 2')
        root.geometry('1240x800')
        root.minsize(970,650)
        root.columnconfigure(0,weight=1)
        root.rowconfigure(1,weight=4)
        root.rowconfigure(2,weight=1)
        style=ttk.Style()
        style.theme_use('clam')
        style.configure('TButton',padding=(7,5))
        style.configure('Accent.TButton',background=TEAL,foreground='white')
        style.configure('Stop.TButton',background='#a33135',foreground='white')
        top=ttk.Frame(root,padding=9);top.grid(row=0,column=0,sticky='ew');top.columnconfigure(1,weight=1)
        ttk.Label(top,text='SOL 电机调试',font=('',16,'bold')).grid(row=0,column=0,padx=(0,14))
        self.badge=ttk.Label(top,text='等待反馈');self.badge.grid(row=0,column=1,sticky='w')
        for col,label,act,sty in [(2,'使能 E','arm','TButton'),(3,'运行一次 T','track','Accent.TButton'),(4,'停止 Space','stop','Stop.TButton')]:
            ttk.Button(top,text=label,command=lambda a=act:self.action(a),style=sty).grid(row=0,column=col,padx=3)
        body=ttk.Frame(root,padding=(9,0));body.grid(row=1,column=0,sticky='nsew');body.columnconfigure(1,weight=1);body.rowconfigure(0,weight=1)
        left=ttk.LabelFrame(body,text='点动与基线',padding=9);left.grid(row=0,column=0,sticky='ns')
        self.group=ttk.Combobox(left,textvariable=self.mode,values=('速度点动','拉力跟踪'),state='readonly',width=16)
        self.group.pack(fill='x',pady=4)
        self.group.bind('<<ComboboxSelected>>',self.choose_mode)
        for item in FIELDS[:2]: self.field(left,item)
        jog=ttk.Frame(left);jog.pack(fill='x',pady=8)
        for name,act in [('负向 K','neg'),('正向 J','pos')]:
            ttk.Button(jog,text=name,command=lambda a=act:self.action(a)).pack(side='left',expand=True,fill='x')
        self.readout=ttk.Label(left,text='等待传感器',justify='left');self.readout.pack(anchor='w',pady=6)
        ttk.Button(left,text='记录预紧力和相对零位',command=lambda:self.action('baseline')).pack(fill='x')
        self.limit_inputs = []
        for label, value in [('位置下限 (°)', rig.angle_min_deg), ('位置上限 (°)', rig.angle_max_deg)]:
            row = ttk.Frame(left)
            row.pack(fill='x')
            ttk.Label(row, text=label).pack(side='left')
            entry = ttk.Entry(row, width=10)
            entry.pack(side='right')
            if rig.angle_min_deg < rig.angle_max_deg:
                entry.insert(0, str(value))
            self.limit_inputs.append(entry)
        ttk.Button(left, text='保存并应用位置范围', command=lambda: self.action('limits')).pack(fill='x')
        self.limit_label = ttk.Label(left, text=self.limit_text())
        self.limit_label.pack(anchor='w')
        self.angle_label = ttk.Label(left, text='电机绝对角度：等待 CAN 反馈')
        self.angle_label.pack(anchor='w')
        self.angle_stamp = -math.inf
        ttk.Label(left,text=f'速度通道 {rig.channel}   CAN ID {rig.motor_id}\n{rig.can_interface}   {rig.sensor}\n拉力保护 {rig.max_force_n:g} N\n速度限幅 {rig.max_velocity_rad_s:g} rad/s',justify='left').pack(anchor='w',pady=10)
        mid=ttk.LabelFrame(body,text='跟踪曲线',padding=3);mid.grid(row=0,column=1,sticky='nsew',padx=6)
        tools=ttk.Frame(mid);tools.pack(fill='x')
        self.legend=ttk.Label(tools,text='本次实测 ━   目标 / 指令 ┄');self.legend.pack(side='left',padx=6)
        ttk.Checkbutton(tools,text='实时观察',variable=self.observe,
                        command=lambda:setattr(self,'redraw',True)).pack(side='right')
        self.plot=Traces(mid);self.plot.pack(fill='both',expand=True)
        self.plot.bind('<Configure>',lambda e:setattr(self,'redraw',True))
        right=ttk.LabelFrame(body,text='参考曲线 · 上升 / 保持 / 下降',padding=8);right.grid(row=0,column=2,sticky='ns')
        for item in FIELDS[2:6]: self.field(right,item)
        ttk.Separator(right).pack(fill='x',pady=5)
        ttk.Label(right,text='拉力外环 PID',font=('',11,'bold')).pack(anchor='w')
        for item in FIELDS[6:]: self.field(right,item)
        self.applybtn=ttk.Button(right,text='应用草稿参数 Enter',command=lambda:self.action('params'))
        self.applybtn.pack(fill='x',pady=4)
        self.feedback=ttk.Label(right,text='待应用');self.feedback.pack(anchor='w')
        hist=ttk.LabelFrame(root,text='历史试验（双击行可叠加或隐藏）',padding=5)
        hist.grid(row=2,column=0,sticky='nsew',padx=9,pady=5);hist.columnconfigure(0,weight=1);hist.rowconfigure(0,weight=1)
        columns=('叠加','开始时间','试验类型','预紧力(N)','Kp','Ki','Kd','结果')
        self.table=ttk.Treeview(hist,columns=columns,show='headings',height=5,selectmode='extended')
        for col,width in zip(columns,(47,170,82,80,66,66,66,125)):
            self.table.heading(col,text=col);self.table.column(col,width=width,anchor='center')
        self.table.grid(row=0,column=0,sticky='nsew')
        scroll=ttk.Scrollbar(hist,command=self.table.yview);scroll.grid(row=0,column=1,sticky='ns');self.table.configure(yscrollcommand=scroll.set)
        self.table.bind('<Double-1>',lambda e:self.overlay())
        ops=ttk.Frame(hist);ops.grid(row=0,column=2,sticky='n')
        for label,fn in [('叠加 / 隐藏选中',self.overlay),('清除叠加',self.clear_overlays),('移除选中记录',self.remove)]:
            ttk.Button(ops,text=label,command=fn).pack(fill='x')
        self.status=tk.StringVar(value='数据目录：'+str(folder))
        ttk.Label(root,textvariable=self.status,anchor='w',padding=(10,4),wraplength=1120).grid(row=3,column=0,sticky='ew')
        self.files={}
        self.refresh_history()
        self.index_records()
        ctx=mp.get_context('spawn')
        self.commands=ctx.Queue();self.updates=ctx.Queue(12);self.events=ctx.Queue()
        self.stop=ctx.Event();self.quit=ctx.Event();self.heartbeat=ctx.Value('d',time.monotonic())
        self.process=ctx.Process(target=run,args=(rig,str(folder),self.commands,self.updates,self.events,self.stop,self.quit,self.heartbeat,config_path))
        self.process.start()
        self.bind_keys()
        root.protocol('WM_DELETE_WINDOW',self.close)
        root.after(20,self.tick)

    def limit_text(self):
        if self.rig.angle_min_deg == self.rig.angle_max_deg:
            return '未设置位置范围，禁止使能'
        return f'生效范围：{self.rig.angle_min_deg:g} 至 {self.rig.angle_max_deg:g}°'

    def field(self,parent,item):
        key,label,_=item
        row=ttk.Frame(parent);row.pack(fill='x',pady=2)
        ttk.Label(row,text=label).pack(side='left',padx=(0,4))
        var=tk.StringVar(value=f'{self.params[key]:g}');self.variables[key]=var
        step=.001 if key in ('kp','ki','kd','jog') else .01
        w=ttk.Spinbox(row,textvariable=var,from_=0,to=1e5,increment=step,width=8)
        w.pack(side='right');self.entries.append(w)
        var.trace_add('write',lambda *_:self.mark_dirty())

    def mark_dirty(self):
        self.applied=False
        if hasattr(self,'feedback'):self.feedback.config(text='草稿有更改，待应用')

    def choose_mode(self,event):
        self.redraw=True
        self.root.focus_set()

    def action(self,a):
        if a=='stop':
            self.stop.set()
            self.status.set('已请求停止与失能，请核对 CAN 状态和残余拉力')
            return
        if self.ended:return
        if a in ('pos','neg','track') and not self.applied:
            self.status.set('先按 Enter 应用当前参数')
            return
        if a in ('pos','neg') and self.mode.get()!='速度点动' or a=='track' and self.mode.get()!='拉力跟踪':
            self.status.set('先在左侧选择相应试验模式')
            return
        args=None
        if a=='limits':
            try:
                args = tuple(float(entry.get()) for entry in self.limit_inputs)
            except ValueError:
                self.status.set('请输入数字形式的绝对角度上下限')
                return
        if a=='params':
            try:
                args={k:float(v.get()) for k,v in self.variables.items()}
                validate(args,self.rig)
            except ValueError as e:
                self.status.set('参数未应用：'+str(e));return
            self.root.focus_set()
        self.commands.put((a,time.monotonic(),args))

    def bind_keys(self):
        actions={'space':'stop','e':'arm','t':'track','j':'pos','k':'neg','Return':'params','KP_Enter':'params'}
        # Bind before native widgets, so Space cannot activate a focused motion button.
        def tag(w):
            w.bindtags(('SolKeys',)+w.bindtags())
            for ch in w.winfo_children():tag(ch)
        tag(self.root)
        self.held=set()
        def down(e):
            k=e.keysym.lower() if len(e.keysym)==1 else e.keysym
            if k not in actions:return
            if k not in ('space','Return','KP_Enter') and isinstance(e.widget,(ttk.Entry,tk.Entry)):
                return
            release=self.pressed.pop(k,None)
            if release:self.root.after_cancel(release)
            if k not in self.held:
                self.held.add(k);self.action(actions[k])
            return 'break'
        def up(e):
            k=e.keysym.lower() if len(e.keysym)==1 else e.keysym
            if k in actions:
                self.pressed[k]=self.root.after_idle(lambda:self.held.discard(k))
                return 'break'
        self.root.bind_class('SolKeys','<KeyPress>',down)
        self.root.bind_class('SolKeys','<KeyRelease>',up)
        for i,w in enumerate(self.entries):
            for key,d in [('Left',-1),('Right',1)]:
                def move(e,idx=(i+d)%len(self.entries)):
                    self.entries[idx].focus_set()
                    self.entries[idx].selection_range(0,'end')
                    return 'break'
                w.bind('<'+key+'>',move)

    def refresh_history(self):
        selected=self.table.selection()
        self.table.delete(*self.table.get_children())
        self.files={}
        for path,m in history(self.folder):
            key=path.name
            self.files[key]=path
            flag='●' if key in self.overlays else '○'
            values=[flag,m['开始时间'][:19].replace('T',' '),m['试验类型'],m['预紧力(N)']]
            values += [m.get(label,'') for k,label,_ in FIELDS if k in ('kp','ki','kd')]
            tag='history_'+key
            if key in self.overlays:self.table.tag_configure(tag,foreground=self.overlays[key][1])
            self.table.insert('', 'end',iid=key,values=values+[m.get('结果','')],tags=(tag,) if key in self.overlays else ())
        self.table.selection_set([k for k in selected if k in self.files])

    def index_records(self):
        try:update_index(self.folder)
        except OSError as e:self.status.set('汇总表更新失败，每次试验的原表仍可独立查看：'+str(e))

    def overlay(self):
        if self.state not in ('观察','已就绪'):return
        for key in self.table.selection():
            if key in self.overlays:del self.overlays[key]
            else:
                try:
                    data=read_curve(self.files[key])
                    # Bound drawing cost while keeping original CSV at full resolution.
                    used={item[1] for item in self.overlays.values()}
                    color=next((c for c in PALETTE if c not in used),PALETTE[len(used)%len(PALETTE)])
                    self.overlays[key]=(data,color,key[9:15])
                except (OSError,ValueError) as e:self.status.set('读取失败：'+str(e))
        self.refresh_history();self.redraw=True

    def clear_overlays(self):
        self.overlays.clear();self.refresh_history();self.redraw=True

    def remove(self):
        keys=self.table.selection()
        if self.state!='观察' or not keys:
            self.status.set('请失能后选择要移除的记录');return
        if not messagebox.askyesno('移除记录',f'将选中的 {len(keys)} 次试验移至桌面记录目录的“已移除”？可以手动还原。'):return
        dest=self.folder/'已移除'
        try:
            dest.mkdir(exist_ok=True)
            for k in keys:
                path=self.files[k]
                if path.resolve().parent!=self.folder.resolve():raise ValueError('路径不在记录目录内')
                path.rename(dest/path.name)
                self.overlays.pop(k,None)
        except (OSError,ValueError) as e:self.status.set(str(e))
        self.refresh_history();self.index_records();self.redraw=True

    def tick(self):
        self.heartbeat.value=time.monotonic()
        try:
            while True:
                typ,data=self.events.get_nowait()
                if typ=='start':
                    self.current_id,kind=data
                    self.observe.set(False)
                    self.points=[];self.preview=False;self.status.set('正在记录：'+kind);self.redraw=True
                elif typ=='saved':
                    self.refresh_history();self.status.set('已保存：'+str(self.folder/data))
                    self.index_records()
                    if data==self.current_id:
                        try:self.points=read_curve(self.folder/data)
                        except (OSError,ValueError) as e:self.status.set('读取曲线失败：'+str(e))
                        self.redraw=True
                elif typ=='limits':
                    self.rig = replace(self.rig, angle_min_deg=data[0], angle_max_deg=data[1])
                    self.limit_label.config(text=self.limit_text())
                    self.status.set('位置范围已保存，下次启动自动加载')
                elif typ=='applied':
                    self.params=data
                    try:self.applied=all(float(self.variables[k].get())==v for k,v in data.items())
                    except ValueError:self.applied=False
                    self.feedback.config(text='当前草稿已生效' if self.applied else '已应用上次草稿')
                    self.preview=True;self.redraw=True
                else:self.status.set(str(data))
                if typ=='fatal':self.ended=True
        except Empty:pass
        try:
            while True:
                state,why,base,f,a,v,enabled,pattern,err,trial_id,live,self.angle_stamp,fresh=self.updates.get_nowait()
                self.state=state
                if self.base!=base:self.base=base;self.redraw=True
                self.group.configure(state='disabled' if state in ('运行中','使能中','停止中') else 'readonly')
                self.badge.config(text=f'{state}  ·  驱动使能 {int(enabled)}  ·  CAN 状态 {pattern}  ·  故障 {err}  {why}')
                self.angle_label.config(text=f'电机绝对角度：{fmt(math.degrees(a))}°')
                delta=math.degrees(a-base[1]) if base else None
                if fresh and all(math.isfinite(x) for x in (f,a,v)):
                    self.observed.append((time.monotonic(),None,f,None,v,delta))
                    if self.observe.get(): self.redraw=True
                elif self.observed:
                    self.observed.clear();self.redraw=True
                self.readout.config(text=f'实测拉力   {fmt(f)} N\n预紧力 F₀   {fmt(base[0] if base else None)} N\n相对角度   {fmt(delta)}°\n速度   {fmt(v)} rad/s')
                if live and trial_id==self.current_id and (not self.points or self.points[-1][0]<live[0]):
                    self.points.append(live);self.redraw=True
        except Empty:pass
        if time.monotonic() - self.angle_stamp > self.rig.feedback_timeout_ms / 1000 or self.ended:
            self.angle_label.config(text='电机绝对角度：等待新鲜 CAN 反馈')
        if self.redraw:
            shown=self.points
            if self.observe.get() and self.state!='运行中' and self.observed:
                t0=self.observed[0][0]
                shown=[(r[0]-t0,*r[1:]) for r in self.observed]
            self.plot.draw(shown,self.overlays.values(),self.params,self.base,self.mode.get()=='拉力跟踪' and self.preview)
            self.legend.config(text='本次实测 ━    目标 / 指令 ┄   '+ '   '.join(x[2] for x in self.overlays.values()))
            self.redraw=False
        if not self.process.is_alive():
            self.badge.config(text='控制进程已退出')
            self.ended=True
        self.root.after(50,self.tick)

    def close(self):
        self.stop.set()
        self.quit.set()
        self.root.withdraw()
        def wait():
            if self.process.is_alive():self.root.after(50,wait)
            else:
                self.process.join();self.root.destroy()
        wait()

def main():
    parser=argparse.ArgumentParser(description='SOL 实机调试站')
    parser.add_argument('--config',required=True,help='现场台架配置 INI 文件')
    parser.add_argument('--observe', action='store_true', help='打开只读观察与配置窗口')
    args=parser.parse_args()
    try:
        config_path=Path(args.config).expanduser().resolve()
        try:
            rig=None if args.observe else Rig.read(config_path)
        except (FileNotFoundError, ValueError, KeyError):
            rig=None
        folder=desktop()/'SOL电机调试记录'
        folder.mkdir(parents=True,exist_ok=True)
    except (ValueError,OSError,KeyError,configparser.Error) as e: parser.error(str(e))
    root=tk.Tk()
    if rig is None:
        from .observer import observe
        rig=observe(root,config_path,start_debug=not args.observe)
        if rig is None:
            root.destroy()
            return
    Window(root,rig,folder,config_path)
    root.mainloop()

if __name__=='__main__':
    main()

