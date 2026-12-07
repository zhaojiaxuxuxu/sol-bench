"""Dedicated control process. UI and plotting do not schedule motor writes."""
from dataclasses import replace
import math
import time
from pathlib import Path
from queue import Empty, Full
from .model import PID,reference,validate,DEFAULTS
from .record import Record,record_applied

JOBS={'pos':'正向点动','neg':'负向点动','track':'拉力跟踪'}

def run(rig, root, commands, updates, events, stop, quit_event, heartbeat, config_path):
    from .transport import Transport
    bus=None
    rec=None
    state='观察'
    base=None
    job=''
    p=dict(DEFAULTS)
    p['jog']=min(p['jog'],rig.max_velocity_rad_s)
    p['delta']=min(p['delta'],rig.max_force_n/4)
    armed_at=started=stop_at=last_ui=0.
    reason=''
    last_angle=None
    cmd=0.
    ref=None
    live=None
    trial_id=''
    def finish(message):
        nonlocal rec
        if rec is not None:
            obj,rec=rec,None
            obj.close(message)
            events.put(('saved',obj.folder.name))
    def disable(message,now):
        nonlocal state,stop_at,reason,cmd,ref
        if state!='停止中': stop_at=now
        state='停止中'
        reason=message
        cmd,ref=0.,None
        bus.send(0.,False)
        finish(message)
    try:
        bus=Transport(rig)
        last=time.monotonic()
        next_tick=last
        while True:
            now=time.monotonic()
            dt=max(1e-5,now-last)
            last=now
            bus.poll()
            now=time.monotonic()
            problem=bus.health(now)
            if last_angle is not None and math.isfinite(bus.angle) and abs(bus.angle-last_angle)>math.pi:
                base=None
                problem='角度跳变，重新检查零位'
            if math.isfinite(bus.angle): last_angle=bus.angle
            if problem and (now-bus.ct>.5 or now-bus.ft>.5): base=None
            closing=quit_event.is_set() or now-heartbeat.value>2.
            pressed=stop.is_set()
            if pressed: stop.clear()
            if state in ('使能中','已就绪','运行中'):
                if pressed or closing or problem or dt>.05 or now-heartbeat.value>.45:
                    disable(problem or ('操作停止' if pressed else '控制或界面超时'),now)
                elif state=='使能中' and now-armed_at>.6:
                    disable('未收到使能确认',now)
                elif state in ('已就绪','运行中') and (bus.pattern!=2 or not bus.enabled):
                    disable('运行状态丢失',now)
                elif state=='已就绪' and now-armed_at>20:
                    disable('空闲自动失能',now)
            if closing and state=='观察': break
            for _ in range(16):
                try: action,when,args=commands.get_nowait()
                except Empty: break
                if pressed or closing or state=='停止中' or now-when>.4: continue
                try:
                    if action=='limits':
                        if state!='观察' or bus.enabled or bus.pattern!=0 or max(now-bus.ct,now-bus.st)>rig.feedback_timeout_ms/1000:
                            raise ValueError('请在反馈正常、电机失能时应用位置范围')
                        low, high = args
                        if not -720 < low < math.degrees(bus.angle) < high < 720:
                            raise ValueError('上下限必须在 (-720°, 720°) 内，并包含当前绝对角度')
                        candidate = replace(rig, angle_min_deg=low, angle_max_deg=high)
                        candidate.save_limits(config_path)
                        rig = candidate
                        bus.rig = rig
                        problem = bus.health(now)
                        events.put(('limits', (low, high)))
                    elif action=='params':
                        if state!='观察' and state!='已就绪': raise ValueError('请在两次试验之间应用参数')
                        validate(args,rig)
                        record_applied(Path(root),rig,args,base)
                        p=dict(args)
                        events.put(('applied',p))
                    elif action=='baseline':
                        if state!='观察' or problem or bus.enabled or bus.pattern==2 or abs(bus.velocity)>.025:
                            raise ValueError(problem or '请在卷筒静止、失能时记录基线')
                        base=(bus.force,bus.angle)
                        events.put(('info','已记录实测预紧力与卷筒零位'))
                    elif action=='arm':
                        if state!='观察' or problem or bus.enabled or bus.pattern!=0:
                            raise ValueError(problem or '通道已在运行或尚未完成停机')
                        state='使能中'
                        armed_at=now
                        reason=''
                    elif action in JOBS:
                        if state!='已就绪' or problem: raise ValueError(problem or '请先零目标使能并等候实机确认')
                        validate(p,rig)
                        if action in ('pos','neg'):
                            travel=(1 if action=='pos' else -1)*p['jog']*p['pulse']/2
                            if not rig.angle_min_deg<math.degrees(bus.angle+travel)<rig.angle_max_deg:
                                raise ValueError('点动指令的预计终点超出现场行程边界')
                        if action=='track':
                            if not rig.wind_sign: raise ValueError('请用点动确认方向，在配置中填写 wind_sign 后重开上位机')
                            if base is None: raise ValueError('请先在失能时记录拉力与角度基线')
                            if base[0]+p['delta']>=rig.max_force_n: raise ValueError('参考峰值达到保护限值')
                            if abs(bus.force-base[0])>rig.baseline_tolerance_n: raise ValueError('起始力偏离预紧力，请恢复台架起点')
                            if not any(p[k]>0 for k in ('kp','ki','kd')): raise ValueError('PID 参数全为零')
                        origin=base[1] if base else bus.angle
                        rec=Record(Path(root),JOBS[action],p,rig,base,bus.angle,bus.force)
                        trial_id=rec.folder.name
                        live=None
                        pid=PID(bus.force)
                        job=action
                        state='运行中'
                        started=time.monotonic()
                        events.put(('start',(trial_id,JOBS[job])))
                except (ValueError,OSError) as e:
                    events.put(('info',str(e)))
                    if isinstance(e,OSError) and state!='观察': disable('记录失败',now)
            if state in ('使能中','已就绪','运行中') and (
                    time.monotonic()-now>.04 or stop.is_set() or quit_event.is_set()):
                disable('停止请求或控制周期延迟',time.monotonic())
            if state=='停止中':
                bus.send(0.,False)
                if (now-stop_at>.1 and bus.ct>stop_at and bus.st>stop_at
                        and bus.pattern!=2 and not bus.enabled):
                    state='观察'
                elif now-stop_at>1.5 and closing: break
            elif state=='使能中':
                bus.send(0.,True)
                if bus.pattern==2 and bus.enabled: state='已就绪'
            elif state=='已就绪':
                bus.send(0.,True)
            elif state=='运行中':
                t=max(0.,time.monotonic()-started)
                duration=(p['rise']+p['hold']+p['fall']) if job=='track' else p['pulse']
                final=t>=duration
                if job=='track':
                    ref=reference(t,p,base[0])
                    cmd=rig.wind_sign*pid.step(ref,bus.force,dt,p,rig.max_velocity_rad_s)
                else:
                    ref=None
                    cmd=(1 if job=='pos' else -1)*p['jog']*max(0.,1.-abs(2*t/duration-1))
                if final: cmd=0.
                bus.send(cmd,True)
                live=(t,ref,bus.force,cmd,bus.velocity,math.degrees(bus.angle-origin))
                rec.sample((*live,bus.angle,bus.raw,bus.torque,bus.temp,bus.sequence,bus.stamp,
                            bus.force_count,bus.error,bus.pattern,int(bus.enabled),
                            round((now-bus.ft)*1000,2),round((now-bus.ct)*1000,2)))
                if final:
                    finish('完成')
                    state='已就绪'
                    armed_at=now
            if now-last_ui>=.04:
                sample=(state,problem or reason,base,bus.force,bus.angle,bus.velocity,bus.enabled,
                        bus.pattern,bus.error,trial_id,live,bus.ct,
                        max(now-bus.ft,now-bus.ct)<=rig.feedback_timeout_ms*.001)
                try: updates.put_nowait(sample)
                except Full: pass
                last_ui=now
            next_tick=max(next_tick+.01,time.monotonic())
            time.sleep(max(0.,next_tick-time.monotonic()))
    except Exception as e:
        events.put(('fatal',f'{type(e).__name__}：{e}'))
    finally:
        if bus is not None and state!='观察':
            for _ in range(15):
                try: bus.send(0.,False)
                except Exception: break
                time.sleep(.01)
        if rec is not None:
            try: finish('中断')
            except Exception as e: events.put(('fatal',str(e)))
        if bus is not None:
            bus.close()

