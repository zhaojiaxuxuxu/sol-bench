"""Control quantities use N, rad, rad/s and seconds."""
import configparser
import math
import os
import re
from pathlib import Path
from tempfile import NamedTemporaryFile
from dataclasses import dataclass, asdict, fields

@dataclass(frozen=True)
class Rig:
    channel: int
    motor_id: int
    can_interface: str
    master_id: int
    sensor: str
    zero_raw: float
    newton_per_raw: float
    wind_sign: int
    angle_min_deg: float
    angle_max_deg: float
    max_force_n: float
    max_velocity_rad_s: float
    feedback_timeout_ms: float
    baseline_tolerance_n: float

    def save_limits(self, path):
        path = Path(path)
        lines = path.read_bytes().decode('utf-8-sig').splitlines(keepends=True)
        start = next((i for i, line in enumerate(lines) if line.strip() == '[sol]'), None)
        if start is None:
            raise ValueError('现场配置缺少 [sol]，位置范围未保存')
        end = next((i for i in range(start + 1, len(lines))
                    if lines[i].lstrip().startswith('[')), len(lines))
        section = ''.join(lines[start:end])
        for key in ('angle_min_deg', 'angle_max_deg'):
            pattern = rf'^([ \t]*{key}[ \t]*[=:][ \t]*)[^\r\n]*'
            section, count = re.subn(pattern, lambda m: m[1] + str(getattr(self, key)),
                                     section, flags=re.MULTILINE | re.IGNORECASE)
            if count == 0:
                section = section.rstrip('\r\n') + f'\n{key} = {getattr(self, key)}\n'
        temp = None
        try:
            with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
                temp = Path(stream.name)
                stream.write((''.join(lines[:start]) + section + ''.join(lines[end:])).encode())
                stream.flush()
                os.fsync(stream.fileno())
            if Rig.read(temp) != self:
                raise ValueError('现场配置已变化，请重启后再保存位置范围')
            temp.chmod(path.stat().st_mode)
            os.replace(temp, path)
        finally:
            if temp is not None:
                temp.unlink(missing_ok=True)

    @classmethod
    def read(cls, path):
        ini = configparser.ConfigParser(interpolation=None)
        with open(path, encoding='utf-8-sig') as f:
            ini.read_file(f)
        data = ini['sol']
        empty_limits = all(not data.get(key, '').strip() for key in ('angle_min_deg', 'angle_max_deg'))
        values={}
        for field in fields(cls):
            if empty_limits and field.name in ('angle_min_deg', 'angle_max_deg'):
                values[field.name] = 0.0
                continue
            try: values[field.name]=field.type(data[field.name].strip())
            except (KeyError,ValueError) as exc: raise ValueError(f'请在配置中填写 {field.name}') from exc
        rig=cls(**values)
        if not all(math.isfinite(v) for v in asdict(rig).values() if isinstance(v,float)):
            raise ValueError('配置中含有无效数值')
        if (rig.channel not in (1,2) or rig.sensor not in ('tension1','tension2')
                or rig.wind_sign not in (-1,0,1) or not 1<=rig.motor_id<=255
                or not 0<=rig.master_id<=255 or rig.motor_id==rig.master_id or not rig.can_interface
                or (not empty_limits and not -720<rig.angle_min_deg<rig.angle_max_deg<720)
                or rig.max_force_n<=0 or not 0<rig.max_velocity_rad_s<=5
                or not 0<rig.baseline_tolerance_n<rig.max_force_n
                or rig.newton_per_raw==0 or not 0<rig.feedback_timeout_ms<=500):
            raise ValueError('检查速度通道、CAN ID、力标定、绝对角度范围和保护限值')
        return rig

# 草稿参数。实际应用值写入每次试验的表格。
FIELDS = (
    ('jog','点动峰值(rad/s)',.05), ('pulse','点动时长(s)',.2),
    ('delta','拉力增量(N)',.5), ('rise','上升时间(s)',1.),
    ('hold','保持时间(s)',2.), ('fall','下降时间(s)',1.),
    ('kp','Kp [(rad/s)/N]',.02), ('ki','Ki [(rad/s)/(N·s)]',0.),
    ('kd','Kd [(rad/s)/(N/s)]',0.), ('tau','微分滤波时间(s)',.08))
DEFAULTS = {k:v for k,_,v in FIELDS}

def validate(p, rig):
    if set(p)!=set(DEFAULTS) or not all(math.isfinite(x) and x>=0 for x in p.values()):
        raise ValueError('各参数必须为非负有限数值')
    if not 0<p['jog']<=rig.max_velocity_rad_s or not .05<=p['pulse']<=5:
        raise ValueError('点动峰值需在限速内，时长为 0.05 至 5 秒')
    if min(p['rise'],p['fall'],p['tau'],p['delta'])<=0 or p['delta']>=rig.max_force_n:
        raise ValueError('请检查曲线增量、上升/下降时间和微分滤波时间')
    if p['rise']+p['hold']+p['fall']>300:
        raise ValueError('单次拉力试验最长 300 秒')

def reference(t,p,f0):
    # Cubic smoothstep gives zero slope at each endpoint.
    rise,hold,fall=p['rise'],p['hold'],p['fall']
    if t<rise: u=max(0.,t/rise)
    elif t<rise+hold: u=1.
    else: u=max(0.,1.-(t-rise-hold)/fall)
    return f0 + p['delta']*u*u*(3.-2.*u)

class PID:
    def __init__(self,force):
        self.integral=0.
        self.derivative=0.
        self.previous=force

    def step(self,target,force,dt,p,limit):
        error=target-force
        self.derivative += dt/(p['tau']+dt)*((force-self.previous)/dt-self.derivative)
        self.previous=force
        inc=p['ki']*error*dt
        pd=p['kp']*error-p['kd']*self.derivative
        proposed=pd+self.integral+inc
        if abs(proposed)<=limit or proposed*inc<0:
            self.integral=max(-limit,min(limit,self.integral+inc))
        return max(-limit,min(limit,pd+self.integral))

