import csv
import os
import re
import tempfile
from datetime import datetime
from pathlib import Path
from uuid import uuid4
from dataclasses import asdict
from .model import FIELDS

RIG_NAMES = dict(channel='ROS速度通道',motor_id='电机CAN编号',master_id='主机CAN编号',
                can_interface='CAN接口',sensor='拉力字段',zero_raw='空载原值',
                newton_per_raw='标定系数(N/原值)',wind_sign='收绳方向',
                angle_min_deg='角度下限(°)',angle_max_deg='角度上限(°)',
                max_force_n='拉力限值(N)',max_velocity_rad_s='速度限值(rad/s)',
                feedback_timeout_ms='反馈超时(ms)',baseline_tolerance_n='基线容差(N)')
COLUMNS = ('相对时间(s)','目标拉力(N)','实测拉力(N)','下发速度(rad/s)','实测速度(rad/s)',
           '相对角度(°)','绝对角度(rad)','传感器原值','电机力矩(N·m)','温度(°C)',
           'STM32序号','MCU时间(us)','拉力解析计数','故障位','运行状态','主机使能',
           '拉力数据年龄(ms)','CAN反馈年龄(ms)')

def desktop():
    config=Path(os.environ.get('XDG_CONFIG_HOME',Path.home()/'.config'))/'user-dirs.dirs'
    if config.is_file():
        for line in config.read_text(encoding='utf-8').splitlines():
            match=re.fullmatch(r'\s*XDG_DESKTOP_DIR="([^"]+)"\s*',line)
            if match:
                path=Path(match[1].replace('${HOME}',str(Path.home())).replace('$HOME',str(Path.home())))
                if path.is_absolute(): return path
    chinese=Path.home()/'桌面'
    return chinese if chinese.is_dir() else Path.home()/'Desktop'

def write_meta(folder,data):
    with tempfile.NamedTemporaryFile(mode='w',newline='',encoding='utf-8-sig',suffix='.tmp',
                                     dir=folder,delete=False) as f:
        csv.writer(f).writerows([data.keys(),data.values()])
    os.replace(f.name,folder/'参数.csv')

class Record:
    def __init__(self,root,kind,p,rig,base,angle,force):
        now=datetime.now().astimezone()
        self.folder=root/(now.strftime('%Y%m%d_%H%M%S_%f')+'_'+uuid4().hex[:6])
        self.folder.mkdir(parents=True,exist_ok=False)
        self.meta={'试验编号':self.folder.name,'开始时间':now.isoformat(timespec='milliseconds'),
                   '对象':'SOL','试验类型':kind,'结果':'记录中（若进程意外退出请检查曲线）',
                   '基线已记录':'是' if base else '否','预紧力(N)':base[0] if base else '',
                   '参考零位(rad)':base[1] if base else angle,'起始拉力(N)':force}
        self.meta.update({RIG_NAMES[k]:v for k,v in asdict(rig).items()})
        self.meta.update({label:p[k] for k,label,_ in FIELDS})
        write_meta(self.folder,self.meta)
        self.file=(self.folder/'曲线.csv').open('x',encoding='utf-8-sig',newline='')
        self.writer=csv.writer(self.file)
        self.writer.writerow(COLUMNS)
        self.file.flush()
        self.count=0

    def sample(self,row):
        self.writer.writerow(row)
        self.count+=1
        if self.count%10==0: self.file.flush()

    def close(self,reason):
        self.file.close()
        self.meta.update({'结果':reason,'结束时间':datetime.now().astimezone().isoformat(timespec='milliseconds'),
                          '记录行数':self.count})
        write_meta(self.folder,self.meta)

def record_applied(root,rig,params,base):
    row={'应用时间':datetime.now().astimezone().isoformat(timespec='milliseconds'),
         '对象':'SOL','ROS速度通道':rig.channel,'电机CAN编号':rig.motor_id,
         '拉力字段':rig.sensor,'预紧力(N)':base[0] if base else '',
         '参考零位(rad)':base[1] if base else ''}
    row.update({label:params[key] for key,label,_ in FIELDS})
    with (root/'参数调整记录.csv').open('a',encoding='utf-8-sig',newline='') as f:
        if os.name=='posix':
            import fcntl
            fcntl.flock(f,fcntl.LOCK_EX)
        f.seek(0,os.SEEK_END)
        writer=csv.DictWriter(f,fieldnames=list(row))
        if f.tell()==0: writer.writeheader()
        writer.writerow(row)
        f.flush()

def history(root):
    result=[]
    for path in sorted(root.glob('20*/参数.csv'),reverse=True):
        try:
            with path.open(encoding='utf-8-sig',newline='') as f:
                data=next(csv.DictReader(f))
            if data.get('试验编号')==path.parent.name:
                result.append((path.parent,data))
        except (OSError,ValueError,StopIteration,csv.Error): continue
    return result

def read_curve(path):
    with (path/'曲线.csv').open(encoding='utf-8-sig',newline='') as f:
        reader=csv.reader(f)
        next(reader,None)
        return [tuple(float(v) if v else None for v in row[:6])
                for row in reader if len(row)>=6]

def update_index(root):
    records=[m for _,m in history(root)]
    titles=list(dict.fromkeys(k for m in records for k in m))
    if not titles: titles=['试验编号','开始时间','试验类型','结果']
    with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8-sig',newline='',
                                     dir=root,delete=False) as f:
        writer=csv.DictWriter(f,fieldnames=titles)
        writer.writeheader()
        writer.writerows(records)
    os.replace(f.name,root/'试验参数汇总.csv')

