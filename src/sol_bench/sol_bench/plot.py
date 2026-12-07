import math
import tkinter as tk
from .model import reference

TEAL='#00766e'
PALETTE=('#c16b16','#7856ae','#3a70b2','#ae4773','#688335')
class Traces(tk.Canvas):
    def __init__(self,parent):
        super().__init__(parent,bg='white',highlightthickness=0,width=510,height=375)

    def draw(self,points,previous,p,base,preview):
        self.delete('all')
        w,h=self.winfo_width(),self.winfo_height()
        if w<150 or h<120: return
        series=[(points,TEAL,'本次')]+list(previous)
        duration=max([1]+[s[-1][0] for s,_,_ in series if s])
        ref=[]
        if preview and base:
            end=p['rise']+p['hold']+p['fall']
            ref=[(end*i/100,reference(end*i/100,p,base[0])) for i in range(101)]
            duration=max(duration,end)
        left,right=68,w-17
        top=10
        height=(h-32)/3
        for k,(name,actual,target) in enumerate([('拉力 (N)',2,1),('角速度 (rad/s)',4,3),('相对角度 (°)',5,None)]):
            y0=top+k*height+17
            y1=top+(k+1)*height-9
            curves=[]
            for s,color,label in series:
                # Preserve peaks when reducing dense archived curves for the display.
                for index in ([target,actual] if target is not None else [actual]):
                    vals=[(r[0],r[index]) for r in s if r[index] is not None and math.isfinite(r[index])]
                    if len(vals)>2*(right-left):
                        step=math.ceil(len(vals)/(right-left))
                        slim=[]
                        for j in range(0,len(vals),step):
                            segment=vals[j:j+step]
                            slim.extend(sorted([min(segment,key=lambda z:z[1]),max(segment,key=lambda z:z[1])]))
                        vals=slim
                    curves.append((vals,color,index==target))
            if k==0 and ref: curves.append((ref,'#435466',True))
            values=[v for line,_,_ in curves for _,v in line]
            lo,hi=(min(values),max(values)) if values else (0.,1.)
            pad=max((hi-lo)*.12, .005 if k==1 else .05)
            lo-=pad
            hi+=pad
            self.create_text(8,y0-10,text=name,anchor='w',fill='#293e48')
            for i in range(3):
                y=y1+(y0-y1)*i/2
                self.create_line(left,y,right,y,fill='#dbe3e6')
                self.create_text(left-5,y,anchor='e',text=f'{lo+(hi-lo)*i/2:.3g}',fill='#51646d')
            for i in range(5):
                x=left+(right-left)*i/4
                self.create_line(x,y0,x,y1,fill='#edf1f1')
                if k==2: self.create_text(x,y1+10,text=f'{duration*i/4:.2g}',fill='#51646d')
            for vals,color,dashed in curves:
                coords=[]
                for t,v in vals: coords.extend((left+(right-left)*t/duration,y1-(y1-y0)*(v-lo)/(hi-lo)))
                if len(coords)>=4:
                    self.create_line(*coords,fill=color,width=2,dash=(5,4) if dashed else ())
        self.create_text(w-10,h-9,text='时间 (s)',anchor='e',fill='#51646d')

