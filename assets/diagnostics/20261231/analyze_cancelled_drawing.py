"""Read-only analysis of the archived cancelled drawing. Python + NumPy + Pillow."""
from pathlib import Path
import csv
import hashlib
import os
import sys
import numpy as np
from PIL import Image, ImageDraw, ImageFont

folder = Path(__file__).resolve().parent
sys.path.insert(0,str(folder/'compensation-v15'))
from study import fk

p = folder/'ipc-D-8d3a5dc83c20.csv'
assert hashlib.sha256(p.read_bytes()).hexdigest() == '8d3a5dc83c20b19c0743cf2fab8f379754e7c22d968be79b34aa6f46161d6a78'
with p.open(encoding='utf-8-sig',newline='') as f:
    rows=list(csv.DictReader(f))
def col(key):
    return np.array([float(r[key]) for r in rows])
assert len(rows)==285 and all(r['phase']=='move' and r['mode']=='D' and r['source']=='ethercat' for r in rows)
legs=col('stroke')
assert np.array_equal(legs,np.r_[np.ones(265),np.full(20,2)])
t=col('t_ms')
q,fb=[np.column_stack([col(f'q{src}_deg_{i}') for i in range(1,7)]) for src in ['cmd','fb']]
cmd,actual=fk(q)[0],fk(fb)[0]
dz=col('dZ_mm')
assert np.max(np.abs(actual[:,2]-cmd[:,2]-dz))<2e-5
for pos,suffix in [(cmd,'cmd_mm'),(actual,'fb_mm')]:
    assert np.max(np.abs(pos-np.column_stack([col(a+suffix) for a in 'XYZ'])))<1e-5
first=legs==1
last=np.flatnonzero(first)[-1]
y=col('Ycmd_mm')
u=(y-y[0])/(y[last]-y[0])
mid=first & (u>.2) & (u<.8)
for a in ('Ycmd_mm','Yfb_mm'):
    print(a,'mid slope',np.polyfit(t[mid]/1000,col(a)[mid],1)[0])
peaki=dz.argmin()
print('t (ms), Y feedback, Z cmd/fb and dZ at minimum',t[peaki],actual[peaki,1],cmd[peaki,2],actual[peaki,2],dz[peaki])
print('Zcmd range',np.ptp(col('Zcmd_mm')[first]),'central mean',dz[mid].mean(),'final',dz[-1])
over=np.flatnonzero(first & (dz<-.5))
assert np.array_equal(over,np.arange(31,265))
print('dZ below -0.5',len(over),'samples from',t[over[0]],'through',t[over[-1]],'ms')
lag=[]
for j in (1,2):
    sign=np.sign(q[last,j]-q[0,j])
    assert np.all(np.diff(sign*q[first,j])>0)
    crossing=np.interp(sign*fb[mid,j],sign*q[first,j],t[first])
    lag.append(np.median(t[mid]-crossing))
    print('J',j+1,'ms',lag[-1])
print('gap ms',lag[0]-lag[1])
print('axis effects at minimum (mm)',[rows[peaki][f'single_axis_dZ_mm_{i}'] for i in (2,3,4)])
print('max joint tracking error, deg',np.max(np.abs(q-fb)))
# No interpolation between strokes. Unknown contact status.
im=Image.new('RGB',(2800,1760),'#F4F7F9')
d=ImageDraw.Draw(im)
fonts=Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'
navy,gray,rust,teal='#102F46','#455F73','#AC422A','#006D6B'
def text(x,y,s,size=22,c=navy,anchor='lm',bold=False):
    font=ImageFont.truetype(str(fonts/('msyhbd.ttc' if bold else 'msyh.ttc')),size*2)
    d.text((x*2,y*2),s,font=font,fill=c,anchor=anchor)
def line(x0,y0,x1,y1,c,w=1):
    d.line((2*x0,2*y0,2*x1,2*y1),fill=c,width=2*w)
def rect(x0,y0,x1,y1,c):
    d.rectangle((2*x0,2*y0,2*x1,2*y1),fill=c)
x=lambda ms: 135+ms*.4
z=lambda mm: 230-400*mm
text(55,56,'绘画中止前的法兰高度偏差',38,bold=True)
text(1346,56,'真机记录   /   285 条快照',24,gray,'rm')
text(55,117,'反馈 Z − 指令 Z（mm）',24)
text(1346,117,'第 1 段沿 −Y 走约 24.2 mm    ·    中段约 10 mm/s',23,gray,'rm')
rect(x(0),z(.1),x(3000),z(-1),'white')
rect(x(t[last]),z(.1),x(t[last+1]),z(-1),'#DFE6EB')
for tick in range(-10,1,2):
    v=tick/10
    line(x(0),z(v),x(3000),z(v),teal if tick==0 else '#D6E1E7',2 if tick==0 else 1)
    text(x(0)-18,z(v),f'{v:.1f}',21,gray,'rm')
for ms in range(0,3001,500):
    text(x(ms),655,f'{ms/1000:g}',21,gray,'mm')
for xx in range(135,1335,18):
    line(xx,z(-.5),xx+10,z(-.5),'#C78333',2)
text(156,z(-.5)+24,'−0.5',21,'#894C16')
for ids in [np.flatnonzero(first),np.flatnonzero(~first)]:
    d.line([(x(t[i])*2,z(dz[i])*2) for i in ids],fill=rust,width=7)
text(605,204,'第 1 段    −Y',23,teal,'mm',True)
text(1287,204,'第 2 段',20,teal,'mm',True)
xx,yy=x(t[peaki]),z(dz[peaki])
line(xx,yy,xx+60,yy-110,rust,2)
d.ellipse(((xx-7)*2,(yy-7)*2,(xx+7)*2,(yy+7)*2),fill=rust)
text(xx+70,yy-112,'最低 −0.899 mm',24,rust,bold=True)
text(1340,692,'经过时间（秒）',20,gray,'rm')
text(55,703,'灰区为分段记录间隔，未插值。虚线是旧版 0.5 mm 偏差检查的下界。',21,gray)
line(55,740,1345,740,'#BACBD5')
text(55,782,'第一段指令 Z 为 284.500 mm，中段反馈平均低约 0.802 mm。',26,navy,bold=True)
text(55,836,'高度由关节编码器正解得到。触纸状态未知，曲线无法给出笔尖间隙或受力。',22,gray)
im.resize((1400,880),Image.Resampling.LANCZOS).save(p.with_suffix('.png'))
