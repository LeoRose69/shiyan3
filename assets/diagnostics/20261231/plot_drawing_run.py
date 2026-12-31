"""用中心线颜色展示逐点法兰反馈偏差。输入已存的普通绘画 CSV。"""
import os,sys
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
import numpy as np
from analyze_drawing_run import report

path=Path(sys.argv[1])
ss,t,cmd,fb,dz,pred,speed,dirs=report(path)
W,H=1580,1040
img=Image.new('RGB',(W*2,H*2),'#f3f7fa')
d=ImageDraw.Draw(img)
navy,muted,rule='#10314a','#4c6578','#d9e3eb'
rust,teal,purple='#b44b20','#006e83','#8246a0'
@lru_cache(maxsize=60)
def font(n,bold):
    return ImageFont.truetype(str(Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'/('msyhbd.ttc' if bold else 'msyh.ttc')),2*n)
def text(x,y,s,n=21,color=navy,anchor='lm',b=False):
    d.text((round(2*x),round(2*y)),s,font=font(n,b),anchor=anchor,fill=color)
def stroke(x,y,u,v,c=rule,w=1):
    d.line((round(2*x),round(2*y),round(2*u),round(2*v)),width=2*w,fill=c)
def box(x,y,u,v,c='white'):
    d.rounded_rectangle((2*x,2*y,2*u,2*v),24,fill=c)
def dot(x,y,c,r=5):
    d.ellipse(((x-r)*2,(y-r)*2,(x+r)*2,(y+r)*2),fill=c)
def paint(v):
    rgb=np.array([[134,48,16],[210,94,28],[234,165,92],[139,157,169],[69,158,187],[0,102,149],[29,58,122]])
    pos=np.clip(v+3,0,6)
    a=int(pos)
    return tuple(np.rint(rgb[a]+(pos-a)*(rgb[min(6,a+1)]-rgb[a])).astype(int))
text(47,59,'绘画时，法兰偏离了多少？',37,b=True)
text(1530,57,f'真机   /   {len(np.unique(ss))} 段   /   {len(dz):,} 条笔内记录',23,muted,'rm')
span=np.ptp(cmd[:,2])
extent='小于 0.0001' if span<.0001 else f'为 {span:.4f}'
text(48,115,f'以每帧指令 Z 为基准     ·     反馈较高为正值，较低为负值     ·     指令 Z 中位数 {np.median(cmd[:,2]):.3f} mm，变化幅度{extent} mm',22,muted)
box(46,162,775,921)
box(796,162,1534,428)
box(796,452,1534,921)
text(78,204,'按指令 XY 位置查看偏差',25,b=True)
text(743,205,'上方为 +Y，右侧为 +X',18,muted,'rm')
a=cmd[:,:2].min(axis=0);b=cmd[:,:2].max(axis=0)
zoom=511/max(b-a)
xy=(cmd[:,:2]-(a+b)/2)*[zoom,-zoom]+[408,518]
for i in range(1,len(xy)):
    if ss[i]==ss[i-1] and t[i]-t[i-1]<25:
        stroke(*xy[i-1],*xy[i],paint(dz[i]),4)
for k,letter,offset,col in [(np.argmin(dz),'低',-1,rust),(np.argmax(dz),'高',1,teal)]:
    x,y=xy[k]
    xlab=x+(37 if x<408 else -37)
    ylab=y+offset*31
    stroke(x,y,xlab,ylab,col,2)
    dot(x,y,col,6);dot(xlab,ylab,col,17)
    text(xlab,ylab,letter,17,'white','mm',True)
for xx in range(571):stroke(122+xx,840,122+xx,859,paint(6*xx/570-3),2)
for i,s in enumerate(['≤ −3','−2','−1','0','+1','+2','≥ +3']):
    text(122+i*95,884,s,18,muted,'mm')
text(746,850,'mm',17,muted,'rm')
text(827,204,'反馈 Z 减去指令 Z',25,b=True)
for x,mask,k,title,color in [(831,None,dz.argmin(),'最低点',rust),(1067,None,dz.argmax(),'最高点',teal),(1306,None,None,'±1 mm 以内',navy)]:
    text(x,260,title,20,muted)
    if k is not None:
        text(x,309,f'{dz[k]:+.3f} mm',28,color,b=True)
        text(x,364,f'第 {ss[k]} 段 · {t[k]*.001:.1f} 秒',18,muted)
    else:
        text(x,309,f'{np.mean(abs(dz)<=1)*100:.2f}%',28,color,b=True)
        text(x,364,'按采样点计',18,muted)
text(827,498,'真机与旧参数模型',25,b=True)
text(1503,498,'单位  mm',18,muted,'rm')
text(827,550,'组别',18,muted)
for x,s in [(1042,'真机均值'),(1186,'预测均值'),(1338,'平均绝对差'),(1499,'最大绝对差')]:
    text(x,550,s,18,muted,'rm')
for i,label in enumerate(['+Y','-Y','+X','-X','全部']):
    y=604+52*i
    stroke(828,y-26,1500,y-26)
    m=dirs==label if i<4 else ss>0
    text(827,y,label.replace('-','−'),21,navy,b=True)
    if not m.any():continue
    err=abs(dz[m]-pred[m])
    for x,val in [(1042,f'{dz[m].mean():+.3f}'),(1186,f'{pred[m].mean():+.3f}'),(1338,f'{err.mean():.3f}'),(1499,f'{err.max():.3f}')]:
        text(x,y,val.replace('-','−'),21,navy,'rm',i==4)
text(827,878,'分向统计取距坐标轴 15° 内、速度 ≥ 0.5 mm/s 的样本。全部含斜线和启停。',17,muted)
text(47,963,'模型沿用早先 1 mm/s 悬空数据的参数。每段以首帧指令为初值，段间不插值，衔接处可能放大预测误差。',20,muted)
text(47,1004,'法兰位置由关节角正解得到。笔尖离板距离、笔头形变与实际受力需要独立测量。',20,muted)
img.resize((W,H),Image.Resampling.LANCZOS).save(path.with_suffix('.png'))
