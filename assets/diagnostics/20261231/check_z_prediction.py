"""复用旧 +Y 短程估参，离线检验不同方向、速度、行程的未补偿法兰 Z。"""
from pathlib import Path
import csv
import sys
import os
import numpy as np

root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parents[2]/'.verify_tmp'))
from check_draw_response import predict, angles, z_mm
with (root/'response-holdout.csv').open(encoding='utf-8-sig') as f:
    fit=next(csv.DictReader(f))
assert fit['set']=='fit' and fit['leg']=='+Y'
j2,j3,j4=(float(fit[f'j{i}_ms']) for i in (2,3,4))
assert (j2,j3,j4)==(145.2,75.,77.3)
tau=[j3,j2,j3,j4,j3,j3]
sources=['Y-124039.csv','X-123827.csv']+sorted(p.name for p in root.glob('[XY]-v1[345]-*.csv'))+['ipc-D-8d3a5dc83c20.csv']
summary=[]
def check(leg,file):
    def col(key):return np.array([float(r[key]) for r in leg])
    assert all(r['source']=='ethercat' and r['phase']=='move' for r in leg)
    t=col('t_ms')
    assert np.all(np.diff(t)>0)
    axis='X' if leg[0]['mode']=='X' else 'Y'
    s=col(axis+'cmd_mm')
    u=(s-s[0])/(s[-1]-s[0])
    mid=(u>.2)&(u<.8)
    # predict() 只使用各段首帧指令、六轴指令序列和采样时刻，不含被检验段反馈。
    inputs=[{k:r[k] for k in ['t_ms']+[f'qcmd_deg_{j}' for j in range(1,7)]} for r in leg]
    predicted=np.array(predict(inputs,tau))
    actual=col('dZ_mm')
    assert np.max(abs(col('Zfb_mm')-col('Zcmd_mm')-actual))<2e-6
    for src in ['cmd','fb']:
        assert max(abs(z_mm(angles(r,src))-float(r[f'Z{src}_mm'])) for r in leg)<1e-5
    error=predicted-actual
    def peak(arr):return arr[np.argmax(abs(arr))]
    def rms(x):return np.sqrt(np.mean(x*x))
    marker='fit' if file=='Y-124039.csv' and leg[0]['stroke']=='1' else 'test'
    row=dict(file=file,set=marker,stroke=leg[0]['stroke'],axis=('+' if s[-1]>s[0] else '-')+axis,
             speed_mm_s=round(abs(np.polyfit(t[mid]/1000,s[mid],1)[0]),3),n=len(leg),
             mid_actual=actual[mid].mean(),mid_predicted=predicted[mid].mean(),
             peak_actual=peak(actual),peak_predicted=peak(predicted),mae=abs(error).mean(),rmse=rms(error),
             worst=abs(error).max(),worst_t_ms=t[np.argmax(abs(error))],ideal_rmse=rms(actual),
             time_peak_actual_ms=t[np.argmax(abs(actual))],time_peak_predicted_ms=t[np.argmax(abs(predicted))],
             predicted_at_actual_peak=predicted[np.argmax(abs(actual))],max_dt_ms=max(np.diff(t)))
    summary.append({k:(round(float(v),7) if isinstance(v,(float,np.floating)) else v) for k,v in row.items()})
    return t,actual,predicted

for file in sources:
    with (root/file).open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
    for stroke in ('1','2'):
        leg=[r for r in rows if r['phase']=='move' and r['stroke']==stroke]
        if file.startswith('ipc-D-'):
            if stroke=='2': continue  # 第二段只有开头 20 条。
            assert len(leg)==265
            drawing=check(leg,file)
        else:
            check(leg,file)


with (root/'z-model-check.csv').open('w',encoding='utf8',newline='') as f:
    out=csv.DictWriter(f,fieldnames=list(summary[0]))
    out.writeheader()
    out.writerows(summary)
for r in summary:
    print(r['file'],r['axis'],r['speed_mm_s'],r['n'],*[round(r[k],4) for k in ('mid_actual','mid_predicted','peak_actual','peak_predicted','mae','rmse','worst')])
print('drawing',summary[-1])
t,actual,predicted=drawing
with (root/'z-model-first-stroke.csv').open('w',encoding='utf8',newline='') as f:
    out=csv.writer(f)
    out.writerow(['t_ms','observed_dZ_mm','predicted_dZ_mm','prediction_minus_observation_mm'])
    for values in zip(t,actual,predicted,predicted-actual):
        out.writerow([round(x,7) for x in values])
print('vs 284.5 if reference',sum(abs(float(r['Zfb_mm'])-284.5)<=1 for r in rows),len(rows),
      'above 2',sum(float(r['Zfb_mm'])-284.5>2 for r in rows))
from PIL import Image,ImageDraw,ImageFont
img=Image.new('RGB',(2760,1740),'#f5f8fa')
d=ImageDraw.Draw(img)
navy,dim,teal,rust='#12334b','#4a6477','#00766e','#ad4721'
def text(x,y,label,size=20,color=navy,anchor='lm',bold=False):
    fn='msyhbd.ttc' if bold else 'msyh.ttc'
    font=ImageFont.truetype(str(Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'/fn),size*2)
    d.text((2*x,2*y),label,fill=color,anchor=anchor,font=font)
def line(x,y,u,v,color,width=1):
    d.line((2*x,2*y,2*u,2*v),fill=color,width=width*2)
def dot(x,y,color,r=6):
    d.ellipse((2*(x-r),2*(y-r),2*(x+r),2*(y+r)),fill=color)
x=lambda ms:124+ms*1190/2640
y=lambda mm:201-mm*386
text(52,59,'−Y 第一段   |   法兰高度的预测与实测',35,bold=True)
text(1322,59,'24.2 mm     /     约 10 mm/s     /     265 个采样点',22,dim,'rm')
text(53,121,'相对指令的 Z 偏差（mm）',22)
for xx,c,label in [(721,rust,'真机关节反馈回算'),(1020,teal,'旧参数预测，未重新拟合')]:
    line(xx,121,xx+44,121,c,4)
    text(xx+54,121,label,20,c)
d.rectangle((248,362,2628,1174),fill='white')
for i in range(6):
    yy=y(-i/5)
    line(124,yy,1314,yy,'#d6dfe6' if i else '#8b9ba7')
    text(106,yy,format(-i/5,'.1f'),19,dim,'rm')
for i in range(0,2501,500):
    text(x(i),616,f'{i/1000:g}',19,dim,'mm')
text(1318,618,'秒',18,dim,'rm')
for arr,color in [(actual,rust),(predicted,teal)]:
    d.line([(2*x(a),2*y(b)) for a,b in zip(t,arr)],fill=color,width=7)
k=np.argmax(abs(actual-predicted))
xx,yy=x(t[k]),y(actual[k])
line(xx,yy,xx,y(predicted[k]),navy,2)
for arr,c in [(actual,rust),(predicted,teal)]:dot(xx,y(arr[k]),c,5)
line(xx+4,yy+19,xx+75,yy+10,navy,1)
text(xx+85,yy+8,'0.23 秒时相差 0.146 mm，为全段最大值',21,navy,bold=True)
k=np.argmin(actual)
xx,yy=x(t[k]),y(actual[k])
dot(xx,yy,rust)
line(xx,yy,xx+90,yy-181,rust,2)
text(xx+100,yy-195,'反馈最低 −0.899 mm',22,rust,bold=True)
text(xx+100,yy-160,'同一时刻预测 −0.782 mm',21,teal)
line(52,660,1325,660,'#c7d4da')
text(54,710,'逐点平均绝对差 0.036 mm',25,bold=True)
text(522,710,'中段均值相差 0.023 mm',25,bold=True)
text(1325,710,'最低值相差 0.113 mm',25,navy,'rm',True)
text(54,775,'中段取指令行程的 20% 至 80%。预测仅使用指令角和采样时刻，参数取自较早的 1 mm/s 悬空记录。',21,dim)
text(54,815,'两条曲线均为法兰高度。笔尖与板面间隙、笔头压缩量和接触力尚无同步测量。',21,dim)
img.resize((1380,870),Image.Resampling.LANCZOS).save(root/'z-model-first-stroke.png')
