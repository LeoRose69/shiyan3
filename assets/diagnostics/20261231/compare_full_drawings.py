"""对照同一图稿的笔内法兰记录和已归档的成品照片。只处理本地文件。"""
from pathlib import Path
import argparse, csv, os, json, itertools
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps
from analyze_drawing_run import data, read, predict, report

ROOT=Path(__file__).resolve().parent
Z0, OFF = 283.5, 285.0  # 本次用户现场观察，仅用于分析
with (ROOT/'acrylic-reference-path.csv').open(encoding='utf-8-sig') as f:
    pattern=list(csv.DictReader(f))
def points(i):
    return np.array([[float(r['x_mm']),float(r['y_mm'])] for r in pattern
                     if int(r['stroke'])==i and r['action']!='up'])
assert sum(r['action']=='move' for r in pattern)==13
assert sum(r['action']!='up' for r in pattern)==914
print('Reference length',sum(np.linalg.norm(np.diff(points(i),axis=0),axis=1).sum() for i in range(1,22)))

def check_path(legs):
    worst=0.
    for s,t,cmd,fb,dz,pred,speed,dirs in legs:
        p=points(s)
        assert np.linalg.norm(cmd[0,:2]-p[0])<.02 and np.linalg.norm(cmd[-1,:2]-p[-1])<.02
        u=np.diff(p,axis=0)
        for chunk in np.array_split(cmd[:,:2],len(cmd)//256+1):
            v=chunk[:,None,:]-p[None,:-1,:]
            h=np.clip((v*u).sum(axis=2)/np.maximum(1e-18,(u*u).sum(axis=1)),0,1)
            dist=np.linalg.norm(v-u*h[:,:,None],axis=2).min(1)
            worst=max(worst,float(dist.max()))
    print('Command to reference polyline, worst mm',worst)
    assert worst<.01
    return worst

def run(f,out):
    status=json.loads(f.with_suffix('.json').read_text(encoding='utf-8-sig'))
    complete='-complete-' in status['draw_trace_status']
    assert not status['demo'] and status['draw_points']==914 and status['draw_strokes']==13
    ss,t,cmd,fb,dz,pred,speed,dirs=report(f,Z0,OFF)
    legs=data(f)
    assert [a[0] for a in legs]==list(range(1,len(legs)+1))
    assert not complete or len(legs)==21
    assert str(len(ss))+' 条' in status['draw_trace_status']
    worst=check_path(legs)
    # 等时间常数的对照模型也只使用指令和时刻。
    rows=read(f)
    common=np.array([z for _,g in itertools.groupby(rows,key=lambda r:r['stroke'])
                     for z in predict(list(g),[75.]*6)])
    axes=np.array([[float(r[f'single_axis_dZ_mm_{j}']) for j in range(1,7)] for r in rows])
    age=np.concatenate([a[1]-a[1][0] for a in legs])
    within=abs(fb[:,2]-Z0)<=1
    high=fb[:,2]>=OFF
    good=(np.diff(ss)==0)&(np.diff(t)<25)
    dt=np.diff(t)/1000
    ds=np.linalg.norm(np.diff(cmd[:,:2],axis=0),axis=1)
    groups=[('all',ss>0),('first_200ms',age<200),('later',age>=200),('first_4',ss<=4)]
    groups.extend((key,dirs==key) for key in ['+Y','-Y','+X','-X'])
    for s in (19,20,21):
        if not (ss==s).any():continue
        groups.append((f'{s}_Yfb_le420',(ss==s)&(fb[:,1]<=420)))
        groups.append((f'{s}_Yfb_ge534',(ss==s)&(fb[:,1]>=534)))
        xy=cmd[ss==s,:2]
        v=cmd[:,:2]-(xy.max(0)+xy.min(0))/2
        for sign,label in [(-1,'left'),(1,'right')]:
            groups.append((f'{s}_{label}',(ss==s)&(sign*v[:,0]>.95*np.linalg.norm(v,axis=1))&(speed>5)))
    for group,m in groups:
        if not m.any():continue
        e=abs(dz[m]-pred[m])
        take=good&m[1:]&m[:-1]
        above=take&high[1:]&high[:-1]
        line=[f.name,'complete' if complete else 'partial',group,int(m.sum())]
        values=[np.median(speed[m]),np.median(cmd[m,2]),fb[m,2].min(),fb[m,2].max(),
                dz[m].min(),dz[m].max(),dz[m].mean(),within[m].mean()*100,high[m].sum(),high[m].mean()*100,
                dt[take].sum(),dt[above].sum(),ds[take].sum(),ds[above].sum(),e.mean(),np.sqrt(np.mean(e**2)),
                e.max(),np.sqrt(np.mean((dz[m]-common[m])**2)),*axes[m,1:4].mean(axis=0),worst]
        out.writerow(line+[round(float(x),7) for x in values])
    if complete:return dict(ss=ss,t=t,fb=fb,cmd=cmd,dz=dz,within=within,high=high,speed=speed,file=f)

navy, muted, cool, warm, middle, transition='#0d2e47','#405e74','#0074ba','#bc491c','#217162','#b39847'
def compare(items,filename):
    # 左侧成品照片仅旋转和裁切。轨迹放在并排画幅，避免把透视误差误认成 XY 误差。
    w=1148
    canvas=Image.new('RGB',(w*2,3000),'#f2f6f8')
    d=ImageDraw.Draw(canvas)
    def text(x,y,s,size=19,c=navy,bold=False,anchor='lm'):
        font=ImageFont.truetype(str(Path(os.environ.get('WINDIR','C:/Windows'))/'Fonts'/('msyhbd.ttc' if bold else 'msyh.ttc')),2*size)
        d.text((x*2,y*2),s,fill=c,anchor=anchor,font=font)
    text(38,47,'降速后，法兰更稳，底部仍缺线',32,bold=True)
    text(w-38,48,'同一图稿、笔和板面   /   指令 Z 均为 283.5 mm',20,muted,anchor='rm')
    labels=[(warm,'低于 282.5'),(middle,'282.5 至 284.5'),(transition,'高于 284.5 且低于 285'),(cool,'达到或超过 285 mm')]
    for i,(c,s) in enumerate(labels):
        x=40+i*(w-60)//4
        d.rounded_rectangle((2*x,193,2*x+52,215),radius=6,fill=c)
        text(x+38,102,s,19,c,bold=True)
    crops={'fb0e242a7df1':(280,224,1240,1184),'2530625c7525':(290,260,1150,1120)}
    assert len(items)==2
    for i,a in enumerate(items):
        x=34+550*i
        d.rounded_rectangle((x*2,285,(x+530)*2,2680),radius=30,fill='white')
        v=np.median(a['speed'])
        text(x+22,181,f'{v:.0f} mm/s  成品',24,bold=True)
        text(x+507,181,f"{len(a['ss']):,} 条笔内记录",18,muted,anchor='rm')
        im=ImageOps.exif_transpose(Image.open(a['file'].with_name(a['file'].stem+'-photo.jpg')))
        assert im.size==(1706,1279)
        im=im.crop(crops[a['file'].stem[-12:]]).transpose(Image.Transpose.ROTATE_270)
        canvas.paste(im.resize((990,990),Image.Resampling.LANCZOS),(2*x+35,422))
        text(x+22,751,'法兰反馈 Z',22,bold=True)
        text(x+507,751,f"{a['fb'][:,2].min():.3f} 至 {a['fb'][:,2].max():.3f} mm",19,muted,anchor='rm')
        # 采用反馈 XY。右为 +X，上为 +Y。
        xy=(a['fb'][:,:2]-[140,477])*[2.79,-2.79]+[x+265,1013]
        for k in range(1,len(xy)):
            if a['ss'][k]!=a['ss'][k-1] or a['t'][k]-a['t'][k-1]>=25:continue
            z=a['fb'][k,2]
            c=warm if z<Z0-1 else middle if z<=Z0+1 else transition if z<OFF else cool
            d.line([tuple(p*2) for p in xy[k-1:k+1]],fill=c,width=9)
            u,y=xy[k]*2
            d.ellipse((u-4,y-4,u+4,y+4),fill=c)
        text(x+22,1298,f"±1 mm 内  {a['within'].mean()*100:.2f}%",19,middle,True)
        text(x+505,1298,f"≥285 mm  {a['high'].mean()*100:.2f}%",19,cool,True,'rm')
    text(39,1383,'绿色只说明法兰在标定高度 ±1 mm 内。慢速图底部三个圆都缺线，说明这个范围不能保证笔尖着墨。',20,navy,bold=True)
    text(39,1427,'按笔内采样点统计。位置和高度由关节反馈计算，无法直接测量笔尖与板面的距离或接触力。',19,muted)
    text(39,1466,'原照裁切后顺时针旋转 90°，未做透视校正。轨迹上方为 +Y，右侧为 +X。',19,muted)
    canvas.resize((w,1500),Image.Resampling.LANCZOS).save(ROOT/filename)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files',type=Path,nargs='+')
    args=parser.parse_args()
    with (ROOT/'drawing-comparison.csv').open('w',newline='',encoding='utf-8') as table:
        out=csv.writer(table)
        out.writerow('file,status,group,n,speed_median_mm_s,Zcmd_median,Zfb_min,Zfb_max,dZ_min,dZ_max,dZ_mean,within_1_pct,at_least_285_n,at_least_285_pct,seconds,at_least_285_s,cmd_length_mm,at_least_285_cmd_length_mm,model_mae,model_rmse,model_max_error,same_tau_rmse,J2_mean_mm,J3_mean_mm,J4_mean_mm,max_path_distance_mm'.split(','))
        full=[a for f in args.files if (a:=run(f,out)) is not None]
    compare(full,'drawing-comparison.png')
