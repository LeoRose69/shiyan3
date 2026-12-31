"""按笔内采样点统计普通绘画的法兰偏差。只读真机 CSV，不做运动控制。"""
from pathlib import Path
import argparse,csv,itertools,sys,hashlib
import numpy as np
root=Path(__file__).resolve().parent
if not (root/'check_draw_response.py').is_file():
    sys.path.append(str(root.parents[2]/'.verify_tmp'))
from check_draw_response import predict
sys.path.insert(0,str(root/'compensation-v15'))
from study import fk

def read(file):
    with file.open(encoding='utf-8-sig',newline='') as inp:
        rows=list(csv.DictReader(inp))
    if not rows or not all(r['source']=='ethercat' and r['mode']=='D' and len(r)==31 for r in rows):
        raise ValueError('需要普通绘画的原始真机 CSV')
    t=np.array([float(r['t_ms']) for r in rows])
    if not (np.diff(t)>0).all():
        raise ValueError('时间顺序异常')
    return rows

def data(file):
    rows=read(file)
    print('sha256',hashlib.sha256(file.read_bytes()).hexdigest(), 'N',len(rows),'time ms',rows[0]['t_ms'],rows[-1]['t_ms'])
    print('phase', {p:sum(r['phase']==p for r in rows) for p in set(r['phase'] for r in rows)})
    legdata=[]
    for s,leg in itertools.groupby(rows,key=lambda r:int(r['stroke'])):
        g=[r for r in leg if r['phase']=='move']
        if not g:continue
        def col(k):
            return np.array([float(r[k]) for r in g])
        t=col('t_ms')
        cmd,fb=[np.column_stack([col(c+suffix+'_mm') for c in 'XYZ']) for suffix in ['cmd','fb']]
        for kind,xyz in [('cmd',cmd),('fb',fb)]:
            q=np.column_stack([col(f'q{kind}_deg_{j}') for j in range(1,7)])
            if np.max(abs(fk(q)[0]-xyz))>2e-5: raise ValueError('关节角与坐标不符')
        dz=col('dZ_mm')
        assert np.max(abs(fb[:,2]-cmd[:,2]-dz))<2e-6
        assert np.all(np.diff(col('k'))>0)
        # 旧模型，仅使用指令和时间，每个子段从首帧指令初始化，不模拟段间过渡。
        inputs=[{k:r[k] for k in ['t_ms']+[f'qcmd_deg_{j}' for j in range(1,7)]} for r in g]
        pred=np.array(predict(inputs,[75.,145.2,75.,77.3,75.,75.]))
        vel=np.zeros_like(cmd[:,:2])
        if len(g)>1:vel=np.gradient(cmd[:,:2],t*.001,axis=0)
        speed=np.linalg.norm(vel,axis=1)
        directions=np.full(len(g),'other',dtype='U8')
        for j,axis in enumerate(['X','Y']):
            for sign in [-1,1]:
                match=(speed>=.5)&(sign*vel[:,j]>=np.cos(np.deg2rad(15))*speed)
                directions[match]=('+' if sign>0 else '-')+axis
        legdata.append((s,t,cmd,fb,dz,pred,speed,directions))
    return legdata

def report(file,z0=None,off_z=None):
    if off_z is not None and (z0 is None or off_z<=z0):
        raise ValueError('离纸参考高度应高于人工标定的落笔高度')
    legs=data(file)
    base=file.with_suffix('')
    if z0 is not None:base=str(base)+f'-ref{z0:g}'
    if off_z is not None:base+=f'-off{off_z:g}'
    ss,t,cmd,fb,dz,pred,speed,dirs=[np.concatenate([np.full(len(leg[1]),leg[0]) if j==0 else leg[j] for leg in legs]) for j in range(8)]
    valid=(np.diff(ss)==0)&(np.diff(t)<25)
    dt=np.where(valid,np.diff(t),0.)
    height=fb[:,2]-z0 if z0 is not None else dz
    print('height reference',z0 if z0 is not None else 'cmd','cmd range',cmd[:,2].min(),cmd[:,2].max(),'strokes',ss[0],ss[-1],'move time s',dt.sum()/1000,'large gaps within strokes',sum((np.diff(ss)==0)&~valid))
    # 对跨段、明显缺帧的时间不作推断。仅统计相邻两个采样值都满足条件的时间间隔。
    masks=[('within_1mm',abs(height)<=1),('above_2mm',height>2),('below_minus_1mm',height< -1),('above_1mm',height>1)]
    if off_z is not None:masks.append(('at_or_above_off_reference',fb[:,2]>=off_z))
    ds=np.where(valid,np.linalg.norm(np.diff(cmd[:,:2],axis=0),axis=1),0.)
    for name,mask in masks:
        both=mask[:-1]&mask[1:]
        print(name,'samples',mask.sum(),'percent',round(mask.mean()*100,3),'adjacent_time_s',round(dt[both].sum()/1000,3),'command_length_mm',round(ds[both].sum(),3))
    events=[]
    for sign,mask in masks[1:]:
        indices=np.where(mask)[0]
        if not len(indices):continue
        for run in np.split(indices,np.where((np.diff(indices)>1)|(np.diff(t[indices])>=25)|(np.diff(ss[indices])!=0))[0]+1):
            k=run[np.argmax(abs(height[run]))]
            events.append([sign,ss[k],t[run[0]],t[run[-1]],round(t[run[-1]]-t[run[0]],4),len(run),height[k],*fb[k,:2],round(ds[run[:-1]].sum(),5)])
    with Path(str(base)+'-events.csv').open('w',encoding='utf8',newline='') as f:
        out=csv.writer(f)
        out.writerow(['interval','stroke','start_ms','end_ms','span_ms','samples','peak_relative_mm','peak_Xfb_mm','peak_Yfb_mm','command_length_mm'])
        out.writerows(events)
    for k in [dz.argmin(),dz.argmax(),np.argmax(abs(dz-pred))]:
        print('sample',k,'t',t[k],'stroke',ss[k],'command',cmd[k],'fb',fb[k],'direction',dirs[k],'dZ',dz[k],'pred',pred[k])
    with Path(str(base)+'-summary.csv').open('w',encoding='utf8',newline='') as f:
        out=csv.writer(f)
        out.writerow(['group','n','speed_median_mm_s','min_dZ_mm','max_dZ_mm','mean_dZ_mm','mean_prediction_mm','MAE_mm','RMSE_mm','max_error_mm','within_1_pct','above_2_samples','min_Zfb_mm','max_Zfb_mm','below_minus_1_samples']+(['off_reference_samples','off_reference_pct'] if off_z is not None else []))
        for group,m in [('all',ss>0)]+[(a,dirs==a) for a in ['+Y','-Y','+X','-X','other']]+[(str(s),ss==s) for s in np.unique(ss)]:
            if not m.any():continue
            v=dz[m]
            err=pred[m]-v
            row=[group,len(v),np.median(speed[m]),v.min(),v.max(),v.mean(),pred[m].mean(),abs(err).mean(),np.sqrt((err**2).mean()),abs(err).max(),100*np.mean(abs(height[m])<=1),np.sum(height[m]>2)]
            row.extend([fb[m,2].min(),fb[m,2].max(),np.sum(height[m]<-1)])
            if off_z is not None:
                high=fb[m,2]>=off_z
                row.extend([high.sum(),high.mean()*100])
            out.writerow([group,len(v),*[round(float(x),6) for x in row[2:]]])
            print(group,len(v),*[round(float(x),3) for x in row[2:]])
    return ss,t,cmd,fb,dz,pred,speed,dirs

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file',type=Path)
    parser.add_argument('--reference-z-mm',type=float,help='人工标定高度。未提供时仅计算相对每帧指令的跟随偏差。')
    parser.add_argument('--off-z-mm',type=float,help='用户观察到的离纸高度，仅作对照。')
    args=parser.parse_args()
    report(args.file,args.reference_z_mm,args.off_z_mm)
