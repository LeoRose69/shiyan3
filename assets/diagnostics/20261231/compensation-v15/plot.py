"""Recreate the offline comparison figure with NumPy, Pillow and Microsoft YaHei."""
from pathlib import Path
import os
from PIL import Image, ImageDraw, ImageFont
from study import OUT, TRAIN, TEST, Trace, estimate, perturbation, response, fk, peak


def chart():
    lags = estimate(Trace(TRAIN))
    tr = Trace(TEST[-1])
    shift, _ = perturbation(tr, lags, .5, True)
    q = tr.fb.copy()
    q[:,1:3] += response(tr.t, shift, lags, "delay")
    cmd = tr.cmd.copy()
    cmd[:,1:3] += shift
    observed = tr.xyz[:,2] - tr.ref[:,2]
    adjusted = fk(q)[0][:,2] - tr.ref[:,2]
    following = fk(q)[0][:,2] - fk(cmd)[0][:,2]
    assert abs(peak(observed)-.285431)<1e-5 and abs(peak(adjusted)-.225429)<1e-5
    scale = 2
    im = Image.new("RGB", (1500*scale,970*scale), "#F4F7FA")
    d = ImageDraw.Draw(im)
    navy, gray, teal, rust = "#142D45","#486074","#00746F","#B24A27"
    fonts = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
    def label(x,y,text,size=24,color=navy,anchor="lm",bold=False):
        font = ImageFont.truetype(str(fonts / ("msyhbd.ttc" if bold else "msyh.ttc")),size*scale)
        d.text((scale*x,scale*y),text,font=font,fill=color,anchor=anchor)
    def line(x1,y1,x2,y2,color,width=1):
        d.line((x1*scale,y1*scale,x2*scale,y2*scale),fill=color,width=width*scale)
    def rect(box,fill):
        d.rectangle(tuple(v*scale for v in box),fill=fill)
    label(58,59,"Y 向悬空往返   /   两轴分担的离线估算",39,bold=True)
    label(1442,61,"单程 10 mm    ·    2 mm/s",27,gray,"rm")
    label(58,126,"相对原定路径的法兰 Z 偏差（mm）",26,navy)
    for x,text,col in [(838,"原始记录",gray),(1094,"模型估算 · 未上机",teal)]:
        line(x,125,x+55,125,col,5)
        label(x+70,125,text,24,col,bold=True)
    x1,x2=150,1440
    tx=lambda t:x1+(x2-x1)*t/tr.t[-1]
    zy=lambda z:392-z*640
    rect((x1,zy(.32),x2,zy(-.32)),"white")
    for ids in tr.legs:
        hold=ids[tr.hold[ids]]
        rect((tx(tr.t[hold[0]]),zy(.32),tx(tr.t[hold[-1]]),zy(-.32)),"#E3EAF0")
    for i in range(-3,4):
        y=zy(i/10)
        line(x1,y,x2,y,"#8299AB" if i==0 else "#DBE4EB",2 if i==0 else 1)
        label(x1-17,y,f"{i/10:+.1f}" if i else "0",22,gray,"rm")
    for sec in range(12):
        x=tx(sec*1000)
        label(x,633,str(sec),21,gray,"mm")
    label(x2,667,"时间（秒）",20,gray,"rm")
    for i,txt in enumerate(["+Y 去程","−Y 回程"]):
        label(tx((tr.t[tr.legs[i][0]]+tr.t[tr.stops[i]])/2),169,txt,23,navy,"mm",True)
    for series,color,w in [(observed,gray,2),(adjusted,teal,3)]:
        d.line([(tx(t)*scale,zy(z)*scale) for t,z in zip(tr.t,series)],fill=color,width=w*scale)
    label(58,670,"灰色区为端点观察期。正值表示上浮，负值表示下沉。",22,gray)
    for x,title,before,after,col in [
        (58,"相对原路径的 Z 峰值",peak(observed),peak(adjusted),teal),
        (535,"换向附近的 Z 峰值",peak(observed[tr.turn]),peak(adjusted[tr.turn]),teal),
        (1012,"相对各自指令的 Z 跟随峰值",peak(observed),peak(following),rust)]:
        line(x,720,x+424,720,col,3)
        label(x,763,title,24,navy,bold=True)
        label(x,825,f"{before:.3f}  →  {after:.3f} mm",34,col,bold=True)
    label(58,913,"估算保留原记录的波动，假设新增调整按固定延时响应。调整高度上限 0.06 mm，未测量笔尖间隙或接触力。",22,gray)
    im.resize((1500,970),Image.Resampling.LANCZOS).save(OUT/"comparison.png")


if __name__=="__main__":
    chart()
