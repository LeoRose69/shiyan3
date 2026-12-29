import math
from pathlib import Path
import numpy as np

W, H = 800, 600
img = np.full((H, W), 255, dtype=np.uint8)

def line(x0, y0, x1, y1, r=3):
    steps = max(abs(x1-x0), abs(y1-y0), 1)
    for i in range(steps+1):
        x = int(round(x0 + (x1-x0)*i/steps))
        y = int(round(y0 + (y1-y0)*i/steps))
        for yy in range(y-r, y+r+1):
            for xx in range(x-r, x+r+1):
                if 0 <= xx < W and 0 <= yy < H and (xx-x)**2 + (yy-y)**2 <= r*r:
                    img[yy, xx] = 0

# house outline
line(180,470,180,300); line(180,300,400,150); line(400,150,620,300); line(620,300,620,470)
line(180,470,620,470); line(320,470,320,360); line(320,360,480,360); line(480,360,480,470)
line(230,330,300,330); line(300,330,300,410); line(300,410,230,410); line(230,410,230,330)
# circle sun-ish / ball at right-bottom inside? separate circle upper right
cx, cy, r = 650, 130, 55
for t in range(0, 3601):
    a = math.radians(t/10)
    x = int(round(cx + r*math.cos(a))); y = int(round(cy + r*math.sin(a)))
    for yy in range(y-3,y+4):
        for xx in range(x-3,x+4):
            if 0<=xx<W and 0<=yy<H and (xx-x)**2+(yy-y)**2<=9: img[yy,xx]=0

out = Path('.verify_tmp/draw_test/input.ppm')
out.parent.mkdir(parents=True, exist_ok=True)
out.write_bytes(f'P5\n{W} {H}\n255\n'.encode('ascii') + img.tobytes())
print(out, out.stat().st_size)
