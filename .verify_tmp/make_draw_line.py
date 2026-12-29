from pathlib import Path
import numpy as np

W, H = 400, 200
img = np.full((H, W), 255, dtype=np.uint8)
# 一条粗横线：骨架应为单笔直线，便于快速验证演示执行链路
img[96:105, 50:351] = 0
out = Path('.verify_tmp/draw_test/line.ppm')
out.parent.mkdir(parents=True, exist_ok=True)
out.write_bytes(f'P5\n{W} {H}\n255\n'.encode('ascii') + img.tobytes())
print(out, out.stat().st_size)
