import struct
from pathlib import Path
import numpy as np

data = Path('.verify_tmp/draw_test/logo.bmp').read_bytes()
off = struct.unpack_from('<I', data, 10)[0]
w = struct.unpack_from('<i', data, 18)[0]
h_signed = struct.unpack_from('<i', data, 22)[0]
bpp = struct.unpack_from('<H', data, 28)[0]
print('w', w, 'h', h_signed, 'bpp', bpp, 'off', off)
h = abs(h_signed)
bytes_pp = bpp // 8
row_stride = ((w * bytes_pp + 3) // 4) * 4
raw = np.frombuffer(data[off:off+row_stride*h], dtype=np.uint8).reshape(h, row_stride)
pixels = raw[:, :w*bytes_pp].reshape(h, w, bytes_pp)
# BMP bottom-up when h_signed>0
if h_signed > 0:
    pixels = pixels[::-1]
if bytes_pp == 4:
    bgr = pixels[:, :, :3].astype(np.float32)
    alpha = pixels[:, :, 3:4].astype(np.float32)/255.0
    bgr = bgr*alpha + 255.0*(1-alpha)
    gray = bgr[:, :, 2]*0.299 + bgr[:, :, 1]*0.587 + bgr[:, :, 0]*0.114
elif bytes_pp == 3:
    gray = pixels[:, :, 2].astype(np.float32)*0.299 + pixels[:, :, 1].astype(np.float32)*0.587 + pixels[:, :, 0].astype(np.float32)*0.114
else:
    raise SystemExit(f'unsupported bpp {bpp}')
gray = np.clip(np.rint(gray),0,255).astype(np.uint8)
out = Path('.verify_tmp/draw_test/logo.ppm')
out.write_bytes(f'P5\n{w} {h}\n255\n'.encode('ascii') + gray.tobytes())
print(out, gray.shape, 'fg<128 frac', float((gray<128).mean()))
