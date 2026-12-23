# 手册抽取: 搜 机械零位/零点/蜡烛/原点位置 + 各轴最高速度, 打印页码与上下文
import sys
from pypdf import PdfReader

KEYS = ["机械零位", "蜡烛", "零点位置", "原点位置", "零位", "最高速度", "最大速度", "关节速度"]
FILES = [
    r"manual\埃斯顿酷卓机器人初级培训.pdf",
    r"manual\_埃斯顿酷卓_S系列用户手册CN20250213.pdf",
    r"manual\媒介法兰使用说明_5_.pdf",
]

for path in FILES:
    print("=" * 60)
    print(path)
    try:
        r = PdfReader(path)
    except Exception as e:
        print("OPEN_ERROR", e)
        continue
    print("pages:", len(r.pages))
    for i, page in enumerate(r.pages):
        try:
            text = page.extract_text() or ""
        except Exception:
            continue
        for k in KEYS:
            idx = 0
            hits = 0
            while hits < 2:
                pos = text.find(k, idx)
                if pos < 0:
                    break
                snip = text[max(0, pos - 60):pos + 110].replace("\n", " ")
                print(f"p{i+1} [{k}] ...{snip}...")
                idx = pos + len(k)
                hits += 1
