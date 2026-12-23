# 手册第二轮: 搜 机械零点/home点位/安全点位/工作半径/臂展, 用户手册 p62-64 与培训手册零位附近整页
from pypdf import PdfReader

def show(path, pages=None, keys=None):
    print("=" * 60)
    print(path)
    r = PdfReader(path)
    if pages:
        for pno in pages:
            if 1 <= pno <= len(r.pages):
                t = (r.pages[pno - 1].extract_text() or "").replace("\n", " ")
                print(f"--- page {pno} ---\n{t[:1800]}\n")
        return
    hits = 0
    for i, page in enumerate(r.pages):
        t = page.extract_text() or ""
        for k in keys:
            pos = t.find(k)
            if pos >= 0 and hits < 14:
                print(f"p{i+1} [{k}] ...{t[max(0,pos-70):pos+130].replace(chr(10),' ')}...")
                hits += 1

show(r"manual\_埃斯顿酷卓_S系列用户手册CN20250213.pdf", pages=[62, 63, 113])
show(r"manual\_埃斯顿酷卓_S系列用户手册CN20250213.pdf", keys=["机械零点", "home 点位", "工作半径"])
show(r"manual\埃斯顿酷卓机器人初级培训.pdf", pages=[30])
