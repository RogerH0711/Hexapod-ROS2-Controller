"""Fusion 匯出的板子 DXF → 給雷射切割的乾淨 DXF ＋ 1:1 列印用 PDF。

用法（在 design/ 資料夾內）：
    pip install ezdxf matplotlib
    python dxf_tools.py bottom_plate.dxf top_plate.dxf
    python dxf_tools.py --printed 93.5 top_plate.dxf   # 列印會自動縮小時（如超商雲端列印）：
                                                       # 填上次印出的比例尺實際長度(mm)，輸出放大補償版

輸出：
    <name>_cut.dxf     只有原檔含構造線（DASHED）或草圖點（POINT）時才產生，移除後只留要切的輪廓與孔
    plates_1to1.pdf    A4 每頁一塊板，列印時選「實際大小／100%」，用頁面上的 100mm 比例尺確認
"""
import math
import sys
from collections import Counter

import ezdxf
from ezdxf import path as dxfpath
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages

A4_W, A4_H = 210.0, 297.0


def clean(src):
    doc = ezdxf.readfile(src)
    msp = doc.modelspace()
    removed = Counter()
    for e in list(msp):
        lt = (e.dxf.get("linetype") or "BYLAYER").upper()
        if e.dxftype() == "POINT" or lt == "DASHED":
            removed[e.dxftype() if e.dxftype() == "POINT" else "construction " + e.dxftype()] += 1
            msp.delete_entity(e)
    if not removed:  # 原檔已經乾淨，不另存
        return doc, src, removed
    dst = src.replace(".dxf", "_cut.dxf")
    doc.saveas(dst)
    return doc, dst, removed


def report(doc, name):
    msp = doc.modelspace()
    print(f"== {name}")
    holes = Counter(round(2 * c.dxf.radius, 2) for c in msp.query("CIRCLE"))
    for d, n in sorted(holes.items()):
        print(f"   孔 Ø{d}: {n} 個")
    polys = [p for p in msp.query("LWPOLYLINE") if p.closed]
    polys.sort(key=lambda p: -max(abs(x) for x, *_ in p.get_points()))
    for i, p in enumerate(polys):
        pts = list(dxfpath.make_path(p).flattening(0.01))  # 含圓角弧線的實際外形
        xs = [v.x for v in pts]
        ys = [v.y for v in pts]
        w, h = max(xs) - min(xs), max(ys) - min(ys)
        tag = "外框" if i == 0 else "!! 內部封閉輪廓（會被切掉，確認是否為構造線忘了轉）"
        print(f"   {tag}: {w:.1f} x {h:.1f} mm")
    others = Counter(e.dxftype() for e in msp if e.dxftype() not in ("CIRCLE", "LWPOLYLINE"))
    if others:
        print(f"   其他圖元：{dict(others)}")


def draw(ax, doc, title, scale=1.0):
    for e in doc.modelspace():
        try:
            p = dxfpath.make_path(e)
        except TypeError:
            continue
        pts = list(p.flattening(0.05))
        if pts:
            ax.plot([v.x for v in pts], [v.y for v in pts], "k-", lw=0.4)
    # scale > 1 時整頁內容放大，抵銷印表機自動縮小
    hw, hh = A4_W / 2 / scale, A4_H / 2 / scale
    ax.set_xlim(-hw, hw)
    ax.set_ylim(-hh, hh)
    ax.set_aspect("equal")
    ax.axis("off")
    # 100mm 比例尺（水平＋垂直）：印出來量，兩條都必須剛好 100mm
    y0 = -hh + 20
    ax.plot([-50, 50], [y0, y0], "k-", lw=0.8)
    for x in (-50, 50):
        ax.plot([x, x], [y0 - 3, y0 + 3], "k-", lw=0.8)
    ax.text(0, y0 + 4, "100 mm（列印後量這條，必須剛好 100mm）", ha="center", fontsize=8)
    x0 = -hw + 12
    ax.plot([x0, x0], [-50, 50], "k-", lw=0.8)
    for y in (-50, 50):
        ax.plot([x0 - 3, x0 + 3], [y, y], "k-", lw=0.8)
    ax.text(x0 + 4, 0, "100 mm", rotation=90, va="center", fontsize=8)
    note = f"（補償放大 {scale:.4f} 倍）" if scale != 1.0 else ""
    ax.text(0, hh - 15, title + "（↑ 為前進方向 +Y）" + note, ha="center", fontsize=10)
    ax.plot([0, 0], [-3, 3], "k-", lw=0.3)
    ax.plot([-3, 3], [0, 0], "k-", lw=0.3)


def main(files, printed=None):
    plt.rcParams["font.family"] = ["Microsoft JhengHei", "sans-serif"]
    scale = 100.0 / printed if printed else 1.0
    out = f"plates_1to1_x{scale:.4f}.pdf" if printed else "plates_1to1.pdf"
    with PdfPages(out) as pdf:
        for f in files:
            doc, dst, removed = clean(f)
            print(f"{f} → {dst}，移除 {dict(removed)}")
            report(doc, dst)
            fig = plt.figure(figsize=(A4_W / 25.4, A4_H / 25.4))
            ax = fig.add_axes([0, 0, 1, 1])
            draw(ax, doc, f.replace(".dxf", ""), scale)
            pdf.savefig(fig)
            plt.close(fig)
    print(f"已輸出 {out}")


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*", default=["bottom_plate.dxf", "top_plate.dxf"])
    ap.add_argument("--printed", type=float, help="上次印出的 100mm 比例尺實際量到幾 mm")
    a = ap.parse_args()
    main(a.files, a.printed)
