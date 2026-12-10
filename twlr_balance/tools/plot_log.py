#!/usr/bin/env python3
"""TWLR 로그 그래프 (main_teensy.py 가 만든 ~/logs/tbal_*.csv -> PNG)

사용:
  python3 tools/plot_log.py                    # 가장 최근 로그
  python3 tools/plot_log.py ~/logs/tbal_XXXX.csv
  python3 tools/plot_log.py --t0 30 --t1 90    # 30~90 s 구간만 확대

결과: CSV 옆에 같은 이름의 .png  (예: tbal_20261125_150102.png)
화면이 없는 Khadas 에서도 됨 (그림 파일로 저장). 노트북으로 받아서 보기.
없는 열은 건너뜀 -> v5.2 ~ v5.4 로그 모두 OK.
"""
import argparse, csv, glob, math, os, sys

import matplotlib
matplotlib.use("Agg")                      # 화면 없이 파일로 저장
import matplotlib.pyplot as plt

RAD2DEG = 180.0 / math.pi


def latest_log(log_dir):
    files = sorted(glob.glob(os.path.join(os.path.expanduser(log_dir), "tbal_*.csv")))
    files = [f for f in files if not f.endswith("_summary.csv")]
    if not files:
        sys.exit(f"로그 없음: {log_dir}/tbal_*.csv")
    return files[-1]


def load(path):
    cols = {}
    with open(path, newline="") as f:
        r = csv.DictReader(f)
        for name in r.fieldnames:
            cols[name] = []
        for row in r:
            for k, v in row.items():
                try:
                    cols[k].append(float(v))
                except (TypeError, ValueError):
                    cols[k].append(float("nan"))
    return cols


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?", help="로그 파일 (생략하면 가장 최근)")
    ap.add_argument("--log-dir", default="~/logs")
    ap.add_argument("--t0", type=float, default=None, help="시작 시간 [s]")
    ap.add_argument("--t1", type=float, default=None, help="끝 시간 [s]")
    ap.add_argument("--out", default=None, help="저장할 PNG 경로")
    a = ap.parse_args()

    path = os.path.expanduser(a.csv) if a.csv else latest_log(a.log_dir)
    d = load(path)
    n = len(d.get("t_pc", []))
    if n < 2:
        sys.exit(f"데이터가 거의 없음: {path}")

    t = [x - d["t_pc"][0] for x in d["t_pc"]]
    i0 = 0 if a.t0 is None else next((i for i, x in enumerate(t) if x >= a.t0), 0)
    i1 = n if a.t1 is None else next((i for i, x in enumerate(t) if x > a.t1), n)
    t = t[i0:i1]

    def col(name, scale=1.0):
        if name not in d:
            return None
        return [x * scale for x in d[name][i0:i1]]

    def plot(ax, name, label, scale=1.0, **kw):
        y = col(name, scale)
        if y is not None:
            ax.plot(t, y, label=label, lw=0.9, **kw)

    panels = [
        ("기울기 [deg]", [("th_com", "θ (CoM 기울기)", RAD2DEG), ("th_ref", "θ_ref", RAD2DEG)]),
        ("속도 [m/s]", [("v_meas", "v 측정", 1), ("v_cmd", "v 명령", 1), ("v_ref", "v 목표(키)", 1)]),
        ("다리 q [deg]", [("q", "q 측정", 1), ("q_cmd", "q 명령", 1)]),
        ("힙 토크 [N·m]", [("hipTL", "힙 L", 1), ("hipTR", "힙 R", 1), ("ff_L", "FF L", 1)]),
        ("바퀴 전류 [A]", [("iq_L", "Iq L", 1), ("iq_R", "Iq R", 1)]),
        ("ODrive 수신 [Hz]", [("od_hb_hz", "하트비트 (정상 ~20)", 1), ("od_enc_hz", "엔코더 /25 (정상 ~20)", 1 / 25)]),
        ("배터리 [V]", [("vbus", "vbus", 1)]),
    ]

    fig, axes = plt.subplots(len(panels), 1, figsize=(14, 2.1 * len(panels)), sharex=True)
    for ax, (title, series) in zip(axes, panels):
        for name, label, scale in series:
            plot(ax, name, label, scale)
        ax.set_ylabel(title, fontsize=9)
        ax.grid(alpha=0.3)
        if ax.lines:
            ax.legend(loc="upper right", fontsize=8, ncol=3)

    # 밸런싱 중(bal_mode == 1) 구간을 초록 배경으로, 에러 정지(2)는 빨간 세로선
    bm = col("bal_mode")
    if bm:
        start = None
        for i, m in enumerate(bm + [0]):
            on = (m == 1)
            if on and start is None:
                start = t[i]
            if not on and start is not None:
                end = t[min(i, len(t) - 1)]
                for ax in axes:
                    ax.axvspan(start, end, color="green", alpha=0.07)
                start = None
        prev = 0
        for i, m in enumerate(bm):
            if m == 2 and prev != 2:
                for ax in axes:
                    ax.axvline(t[i], color="red", lw=1, ls="--")
            prev = m

    # ODrive 살아있음 비트(flags bit4 L, bit5 R) 가 꺼진 순간 = 끊김 -> 보라 세로선
    fl = col("flags")
    if fl:
        prev_ok = True
        for i, f in enumerate(fl):
            if f != f:
                continue
            ok = (int(f) & 0x30) == 0x30
            if prev_ok and not ok:
                for ax in axes:
                    ax.axvline(t[i], color="purple", lw=1.2)
                axes[0].annotate("ODrive 끊김", (t[i], 0), xycoords=("data", "axes fraction"),
                                 color="purple", fontsize=8, va="bottom")
            prev_ok = ok

    axes[-1].set_xlabel("시간 [s]")
    fig.suptitle(os.path.basename(path) + "   (초록 = 밸런싱 중, 빨강 점선 = 에러 정지, 보라 = ODrive 끊김)", fontsize=10)
    fig.tight_layout()

    out = a.out or os.path.splitext(path)[0] + ".png"
    fig.savefig(out, dpi=110)
    print("저장:", out)


if __name__ == "__main__":
    # 한글 글꼴 (있으면 사용, 없으면 네모로 보일 수 있음 -> 아래 README 참고)
    for fnt in ("NanumGothic", "Noto Sans CJK KR", "Malgun Gothic", "UnDotum"):
        if any(fnt in f.name for f in matplotlib.font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = fnt
            break
    plt.rcParams["axes.unicode_minus"] = False
    main()
