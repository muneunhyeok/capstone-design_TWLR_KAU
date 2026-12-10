#!/usr/bin/env python3
"""TWLR 서 있을 때 앞뒤 흔들림(피치 진동) FFT / 스펙트로그램 비교  (v5.5 로그 기준, 옛 로그도 됨)

게인이나 FF 를 바꾸기 전후 구간을 나눠서, 구간마다
  - 진동 주파수 (피크) 와 그 크기 (같은 주파수 사인파로 환산한 진폭 ±deg)
  - 0.2~5 Hz 대역 RMS, p2p (5 s 창 중앙값), SD
를 표로 뽑고, 그림(스펙트로그램 + 구간별 스펙트럼 겹쳐 그리기)을 저장한다.

사용:
  python3 tools/vib_fft.py                       # 가장 최근 로그. 설정값(fr, acc, 게인)이 바뀐 시점마다 자동으로 구간 나눔
  python3 tools/vib_fft.py ~/logs/tbal_XXXX.csv
  python3 tools/vib_fft.py --seg 40:70 --seg 90:120   # 구간 직접 지정 [s, 로그 시작 기준]
  python3 tools/vib_fft.py --signal w            # 기울기 대신 기울기 각속도(w_com)로

자동 구간: 밸런싱 중 + 주행 키/스쿼트/롤/다리 이동 없음 + 설정값 같은 동안. 값 바꾼 뒤 1.2 s 는 버림, 5 s 미만 구간은 뺌.
결과: CSV 옆에 _vib.png, _vib.csv
"""
import argparse, csv, glob, math, os, sys, warnings
warnings.filterwarnings("ignore", message="Glyph")

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

R2D = 180.0 / math.pi
FS = 100.0            # 다시 샘플링 [Hz]
SETTLE = 1.2          # 값 바꾼 뒤 버리는 시간 [s]
MIN_LEN = 5.0         # 이보다 짧은 구간은 뺌 [s] (한 값에 10 s 이상 머물면 됨)
WELCH = 4.0           # Welch 창 길이 [s] (주파수 분해능 0.25 Hz)
BAND = (0.2, 5.0)     # 진동을 찾는 대역 [Hz]
SET_COLS = ["WFRIC", "WACC", "KTH", "KW", "KPV", "KIV", "gain"]


def font():
    for name in ("NanumGothic", "Noto Sans CJK KR", "Malgun Gothic", "AppleGothic"):
        try:
            from matplotlib import font_manager
            if any(name in f.name for f in font_manager.fontManager.ttflist):
                plt.rcParams["font.family"] = name; break
        except Exception:
            pass
    plt.rcParams["axes.unicode_minus"] = False


def latest_log(d="~/logs"):
    fs = [f for f in sorted(glob.glob(os.path.join(os.path.expanduser(d), "tbal_*.csv"))) if not f.endswith(("_summary.csv", "_vib.csv"))]
    if not fs:
        sys.exit("로그 없음: ~/logs/tbal_*.csv")
    return fs[-1]


def load(path, want):
    with open(path, newline="") as f:
        r = csv.reader(f)
        head = next(r)
        idx = {k: head.index(k) for k in want if k in head}
        data = {k: [] for k in idx}
        for row in r:
            if len(row) < len(head):
                continue
            for k, i in idx.items():
                try:
                    data[k].append(float(row[i]))
                except ValueError:
                    data[k].append(float("nan"))
    return {k: np.asarray(v) for k, v in data.items()}


def timebase(d):
    if "t_us" in d:                              # Teensy 시계 (PC 수신 지연 없음). 32비트 넘침 처리
        t = d["t_us"].astype(np.float64)
        dt = np.diff(t); dt[dt < -2**31] += 2**32
        dt *= 1e-6
        if "t_pc" in d:                          # 시작 때 남아 있던 옛 패킷 등으로 튄 곳은 PC 시간 차이로 대신
            bad = (dt < 0) | (dt > 0.5)
            dt[bad] = np.diff(d["t_pc"])[bad]
        return np.concatenate([[0.0], np.cumsum(dt)])
    return d["t_pc"] - d["t_pc"][0]


def still_mask(d, n):
    m = np.ones(n, bool)
    if "bal_mode" in d: m &= d["bal_mode"] == 1
    for k, lim in (("v_ref", 0.005), ("yaw_ref", 0.01), ("q_vel", 0.05)):
        if k in d: m &= np.abs(d[k]) < lim
    for k in ("seq", "roll_state"):
        if k in d: m &= d[k] == 0
    return m


def auto_segments(t, d, mask):
    sets = np.stack([d[k] for k in SET_COLS if k in d], 1) if any(k in d for k in SET_COLS) else np.zeros((len(t), 1))
    segs, start = [], None
    for i in range(len(t)):
        ok = mask[i]
        changed = start is not None and not np.allclose(sets[i], sets[start], rtol=1e-4, atol=1e-6)
        if start is not None and (not ok or changed):
            segs.append((start, i)); start = None
        if start is None and ok:
            start = i
    if start is not None:
        segs.append((start, len(t)))
    out = []
    for a, b in segs:
        t0, t1 = t[a] + SETTLE, t[b - 1]
        if t1 - t0 >= MIN_LEN:
            out.append((t0, t1, a))
    return out, sets


def label_for(d, i):
    parts = []
    if "WFRIC" in d: parts.append(f"fr{d['WFRIC'][i]:.2f}")
    if "WACC" in d and d["WACC"][i] > 0: parts.append(f"acc{d['WACC'][i]:.2f}")
    if "KPV" in d: parts.append(f"KPv{d['KPV'][i]:.3f}")
    if "KTH" in d: parts.append(f"KPθ{d['KTH'][i]:.1f}")
    if "KW" in d: parts.append(f"KDθ{d['KW'][i]:.2f}")
    if "gain" in d and abs(d["gain"][i] - 1) > 1e-3: parts.append(f"x{d['gain'][i]:.2f}")
    return " ".join(parts) or "기본"


def resample(t, y, t0, t1):
    tu = np.arange(t0, t1, 1.0 / FS)
    return tu, np.interp(tu, t, y)


def amp_spectrum(y):
    """Welch, Hann. 반환: 주파수, 사인파 진폭 [단위 그대로] (피크 높이 = 그 주파수 사인파의 진폭)"""
    n = int(WELCH * FS); n = min(n, len(y))
    step = n // 2
    w = np.hanning(n)
    acc, k = None, 0
    for s in range(0, len(y) - n + 1, step):
        seg = y[s:s + n]
        seg = seg - np.polyval(np.polyfit(np.arange(n), seg, 1), np.arange(n))
        X = np.abs(np.fft.rfft(seg * w)) * 2.0 / w.sum()
        acc = X**2 if acc is None else acc + X**2; k += 1
    f = np.fft.rfftfreq(n, 1.0 / FS)
    return f, np.sqrt(acc / k)


def p2p_median(y, win=5.0):
    n = int(win * FS); vals = []
    for s in range(0, len(y) - n + 1, n // 2):
        seg = y[s:s + n]; seg = seg - np.polyval(np.polyfit(np.arange(n), seg, 1), np.arange(n))
        vals.append(seg.max() - seg.min())
    return float(np.median(vals)) if vals else float("nan")


def band_rms(y, lo=None, hi=None):
    lo = BAND[0] if lo is None else lo; hi = BAND[1] if hi is None else hi
    y = y - np.polyval(np.polyfit(np.arange(len(y)), y, 1), np.arange(len(y)))
    Y = np.fft.rfft(y); f = np.fft.rfftfreq(len(y), 1.0 / FS)
    Y[(f < lo) | (f > hi)] = 0
    return float(np.sqrt(np.mean(np.fft.irfft(Y, len(y))**2)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="?")
    ap.add_argument("--seg", action="append", default=[], help="구간 a:b [s] (여러 번 가능)")
    ap.add_argument("--signal", choices=["th", "w"], default="th", help="th = CoM 기울기 [deg], w = 기울기 각속도 [deg/s]")
    a = ap.parse_args()
    path = os.path.expanduser(a.log) if a.log else latest_log()
    want = ["t_us", "t_pc", "th_com", "w_com", "v_meas", "bal_mode", "v_ref", "yaw_ref", "q_vel", "seq", "roll_state"] + SET_COLS
    d = load(path, want)
    t = timebase(d)
    sig = d["th_com" if a.signal == "th" else "w_com"] * R2D
    unit = "deg" if a.signal == "th" else "deg/s"
    mask = still_mask(d, len(t))

    if a.seg:
        segs = []
        for s in a.seg:
            t0, t1 = (float(x) for x in s.split(":"))
            i = int(np.searchsorted(t, t0)); segs.append((t0, t1, min(i, len(t) - 1)))
    else:
        segs, _ = auto_segments(t, d, mask)
    if not segs:
        sys.exit("비교할 구간이 없음 (밸런싱 중 + 주행/스쿼트/롤 없이 12 s 이상 서 있던 구간이 필요). --seg a:b 로 직접 지정해 봐.")

    rows = []
    font()
    fig, ax = plt.subplots(3, 1, figsize=(13, 11), gridspec_kw={"height_ratios": [1, 1.2, 1.4]})
    bal = mask if not a.seg else np.ones(len(t), bool)
    ax[0].plot(t, sig, lw=0.6, color="0.3")
    ax[0].set_ylabel(f"{'기울기' if a.signal == 'th' else '각속도'} [{unit}]")
    ax[0].set_title(os.path.basename(path) + "  (색칠 = 비교 구간)")
    colors = plt.cm.viridis(np.linspace(0, 0.9, len(segs)))
    print(f"\n로그: {path}\n신호: {'θ (CoM 기울기)' if a.signal == 'th' else 'ω (기울기 각속도)'} [{unit}]\n")
    print(f"{'#':>2} {'구간 [s]':>15} {'설정':<32} {'피크 Hz':>7} {'피크 진폭 ±':>11} {'대역RMS':>8} {'p2p':>6} {'SD':>6} {'바퀴v SD':>8} {'떨림5-20Hz':>10}")
    for n, ((t0, t1, i0), c) in enumerate(zip(segs, colors), 1):
        tu, yu = resample(t, sig, t0, t1)
        f, A = amp_spectrum(yu)
        sel = (f >= BAND[0]) & (f <= BAND[1])
        k = np.argmax(A[sel]); fp, ap_ = f[sel][k], A[sel][k]
        lab = label_for(d, i0)
        vsd = float(np.std(resample(t, d["v_meas"], t0, t1)[1])) if "v_meas" in d else float("nan")
        r = dict(n=n, t0=t0, t1=t1, label=lab, f_peak=fp, amp_peak=ap_, band_rms=band_rms(yu), buzz_rms=band_rms(yu, 5.0, 20.0), p2p=p2p_median(yu), sd=float(np.std(yu - np.polyval(np.polyfit(tu, yu, 1), tu))), v_sd=vsd)
        rows.append(r)
        print(f"{n:>2} {t0:7.1f}~{t1:7.1f} {lab:<32} {fp:7.2f} {ap_:11.3f} {r['band_rms']:8.3f} {r['p2p']:6.2f} {r['sd']:6.3f} {vsd:8.4f} {r['buzz_rms']:10.3f}")
        ax[0].axvspan(t0, t1, color=c, alpha=0.18)
        ax[0].text((t0 + t1) / 2, 1.0, str(n), ha="center", va="top", fontsize=9, transform=ax[0].get_xaxis_transform())
        ax[2].plot(f, A, color=c, lw=1.4, label=f"#{n} {lab}  (피크 {fp:.2f} Hz, ±{ap_:.2f})")

    # 스펙트로그램: 비교 구간 전체 범위
    T0, T1 = min(s[0] for s in segs) - SETTLE, max(s[1] for s in segs)
    tu, yu = resample(t, sig, max(T0, t[0]), T1)
    yu = yu - np.convolve(yu, np.ones(int(4 * FS)) / int(4 * FS), mode="same")   # 4 s 이동평균 빼서 느린 드리프트 제거
    nfft = int(WELCH * FS)
    ax[1].specgram(yu, NFFT=nfft, Fs=FS, noverlap=int(nfft * 0.875), xextent=(tu[0], tu[-1]), cmap="magma", scale="dB")
    ax[1].set_ylim(0, BAND[1]); ax[1].set_ylabel("주파수 [Hz]"); ax[1].set_title("스펙트로그램 (밝을수록 그 주파수 진동이 큼)")
    for t0, t1, _ in segs:
        ax[1].axvline(t0, color="c", lw=0.7, ls="--")
    ax[1].set_xlim(tu[0], tu[-1]); ax[0].set_xlim(tu[0], tu[-1])
    win = (t >= tu[0]) & (t <= tu[-1])
    lo, hi = np.nanpercentile(sig[win], [0.5, 99.5]); pad = 0.2 * (hi - lo + 1e-6)
    ax[0].set_ylim(lo - pad, hi + pad)
    ax[1].set_xlabel("시간 [s]")
    ax[2].set_xlim(0, BAND[1]); ax[2].set_xlabel("주파수 [Hz]"); ax[2].set_ylabel(f"사인파 진폭 [{unit}]")
    ax[2].set_title("구간별 진폭 스펙트럼 (낮을수록 좋음)"); ax[2].grid(alpha=0.3); ax[2].legend(fontsize=8)
    fig.tight_layout()
    base = os.path.splitext(path)[0]
    fig.savefig(base + "_vib.png", dpi=110)
    with open(base + "_vib.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print(f"\n그림: {base}_vib.png\n표:   {base}_vib.csv")
    print("읽는 법: 피크 Hz = 흔들림 주기(1/Hz 초), 피크 진폭 = 그 주파수로 ± 몇 도 흔들리는지, 대역RMS = 앞뒤 흔들림 크기 (낮을수록 좋음)")
    print("        떨림5-20Hz = 빠른 잔떨림(바퀴 '징'). 0.01 근처면 정상, 0.02 넘게 커지면 FF/게인을 너무 올린 것")


if __name__ == "__main__":
    main()
