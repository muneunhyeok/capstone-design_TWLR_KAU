#!/usr/bin/env python3
"""TWLR 게인 튜닝 성적표 — 로그 하나를 숫자 몇 개로 줄여서 실행끼리 비교

사용:
  python3 tools/tune_report.py                       # 가장 최근 로그
  python3 tools/tune_report.py ~/logs/tbal_XXXX.csv
  python3 tools/tune_report.py --note "vel_gain 0.3"  # 이번에 바꾼 것 메모 (기록에 같이 저장)
  python3 tools/tune_report.py --t0 60 --t1 120      # 이 구간만 (실행 중에 5/6 키로 값을 바꿨으면 구간별로 따로)

출력: 화면 성적표 + ~/logs/tune_history.csv 에 한 줄 추가 (실행끼리 비교용)
필요: numpy 만 (pandas 없어도 됨). v5.2 ~ v5.4 로그 모두 OK.

봐야 할 숫자 (좋아지는 방향):
  서 있기  흔들림 SD ↓, p2p ↓, 바퀴 추종(작은 명령) ↑ (목표 0.8 이상), 바퀴 멈춤 비율 ↓
  주행     80% 도달 시간 ↓ (목표 < 1 s), 최고 속도 / 목표 → 1.0 (오버슈트 ↓)
  CAN      하트비트 최저 ~20, 끊김 0
"""
import argparse, csv, glob, math, os, sys, time
import numpy as np

R2D = 180.0 / math.pi
TRACK_LAG = 9          # 바퀴 응답 지연 [행] (11-25 로그: 약 54 ms = 9 행 x 6 ms)


def latest_log(log_dir):
    fs = [f for f in sorted(glob.glob(os.path.join(os.path.expanduser(log_dir), "tbal_*.csv")))
          if not f.endswith("_summary.csv")]
    if not fs:
        sys.exit("로그 없음")
    return fs[-1]


def load(path):
    with open(path, newline="") as f:
        r = csv.reader(f)
        head = next(r)
        rows = []
        for row in r:
            try:
                rows.append([float(x) if x != "" else np.nan for x in row])
            except ValueError:
                continue
    a = np.array([r for r in rows if len(r) == len(head)], dtype=float)
    return {h: a[:, i] for i, h in enumerate(head)}


def zero(d, name, n):
    return d[name] if name in d else np.zeros(n)


def runs(mask):
    """True 구간들의 (시작, 끝) 인덱스"""
    m = np.concatenate([[False], mask, [False]]).astype(int)
    s = np.where(np.diff(m) == 1)[0]
    e = np.where(np.diff(m) == -1)[0]
    return list(zip(s, e))


def peak_freq(t, y):
    if len(y) < 200:
        return np.nan
    fs = 1.0 / np.median(np.diff(t))
    y = (y - y.mean()) * np.hanning(len(y))
    Y = np.abs(np.fft.rfft(y))
    f = np.fft.rfftfreq(len(y), 1 / fs)
    m = (f > 0.2) & (f < 10)
    return f[m][np.argmax(Y[m])]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?")
    ap.add_argument("--log-dir", default="~/logs")
    ap.add_argument("--note", default="", help="이번 실행에서 바꾼 것 (기록용)")
    ap.add_argument("--t0", type=float, default=None, help="분석 시작 [s, 로그 시작 기준]")
    ap.add_argument("--t1", type=float, default=None, help="분석 끝 [s]")
    a = ap.parse_args()
    path = os.path.expanduser(a.csv) if a.csv else latest_log(a.log_dir)
    d = load(path)
    t_all = d["t_pc"] - d["t_pc"][0]
    keep = np.ones(len(t_all), bool)
    if a.t0 is not None: keep &= t_all >= a.t0
    if a.t1 is not None: keep &= t_all <= a.t1
    d = {k: v[keep] for k, v in d.items()}
    n = len(d["t_pc"])
    t = t_all[keep]

    bal = d["bal_mode"] == 1
    vref = zero(d, "v_ref", n); yaw = zero(d, "yaw_ref", n)
    seq = zero(d, "seq", n); roll = zero(d, "roll_state", n)
    x = d["x"]; vcmd = d["v_cmd"]
    th = d["th_com"] * R2D

    # 위치로 구한 실제 바퀴 속도 (속도 측정값보다 덜 계단짐)
    k = 5
    vx = np.full(n, np.nan)
    vx[k:-k] = (x[2 * k:] - x[:-2 * k]) / np.maximum(t[2 * k:] - t[:-2 * k], 1e-3)
    vx[~bal] = np.nan

    # ---------- 서 있기: 밸런싱 중 + 주행/회전/스쿼트/롤 없음 + 밸런싱 시작 3 s 뒤 + 주행 끝 2 s 뒤 ----------
    busy = (np.abs(vref) > 1e-4) | (np.abs(yaw) > 1e-4) | (seq != 0) | (roll != 0)
    quiet = bal & ~busy
    dt_row = np.median(np.diff(t))
    pad = int(2.0 / dt_row)
    # 주행 끝난 뒤 2 s 제외
    for s, e in runs(busy):
        quiet[e:e + pad] = False
    for s, e in runs(bal):
        quiet[s:s + int(3.0 / dt_row)] = False

    stand = {}
    q_runs = [(s, e) for s, e in runs(quiet) if t[e - 1] - t[s] >= 5.0]
    if q_runs:
        idx = np.concatenate([np.arange(s, e) for s, e in q_runs])
        stand["dur"] = sum(t[e - 1] - t[s] for s, e in q_runs)
        # 10 s 창마다 흔들림을 구해서 중앙값 (밸런싱 직후 자리 잡는 구간 하나 때문에 숫자가 튀지 않게)
        sds, p2ps = [], []
        for s, e in q_runs:
            j = s
            while j < e:
                je = np.searchsorted(t, t[j] + 10.0)
                if je > e or t[min(je, n) - 1] - t[j] < 9.5:
                    break
                w = th[j:je]; sds.append(np.std(w)); p2ps.append(np.percentile(w, 97.5) - np.percentile(w, 2.5))
                j = je
        stand["sd"] = np.median(sds) if sds else np.std(th[idx])
        stand["sd_worst"] = max(sds) if sds else np.nan
        stand["p2p"] = np.median(p2ps) if p2ps else np.nan
        s, e = max(q_runs, key=lambda r: r[1] - r[0])
        stand["freq"] = peak_freq(t[s:e], th[s:e])
        ii = idx[idx + TRACK_LAG < n]
        small = np.abs(vcmd[ii]) < 0.03
        vc = vcmd[ii][small]; vr = vx[ii + TRACK_LAG][small]
        ok = ~np.isnan(vr)
        stand["track"] = np.sum(vr[ok] * vc[ok]) / max(np.sum(vc[ok] ** 2), 1e-12)
        stand["still"] = np.mean(np.abs(vr[ok]) < 0.001)
        stand["vcmd_rms"] = np.sqrt(np.mean(vcmd[idx] ** 2))
        drift = sum(abs(x[e - 1] - x[s]) for s, e in q_runs)
        stand["drift"] = drift / stand["dur"] * 60

    # 전체 속도 구간별 바퀴 추종 (작은 명령일수록 안 따라가는지)
    bins = [(0, 0.01), (0.01, 0.03), (0.03, 0.08), (0.08, 0.3)]
    track_bins = []
    ii = np.where(bal)[0]; ii = ii[ii + TRACK_LAG < n]
    for lo, hi in bins:
        m = (np.abs(vcmd[ii]) >= lo) & (np.abs(vcmd[ii]) < hi)
        vc = vcmd[ii][m]; vr = vx[ii + TRACK_LAG][m]; ok = ~np.isnan(vr)
        track_bins.append(np.sum(vr[ok] * vc[ok]) / max(np.sum(vc[ok] ** 2), 1e-12) if ok.sum() > 50 else np.nan)

    # ---------- 주행: v_ref 가 1.5 s 이상 켜진 구간 ----------
    drives = []
    for s, e in runs(bal & (np.abs(vref) > 1e-4)):
        if t[e - 1] - t[s] < 1.5:
            continue
        sg = np.sign(np.mean(vref[s:e])); vmax = np.max(np.abs(vref[s:e]))
        v = sg * vx[s:e]
        hit = np.where(v >= 0.8 * vmax)[0]
        t80 = t[s + hit[0]] - t[s] if len(hit) else np.nan
        peak = np.nanmax(v) / vmax
        # 키 뗀 뒤: 다음 주행 전까지 2.5 s 이상 비어 있으면 굴러간 거리
        coast = np.nan
        nxt = e + int(2.5 / dt_row)
        if nxt < n and not np.any(np.abs(vref[e:nxt]) > 1e-4):
            coast = sg * (x[nxt] - x[e])
        drives.append((t[s], sg, vmax, t80, peak, coast))

    # ---------- CAN ----------
    hb = d.get("od_hb_hz", np.full(n, np.nan))
    fl = d.get("flags", np.full(n, 48)).astype(int)
    alive = (fl & 0x30) == 0x30
    drops = int(np.sum(alive[:-1] & ~alive[1:] & bal[1:]))      # 밸런싱 중 끊긴 횟수
    hb_min = np.nanmin(hb[bal]) if bal.any() else np.nan

    # ---------- 출력 ----------
    g = {k: (d[k][bal][-1] if k in d and bal.any() else np.nan) for k in ("KTH", "KW", "KPV", "KIV", "gain", "WFRIC", "WACC")}
    name = os.path.basename(path)
    print(f"\n=== 튜닝 성적표: {name} ===")
    rng = f"  (구간 {t[0]:.0f}~{t[-1]:.0f} s)" if (a.t0 is not None or a.t1 is not None) else ""
    print(f"게인  KPth {g['KTH']:.2f}  KDth {g['KW']:.2f}  KPv {g['KPV']:.3f}  KIv {g['KIV']:.3f}  배율 {g['gain']:.2f}{rng}")
    if "WFRIC" in d:
        print(f"바퀴 FF (v5.5)  마찰 {g['WFRIC']:.2f} N·m  가속도 {g['WACC']:.2f} N·m/(m/s²)")
        for k in ("WFRIC", "WACC", "KTH", "KW", "KPV", "KIV"):
            v = d[k][bal]
            if len(v) and np.nanmax(v) - np.nanmin(v) > 1e-6:
                ch = np.where(np.abs(np.diff(v)) > 1e-6)[0]
                tb = t[bal]
                print(f"  ※ {k} 가 실행 중에 바뀜: " + ", ".join(f"{tb[i + 1]:.0f}s→{v[i + 1]:.3g}" for i in ch[:8]) +
                      "  → 값별로 --t0 --t1 로 나눠서 다시 돌리기")
    bal_s = sum(t[e - 1] - t[s] for s, e in runs(bal))
    print(f"밸런싱 {bal_s:.0f} s   CAN 하트비트 최저 {hb_min:.0f} Hz, 끊김 {drops} 번   Teensy 루프 {np.nanmedian(d.get('loopHz', [np.nan])):.0f} Hz")
    if stand:
        print(f"\n[서 있기] {stand['dur']:.0f} s 분석")
        print(f"  흔들림 SD {stand['sd']:.2f}° (10 s 창 중앙값, 제일 나쁜 창 {stand['sd_worst']:.2f}°)   p2p(95%) {stand['p2p']:.2f}°   주기 {stand['freq']:.2f} Hz")
        print(f"  바퀴 추종(작은 명령 <0.03 m/s) {stand['track']:.2f}  (1.0 = 명령대로, 목표 ≥ 0.8)   바퀴 멈춤 비율 {stand['still']:.2f}")
        print(f"  속도 명령 RMS {stand['vcmd_rms']:.3f} m/s   위치 흘러감 {stand['drift']:.2f} m/분")
    else:
        print("\n[서 있기] 5 s 이상 가만히 선 구간 없음")
    print("\n[바퀴 추종, 명령 크기별]  " + "   ".join(f"{lo:.2f}~{hi:.2f}: {r:.2f}" for (lo, hi), r in zip(bins, track_bins)))
    if drives:
        print(f"\n[주행] {len(drives)} 번 (1.5 s 이상 누른 것)")
        print("  시작[s]  방향  목표   80%도달[s]  최고/목표  키 뗀 뒤 굴러감[m]")
        for ts, sg, vm, t80, pk, co in drives:
            print(f"  {ts:7.1f}   {'앞' if sg > 0 else '뒤'}   {vm:.2f}    {t80:5.2f}       {pk:4.2f}       {co:+.2f}" .replace("+nan", "  - ").replace("nan", " - "))
        t80s = [r[3] for r in drives if r[3] == r[3]]; pks = [r[4] for r in drives]
        print(f"  평균: 80% 도달 {np.mean(t80s) if t80s else np.nan:.2f} s, 최고/목표 {np.mean(pks):.2f}")

    # ---------- 기록 ----------
    hist = os.path.join(os.path.expanduser(a.log_dir), "tune_history.csv")
    new = not os.path.exists(hist)
    with open(hist, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["log", "made", "note", "t0", "t1", "KPth", "KDth", "KPv", "KIv", "WFRIC", "WACC", "bal_s", "hb_min", "can_drops",
                        "stand_sd", "stand_p2p", "stand_hz", "track_small", "wheel_still", "drift_m_per_min",
                        "n_drive", "t80_mean", "peak_ratio_mean"])
        t80s = [r[3] for r in drives if r[3] == r[3]]
        w.writerow([name, time.strftime("%m-%d %H:%M"), a.note, round(t[0]), round(t[-1]), g["KTH"], g["KW"], g["KPV"], g["KIV"],
                    g["WFRIC"], g["WACC"],
                    round(bal_s), round(hb_min, 1), drops,
                    *(round(stand.get(k, np.nan), 3) for k in ("sd", "p2p", "freq", "track", "still", "drift")),
                    len(drives), round(np.mean(t80s), 2) if t80s else "", round(np.mean([r[4] for r in drives]), 2) if drives else ""])
    print(f"\n기록 추가: {hist}")


if __name__ == "__main__":
    main()
