"""밸런싱 로그(tbal_*.csv) -> 요약 보고서(tbal_*_summary.md + _summary.csv).
main_teensy.py 가 종료할 때 자동 실행. 예전 로그도 직접 돌릴 수 있음:
  python3 session_report.py ~/logs/tbal_20261123_150000.csv

밸런싱 구간(bal_mode=1)마다:
  길이, 끝난 이유, 최대 기울기, 균형점 추천값(COM_TRIM_DEG), 힙 자세·토크, 바퀴 토크, 배터리 전압, ODrive 하트비트
균형점 추천값 = 끝날 때 trim - (안정 구간 평균 th_ref).  제자리에서 버틸 때 적분이 찾아간 진짜 균형점.
v5: 다리 각도 q 별 균형 피치 표 (BAL_TABLE) - 밸런싱 중 거의 안 움직일 때의 IMU 피치를 q 2도 칸마다 평균.
    'y' 스윕 테스트 로그로 돌리면 config.py 에 그대로 붙일 BAL_TABLE 줄이 나옴. 고정 자세 밸런싱 로그도 그 자세 한 점이 나옴.
v5.2: 's' 사인 스쿼트 로그도 표에 씀. 힙 토크를 다리 올라갈 때/내려갈 때로 나눠서 중력·마찰 추정 (HIP_G0, HIP_G1, HIP_FRIC 추천), 힙 최고 온도.
"""
import csv, math, os, sys, time

ERR_TXT = ["", "IMU 끊김", "힙 고장/홀드 아님", "넘어짐(30도)", "ODrive 에러/끊김", "ODrive 준비 안 됨",
           "시작 기울기 너무 큼", "PC 끊김", "ODrive closed-loop 실패", "정지 명령(x)"]
DEG = 180.0 / math.pi
try:
    import config as _C
    _REF = tuple(getattr(_C, "HIP_REF_DEG", (45.5, 99.7))); _IMU_SIGN = _C.IMU_SIGN; _IMU_MOUNT = _C.IMU_MOUNT_DEG
except Exception:
    _REF, _IMU_SIGN, _IMU_MOUNT = (45.5, 99.7), 1.0, 0.0
BIN_DEG = 2.0          # 표 칸 크기 [deg]
MIN_ROWS = 125         # 칸마다 최소 0.5 s


def q_of(r):
    q = _f(r, "q")
    if q == q:
        return q
    return 0.5 * ((_f(r, "hip_abs_L") - _REF[0]) + (_f(r, "hip_abs_R") - _REF[1]))     # v4 로그


def pitch_deg(r):
    return _IMU_SIGN * _f(r, "pitch") * DEG - _IMU_MOUNT


def bal_table(rows):
    """밸런싱 중(시작 2 s 뒤) '스스로 가만히 서 있던' 행만 q 2도 칸별로 평균 -> (q, 균형 피치, 데이터 s, SD)
    조건: |v| < 0.1 m/s, 최근 3 s 동안 0.1 m 안 움직이고 다리가 0.5 도 안 변함 (스윕 1.5 도/s 는 별도 처리),
          속도 적분이 한계에 안 붙음(붙어 있으면 굴러가거나 손이 받친 것), 칸 SD < 1.5 도 (흔들리던 구간 제외)
    스윕(seq=2) 중에는 다리가 계속 움직이니까 다리 조건 대신 3 s 동안 0.15 m 안 움직임만 봄"""
    v5 = bool(rows) and "q" in rows[0]
    try:
        i_max = _C.PID_I_MAX if v5 else 2.0; th_max = _C.PID_THREF_MAX_DEG
    except Exception:
        i_max, th_max = (4.0 if v5 else 2.0), 8.0
    bins, t_start, prev_bal, xs = {}, None, False, []
    for r in rows:
        bal = int(_f(r, "bal_mode", 0)) == 1
        if bal and not prev_bal:
            t_start = _f(r, "t_pc"); xs = []
        prev_bal = bal
        if not bal:
            continue
        x, q = _f(r, "x"), q_of(r); xs.append((x, q))
        if _f(r, "t_pc") - t_start < 3.0 or len(xs) < 750:
            continue
        sat = 0.85 * min(th_max, _f(r, "KIV", 0.036) * i_max * DEG)
        x3, q3 = xs[-750]
        sweeping = int(_f(r, "seq", 0)) in (2, 3)
        if abs(_f(r, "v_meas", 9)) > 0.1 or abs(_f(r, "th_ref", 9) * DEG) > sat:
            continue
        if sweeping:
            if abs(x - x3) > 0.15:
                continue
        elif abs(x - x3) > 0.1 or abs(q - q3) > 0.5:
            continue
        pd = pitch_deg(r)
        if q != q or pd != pd:
            continue
        bins.setdefault(round(q / BIN_DEG), []).append((q, pd))
    out = []
    for k in sorted(bins):
        v = bins[k]
        if len(v) < MIN_ROWS:
            continue
        qs = sum(x for x, _ in v) / len(v); ps = sum(y for _, y in v) / len(v)
        sd = math.sqrt(sum((y - ps) ** 2 for _, y in v) / len(v))
        if sd < 1.5:
            out.append((qs, ps, len(v) / 250.0, sd))
    return out


def hip_ff_table(rows, side=None):
    """v5.7: side = None 좌우 평균, "L" / "R" 한쪽만.
    힙 고정 + 밸런싱 중, 다리가 움직일 때: q 3도 칸마다 올라갈 때(펴짐, q 감소) / 내려갈 때(접힘) 평균 토크 (좌우 평균, 다리 기준)
    중력 = (올라감 + 내려감)/2, 마찰 = (내려감 - 올라감)/2 의 반대 부호 크기"""
    t = [_f(r, "t_pc") for r in rows]; q = [q_of(r) for r in rows]
    n = 50
    out = {}
    for i in range(n, len(rows) - n):
        r = rows[i]
        if int(_f(r, "bal_mode", 0)) != 1 or not (int(_f(r, "flags", 0)) & 4):
            continue
        dt = t[i + n] - t[i - n]
        if not dt or dt <= 0:
            continue
        qd = (q[i + n] - q[i - n]) / dt
        tau = _f(r, "hipTL") if side == "L" else _f(r, "hipTR") if side == "R" else 0.5 * (_f(r, "hipTL") + _f(r, "hipTR"))
        if tau != tau or q[i] != q[i]:
            continue
        k = int(math.floor(q[i] / 3.0))
        d = out.setdefault(k, {"up": [], "dn": []})
        if qd < -1.0: d["up"].append(tau)
        elif qd > 1.0: d["dn"].append(tau)
    res = []
    for k in sorted(out):
        u, dn = out[k]["up"], out[k]["dn"]
        if len(u) > 50 and len(dn) > 50:
            mu, md = sum(u) / len(u), sum(dn) / len(dn)
            res.append((k * 3.0 + 1.5, mu, md, 0.5 * (mu + md), 0.5 * abs(md - mu)))
    return res


def pick8(tab):
    if len(tab) <= 8:
        return tab
    idx = [round(i * (len(tab) - 1) / 7) for i in range(8)]
    return [tab[i] for i in idx]


def _f(r, k, default=float("nan")):
    try:
        return float(r[k])
    except (KeyError, ValueError, TypeError):
        return default


def _stats(vals):
    v = [x for x in vals if x == x]
    if not v:
        return float("nan"), float("nan"), float("nan")
    mean = sum(v) / len(v)
    rms = math.sqrt(sum(x * x for x in v) / len(v))
    return mean, rms, max(abs(x) for x in v)


def segments(rows):
    segs, cur = [], None
    for i, r in enumerate(rows):
        bal = int(_f(r, "bal_mode", 0)) == 1
        if bal and cur is None:
            cur = [i, i]
        elif bal:
            cur[1] = i
        elif cur is not None:
            segs.append((cur[0], cur[1], i)); cur = None
    if cur is not None:
        segs.append((cur[0], cur[1], None))
    return segs


def analyze(rows, kt=None):
    out = []
    for n, (a, b, nxt) in enumerate(segments(rows), 1):
        seg = rows[a:b + 1]
        t0, t1 = _f(seg[0], "t_pc"), _f(seg[-1], "t_pc")
        dur = t1 - t0
        if nxt is not None:
            e = int(_f(rows[nxt], "bal_err", 0)); why = ERR_TXT[e] if 0 <= e < len(ERR_TXT) else str(e)
            if int(_f(rows[nxt], "bal_mode", 0)) == 0 and e == 0: why = "b 로 정지"
        else:
            why = "로그 끝"
        # 안정 구간: 끝 1초 버리고, 마지막 5초 중 거의 멈춰 있는 행 (|v| < 0.1 m/s)
        stable = [r for r in seg if t1 - 6.0 <= _f(r, "t_pc") <= t1 - 1.0 and abs(_f(r, "v_meas", 9)) < 0.1]
        if dur < 4.0 or len(stable) < 50:
            stable = []
        thmax = max(abs(_f(r, "th_com", 0)) * DEG for r in seg)
        trim_end = _f(seg[-1], "trim_deg")
        if stable:
            thref = sum(_f(r, "th_ref") for r in stable) / len(stable) * DEG
            pitch = sum(_f(r, "pitch") for r in stable) / len(stable) * DEG
            rec = trim_end - thref
        else:
            thref = pitch = rec = float("nan")
        base = stable if stable else seg
        hip_abs = (_stats([_f(r, "hip_abs_L") for r in base])[0], _stats([_f(r, "hip_abs_R") for r in base])[0])
        qrange = [q_of(r) for r in seg]; qrange = [x for x in qrange if x == x]
        qmin, qmax = (min(qrange), max(qrange)) if qrange else (float("nan"), float("nan"))
        tauH = (_stats([_f(r, "hipTL") for r in seg]), _stats([_f(r, "hipTR") for r in seg]))
        temps = [x for x in (_f(r, "temp_L") for r in seg) if x == x] + [x for x in (_f(r, "temp_R") for r in seg) if x == x]
        if "tauW_L" in seg[0]:
            tauW = (_stats([_f(r, "tauW_L") for r in seg]), _stats([_f(r, "tauW_R") for r in seg]))
        else:
            k = kt if kt else 1.0
            tauW = (_stats([k * _f(r, "iq_L") for r in seg]), _stats([k * _f(r, "iq_R") for r in seg]))
        vb = [x for x in (_f(r, "vbus") for r in seg) if x == x and x > 1]
        hb = [x for x in (_f(r, "od_hb_hz") for r in seg) if x == x]
        out.append(dict(n=n, t0=t0, dur=dur, why=why, thmax=thmax, trim=trim_end, thref=thref, pitch=pitch, rec=rec,
                        hip_abs=hip_abs, qmin=qmin, qmax=qmax, tauH=tauH, tauW=tauW, vmin=min(vb) if vb else float("nan"),
                        hbmin=min(hb) if hb else float("nan"), stable=bool(stable),
                        tmax=max(temps) if temps else float("nan")))
    return out


def fmt(x, nd=2, sign=True):
    if x != x:
        return "-"
    return f"{x:+.{nd}f}" if sign else f"{x:.{nd}f}"


def write_summary(csv_path, kt=None):
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    base = os.path.splitext(csv_path)[0]
    md_path, sc_path = base + "_summary.md", base + "_summary.csv"
    res = analyze(rows, kt)
    L = [f"# 밸런싱 요약 — {os.path.basename(csv_path)}", "",
         f"- 만든 시각: {time.strftime('%Y-%m-%d %H:%M')}",
         f"- 로그 행 수: {len(rows)} (약 {len(rows) / 250:.0f} 초)", f"- 밸런싱 구간: {len(res)} 개", ""]
    if rows:
        r0 = rows[0]
        L += [f"- 게인: KPth {r0.get('KTH', '-')}, KDth {r0.get('KW', '-')}, KPv {r0.get('KPV', '-')}, KIv {r0.get('KIV', '-')}, 전체배율 {r0.get('gain', '-')}", ""]
    if not res:
        L += ["밸런싱 구간이 없습니다 (b 를 누르지 않았거나 바로 거부됨).", ""]
    else:
        L += ["## 구간별 결과", "",
              "| # | 길이 [s] | 끝난 이유 | 최대 기울기 [°] | 끝 trim [°] | 평균 θ_ref [°] | **추천 COM_TRIM_DEG [°]** | 균형 때 IMU 피치 [°] | 힙 절대각 L / R [°] | 다리 q 범위 [°] |",
              "|---|---|---|---|---|---|---|---|---|---|"]
        for s in res:
            L.append(f"| {s['n']} | {s['dur']:.1f} | {s['why']} | {s['thmax']:.1f} | {fmt(s['trim'])} | {fmt(s['thref'])} | "
                     f"**{fmt(s['rec'])}** | {fmt(s['pitch'])} | {fmt(s['hip_abs'][0], 1)} / {fmt(s['hip_abs'][1], 1)} | {fmt(s['qmin'], 1)} ~ {fmt(s['qmax'], 1)} |")
        L += ["", "추천 COM_TRIM_DEG 는 4초 이상 서 있었고 마지막 5초 동안 거의 멈춰 있던 구간에서만 계산합니다 (나머지는 -).",
              "v5 에서는 균형점 표(BAL_TABLE) 위에 더하는 보정값이라, 표가 맞으면 0 근처가 나옵니다.", ""]
        tab = bal_table(rows)
        L += ["## 다리 각도별 균형점 표 (v5)", ""]
        if tab:
            L += ["| 다리 q [°] (+ 접힘) | 균형 피치 [°] | 데이터 [s] | 흔들림 SD [°] |", "|---|---|---|---|"]
            for q, pd, sec, sd in tab:
                L.append(f"| {q:+.1f} | {pd:+.2f} | {sec:.1f} | {sd:.2f} |")
            sel = pick8(tab)
            line = "BAL_TABLE     = [" + ", ".join(f"({q:.1f}, {pd:.2f})" for q, pd, _, _ in sel) + "]"
            L += ["", "config.py 에 그대로 붙여 넣기:", "", "```python", line, "```", ""]
            if len(tab) >= 2:
                n = len(tab); mq = sum(t[0] for t in tab) / n; mp = sum(t[1] for t in tab) / n
                sxx = sum((t[0] - mq) ** 2 for t in tab)
                if sxx > 1e-6:
                    b = sum((t[0] - mq) * (t[1] - mp) for t in tab) / sxx
                    L += [f"- 직선 근사: 균형 피치 ≈ {mp - b * mq:+.2f} + {b:.3f} × q  (다리 1° 접을 때 균형점 {b:+.3f}° 이동)", ""]
            if len(tab) == 1:
                L += ["- 한 자세 데이터만 있음 → 이 점만 기존 표에 더하거나, 'y' 스윕 테스트로 범위 전체를 측정", ""]
        else:
            L += ["밸런싱 중 가만히 있던 데이터가 부족해서 표를 못 만듦 (칸마다 0.5 s 이상 필요).", ""]
        L += [
              "## 토크 · 전원", "",
              "| # | 힙 토크 L 평균 / 최대 [N·m] | 힙 토크 R 평균 / 최대 [N·m] | 바퀴 토크 L 평균 / RMS / 최대 [N·m] | 바퀴 토크 R 평균 / RMS / 최대 [N·m] | 최저 전압 [V] | 최저 하트비트 [Hz] | 힙 최고 온도 [°C] |",
              "|---|---|---|---|---|---|---|---|"]
        for s in res:
            (hl, _, hlm), (hr, _, hrm) = s["tauH"]
            (wl, wlr, wlm), (wr, wrr, wrm) = s["tauW"]
            L.append(f"| {s['n']} | {fmt(hl)} / {fmt(hlm, 2, False)} | {fmt(hr)} / {fmt(hrm, 2, False)} | "
                     f"{fmt(wl)} / {fmt(wlr, 2, False)} / {fmt(wlm, 2, False)} | {fmt(wr)} / {fmt(wrr, 2, False)} / {fmt(wrm, 2, False)} | "
                     f"{fmt(s['vmin'], 1, False)} | {fmt(s['hbmin'], 0, False)} | {fmt(s['tmax'], 0, False)} |")
        ffs = {sd: hip_ff_table(rows, sd) for sd in ("L", "R")}
        if ffs["L"] or ffs["R"]:
            L += ["", "## 힙 중력 · 마찰 (다리가 움직인 구간, 다리별, 다리 기준 토크) — v5.7 좌우 따로", "",
                  "| 다리 | q [°] | 올라갈 때(펴짐) [N·m] | 내려갈 때(접힘) [N·m] | 중력 = 평균 [N·m] | 마찰 = 차이/2 [N·m] |", "|---|---|---|---|---|---|"]
            fit = {}
            for sd in ("L", "R"):
                ff = ffs[sd]
                for qc, mu, md, g, fr in ff:
                    L.append(f"| {sd} | {qc:+.1f} | {mu:+.2f} | {md:+.2f} | {g:+.2f} | {fr:.2f} |")
                if len(ff) >= 2:
                    n = len(ff); mq = sum(x[0] for x in ff) / n; mg = sum(x[3] for x in ff) / n
                    sxx = sum((x[0] - mq) ** 2 for x in ff)
                    g1 = sum((x[0] - mq) * (x[3] - mg) for x in ff) / sxx if sxx > 1e-6 else 0.0
                    fit[sd] = (mg - g1 * mq, g1, sum(x[4] for x in ff) / n)
            if len(fit) == 2:
                (g0l, g1l, frl), (g0r, g1r, frr) = fit["L"], fit["R"]
                L += ["", "config.py 에 그대로 (힙 피드포워드, (왼쪽, 오른쪽)):", "", "```python",
                      f"HIP_G0        = ({g0l:.2f}, {g0r:.2f})", f"HIP_G1        = ({g1l:.3f}, {g1r:.3f})",
                      f"HIP_FRIC      = ({frl:.2f}, {frr:.2f})", "```", "",
                      f"좌우 마찰 차이 {frl - frr:+.2f} N·m (+ = 왼쪽이 더 뻑뻑). 0.5 넘으면 기구 점검 추천.", ""]
        good = [s["rec"] for s in res if s["rec"] == s["rec"]]
        L += ["", "바퀴 토크 = WHEEL_KT × 측정 전류. WHEEL_KT 는 config.py 값 (tools/measure.py 로 ODrive 값 확인 필요).",
              "하트비트가 0 이면 그 구간에 ODrive CAN 이 끊긴 것.", ""]
        if good:
            avg = sum(good) / len(good)
            L += ["## 결론", "", f"- trim 추천 평균: **COM_TRIM_DEG = {avg:+.2f}**  (구간 {len(good)} 개)",
                  "- 표(BAL_TABLE)를 위 값으로 바꿨다면 COM_TRIM_DEG 는 0 으로. 표를 안 바꿀 때만 이 값을 넣기", ""]
    with open(md_path, "w") as f:
        f.write("\n".join(L) + "\n")
    with open(sc_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["seg", "dur_s", "end", "max_tilt_deg", "trim_end_deg", "thref_mean_deg", "rec_com_trim_deg", "pitch_deg",
                    "hip_abs_L_deg", "hip_abs_R_deg", "hipT_L_mean", "hipT_L_max", "hipT_R_mean", "hipT_R_max",
                    "tauW_L_mean", "tauW_L_rms", "tauW_L_max", "tauW_R_mean", "tauW_R_rms", "tauW_R_max", "vbus_min", "hb_min"])
        for s in res:
            (hl, _, hlm), (hr, _, hrm) = s["tauH"]; (wl, wlr, wlm), (wr, wrr, wrm) = s["tauW"]
            w.writerow([s["n"], round(s["dur"], 2), s["why"], round(s["thmax"], 2), s["trim"], s["thref"], s["rec"], s["pitch"],
                        s["hip_abs"][0], s["hip_abs"][1], hl, hlm, hr, hrm, wl, wlr, wlm, wr, wrr, wrm, s["vmin"], s["hbmin"]])
    return md_path


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__); sys.exit(1)
    for p in sys.argv[1:]:
        print(write_summary(p))
