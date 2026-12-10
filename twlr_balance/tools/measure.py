"""TWLR 센서 측정 도우미 (펌웨어 v5).  화면 안내대로 Enter 만 누르면 됨. 결과는 ~/logs/measure_*.md / .json

  python3 tools/measure.py                  # 전체 (상태 → CAN → 다리 → 힙 토크 → 바퀴 → ODrive 설정)
  python3 tools/measure.py --only leg,wheel # 일부만:  health, can, leg, torque, wheel, odrive
  python3 tools/measure.py --can-sec 300    # CAN 방치 시간 (기본 120 초)

각 단계에서 s 를 입력하면 건너뜀, q 는 지금까지 결과 저장하고 종료.
균형점(자세별)은 main_teensy.py 로 밸런싱하면 종료할 때 요약 보고서에 자동으로 나옴.
"""
import os, sys, time, json, math, threading, argparse, collections
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import config as C
from teensy_link import (Parser, encode_cmd, IX_FLAGS, IX_IMUOK, IX_HBHZ, IX_ENCHZ, IX_HIPABS_L, IX_HIPABS_R,
                         IX_IQ_L, IX_IQ_R, IX_VBUS, IX_X, IX_VMEAS)

I_HIPL, I_HIPR, I_TAUL, I_TAUR, I_LOOP, I_IMUEV = 7, 8, 11, 12, 13, 15

class Link(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        import serial
        self.ser = serial.Serial(port, C.TEENSY_BAUD, timeout=0.005)
        self.par = Parser(); self.buf = collections.deque(maxlen=250 * 10); self.lock = threading.Lock(); self.run_ = True
    def cmd(self, c, a=0.0, b=0.0):
        with self.lock:
            self.ser.write(encode_cmd(c, a, b))
    def run(self):
        t_hb = 0
        while self.run_:
            try:
                d = self.ser.read(1024)
            except Exception:
                time.sleep(0.1); continue
            now = time.monotonic()
            for p in self.par.feed(d):
                self.buf.append((now, p))
            if now - t_hb > 0.1:
                self.cmd('W'); t_hb = now
    def last(self):
        return self.buf[-1][1] if self.buf else None
    def window(self, sec):
        t = time.monotonic()
        return [p for (tt, p) in list(self.buf) if t - tt <= sec]
    def avg(self, idx, sec=1.0):
        w = self.window(sec)
        return sum(p[idx] for p in w) / len(w) if w else float("nan")

def ask(msg):
    a = input(f"\n▶ {msg}  [Enter 진행 / s 건너뛰기 / q 끝내기] ").strip().lower()
    if a == "q":
        raise KeyboardInterrupt
    return a != "s"

def section(t):
    print("\n" + "=" * 70 + f"\n {t}\n" + "=" * 70)

# ---------------------------------------------------------------- 단계들
def st_health(L, R):
    section("0. 상태 확인 (3초)")
    time.sleep(3)
    p = L.last()
    if p is None:
        print("  Teensy 패킷 없음 → 펌웨어 v5 업로드했는지, 포트 확인"); R["health"] = {"ok": False}; return
    fl = int(p[IX_FLAGS])
    h = {"teensy_loop_hz": round(L.avg(I_LOOP, 2), 1), "imu_ok": int(p[IX_IMUOK]), "imu_event_hz": round(L.avg(I_IMUEV, 2), 1),
         "odrive_L_alive": bool(fl & 16), "odrive_R_alive": bool(fl & 32), "hb_hz": round(L.avg(IX_HBHZ, 2), 1),
         "enc_hz": round(L.avg(IX_ENCHZ, 2), 1), "vbus_V": round(L.avg(IX_VBUS, 2), 2)}
    for k, v in h.items(): print(f"  {k:16s} {v}")
    R["health"] = h

def st_can(L, R, sec):
    section(f"1. CAN 안정성 — 가만히 {sec} 초, 그다음 바퀴 돌리기 30 초")
    print("  ODrive 를 막 재부팅했다면 바퀴 움직임이 끝난 뒤 시작하세요. 로봇은 거치대(바퀴 띄움).")
    if not ask("시작"):
        return
    def watch(T, label):
        t0 = time.monotonic(); mins = {"hb": 999, "enc": 9999}; lost = 0; n = 0; first_lost = None
        while time.monotonic() - t0 < T:
            time.sleep(0.1); p = L.last()
            if p is None: continue
            n += 1; fl = int(p[IX_FLAGS])
            if (fl & 48) != 48:
                lost += 1
                if first_lost is None: first_lost = round(time.monotonic() - t0, 1)
            if time.monotonic() - t0 > 2:
                mins["hb"] = min(mins["hb"], p[IX_HBHZ]); mins["enc"] = min(mins["enc"], p[IX_ENCHZ])
            sys.stdout.write(f"\r  [{label}] {time.monotonic() - t0:5.0f}/{T}s  하트비트 {p[IX_HBHZ]:3.0f} Hz  엔코더 {p[IX_ENCHZ]:4.0f} Hz  "
                             f"살아있음 L={(fl >> 4) & 1} R={(fl >> 5) & 1}  끊긴 횟수 {lost}   "); sys.stdout.flush()
        print()
        return {"sec": T, "hb_min_hz": round(mins["hb"], 1), "enc_min_hz": round(mins["enc"], 1),
                "lost_samples_0.1s": lost, "first_lost_at_s": first_lost}
    r = {"idle": watch(sec, "방치")}
    if ask("이제 바퀴를 손으로 세게 앞뒤로 돌리면서 Enter (30초 측정)"):
        r["spin"] = watch(30, "돌리기")
    idle_bad = r["idle"]["lost_samples_0.1s"] > 0; spin_bad = r.get("spin", {}).get("lost_samples_0.1s", 0) > 0
    r["verdict"] = ("가만히 있어도 끊김 → 배선/종단 저항 문제" if idle_bad else
                    "돌릴 때만 끊김 → 모터 노이즈 (선 꼬기·GND·모터선과 분리)" if spin_bad else "끊김 없음")
    print("  판정:", r["verdict"]); R["can"] = r

def st_leg(L, R):
    section("2. 다리 펴는 방향 부호 + 가동 범위 (거치대, 다리 힘 빠진 상태)")
    print("  로봇을 거치대에 올려 바퀴가 뜨게 하세요. 힙에 힘이 빠지니 다리를 손으로 잡고 진행.")
    if not ask("준비되면"):
        return
    L.cmd('K', C.HIP_KP, C.HIP_KD); L.cmd('E'); time.sleep(0.5)
    pts = {}
    for key, msg in [("folded", "다리를 기구가 걸릴 때까지 끝까지 '접은' 상태로 잡고"),
                     ("extended", "다리를 끝까지 '편' 상태로 잡고"),
                     ("normal", "평소 밸런싱할 때 다리 자세로 잡고")]:
        if ask(msg):
            time.sleep(0.3)
            pts[key] = (round(L.avg(IX_HIPABS_L, 1.0), 2), round(L.avg(IX_HIPABS_R, 1.0), 2))
            print(f"  힙 절대각 L={pts[key][0]:+.2f}  R={pts[key][1]:+.2f} deg")
    L.cmd('D')
    r = {"abs_deg": pts}
    if "folded" in pts and "extended" in pts:
        d = [pts["extended"][i] - pts["folded"][i] for i in range(2)]
        r["range_deg"] = [round(abs(x), 2) for x in d]
        if min(abs(d[0]), abs(d[1])) < 5.0:
            print(f"  ⚠ 접음↔폄 차이가 너무 작음 (L {d[0]:+.1f}°, R {d[1]:+.1f}°) — 다리를 끝까지 움직였는지 확인. 부호 판정 안 함")
            R["leg"] = r; return
        sign = 1.0 if (d[0] + d[1]) > 0 else -1.0
        r["DPHI_SIGN"] = sign
        r["LR_same_sign"] = (d[0] > 0) == (d[1] > 0)
        print(f"  가동 범위 L {abs(d[0]):.1f}°, R {abs(d[1]):.1f}°   → 펼 때 각도 {'+' if sign > 0 else '−'}  → DPHI_SIGN = {sign:+.0f} (현재 config {C.DPHI_SIGN:+.0f})")
        if not r["LR_same_sign"]:
            print("  ⚠ 좌우 부호가 다름 — 펌웨어 dir 설정 확인 필요")
    R["leg"] = r

def st_torque(L, R):
    section("3. 자세별 힙 토크 · 처짐 (바닥에 내려놓고 몸통을 손으로 받친 상태)")
    print("  자세마다: 거치대에서 자세 잡기 → 고정 → 바닥에 내려 몸통을 똑바로 받치기 → 3초 측정 → 다시 거치대")
    print("  ⚠ 많이 접은 자세는 토크가 커서 힙 fault(10 N·m) 가 날 수 있음. 조금씩.")
    res = {}
    for pose in ["펴짐", "중간", "접힘"]:
        if not ask(f"[{pose}] 거치대 위에서 다리를 '{pose}' 자세로 잡고"):
            continue
        L.cmd('K', C.HIP_KP, C.HIP_KD); L.cmd('E'); time.sleep(0.4); L.cmd('H'); time.sleep(0.4)
        absd = (L.avg(IX_HIPABS_L, 0.3), L.avg(IX_HIPABS_R, 0.3))
        if not ask(f"[{pose}] 고정됨. 로봇을 바닥에 내려놓고 몸통을 똑바로 받친 채"):
            L.cmd('E'); continue
        time.sleep(3.0)
        fl = int(L.last()[IX_FLAGS])
        r = {"abs_deg_at_hold": [round(x, 2) for x in absd],
             "sag_deg": [round(L.avg(I_HIPL, 2.5), 2), round(L.avg(I_HIPR, 2.5), 2)],
             "torque_Nm": [round(L.avg(I_TAUL, 2.5), 2), round(L.avg(I_TAUR, 2.5), 2)],
             "hip_fault": bool(fl & 8)}
        print(f"  처짐 L={r['sag_deg'][0]:+.2f} R={r['sag_deg'][1]:+.2f} deg   토크 L={r['torque_Nm'][0]:+.2f} R={r['torque_Nm'][1]:+.2f} N·m"
              + ("   ⚠ 힙 fault!" if r["hip_fault"] else ""))
        res[pose] = r
        ask(f"[{pose}] 끝. 로봇을 다시 거치대에 올리고")
        L.cmd('E')
    L.cmd('D'); R["hip_torque"] = res

def st_wheel(L, R):
    section("4. 바퀴 반지름 (바닥에서 줄자로 밀기)")
    print(f"  지금 설정 WHEEL_RADIUS = {C.WHEEL_RADIUS} m. 로봇을 바닥에 두고 몸통을 잡은 채 굴려서 밀기.")
    if not ask("출발선에 바퀴축을 맞추고"):
        return
    time.sleep(0.3); x0 = L.avg(IX_X, 0.3)
    if not ask("줄자로 정확히 1 m 밀고 멈춘 뒤 (다른 거리면 Enter 후 입력)"):
        return
    time.sleep(0.3); x1 = L.avg(IX_X, 0.3)
    d = input("  실제로 민 거리 [m] (그냥 Enter = 1.0): ").strip()
    dist = float(d) if d else 1.0
    meas = x1 - x0
    r = {"real_m": dist, "measured_m": round(meas, 4)}
    if abs(meas) > 0.05:
        r["WHEEL_RADIUS_suggest"] = round(C.WHEEL_RADIUS * dist / abs(meas), 4)
        r["sign_ok"] = meas > 0
        print(f"  화면 이동거리 {meas:+.3f} m → WHEEL_RADIUS 추천 {r['WHEEL_RADIUS_suggest']} m"
              + ("" if meas > 0 else "   ⚠ 앞으로 밀었는데 − → 바퀴 방향 부호 확인"))
    else:
        print("  이동거리가 거의 0 — ODrive CAN(엔코더) 연결 확인")
    R["wheel"] = r

def st_odrive(R):
    section("5. ODrive 설정값 (USB, odrivetool 은 꺼져 있어야 함)")
    if not ask("읽기"):
        return
    try:
        import odrive
        print("  ODrive 찾는 중 (최대 15초)...")
        od = odrive.find_any(timeout=15)
    except Exception as e:
        print(f"  ODrive USB 연결 실패: {e}"); R["odrive"] = {"error": str(e)}; return
    def g(f):
        try: return f()
        except Exception as e: return f"읽기 실패 ({type(e).__name__})"
    r = {"fw": g(lambda: f"{od.fw_version_major}.{od.fw_version_minor}.{od.fw_version_revision}"),
         "vbus_V": g(lambda: round(od.vbus_voltage, 2))}
    for i, ax in enumerate([od.axis0, od.axis1]):
        r[f"axis{i}"] = {
            "vel_limit": g(lambda: ax.controller.config.vel_limit), "vel_gain": g(lambda: ax.controller.config.vel_gain),
            "vel_integrator_gain": g(lambda: ax.controller.config.vel_integrator_gain),
            "current_lim": g(lambda: ax.motor.config.current_lim), "torque_constant": g(lambda: ax.motor.config.torque_constant),
            "pole_pairs": g(lambda: ax.motor.config.pole_pairs), "encoder_cpr": g(lambda: ax.encoder.config.cpr),
            "can_node_id": g(lambda: ax.config.can_node_id)}
    for k, v in r.items(): print(f"  {k}: {v}")
    R["odrive"] = r

# ---------------------------------------------------------------- 보고서
def write_report(R):
    d = os.path.expanduser(C.LOG_DIR); os.makedirs(d, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    jp, mp = os.path.join(d, f"measure_{stamp}.json"), os.path.join(d, f"measure_{stamp}.md")
    with open(jp, "w") as f: json.dump(R, f, ensure_ascii=False, indent=2)
    M = [f"# TWLR 센서 측정 — {time.strftime('%Y-%m-%d %H:%M')}", ""]
    rec = []
    if "health" in R:
        M += ["## 0. 상태", "", "| 항목 | 값 |", "|---|---|"] + [f"| {k} | {v} |" for k, v in R["health"].items()] + [""]
    if "can" in R:
        c = R["can"]; M += ["## 1. CAN 안정성", "", "| 단계 | 시간 [s] | 최저 하트비트 [Hz] | 최저 엔코더 [Hz] | 끊긴 샘플 (0.1 s) | 처음 끊긴 시점 [s] |", "|---|---|---|---|---|---|"]
        for k in ["idle", "spin"]:
            if k in c:
                v = c[k]; M.append(f"| {'방치' if k == 'idle' else '바퀴 돌리기'} | {v['sec']} | {v['hb_min_hz']} | {v['enc_min_hz']} | {v['lost_samples_0.1s']} | {v['first_lost_at_s']} |")
        M += ["", f"**판정: {c['verdict']}**", ""]
    if "leg" in R:
        l = R["leg"]; M += ["## 2. 다리 부호 · 가동 범위 (힙 절대각, deg)", "", "| 자세 | L | R |", "|---|---|---|"]
        names = {"folded": "끝까지 접음", "extended": "끝까지 폄", "normal": "평소 자세"}
        for k, v in l["abs_deg"].items(): M.append(f"| {names[k]} | {v[0]:+.2f} | {v[1]:+.2f} |")
        if "DPHI_SIGN" in l:
            M += ["", f"- 가동 범위: L {l['range_deg'][0]}°, R {l['range_deg'][1]}°", f"- **DPHI_SIGN = {l['DPHI_SIGN']:+.0f}** (현재 {C.DPHI_SIGN:+.0f})",
                  f"- 좌우 부호 일치: {'예' if l['LR_same_sign'] else '아니오 ⚠'}"]
            if l["DPHI_SIGN"] != C.DPHI_SIGN: rec.append(f"DPHI_SIGN = {l['DPHI_SIGN']:+.1f}")
        M.append("")
    if "hip_torque" in R and R["hip_torque"]:
        M += ["## 3. 자세별 힙 토크 · 처짐 (바닥, 몸통 받침)", "", "| 자세 | 고정 때 절대각 L / R [°] | 처짐 L / R [°] | 토크 L / R [N·m] | fault |", "|---|---|---|---|---|"]
        for k, v in R["hip_torque"].items():
            M.append(f"| {k} | {v['abs_deg_at_hold'][0]:+.1f} / {v['abs_deg_at_hold'][1]:+.1f} | {v['sag_deg'][0]:+.2f} / {v['sag_deg'][1]:+.2f} | "
                     f"{v['torque_Nm'][0]:+.2f} / {v['torque_Nm'][1]:+.2f} | {'⚠' if v['hip_fault'] else '-'} |")
        M += ["", "토크 = 다리 하나가 무게를 버티는 데 쓰는 힘 → 중력보상 값으로 사용.", ""]
    if "wheel" in R:
        w = R["wheel"]; M += ["## 4. 바퀴 반지름", "", f"- 실제 거리 {w['real_m']} m, 화면 거리 {w['measured_m']} m"]
        if "WHEEL_RADIUS_suggest" in w:
            M.append(f"- **WHEEL_RADIUS 추천 {w['WHEEL_RADIUS_suggest']} m** (현재 {C.WHEEL_RADIUS})")
            if abs(w["WHEEL_RADIUS_suggest"] - C.WHEEL_RADIUS) > 0.002: rec.append(f"WHEEL_RADIUS = {w['WHEEL_RADIUS_suggest']}")
        M.append("")
    if "odrive" in R:
        M += ["## 5. ODrive 설정", "", "```", json.dumps(R["odrive"], ensure_ascii=False, indent=2), "```", ""]
        try:
            kt = R["odrive"]["axis0"]["torque_constant"]
            if isinstance(kt, (int, float)):
                M.append(f"- ODrive torque_constant = {kt} N·m/A (config WHEEL_KT = {C.WHEEL_KT})")
                if abs(kt - C.WHEEL_KT) > 1e-3: rec.append(f"WHEEL_KT = {kt}   # ODrive 설정값. 실제 모터 Kt 와 같은지 데이터시트로 확인")
        except Exception:
            pass
        M.append("")
    M += ["## config.py 수정 추천", ""] + ([f"- `{x}`" for x in rec] if rec else ["- 없음"]) + ["",
          "균형점(COM_TRIM_DEG)은 main_teensy.py 로 밸런싱한 뒤 나오는 tbal_*_summary.md 참고."]
    with open(mp, "w") as f: f.write("\n".join(M) + "\n")
    return mp

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=C.TEENSY_PORT)
    ap.add_argument("--only", default="health,can,leg,torque,wheel,odrive")
    ap.add_argument("--can-sec", type=int, default=120)
    a = ap.parse_args()
    steps = [s.strip() for s in a.only.split(",")]
    R = {"time": time.strftime("%Y-%m-%d %H:%M:%S")}
    L = None
    if any(s in steps for s in ["health", "can", "leg", "torque", "wheel"]):
        L = Link(a.port); L.start(); time.sleep(0.5)
        from main_teensy import default_params, IDX
        for n, v in default_params().items(): L.cmd('P', IDX[n], v)
        L.cmd('K', C.HIP_KP, C.HIP_KD)
    try:
        if "health" in steps: st_health(L, R)
        if "can" in steps: st_can(L, R, a.can_sec)
        if "leg" in steps: st_leg(L, R)
        if "torque" in steps: st_torque(L, R)
        if "wheel" in steps: st_wheel(L, R)
        if "odrive" in steps:
            if L: L.run_ = False; time.sleep(0.1)
            st_odrive(R)
    except KeyboardInterrupt:
        print("\n중단 — 지금까지 결과 저장")
    finally:
        if L:
            try: L.cmd('D')
            except Exception: pass
        p = write_report(R)
        print(f"\n보고서: {p}\n노트북에서 받기 (PowerShell):  scp -r khadas@192.168.0.14:~/logs $HOME\\Downloads\\twlr_logs")

if __name__ == "__main__":
    main()
