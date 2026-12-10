"""TWLR 밸런싱 v6.2 - Teensy 제어 버전 (펌웨어 v5.8 + 파이썬 v6.2 = v/f 속도 기어, v5.8 g 한 번에 일어서기 + 힙 좌우 FF 따로 + 힙 KP/KD 실행 중 조정, v5.6 F710 게임패드 포함). 종료(q)하면 ~/logs/tbal_*_summary.md 요약 보고서 자동 생성.  밸런싱 계산/바퀴 제어/안전은 전부 Teensy 안에서 250 Hz.
이 파이썬은 키보드 -> 명령, 상태 표시, CSV 로그만 한다. (ODrive USB 안 씀 -> odrivetool 켜져 있어도 됨)

  python3 main_teensy.py               # 시작할 때 ODrive 를 USB 로 자동 재부팅 (바퀴 띄우고 Enter)
  python3 main_teensy.py --no-reboot   # 재부팅 건너뛰기
  python3 main_teensy.py --no-pad      # 게임패드 안 씀 (키보드만)

게임패드 F710 (뒷면 스위치 X, 수신기는 Khadas 에. 키보드도 같이 됨):
  LB 누르고 있기 = 주행 허용 (떼면 천천히 멈춤)   왼쪽 스틱 위아래 = 앞뒤   오른쪽 스틱 좌우 = 회전
  RB 같이 누르기 = 최고 속도 (안 누르면 PAD_SLOW 배)
  B 전체정지(= 스페이스)   A b 밸런싱   Y g 한 번에 일어서기   X s 스쿼트   오른쪽 스틱 누르기 t 롤
  START e 힙 켜기   BACK h 힙 고정   십자키 위/아래 m/n 다리 펴기/접기   십자키 좌/우 [ ] trim
  v6.2: RT v 속도 기어 올림   LT f 속도 기어 내림 (스틱 최고 속도 = 지금 기어, RB 안 누르면 그 PAD_SLOW 배)

키 (엔터 없이, 영문 모드):
  e  힙 켜기(FREE)        h  지금 자세로 힙 고정(= 시작 자세)
  b  밸런싱 시작/정지 (균형점 표 사용 -> 손으로 대충 세우고 b)
  g  ★ 한 번에 일어서기 (v5.8, 패드 Y): 쪼그린 자세에서 무게중심 맞춰 잡고 g -> 힙 켜기·고정 -> 그 자세로 밸런싱 시작
     ("밸런싱 시작 - 손 떼기" 뜨면 손 떼기) -> 밸런싱하면서 STAND_Q 까지 다리 펴기. 중간에 x/스페이스/B = 취소+정지
  u  자동 일어서기: 다리를 STAND_Q 까지 천천히 펴고, 바퀴가 꺼져 있었으면 도착 후 밸런싱 자동 시작
  n m  다리 목표 접기(낮게) / 펴기(높게) 2도씩 (힙 고정 중. 밸런싱 중이면 스쿼트)
  s  사인 스쿼트 시작/정지: 지금 높이 <-> SQ_TO 를 SQ_PERIOD 주기로 왕복 (Teensy 가 생성, 정지 누르면 시작 높이까지 마저 가서 멈춤)
  t  롤(좌우 들썩) 사인 시작/정지: 한쪽 다리 접고 반대쪽 펴기를 ±ROLL_AMP, ROLL_PERIOD 주기로 왕복 (첫 주기에 크기를 키우고, 정지 누르면 한 주기에 걸쳐 0 으로)
  --- 테스트 / 측정용 ---
  y  스윕 테스트 시작/정지 (밸런싱 중에만): 다리를 SWEEP_LO~HI 로 천천히 왕복 -> 요약 보고서에 다리 각도별 균형점 표
  c  지금 자세를 균형점으로 (trim 자동)     [ ]  trim -/+0.2 deg
  - =  전체 게인 x0.9 / x1.1
  1 2 3 4  게인 선택 (1 기울기P  2 기울기D  3 속도P  4 속도I)   , .  선택한 게인 x0.9 / x1.1
  5 6      v5.5 바퀴 FF 선택 (5 마찰 WHEEL_FRIC  6 가속도 WHEEL_ACC_FF)   , .  -/+ 한 칸 (마찰 0.02, 가속도 0.05)
  9 0      v6.1 힙 마찰 FF 선택 (9 왼쪽  0 오른쪽)   , .  -/+0.1 N*m. 스쿼트 중에도 바로 바뀜, 로그 FRIC_L / FRIC_R.
           맞는 값 찾으면 화면에 나온 HIP_FRIC = (..) 줄을 config 에 옮겨 적기 (안 적으면 다시 켤 때 config 값으로 돌아감)
  7 8      v5.7 힙 게인 선택 (7 힙 KP  8 힙 KD)   , .  KP x0.9 / x1.1 (40~150),  KD -/+0.5 (0.5~5). 스쿼트 중에도 바로 바뀜, 로그 hip_kp / hip_kd
  --- 주행 (누르고 있는 동안만 움직임, 손 떼면 0.6 초 뒤 천천히 멈춤) ---
  i  앞으로   k  뒤로   j  왼쪽 회전   l  오른쪽 회전   o  바로 멈춤
  v  속도 기어 올림   f  속도 기어 내림 (v6.2, DRIVE_V_LEVELS. 달리는 중에도 바로 바뀜 = DRIVE_ACC 로 램프. 상태줄 G3/5 0.40)
     V_MAX 여유가 모자란 기어는 안 올라감 (V_MAX >= 1.3*v + 0.4)
     (주행 중에 s 누르면 달리면서 스쿼트)
  r  ODrive 재부팅 (CAN 끊겼을 때. 밸런싱 중엔 안 됨. 바퀴가 돌아서 3초 안에 r 한 번 더 눌러야 실행)
  x 또는 스페이스  전체 정지 (바퀴 + 힙)      q  종료      ?  도움말
"""
import os, sys, time, struct, threading, csv, select, termios, tty, math, argparse
import config as C
from teensy_link import (Parser, encode_cmd, IX_FLAGS, IX_IMUOK, IX_MODE, IX_ERR, IX_THCOM, IX_THREF, IX_VMEAS, IX_VCMD, IX_TRIM, IX_HBHZ, IX_ENCHZ, IX_IQ_L, IX_IQ_R, IX_VBUS,
                         IX_Q, IX_QCMD, IX_QGOAL, IX_PBAL, IX_TAUI_L, IX_TAUI_R, IX_SEQ,
                         IX_TEMP_L, IX_TEMP_R, IX_FF_L, IX_FF_R, IX_QVEL, IX_ROLL_CMD, IX_ROLL_MEAS, IX_ROLL_ST,
                         IX_WFF_L, IX_WFF_R, IX_HKP, IX_HKD)
from session_report import write_summary
from gamepad import Gamepad

# 펌웨어 PRM_* 순서와 같아야 함
PRM = ["KTH", "KW", "KPV", "KIV", "GAIN", "IMU_SIGN", "IMU_MOUNT", "REF_L", "REF_R", "HIP_KI",
       "DIR_L", "DIR_R", "A_MAX", "V_MAX", "FALL_DEG", "START_DEG", "THREF_MAX", "I_MAX", "R_WHEEL", "TRACK",
       "Q_MIN", "Q_MAX", "Q_RATE_MAX", "STAND_Q", "STAND_RATE", "SWEEP_LO", "SWEEP_HI", "SWEEP_RATE", "SWEEP_N", "AUTO_BAL",
       "Q_ACC", "SQ_TO", "SQ_PERIOD", "SQ_N", "HIP_FF", "HIP_G0", "HIP_G1", "HIP_FRIC", "FRIC_V",
       "ROLL_AMP", "ROLL_PERIOD", "ROLL_N", "HIP_TX_DIV", "IQ_EVERY",
       "WFRIC", "WFRIC_V", "WACC",
       "HIP_G0_R", "HIP_G1_R", "HIP_FRIC_R"]          # v5.7: HIP_G0/G1/FRIC = 왼쪽, *_R = 오른쪽
IDX = {n: i for i, n in enumerate(PRM)}
MODE_TXT = {0: "IDLE", 1: "BAL ", 2: "STOP"}
SEQ_TXT = {1: " [일어서는 중]", 2: " [스윕]", 3: " [스쿼트]"}
ERR_TXT = ["", "IMU 끊김", "힙 고장/홀드 아님", "넘어짐(30deg)", "ODrive 에러/끊김", "ODrive 준비 안 됨(CAN/엔코더)",
           "시작 기울기 너무 큼(표/trim 확인, c)", "PC 끊김", "ODrive closed-loop 진입 실패", "정지 명령"]
GAINS = ["KTH", "KW", "KPV", "KIV", "WFRIC", "WACC"]
GAIN_TXT = ["KPth", "KDth", "KPv", "KIv", "Wfric", "Wacc"]
GAIN_STEP = {"WFRIC": 0.02, "WACC": 0.05}            # v5.5: 이 값들은 0 에서 시작하니까 곱하기 대신 더하기로 조정
HIP_SEL = ["HKP", "HKD"]                              # v5.7: 7 / 8 키 (힙 MIT 게인, 'K' 명령으로 보냄. 파라미터 표에는 없음)
HIP_TXT = ["hipKP", "hipKD"]
FRIC_SEL = ["HIP_FRIC", "HIP_FRIC_R"]                 # v6.1: 9 / 0 키 = 왼쪽 / 오른쪽 힙 마찰 FF [N*m], , . 로 -/+0.1 (0~6). 스쿼트 중에도 바로 바뀜
FRIC_TXT = ["fricL", "fricR"]
LOG_COLS = ["t_pc", "t_us", "roll", "pitch", "yaw", "gx", "gy", "gz", "hipL", "hipR", "hipVL", "hipVR", "hipTL", "hipTR",
            "loopHz", "imuUsMax", "imuEvHz", "th_com", "w_com", "v_meas", "v_cmd", "x", "th_ref", "trim_deg", "od_hb_hz", "od_enc_hz",
            "hip_abs_L", "hip_abs_R", "iq_L", "iq_R", "vbus",
            "q", "q_cmd", "q_goal", "pbal_deg", "tauI_L", "tauI_R", "seq",
            "temp_L", "temp_R", "ff_L", "ff_R", "q_vel", "roll_cmd", "roll_leg", "roll_state", "wff_L", "wff_R", "hip_kp", "hip_kd",
            "flags", "imu_ok", "bal_mode", "bal_err", "v_ref", "yaw_ref", "gain", "KTH", "KW", "KPV", "KIV", "WFRIC", "WACC", "tauW_L", "tauW_R",
            "FRIC_L", "FRIC_R", "drive_v"]
# drive_v = v6.2 지금 속도 기어의 최고 속도 [m/s] (v_ref 가 이 값까지 올라감)
# wff_L/R = v5.5 바퀴 토크 FF [N*m, 전진 +] (ODrive 에 보낸 값),  WFRIC / WACC = 그때 설정값
# hip_kp / hip_kd = v5.7 Teensy 가 지금 쓰는 힙 KP [N*m/rad], KD [N*m*s/rad] (7 / 8 키로 바꾸면 여기 남음)
# roll_cmd / roll_leg = 롤 명령 / 측정 [deg] (+ = 왼쪽 다리 접힘 = 왼쪽으로 기울어짐), roll_state 0 꺼짐 1 왕복 2 멈추는 중
# 단위: 각도 rad (hip*, q*, pbal 은 deg. hipL/R = 힙 목표 대비 오차), q + = 다리 접힘, tauI = 힙 적분 토크, ff = 힙 피드포워드(중력+마찰) 토크, temp 힙 온도 C, q_vel 다리 명령 속도 deg/s, 각속도 rad/s, 힙 토크 hipT* N*m, 바퀴 전류 iq A, 바퀴 토크 tauW = WHEEL_KT*iq N*m (전진 방향 +), vbus V

def _lr(v):
    """v5.7: config 값이 (왼쪽, 오른쪽) 이면 그대로, 숫자 하나면 좌우 같게"""
    return (float(v[0]), float(v[1])) if isinstance(v, (tuple, list)) else (float(v), float(v))

def default_params():
    if C.IMU_AXIS != "pitch":
        print("경고: Teensy 제어 버전은 pitch 축만 씀 (config.IMU_AXIS 무시)")
    return {
        "KTH": C.PID_KP_TH, "KW": C.PID_KD_TH, "KPV": C.PID_KP_V, "KIV": C.PID_KI_V, "GAIN": 1.0,
        "IMU_SIGN": C.IMU_SIGN, "IMU_MOUNT": C.IMU_MOUNT_DEG, "REF_L": C.HIP_REF_DEG[0], "REF_R": C.HIP_REF_DEG[1],
        "HIP_KI": C.HIP_KI, "DIR_L": C.WHEEL_DIR[0], "DIR_R": C.WHEEL_DIR[1],
        "A_MAX": C.A_MAX, "V_MAX": C.V_MAX, "FALL_DEG": C.FALL_DEG, "START_DEG": C.START_MAX_DEG,
        "THREF_MAX": C.PID_THREF_MAX_DEG, "I_MAX": C.PID_I_MAX, "R_WHEEL": C.WHEEL_RADIUS, "TRACK": C.TRACK_WIDTH,
        "Q_MIN": C.Q_MIN, "Q_MAX": C.Q_MAX, "Q_RATE_MAX": C.Q_RATE_MAX, "STAND_Q": C.STAND_Q, "STAND_RATE": C.STAND_RATE,
        "SWEEP_LO": C.SWEEP_LO, "SWEEP_HI": C.SWEEP_HI, "SWEEP_RATE": C.SWEEP_RATE, "SWEEP_N": C.SWEEP_N,
        "AUTO_BAL": 1.0 if C.STAND_AUTO_BAL else 0.0,
        "Q_ACC": C.Q_ACC, "SQ_TO": C.SQ_TO, "SQ_PERIOD": C.SQ_PERIOD, "SQ_N": C.SQ_N,
        "HIP_FF": 1.0 if C.HIP_FF else 0.0, "HIP_G0": _lr(C.HIP_G0)[0], "HIP_G1": _lr(C.HIP_G1)[0], "HIP_FRIC": _lr(C.HIP_FRIC)[0], "FRIC_V": C.FRIC_V,
        "ROLL_AMP": getattr(C, "ROLL_AMP", 3.0), "ROLL_PERIOD": getattr(C, "ROLL_PERIOD", 4.0), "ROLL_N": getattr(C, "ROLL_N", 0),
        "HIP_TX_DIV": getattr(C, "HIP_TX_DIV", 1), "IQ_EVERY": getattr(C, "IQ_EVERY", 1),
        "WFRIC": getattr(C, "WHEEL_FRIC", 0.0), "WFRIC_V": getattr(C, "WHEEL_FRIC_V", 0.01), "WACC": getattr(C, "WHEEL_ACC_FF", 0.0),
        "HIP_G0_R": _lr(C.HIP_G0)[1], "HIP_G1_R": _lr(C.HIP_G1)[1], "HIP_FRIC_R": _lr(C.HIP_FRIC)[1],
    }

class Link(threading.Thread):
    def __init__(self, port, log_path, params, ui):
        super().__init__(daemon=True)
        import serial
        self.ser = serial.Serial(port, C.TEENSY_BAUD, timeout=0.005)
        self.par = Parser(); self.last = None; self.t_last = 0.0; self.n = 0; self.rate = 0.0
        self.lock = threading.Lock(); self.run_ = True; self.params = params; self.ui = ui
        self.f = open(log_path, "w", newline=""); self.w = csv.writer(self.f); self.w.writerow(LOG_COLS)
    def cmd(self, c, a=0.0, b=0.0):
        with self.lock:
            self.ser.write(encode_cmd(c, a, b))
    def send_params(self):
        for n, v in self.params.items():
            self.cmd('P', IDX[n], v)
    def send_table(self):
        self.cmd('N')
        for q, pdeg in sorted(C.BAL_TABLE)[:8]:
            self.cmd('Q', q, pdeg)
    def run(self):
        t_hb = 0.0; t0 = time.monotonic(); n0 = 0; k = 0
        while self.run_:
            try:
                d = self.ser.read(1024)
            except Exception as e:
                self.ui["link_err"] = str(e); time.sleep(0.2); continue
            if d:
                pk = self.par.feed(d)
                now = time.monotonic()
                for p in pk:
                    k += 1
                    self.w.writerow([f"{now:.4f}"] + list(p) + [self.ui["v_ref"], self.ui["yaw_ref"],
                                    self.params["GAIN"]] + [self.params[g] for g in GAINS] +
                                    [round(C.WHEEL_KT * p[IX_IQ_L], 4), round(C.WHEEL_KT * p[IX_IQ_R], 4),
                                     self.params["HIP_FRIC"], self.params["HIP_FRIC_R"], self.ui.get("drive_v", "")])
                if pk:
                    self.last = pk[-1]; self.t_last = now; self.n += len(pk)
                    if k % 500 < len(pk): self.f.flush()
            now = time.monotonic()
            if now - t0 >= 1.0:
                self.rate = (self.n - n0) / (now - t0); n0 = self.n; t0 = now
            if now - t_hb > 0.1:
                self.cmd('W'); t_hb = now

def odrive_reboot():
    """ODrive 를 USB 로 재부팅 (odrivetool 이 켜져 있으면 USB 를 못 잡으니 꺼둘 것). 재부팅하면 엔코더 캘리브레이션으로 바퀴가 잠깐 돎"""
    try:
        import odrive
    except Exception as e:
        print(f"odrive 모듈 없음 ({e}) → source ~/odrive-env/bin/activate 했는지 확인"); return False
    print("ODrive USB 찾는 중 (최대 10초)...", flush=True)
    try:
        od = odrive.find_any(timeout=10)
    except Exception as e:
        print(f"ODrive USB 연결 실패: {e}  (odrivetool 이 켜져 있으면 끄고 다시)"); return False
    try:
        od.reboot()
    except Exception:
        pass                                   # 재부팅하면 USB 가 끊기면서 예외가 나는 게 정상
    print("ODrive 재부팅 요청 완료 → 바퀴 캘리브레이션 (약 10초)", flush=True)
    return True


def wait_odrive(L, timeout=25.0):
    """Teensy 가 ODrive 하트비트를 받을 때까지 기다림"""
    t0 = time.monotonic(); ok_since = None
    while time.monotonic() - t0 < timeout:
        p = L.last
        if p is not None:
            fl = int(p[IX_FLAGS]); alive = (fl & 48) == 48 and p[IX_HBHZ] > 10
            sys.stdout.write(f"\r  ODrive 기다리는 중 {time.monotonic() - t0:4.1f}s  살아있음 L={(fl >> 4) & 1} R={(fl >> 5) & 1}  하트비트 {p[IX_HBHZ]:3.0f} Hz   ")
            sys.stdout.flush()
            if alive:
                ok_since = ok_since or time.monotonic()
                if time.monotonic() - ok_since > 2.0:
                    print("\n  ODrive 연결됨"); return True
            else:
                ok_since = None
        time.sleep(0.2)
    print("\n  ⚠ ODrive 가 CAN 에 안 붙음 → 배선 확인, 또는 실행 중 r 로 다시 재부팅")
    return False


def mode_now(L):
    p = L.last
    return int(p[IX_MODE]) if p else 0


# ---------- v6.2 속도 기어 ----------
def gear_levels():
    return list(getattr(C, "DRIVE_V_LEVELS", [C.DRIVE_V]))

def gear_v(i):
    """기어 i 의 최고 속도 [m/s] (펌웨어 'V' 제한보다 크면 그 값으로 자름)"""
    return min(gear_levels()[i], getattr(C, "FW_V_REF_MAX", 0.5))

def gear_ok(v):
    """V_MAX 여유 확인: 명령 최고 ~1.3 v + 회전 0.2 + 균형 여유 0.2"""
    a, b = getattr(C, "GEAR_MARGIN", (1.3, 0.4))
    return a * v + b <= C.V_MAX + 1e-6

def gear_start():
    lv = gear_levels(); i = max(0, min(len(lv) - 1, int(getattr(C, "DRIVE_V_START", 0))))
    while i > 0 and not gear_ok(gear_v(i)):
        i -= 1                                      # 시작 기어가 V_MAX 여유 넘으면 내려서 시작
    return i


def status_line(L, ui):
    p = L.last
    if p is None:
        return "Teensy 패킷 없음 - 펌웨어 v5 맞는지, 포트 맞는지 확인  " + ui.get("link_err", "")
    fl = int(p[IX_FLAGS]); mode = int(p[IX_MODE]); err = int(p[IX_ERR])
    age = time.monotonic() - L.t_last
    if ui["sel"] < len(GAINS):
        g = GAINS[ui["sel"]]; seltxt = f"{GAIN_TXT[ui['sel']]}={L.params[g]:.3g}"
    elif ui["sel"] >= len(GAINS) + len(HIP_SEL):
        k = ui["sel"] - len(GAINS) - len(HIP_SEL); seltxt = f"{FRIC_TXT[k]}={L.params[FRIC_SEL[k]]:.2f}"
    else:
        k = ui["sel"] - len(GAINS); seltxt = f"{HIP_TXT[k]}={ui[HIP_SEL[k]]:.3g}"
    drv = f" 주행 v={ui['v_ref']:+.2f} w={ui['yaw_ref']:+.1f}" if (ui['v_ref'] or ui['yaw_ref']) else ""
    drv = ui.get("pad", "") + drv
    drv = f"G{ui.get('gear', 0) + 1}/{len(gear_levels())} {ui.get('drive_v', 0.0):.2f} " + drv
    rst = int(p[IX_ROLL_ST])
    roll = f" [롤{p[IX_ROLL_CMD]:+.1f}/{p[IX_ROLL_MEAS]:+.1f}{' 멈추는중' if rst == 2 else ''}]" if rst else ""
    return (f"{MODE_TXT.get(mode, '?')}{drv} θ={math.degrees(p[IX_THCOM]):+5.1f} ref={math.degrees(p[IX_THREF]):+4.1f} "
            f"v={p[IX_VMEAS]:+.2f}/{p[IX_VCMD]:+.2f} q={p[IX_Q]:+5.1f}→{p[IX_QGOAL]:+5.1f}{SEQ_TXT.get(int(p[IX_SEQ]), '')}{roll} pb={p[IX_PBAL]:+4.1f} trim={p[IX_TRIM]:+.1f} x{L.params['GAIN']:.2f} {seltxt} "
            f"hip={fl & 15} od={'L' if fl & 16 else '-'}{'R' if fl & 32 else '-'}{'(CL)' if (fl & 192) == 192 else ''} hb={p[IX_HBHZ]:.0f} "
            f"τh={p[11]:+.1f}/{p[12]:+.1f} kh={p[IX_HKP]:.0f}/{p[IX_HKD]:.1f} {p[IX_TEMP_L]:.0f}/{p[IX_TEMP_R]:.0f}C τw={C.WHEEL_KT * p[IX_IQ_L]:+.1f}/{C.WHEEL_KT * p[IX_IQ_R]:+.1f} "
            f"wff={p[IX_WFF_L]:+.2f}/{p[IX_WFF_R]:+.2f}(fr{L.params['WFRIC']:.2f} acc{L.params['WACC']:.2f}) {p[IX_VBUS]:.1f}V"
            f"{' 끊김!' if age > 0.2 else ''} {ERR_TXT[err] if err < len(ERR_TXT) else err}")

def rise_seq(L, params, ui, drive, rs):
    """v5.8 g: 쪼그린 자세 -> 힙 켜기/고정 -> 밸런싱 -> 밸런싱하며 다리 펴기. rs["cancel"] 이 True 가 되면 그만둠"""
    def say(t):
        sys.stdout.write(f"\r\n[일어서기] {t}\r\n"); sys.stdout.flush()
    def flags(): return int(L.last[IX_FLAGS]) if L.last is not None else 0
    def mode(): return int(L.last[IX_MODE]) if L.last is not None else 0
    def wait(cond, tmo):
        t0 = time.monotonic()
        while time.monotonic() - t0 < tmo:
            if rs["cancel"]: return False
            if L.last is not None and cond(): return True
            time.sleep(0.02)
        return False
    def nap(t): return not wait(lambda: False, t) and not rs["cancel"]
    goal = min(C.Q_MAX, max(C.Q_MIN, C.STAND_Q)); rate = getattr(C, "RISE_RATE", C.STAND_RATE)
    rs["on"] = True; restore = None
    try:
        if L.last is None:
            say("Teensy 패킷 없음 → 취소"); return
        if mode() == 1:                                         # 이미 밸런싱 중 -> 다리만 펴기
            L.cmd('G', goal, rate); say(f"밸런싱 중 → 다리만 q={goal:.1f} 까지 펴기"); return
        if flags() & 8:
            say("힙 fault → x 로 끄고 다시 g"); return
        # 1) 힙 켜기 + 지금 자세로 고정
        if not flags() & 4:
            L.cmd('K', ui.get("HKP", C.HIP_KP), ui.get("HKD", C.HIP_KD)); L.cmd('E')
            if not wait(lambda: (flags() & 3) == 3, 1.0):
                say("힙이 안 켜짐 (CAN/전원 확인) → 취소"); return
            if not nap(0.15): return
            L.cmd('H')
            if not wait(lambda: flags() & 4, 1.0):
                say("힙 고정 실패 → 취소"); return
        if not nap(getattr(C, "RISE_SETTLE_S", 0.6)): return
        # 2) 지금 기울기 (0.3 s 평균) 확인
        ths = []; t0 = time.monotonic()
        while time.monotonic() - t0 < 0.3:
            if rs["cancel"]: return
            ths.append(math.degrees(L.last[IX_THCOM])); time.sleep(0.01)
        th = sum(ths) / len(ths); q0 = L.last[IX_Q]; trim0 = L.last[IX_TRIM]
        tmax = getattr(C, "RISE_TILT_MAX", 6.0)
        if abs(th) > tmax:
            say(f"기울기 θ={th:+.1f}° (표 기준, 한계 ±{tmax:.0f}°) → 무게중심 다시 맞추고 g. 힙은 고정된 채로 둠"); return
        cap = getattr(C, "RISE_CAPTURE", True)
        trim_s = trim0 - th if cap else trim0
        if cap: L.cmd('R', trim_s); restore = trim0
        # 3) 밸런싱 시작
        ui["v_ref"] = ui["yaw_ref"] = 0.0; drive.update(v=0.0, w=0.0, tv=0.0, tw=0.0)
        L.send_params(); L.cmd('V', 0, 0); L.cmd('B', 1)
        if not wait(lambda: mode() == 1, 0.6):
            p = L.last; err = int(p[IX_ERR]) if p is not None else 0
            if cap: L.cmd('R', trim0)
            say(f"밸런싱 시작 실패: {ERR_TXT[err] if err < len(ERR_TXT) else err} → 힙은 고정된 채"); return
        say(f"밸런싱 시작 (q={q0:+.1f}, θ 보정 {-th if cap else 0:+.1f}°) - 손 떼기")
        if not wait(lambda: mode() != 1, getattr(C, "RISE_BAL_WAIT_S", 1.5)) and not rs["cancel"]:
            pass                                                # 시간 다 됨 = 계속 서 있음 = 정상
        if rs["cancel"] or mode() != 1:
            if mode() != 1: say("밸런싱이 멈춤 (넘어짐/에러) → 취소")
            return
        # 4) 밸런싱하면서 다리 펴기 + 캡처한 trim 을 다리 진행만큼 원래 값으로
        L.cmd('G', goal, rate); say(f"다리 펴기 q {q0:+.1f} → {goal:+.1f} ({rate:.0f} deg/s)")
        span = goal - q0; t0 = time.monotonic(); tmo = abs(span) / max(rate, 0.5) + 5.0
        while time.monotonic() - t0 < tmo:
            if rs["cancel"] or mode() != 1:
                if mode() != 1: say("밸런싱이 멈춤 → 취소")
                return
            q = L.last[IX_Q]
            frac = 1.0 if abs(span) < 0.5 else min(1.0, max(0.0, (q - q0) / span))
            if cap: L.cmd('R', trim_s + (trim0 - trim_s) * frac)
            if frac >= 0.97 and abs(L.last[IX_QCMD] - goal) < 0.05:
                break
            time.sleep(0.05)
        if cap: L.cmd('R', trim0)
        say("완료 - 서 있음 (이제 주행/스쿼트 가능)")
    finally:
        if restore is not None:
            try: L.cmd('R', restore)                           # 어떻게 끝나든 trim 은 원래 값으로
            except Exception: pass
        rs["on"] = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=C.TEENSY_PORT)
    ap.add_argument("--no-reboot", action="store_true", help="시작할 때 ODrive 재부팅 안 함")
    ap.add_argument("--no-pad", action="store_true", help="게임패드 안 씀")
    a = ap.parse_args()
    rebooted = False
    if not a.no_reboot:
        ans = input("ODrive 를 재부팅합니다 (바퀴가 잠깐 돎). 바퀴 띄웠으면 Enter, 건너뛰려면 s: ").strip().lower()
        if ans != "s":
            rebooted = odrive_reboot()
    params = default_params()
    ui = {"v_ref": 0.0, "yaw_ref": 0.0, "sel": 0, "HKP": float(C.HIP_KP), "HKD": float(C.HIP_KD)}
    ui["gear"] = gear_start(); ui["drive_v"] = gear_v(ui["gear"])     # v6.2 속도 기어
    os.makedirs(os.path.expanduser(C.LOG_DIR), exist_ok=True)
    path = os.path.join(os.path.expanduser(C.LOG_DIR), time.strftime("tbal_%Y%m%d_%H%M%S.csv"))
    L = Link(a.port, path, params, ui); L.start()
    L.cmd('K', ui["HKP"], ui["HKD"]); L.send_params(); L.send_table(); L.cmd('R', C.COM_TRIM_DEG)
    if rebooted:
        time.sleep(3.0); wait_odrive(L)
    reboot_arm = [0.0]
    def bg_reboot():
        if odrive_reboot():
            time.sleep(3.0); wait_odrive(L)
    gp = None
    if getattr(C, "PAD_ENABLE", True) and not a.no_pad:
        gp = Gamepad(getattr(C, "PAD_DEV", "auto"), vmax=ui["drive_v"], wmax=C.DRIVE_YAW,
                     deadzone=getattr(C, "PAD_DEADZONE", 0.12), expo=getattr(C, "PAD_EXPO", 0.4), slow=getattr(C, "PAD_SLOW", 0.5))
        gp.start(); time.sleep(0.3)
        print(f"게임패드: {'연결됨 ' + gp.name + ' (' + str(gp.path) + ')' if gp.ok else '안 보임 (' + str(gp.path) + ') → 키보드로 진행, 꽂으면 자동 연결'}")
    print(f"속도 기어: {ui['gear'] + 1}/{len(gear_levels())} = {ui['drive_v']:.2f} m/s   (v / 패드 RT 올림, f / 패드 LT 내림, 단계 {gear_levels()}, V_MAX {C.V_MAX})")
    print(f"log -> {path}   ('?' 도움말, 'x' 전체정지, 'q' 종료)")
    fd = sys.stdin.fileno(); old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd); t_st = 0
        drive = {"v": 0.0, "w": 0.0, "tv": 0.0, "tw": 0.0, "t_v": 0.0, "t_w": 0.0, "t_loop": time.monotonic()}
        pad_drv = False                                   # 지난 루프에 패드로 주행 중이었나
        rs = {"on": False, "cancel": False}               # v5.8 g 일어서기 상태
        while True:
            # 키보드 먼저, 없으면 게임패드 버튼 (둘 다 같은 글자 -> 같은 처리)
            ch = sys.stdin.read(1) if select.select([sys.stdin], [], [], 0.05)[0] else (gp.pop_key() if gp else None)
            if ch:
                p = L.last
                mode = int(p[IX_MODE]) if p else 0; trim = p[IX_TRIM] if p else 0.0
                if rs["on"] and ch in ("x", " ", "q", "g", "b"):
                    rs["cancel"] = True                       # 일어서기 도중 -> 취소 (x/스페이스는 아래에서 전체 정지까지)
                    if ch in "gb": sys.stdout.write("\r\n[일어서기] 취소\r\n"); continue
                if ch in ("x", " "):
                    L.cmd('D'); ui["v_ref"] = ui["yaw_ref"] = 0.0
                    drive.update(v=0.0, w=0.0, tv=0.0, tw=0.0)
                elif ch == "g":
                    rs["cancel"] = False
                    threading.Thread(target=rise_seq, args=(L, params, ui, drive, rs), daemon=True).start()
                elif ch == "e": L.cmd('K', ui["HKP"], ui["HKD"]); L.cmd('E')
                elif ch == "h": L.cmd('H')
                elif ch == "b":
                    if mode == 1: L.cmd('B', 0)
                    else:
                        ui["v_ref"] = ui["yaw_ref"] = 0.0
                        drive.update(v=0.0, w=0.0, tv=0.0, tw=0.0)
                        L.send_params(); L.cmd('V', 0, 0); L.cmd('B', 1)
                elif ch in "unmst" and not (p and int(p[IX_FLAGS]) & 4):
                    sys.stdout.write("\r\n힙이 고정 상태가 아님 → 먼저 e (다리 자세 잡고) h\r\n")
                elif ch == "u":
                    L.send_params(); L.cmd('U')
                elif ch in "nm":
                    goal = p[IX_QGOAL] if p else 0.0
                    goal += C.LEG_STEP_DEG if ch == "n" else -C.LEG_STEP_DEG
                    goal = min(C.Q_MAX, max(C.Q_MIN, goal))
                    L.cmd('G', goal, C.STAND_RATE)
                elif ch == "s":
                    seq = int(p[IX_SEQ]) if p else 0
                    if seq == 3:
                        L.cmd('S', 0); sys.stdout.write("\r\n스쿼트 정지 요청 → 이번 왕복 끝나면 시작 높이에서 멈춤 (바로 멈추려면 n 또는 m)\r\n")
                    else:
                        L.send_params(); L.cmd('S', 1)
                elif ch == "t":
                    rst = int(p[IX_ROLL_ST]) if p else 0
                    if rst == 1:
                        L.cmd('L', 0); sys.stdout.write("\r\n롤 정지 요청 → 한 주기에 걸쳐 0 으로 줄이고 멈춤 (바로 멈추려면 h)\r\n")
                    elif rst == 0:
                        L.send_params(); L.cmd('L', 1)
                        sys.stdout.write(f"\r\n롤 시작: ±{params['ROLL_AMP']:.1f} deg, 주기 {params['ROLL_PERIOD']:.1f} s (첫 주기는 크기 키우는 중). 다시 t = 정지\r\n")
                elif ch == "y":
                    seq = int(p[IX_SEQ]) if p else 0
                    if seq == 2: L.cmd('Y', 0)
                    elif mode == 1: L.send_params(); L.cmd('Y', 1)
                    else: sys.stdout.write("\r\ny (스윕 테스트) 는 밸런싱 중에만 → b 로 먼저 세우기\r\n")
                elif ch == "r":
                    if mode == 1:
                        sys.stdout.write("\r\n밸런싱 중엔 재부팅 안 함 → b 로 멈추고 로봇 들어서 바퀴 띄운 뒤 r\r\n")
                    elif time.monotonic() - reboot_arm[0] < 3.0:
                        reboot_arm[0] = 0.0
                        sys.stdout.write("\r\n")
                        threading.Thread(target=bg_reboot, daemon=True).start()
                    else:
                        reboot_arm[0] = time.monotonic()
                        sys.stdout.write("\r\nODrive 재부팅: 바퀴가 돎 → 바퀴 띄우고 3초 안에 r 한 번 더\r\n")
                elif ch == "c": L.cmd('Z')
                elif ch == "[": L.cmd('R', trim - 0.2)
                elif ch == "]": L.cmd('R', trim + 0.2)
                elif ch in "-=":
                    params["GAIN"] = min(2.0, max(0.2, params["GAIN"] * (0.9 if ch == "-" else 1.1)))
                    L.cmd('P', IDX["GAIN"], params["GAIN"])
                elif ch in "1234567890": ui["sel"] = 9 if ch == "0" else int(ch) - 1
                elif ch in ",." and ui["sel"] >= len(GAINS) + len(HIP_SEL):   # v6.1 힙 마찰 FF 좌/우
                    k = FRIC_SEL[ui["sel"] - len(GAINS) - len(HIP_SEL)]
                    params[k] = min(6.0, max(0.0, round(params[k] + (0.1 if ch == "." else -0.1), 2)))
                    L.cmd('P', IDX[k], params[k])
                    sys.stdout.write(f"\r\n힙 마찰 FF  왼쪽 {params['HIP_FRIC']:.2f}  오른쪽 {params['HIP_FRIC_R']:.2f} N*m"
                                     f"  (config: HIP_FRIC = ({params['HIP_FRIC']:.2f}, {params['HIP_FRIC_R']:.2f}))\r\n")
                elif ch in ",." and ui["sel"] >= len(GAINS):   # v5.7 힙 KP / KD
                    k = HIP_SEL[ui["sel"] - len(GAINS)]
                    if k == "HKP": ui[k] = min(150.0, max(40.0, round(ui[k] * (0.9 if ch == "," else 1.1), 1)))
                    else: ui[k] = min(5.0, max(0.5, round(ui[k] + (0.5 if ch == "." else -0.5), 2)))
                    L.cmd('K', ui["HKP"], ui["HKD"])
                elif ch in ",.":
                    g = GAINS[ui["sel"]]
                    if g in GAIN_STEP:                    # v5.5 바퀴 FF: 0 부터 한 칸씩 더하기/빼기
                        params[g] = max(0.0, round(params[g] + (GAIN_STEP[g] if ch == "." else -GAIN_STEP[g]), 3))
                    else:
                        params[g] *= (0.9 if ch == "," else 1.1)
                    L.cmd('P', IDX[g], params[g])
                elif ch in "vf":                          # v6.2 속도 기어 올림 / 내림
                    lv = gear_levels(); ng = max(0, min(len(lv) - 1, ui["gear"] + (1 if ch == "v" else -1)))
                    if ng == ui["gear"]:
                        sys.stdout.write(f"\r\n속도 기어 {'최고' if ch == 'v' else '최저'} ({ui['drive_v']:.2f} m/s)\r\n")
                    elif ch == "v" and not gear_ok(gear_v(ng)):
                        a_, b_ = getattr(C, "GEAR_MARGIN", (1.3, 0.4))
                        sys.stdout.write(f"\r\n기어 {ng + 1} ({gear_v(ng):.2f} m/s) 는 V_MAX {C.V_MAX} 여유 부족 (필요 {a_ * gear_v(ng) + b_:.2f}) → config V_MAX 먼저\r\n")
                    else:
                        ui["gear"] = ng; ui["drive_v"] = gear_v(ng)
                        if gp: gp.vmax = ui["drive_v"]
                        if drive["tv"] != 0 and not pad_drv:   # 키보드로 달리는 중이면 바로 새 속도로 (DRIVE_ACC 로 램프)
                            drive["tv"] = ui["drive_v"] * (1 if drive["tv"] > 0 else -1)
                        cut = " (펌웨어 제한으로 잘림)" if gear_levels()[ng] > ui["drive_v"] + 1e-9 else ""
                        sys.stdout.write(f"\r\n속도 기어 {ng + 1}/{len(lv)} = {ui['drive_v']:.2f} m/s{cut}\r\n")
                elif ch in "ikjlo":
                    now = time.monotonic()
                    if ch == "o":
                        drive["v"] = drive["w"] = 0.0; drive["tv"] = drive["tw"] = 0.0
                    elif ch in "ik":
                        drive["tv"] = ui["drive_v"] * (1 if ch == "i" else -1); drive["t_v"] = now   # v6.2 지금 기어 속도
                    else:
                        drive["tw"] = C.DRIVE_YAW * (1 if ch == "j" else -1); drive["t_w"] = now
                elif ch == "?": sys.stdout.write("\r\n" + __doc__.replace("\n", "\r\n") + "\r\n")
                elif ch == "q": break
            # 주행: 키를 누르고 있는 동안(키 반복 입력) 목표 속도 유지, 끊기면 0. 가속도 제한해서 부드럽게
            now = time.monotonic(); dtl = min(0.1, now - drive["t_loop"]); drive["t_loop"] = now
            if gp:                                        # v5.6 게임패드: LB 누르는 동안 스틱 값이 목표 속도 (키보드보다 우선)
                act, gv, gw = gp.drive()
                if act:
                    drive["tv"], drive["tw"] = gv, gw; drive["t_v"] = drive["t_w"] = now; pad_drv = True
                elif pad_drv:                             # LB 뗌 / 패드 끊김 -> 목표 0, 아래 가속도 제한으로 천천히 멈춤
                    drive["tv"] = drive["tw"] = 0.0; pad_drv = False
                ui["pad"] = ("P* " if act else "P ") if gp.ok else "P! "
            if now - drive["t_v"] > C.DRIVE_HOLD_S: drive["tv"] = 0.0
            if now - drive["t_w"] > C.DRIVE_HOLD_S: drive["tw"] = 0.0
            dv = drive["tv"] - drive["v"]; drive["v"] += max(-C.DRIVE_ACC * dtl, min(C.DRIVE_ACC * dtl, dv))
            dw = drive["tw"] - drive["w"]; drive["w"] += max(-C.DRIVE_YAW_ACC * dtl, min(C.DRIVE_YAW_ACC * dtl, dw))
            if abs(drive["v"]) < 1e-3 and drive["tv"] == 0: drive["v"] = 0.0
            if abs(drive["w"]) < 1e-3 and drive["tw"] == 0: drive["w"] = 0.0
            if abs(drive["v"] - ui["v_ref"]) > 1e-4 or abs(drive["w"] - ui["yaw_ref"]) > 1e-4:
                ui["v_ref"], ui["yaw_ref"] = drive["v"], drive["w"]
                if mode_now(L) == 1: L.cmd('V', ui["v_ref"], ui["yaw_ref"])
            if time.monotonic() - t_st > 0.2:
                t_st = time.monotonic()
                sys.stdout.write("\r" + status_line(L, ui)[:230].ljust(230)); sys.stdout.flush()
    finally:
        if gp: gp.stop()
        try:
            rs["cancel"] = True
        except NameError:
            pass
        try:
            L.cmd('D')
        except Exception:
            pass
        time.sleep(0.2); L.run_ = False; time.sleep(0.1)
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        L.f.close()
        print(f"\r\n종료 (바퀴+힙 꺼짐). 로그: {path}")
        try:
            md = write_summary(path)
            print(f"요약 보고서: {md}")
        except Exception as e:
            print(f"요약 보고서 만들기 실패: {e}")
        print("노트북에서 받기 (PowerShell):  scp -r khadas@192.168.0.14:~/logs $HOME\\Downloads\\twlr_logs")

if __name__ == "__main__":
    main()
