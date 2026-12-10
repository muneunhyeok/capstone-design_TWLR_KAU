"""로지텍 F710 게임패드 읽기 (ROS2 없이, 추가 설치 없이 리눅스 /dev/input/js0 를 직접 읽음).

준비: F710 뒷면 스위치를 X 에 두고, USB 수신기를 Khadas 에 꽂기 (노트북 아님).
      dev="auto" = /dev/input/js* 중 이름으로 패드를 찾음 (Khadas 는 보드 가속도센서 "gsensor" 가 js0 로 잡혀 있어서 건너뜀).  점검: python3 tools/check_gamepad.py

main_teensy.py 에서 쓰는 법:
  gp = Gamepad(vmax=C.DRIVE_V, wmax=C.DRIVE_YAW); gp.start()
  ch = gp.pop_key()             # 버튼 -> 키보드 글자 ('b', 'x', 's' ...) 또는 None
  act, v, w = gp.drive()        # LB 누르고 있을 때만 act=True, v [m/s], w [rad/s]

안전:
  - 주행은 LB(왼쪽 어깨 버튼)를 누르고 있는 동안만. 손 떼면 v=w=0 (main 이 DRIVE_ACC 로 천천히 멈춤).
  - 평소 최고 속도 = vmax x slow (기본 절반). RB 같이 누르면 vmax 전부.
  - 수신기가 빠지거나 패드 전원이 꺼지면 ok=False, 축/버튼 전부 0 -> 주행 멈춤. 다시 연결되면 자동 재연결.
  - F710 앞면 MODE 불(초록)이 켜져 있으면 왼쪽 스틱과 십자키가 바뀜 -> 꺼진 상태로 쓰기.
  - v6.2: RT(오른쪽 트리거) = 속도 기어 올림 'v', LT(왼쪽 트리거) = 내림 'f' (끝까지 당길 때 한 번).
          스틱 최고 속도는 main 이 기어 바꿀 때 gp.vmax 를 바꿔 줌.
"""
import os, struct, threading, time, queue, select, glob

SKIP_NAMES = ("gsensor", "accel", "sensor")          # Khadas 보드 가속도센서가 js0 로 잡힘 -> 건너뜀
PAD_NAMES = ("f710", "logitech", "x-box", "xbox", "gamepad", "rumblepad", "controller", "pad")


def js_name(path):
    try:
        with open(f"/sys/class/input/{os.path.basename(path)}/device/name") as f:
            return f.read().strip()
    except OSError:
        return "?"


def find_pad():
    """/dev/input/js* 중 게임패드 찾기 (이름으로). 없으면 None"""
    devs = sorted(glob.glob("/dev/input/js*"))
    named = [(d, js_name(d).lower()) for d in devs]
    for d, n in named:
        if any(k in n for k in PAD_NAMES) and not any(k in n for k in SKIP_NAMES):
            return d
    for d, n in named:
        if not any(k in n for k in SKIP_NAMES):
            return d
    return None

JS_FMT = "IhBB"                      # struct js_event: 시간 u32, 값 s16, 종류 u8, 번호 u8
JS_SZ = struct.calcsize(JS_FMT)      # 8
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80

# F710 X 모드 (xpad 드라이버) 번호. check_gamepad.py 로 보고 다르면 여기만 고치기
AX_LX, AX_LY, AX_LT, AX_RX, AX_RY, AX_RT, AX_DX, AX_DY = 0, 1, 2, 3, 4, 5, 6, 7
BT_A, BT_B, BT_X, BT_Y, BT_LB, BT_RB, BT_BACK, BT_START, BT_GUIDE, BT_LS, BT_RS = range(11)

# 버튼 -> main_teensy 키 (키보드와 같은 동작)
BUTTON_KEYS = {
    BT_B: "x",        # 전체 정지 (바퀴 + 힙)  ← 비상정지
    BT_A: "b",        # 밸런싱 시작/정지
    BT_Y: "g",        # 한 번에 일어서기 (쪼그린 자세 -> 힙 고정 -> 밸런싱 -> 다리 펴기)
    BT_X: "s",        # 사인 스쿼트 시작/정지
    BT_START: "e",    # 힙 켜기
    BT_BACK: "h",     # 지금 자세로 힙 고정
    BT_RS: "t",       # 오른쪽 스틱 누르기 = 롤(좌우 들썩) 시작/정지
}
# 십자키 -> 키 (축이 -1 / +1 로 갈 때 한 번)
DPAD_KEYS = {(AX_DY, -1): "m",   # 위 = 다리 펴기(높게)
             (AX_DY, +1): "n",   # 아래 = 다리 접기(낮게)
             (AX_DX, -1): "[",   # 왼쪽 = trim -0.2
             (AX_DX, +1): "]"}   # 오른쪽 = trim +0.2
# v6.2 트리거 -> 키 (놓은 상태 -1, 끝까지 당기면 +1. +0.5 넘을 때 한 번, -0.5 아래로 돌아와야 다음 번)
TRIGGER_KEYS = {AX_RT: "v",      # RT = 속도 기어 올림
                AX_LT: "f"}      # LT = 속도 기어 내림

DRIVE_AXIS_V = AX_LY      # 왼쪽 스틱 위아래 = 앞뒤
DRIVE_AXIS_W = AX_RX      # 오른쪽 스틱 좌우 = 회전
DEADMAN_BTN = BT_LB       # 이 버튼 누르고 있을 때만 주행
TURBO_BTN = BT_RB         # 같이 누르면 최고 속도 전부 (안 누르면 slow 배)


class Gamepad(threading.Thread):
    def __init__(self, dev="auto", vmax=0.15, wmax=0.8, deadzone=0.12, expo=0.4, slow=0.5):
        super().__init__(daemon=True)
        self.dev = dev; self.path = dev; self.vmax = vmax; self.wmax = wmax; self.dz = deadzone; self.expo = expo; self.slow = slow
        self.axes = [0.0] * 16; self.btn = [0] * 32
        self.ok = False; self.name = ""; self.run_ = True
        self.keys = queue.Queue(); self.lock = threading.Lock()
        self._dpad = {AX_DX: 0, AX_DY: 0}
        self._trig = {AX_LT: 0, AX_RT: 0}           # v6.2 트리거 눌림 상태 (0 놓음 / 1 당김)

    # ---------- 읽기 스레드 ----------
    def run(self):
        auto = self.dev in ("auto", "", None)
        while self.run_:
            path = find_pad() if auto else self.dev
            if auto:
                self.path = path or "(못 찾음)"
            try:
                if not path:
                    raise OSError
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            except OSError:
                self._lost(); time.sleep(1.0); continue
            self.name = js_name(path)
            self.ok = True
            try:
                while self.run_:
                    if not select.select([fd], [], [], 0.2)[0]:
                        continue
                    data = os.read(fd, JS_SZ * 32)
                    if not data:
                        break
                    for k in range(0, len(data) - JS_SZ + 1, JS_SZ):
                        self._event(*struct.unpack(JS_FMT, data[k:k + JS_SZ]))
            except OSError:
                pass                                  # 수신기 빠짐 / 패드 꺼짐
            finally:
                try:
                    os.close(fd)
                except OSError:
                    pass
                self._lost()

    def _lost(self):
        self.ok = False                                # drive() 가 False -> main 이 천천히 멈춤
        with self.lock:
            self.axes = [0.0] * 16; self.btn = [0] * 32
        self._dpad = {AX_DX: 0, AX_DY: 0}
        self._trig = {AX_LT: 0, AX_RT: 0}

    def _event(self, t, val, typ, num):
        init = bool(typ & JS_INIT); typ &= ~JS_INIT
        if typ == JS_BUTTON and num < len(self.btn):
            with self.lock:
                old = self.btn[num]; self.btn[num] = 1 if val else 0
            if not init and val and not old and num in BUTTON_KEYS:
                self.keys.put(BUTTON_KEYS[num])
        elif typ == JS_AXIS and num < len(self.axes):
            x = max(-1.0, min(1.0, val / 32767.0))
            with self.lock:
                self.axes[num] = x
            if num in self._dpad:
                d = -1 if x < -0.5 else (1 if x > 0.5 else 0)
                if d != self._dpad[num]:
                    self._dpad[num] = d
                    if d and not init and (num, d) in DPAD_KEYS:
                        self.keys.put(DPAD_KEYS[(num, d)])
            if num in self._trig:                     # v6.2 트리거: 히스테리시스로 한 번만
                if self._trig[num] == 0 and x > 0.5:
                    self._trig[num] = 1
                    if not init and num in TRIGGER_KEYS:
                        self.keys.put(TRIGGER_KEYS[num])
                elif self._trig[num] == 1 and x < -0.5:
                    self._trig[num] = 0

    # ---------- main 에서 부르는 것 ----------
    def pop_key(self):
        try:
            return self.keys.get_nowait()
        except queue.Empty:
            return None

    def shape(self, x):
        """데드존 + expo (가운데 근처는 더 섬세하게)"""
        a = abs(x)
        if a < self.dz:
            return 0.0
        s = (a - self.dz) / (1.0 - self.dz)
        s = (1.0 - self.expo) * s + self.expo * s ** 3
        return s if x > 0 else -s

    def drive(self):
        """(주행중, v [m/s], w [rad/s]). 스틱 위 = 전진 +, 스틱 왼쪽 = 왼쪽 회전 + (키보드 j 와 같은 부호)"""
        with self.lock:
            dm = self.btn[DEADMAN_BTN]; tb = self.btn[TURBO_BTN]; ay = self.axes[DRIVE_AXIS_V]; ax = self.axes[DRIVE_AXIS_W]
        if not (self.ok and dm):
            return False, 0.0, 0.0
        k = 1.0 if tb else self.slow
        return True, -self.shape(ay) * self.vmax * k, -self.shape(ax) * self.wmax * k

    def stop(self):
        self.run_ = False
