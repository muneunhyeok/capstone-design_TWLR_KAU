"""F710 게임패드 점검 (로봇 없이, Teensy 없이 돌려도 됨).
  python3 tools/check_gamepad.py
화면: 연결 상태, 축 8개 값, 눌린 버튼 번호, 계산된 주행 명령 v/w, 버튼이 만드는 키.
스틱/버튼을 하나씩 움직여 보고 번호가 gamepad.py 맨 위 표와 다르면 알려주기.  끝내기: Ctrl+C
"""
import sys, os, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import glob
from gamepad import Gamepad, js_name
try:
    import config as C
    VMAX, WMAX = C.DRIVE_V, C.DRIVE_YAW
except Exception:
    VMAX, WMAX = 0.15, 0.8

dev = sys.argv[1] if len(sys.argv) > 1 else "auto"
print("보이는 조이스틱 장치:")
for d in sorted(glob.glob("/dev/input/js*")):
    print(f"  {d}  {js_name(d)}")
gp = Gamepad(dev, vmax=VMAX, wmax=WMAX); gp.start(); time.sleep(0.3)
print(f"고른 장치 {gp.path}  (vmax {VMAX} m/s, wmax {WMAX} rad/s)  Ctrl+C 로 끝")
last_key = ""
try:
    while True:
        k = gp.pop_key()
        while k:
            last_key = k; print(f"\n  버튼 -> 키 '{k}'"); k = gp.pop_key()
        if not gp.ok:
            line = f"패드 없음 ({gp.path}) 수신기/스위치X/권한 확인"
        else:
            act, v, w = gp.drive()
            ax = " ".join(f"{a:+.2f}" for a in gp.axes[:8])
            bt = ",".join(str(i) for i, b in enumerate(gp.btn) if b) or "-"
            line = f"축[{ax}] 버튼[{bt}] {'ON ' if act else 'off'} v={v:+.2f} w={w:+.2f} 키'{last_key}'"
        sys.stdout.write("\r" + line.ljust(100)); sys.stdout.flush()
        time.sleep(0.05)
except KeyboardInterrupt:
    print()
