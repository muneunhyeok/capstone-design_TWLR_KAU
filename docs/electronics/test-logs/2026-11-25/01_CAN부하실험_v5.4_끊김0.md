# 케이스 1 · v5.4 CAN 버스 부하 줄이기 실험

v5.4 (힙 명령 250 Hz, 바퀴 전류 요청 10 Hz, 버스 사용률 계산 45% → 28%) 로 오늘 4번 돌려서 CAN 끊김 0번.

## 결과
| 실행 | 밸런싱 시간 | 하트비트 최저 | 끊김 |
|---|---|---|---|
| 14:41 (tbal_20261125_144134) | 231 s | 18 Hz | 0 |
| 15:45 (tbal_20261125_154528) | 103 s | 18 Hz | 0 |
| 16:18 (tbal_20261125_161817) | 348 s | 18 Hz | 0 |
| 16:33 (tbal_20261125_163353) | 96 s | 19 Hz | 0 |
| 합계 | 778 s | | 0 |

비교: 11-25 오전 v5.2/v5.3 은 실행 9번 중 3번 끊김 (e 2 s 뒤, b 2.5 s 뒤, 밸런싱 중).
→ "바쁜 버스에서 ODrive 0.5.1 CAN 이 멈춘다" 가설과 맞는 방향. 끊김이 원래 드물어서 실행을 더 쌓아야 확정.

## 설정 (config.py)
- HIP_TX_DIV = 2 (75번째 줄), IQ_EVERY = 25 (76번째 줄). v5.3 처럼 하려면 둘 다 1.
- IQ_EVERY 25 라 바퀴 전류는 로그에 10 Hz 로만 남음 (마찰 측정이 필요하면 잠깐 1 로).

## 펌웨어 올리는 법 (Khadas)
```
cd ~/twlr_balance/firmware/twlr_bridge
arduino-cli compile --fqbn teensy:avr:teensy41 --output-dir ~/arduino/build/twlr_bridge .
teensy_loader_cli --mcu=TEENSY41 -w -v ~/arduino/build/twlr_bridge/twlr_bridge.ino.hex
```
패킷이 같은 버전끼리는 옛 펌웨어여도 에러 없이 돌아가므로, 실험 전에 꼭 다시 올릴 것.

## 참고
- Teensy 루프가 500 Hz 가 아니라 472 Hz. IMU 읽기가 한 번에 2.3 ms (2 ms 주기 초과). 밸런싱엔 큰 문제 없음, 나중에 손볼 것.
- 끊기면: q → odrivetool → dump_errors(odrv0) → 결과 기록 → 재부팅.
