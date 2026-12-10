# 케이스 8 · ODrive 휠 게인 (vel_gain / vel_integrator_gain)

ODrive axis0 은 P(vel_gain) 2.0, I(vel_integrator_gain) 4.0. I 가 권장 시작값(5 × P = 10)의 절반도 안 됨 → 서 있을 때 흔들림(케이스 3)에 효과 클 것. 주행 반응에는 효과 거의 없음. 아직 안 바꿈.

## 게인은 두 층
| | 전체 게인 (Teensy) | 휠 게인 (ODrive) |
|---|---|---|
| 하는 일 | 몸을 세우려면 바퀴를 얼마로 돌릴지 | 그 속도를 실제로 내도록 전류를 냄 |
| 어디 | config.py 107~110번째 줄 / 실행 중 1~4 + , . | ODrive 보드 메모리 (odrivetool, 줄 번호 없음) |
| 값 | KPθ 27.9, KDθ 4.65, KPv 0.117, KIv 0.054 | P 2.0, I 4.0 |

## 왜 I 인가
- 서 있을 때 오차 0.03 m/s = 0.055 turn/s × I 4 → 적분 토크 1초에 0.22 N·m. 마찰 넘는 데 ~1 s (0.7 Hz 흔들림과 같은 시간 규모).
- I 10 이면 0.4 s. 주행 속도에선 바퀴가 이미 95% 따라가므로 주행은 안 빨라짐.
- 너무 올리면: 바퀴 "징"·떨림·2~5 Hz 흔들림, 멈췄다 튐(stick-slip).
- 바깥 루프 I(KIv)와 다름: KIv 는 올리면 오버슈트가 커짐 (케이스 9).

## 올리는 법 (main_teensy 끄고, 바퀴 띄우고)
```
odrivetool
odrv0.axis1.controller.config.vel_gain, odrv0.axis1.controller.config.vel_integrator_gain
odrv0.axis0.controller.config.vel_integrator_gain = 6.0
odrv0.axis1.controller.config.vel_integrator_gain = 6.0
odrv0.save_configuration()
quit()
```
| 단계 | I | 판단 |
|---|---|---|
| 1 | 6.0 | 먼저 |
| 2 | 9.0 | 1단계 좋아지고 떨림 없으면 |
| 3 | 12~13 | 2단계도 괜찮으면 |
P 2.0 은 그대로. axis1 값이 다르면 그 값 기준으로 다시 정할 것. 매번 `tune_report.py --note "wheel_i 6"`.
