# Teensy 4.1 펌웨어

| 폴더 | 내용 |
|---|---|
| [`bringup/dm_single_test/`](bringup/) | DM-J4340P-2EC 1개를 Teensy CAN1 로 구동하는 단품 시험(활성화 · 정속 회전 · 정지) — 완료 |
| [`bringup/dm_config_tool/`](bringup/) | CAN 으로 모터 레지스터 읽기 · 쓰기 · 저장, 좌 · 우 ID(1 / 0x11, 2 / 0x12) 설정 — 완료 |
| [`bringup/dm_dual_test/`](bringup/) | DM-J4340P-2EC 2개를 한 버스에서 500 Hz 로 동시 구동 — 완료 |
| [`bringup/hip_step_test/`](bringup/hip_step_test/) | 다리 장착 고관절 5° 계단 스윕 · 100 Hz 로그 · 들기 모드(중력보상 ff) + `plot_log.py`. 순서 · 현황은 [`bringup/README.md`](bringup/README.md) |
| [`teensy_bno085_quat/`](teensy_bno085_quat/) | BNO085 IMU(I²C) 의 Game Rotation Vector 를 읽어 쿼터니언 `i,j,k,real` 을 USB 시리얼 115200 으로 CSV 출력. Arduino IDE + Teensyduino, 라이브러리 `Adafruit BNO08x` |

호스트 수신 코드: [`../host/imu_serial_reader.py`](../host/imu_serial_reader.py)

## 통합 펌웨어 — 실제 구현 (v5.8, 2026-12-02)

**[`../twlr_balance/firmware/twlr_bridge/`](../twlr_balance/firmware/twlr_bridge/)** — CAN1 하나에 DM4340P ×2 + ODrive, BNO085, 힙 500 Hz · 밸런싱 250 Hz, 스쿼트 · 롤 · 일어서기 궤적 생성, 안전. 파이썬 `main_teensy.py` v6.2 와 짝(상태 패킷 200 B). 처음 구조: [07](../docs/electronics/07-balancing-v3-teensy.md) · 이후 진행: [09](../docs/electronics/09-balancing-v5-v6-tests.md)

> 바퀴 드라이버를 ODrive 3.6 → 누리로봇 BCB5910CND 로 교체 완료했습니다. 위 펌웨어(v5.8)는 ODrive 용이고, BCB 용 최종 펌웨어와 4모터 시험 스케치 `twlr_4motor_test` 는 아직 저장소에 없습니다 → [10](../docs/electronics/10-wheel-driver-bcb5910cnd.md)

## (10월) 통합 펌웨어 계획

DM4340P(CAN1) · ODrive(CAN2) · BNO085(I²C)를 Teensy 하나에서 500 Hz 로 묶는 통합 펌웨어(`twlr_teensy/`)와
단품 시험 스케치 중 `bringup/dm_single_test` · `dm_config_tool` · `dm_dual_test` · `hip_step_test` 는 추가했고 `bringup/odrive_can_test` 는 추가할 예정입니다.
구조 · 상태머신 · 제어 법칙 · `config.h` 값은 [`docs/electronics/01`](../docs/electronics/01-can-integration-plan.md#7-teensy-펌웨어-구조)에,
코드 해설은 [`docs/electronics/02`](../docs/electronics/02-control-principles.md)에 정리했습니다.
