# CLAUDE.md — TWLR 저장소 작업 규칙

KAU 캡스톤디자인 2조 KAU_Dynamics 의 이륜 레그형 밸런싱 로봇 TWLR 저장소다. 팀원 여럿이 각자 Claude 로 작업한다.
**이 파일은 사람과 Claude 모두를 위한 규칙이다.** 답변 · 문서 · 커밋 메시지는 한국어로 쓴다.

## 작업 규칙

1. **main 에 직접 푸시하지 않는다.** `이름-작업내용` 브랜치(예: `wonseok-urdf-mass`)를 만들어 Pull Request 로 올린다. 병합은 저장소 주인(문은혁)이 한다.
2. 작업 전에 최신 main 을 pull 하고, `README.md` 와 관련 `docs/` 문서를 먼저 읽는다.
3. 요청받은 파일만 고친다. 관련 없는 파일의 정리 · 포맷 변경 · 이름 변경은 하지 않는다.
4. `.f3d` `.stl` `.step` `.mp4` `.pptx` `.xlsx` 같은 바이너리는 동시에 고치면 합칠 수 없다. **수정하기 전에 사람에게 먼저 확인받는다.** 한 파일 50 MB 를 넘기지 않는다(GitHub 100 MB 한도, 영상은 H.264 로 재인코딩).
5. 커밋 메시지: `[분야] 무엇을 왜 바꿨는지` (분야: 기구 / 전장 / 제어 / 시뮬 / 문서 / 발표).
6. 실측값 · 설정값(질량, CAN ID, 게인, 모터 한계값)을 바꾸면 **출처(실측 / 계산 / 데이터시트)와 날짜**를 커밋 메시지나 문서에 같이 적는다.
7. 문서끼리 숫자가 안 맞으면 하나를 임의로 고르지 말고 사람에게 묻는다. 확인 못 한 것은 "미확인" 으로 적는다.
8. **실물 로봇 동작에 바로 영향을 주는 값**(힙 CAN ID, PMAX/VMAX/TMAX, 게인, 안전 한계, 방향 부호)은 Claude 가 고쳤더라도 PR 병합 전에 사람이 확인한다.
9. 누가 무엇을 맡는지는 팀 단톡에서 정한다. 같은 파일을 두 사람이 동시에 작업하지 않는다.

## 저장소 지도

| 경로 | 내용 |
|---|---|
| `twlr_balance/` | **ODrive 로 돌리던 12-05 까지의 코드** (BCB5910CND 용 최종 코드는 아직 안 올라옴). Khadas `~/twlr_balance` 에 그대로 올리는 배포 폴더 — 파이썬 v6.2 (`main_teensy.py`, `config.py`, `gamepad.py` …) + Teensy 펌웨어 `firmware/twlr_bridge/` v5.8 |
| `firmware/bringup/` | 단품 시험 스케치 (DM4340P 설정 · 동시 구동 · 고관절 스윕) |
| `docs/electronics/` | 01–03 = 10월 계획(실제와 다름), 04–06 = 고관절 bring-up, 07 = 밸런싱 v3, 08 = 로드맵, 09 = v4 → v6.2 시험 기록, 10 = 바퀴 드라이버 교체, `test-logs/` = 시험 원자료 |
| `docs/mechanical/`, `hardware/` | 기구 설계 · 해석 · CAD · STL · BOM |
| `sim/`, `docs/simulation/` | ROS 2 Jazzy + Gazebo Harmonic 시뮬레이션 (URDF 9.62 kg) |
| `urdf/`, `meshes/`, `launch/` … (루트) | 구버전 Fusion URDF 패키지 — 질량이 틀려서 쓰지 않음 |
| `docs/presentations/` | 주간 발표 |

새 문서는 해당 폴더의 다음 번호로 만들고 그 폴더 `README.md` 표와 루트 `README.md` 에 링크를 추가한다.

## 하드웨어 기준 (2026-12)

- 고관절: Damiao **DM-J4340P-2EC ×2** — CAN ID 1 = L (Master 0x11), 2 = R (Master 0x12), MIT 모드, PMAX 12.5 · VMAX 10 · TMAX 28
- 바퀴: 누리로봇 WA172 인휠 ×2. 드라이버는 **ODrive 3.6 (노드 3 = L, 4 = R) 이 12-05 고장 → 누리로봇 BCB5910CND 로 교체 완료** (노드 3 · 4, 12-10 실측. `docs/electronics/10`). `twlr_balance/` 의 코드는 아직 ODrive 용이고, BCB 용 최종 코드는 저장소에 없다
- Teensy 4.1: **CAN1 1 Mbps 한 줄**에 모터 4개, 힙 500 Hz · 밸런싱 250 Hz. IMU BNO085 는 I²C
- 상위: Khadas VIM4 (Ubuntu 24.04, aarch64), 노트북에서 SSH. **ROS 2 는 아직 실물 구동에 쓰지 않는다**
- 전원: 6S 22.2 V 5200 mAh

## 코드 규약 (틀리기 쉬운 것)

- **펌웨어와 파이썬은 항상 같이 바꾼다** — 상태 패킷(지금 200 B)과 파라미터 순서(`main_teensy.py` 의 `PRM` ↔ 펌웨어 `PRM_*`)가 짝이다. 짝이 안 맞으면 `Teensy 패킷 없음`.
- 다리 각도 q = 힙 절대각 − 기준각(L 45.5°, R 99.7°), **+ = 접힘(낮아짐)**. 힙 방향 `dir` L +1 / R −1 (오른쪽 모터 거울 장착).
- 바퀴 `WHEEL_DIR` (−1, −1). 균형점은 `config.py` 의 `BAL_TABLE` (아크릴 장착 후 값).
- 실행 중 키로 바꾼 게인은 저장되지 않는다 → 좋으면 `config.py` 에 직접 적고 커밋.
- 시험 로그 CSV(`tbal_*.csv`)는 수십 MB 라 커밋하지 않는다. 요약 보고서(`*_summary.md`)와 그래프만 `docs/electronics/test-logs/날짜/` 에 둔다.

## 안전

- 처음 올리는 펌웨어 · 새 드라이버는 **바퀴를 띄우고**, 첫 전원은 전류 제한 파워서플라이로.
- ODrive 를 쓸 때 CAN 0x16(재부팅) · 0x02(비상정지)를 보내지 않는다.
- 넓고 장애물 없는 곳에서만 주행. 비상정지는 스페이스 / `x` / 패드 B (힙도 꺼짐 → 몸을 잡을 것).
