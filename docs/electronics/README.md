# 전장 · 제어 문서

출처: [2학기 통합본 발표](../presentations/2026-2-integrated/) PART 06–08 — 슬라이드의 표 · 수식 · 코드를 글로 옮겨 정리했습니다.

| 문서 | 내용 | 슬라이드 |
|---|---|---|
| [01 CAN 통합 구동 계획](01-can-integration-plan.md) | 현황, 전장 구성, 시스템 구조, 전원 · 배선, CAN ID 지도, DM4340P · ODrive 프로토콜, 펌웨어 구조 · 상태머신, 제어 법칙, ROS 2 패킷, `config.h`, bring-up 8단계 · 일정, 안전 · 추가 구매 | 55–76 |
| [02 코드 해설 · 원리 · 이론](02-control-principles.md) | CAN 물리층 · 중재, 비트 패킹, MIT 모드(스프링 · 댐퍼), 중력보상, FOC, IMU 자세 추정, 역진자 모델, LQR, 3중 워치독, CRC, ROS 2 오도메트리, 단품 시험 | 77–98 |
| [03 운용 방법](03-operation-manual.md) | 1회 설정, 부호 · 균형각 측정, 켜기 → 밸런싱 → 주행 → 끄기, 비상 대처, 고장 코드, 게인 튜닝, 배터리 점검 | 99–109 |
| [04 단품 시험 진행 · 다음 단계 · 원격 조종](04-bringup-progress.md) | 2026-11 시험 결과(DM 단품 · 좌우 ID · 2개 동시 · 다리 구동), 언어 · 역할, 다음 단계, 노트북 vs 게임패드 조종, failsafe | — |
| [05 고관절 구동 시험 절차 (Khadas · Teensy)](05-hip-drive-test-procedure.md) | 노트북 SSH → Khadas 빌드 · 업로드 → `hip_step_test` 시험 → 로그 플롯, 겪은 문제와 해결 | — |
| [06 고관절 토크 실측 · 중력보상](06-hip-torque-gravity-comp.md) | 실측 토크 = Kp × 오차, 펼침이 접힘보다 어려운 이유, 각도별 중력보상 LUT · 부호 처리 · 확인 순서 | — |
| [**07 실물 밸런싱 v3 (11-22)**](07-balancing-v3-teensy.md) | 실제 구현 구조(ROS 2 미사용), 10월 계획과의 차이표, 제어식, 확정 설정, 실행 순서, 알려진 문제 | — |
| [**08 다음 단계 계획**](08-next-motions-roadmap.md) | 안전 선행 작업, 선회 요레이트 피드백, 스쿼트(펌웨어 수정 지점 · 높이별 토크 표), 롤, ROS 2 브리지 노드 | — |
| [**09 밸런싱 v4 → v6.2 시험 기록 (11-23 ~ 12-05)**](09-balancing-v5-v6-tests.md) | 균형점 표 · 자동 일어서기 · 힙 FF · 스쿼트 · 롤 · 주행 · 게임패드 · 한 번에 일어서기 · 속도 기어, 12-02 속도 시험, 12-05 넘어짐 · ODrive 고장, 현재 설정값 | — |
| [**10 바퀴 드라이버 교체 (BCB5910CND)**](10-wheel-driver-bcb5910cnd.md) | ODrive ↔ BCB 대응표, CAN ID · 부하, 4모터 시험 스케치, 첫 연결 순서, 보호 기능 · 남는 위험, 미확인 항목 | — |

시험 원자료(케이스 메모 · 그래프 · 요약 보고서): [`test-logs/`](test-logs/)

설정 파일: [`host/odrive_can_setup.odrivetool.py`](../../host/odrive_can_setup.odrivetool.py) · [`host/dm4340p_setup.md`](../../host/dm4340p_setup.md)

> 상태 (2026-12): 밸런싱 · 스쿼트 · 롤 · 주행 · 선회 · 게임패드 조종까지 실물 확인 (코드 v6.2, [`twlr_balance/`](../../twlr_balance/)). 12-05 ODrive 고장으로 **바퀴 드라이버를 BCB5910CND 로 교체 완료**, 교체 후 [최종 구동](../../hardware/media/final-demo.mp4) 확인 (BCB 용 코드는 아직 저장소에 없음, [10](10-wheel-driver-bcb5910cnd.md)). ROS 2 패키지는 아직 없습니다 (계획: [08 §4](08-next-motions-roadmap.md#4-ros-2-로-올리기)).
> 01–03 은 10월 계획 기준이라 CAN 버스 구성 · ODrive 모드 · 노드 번호가 실제와 다릅니다 → [07 §1 차이표](07-balancing-v3-teensy.md#10월-계획-문서01와-달라진-점).
