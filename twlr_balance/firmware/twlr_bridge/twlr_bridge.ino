// twlr_bridge.ino (v5.8) - TWLR Teensy 4.1
//   v5.8: 앞뒤 목표 속도 'V' 제한 0.5 -> 0.8 m/s (V_REF_LIM). 파이썬 v6.2 속도 기어(최고 0.6) 용.
//         바퀴 명령 상한은 그대로 PRM_V_MAX (config V_MAX, 0.6 기어면 1.2). 나머지 동작·패킷은 v5.7 과 같음
//   v5.7: 힙 좌우 피드포워드 따로 (11-26 15:23 사인 스쿼트 로그: 마찰 L 2.5 / R 1.7 N*m, 중력 L -7.9 / R -6.85 N*m
//         -> 좌우 같은 값(2.2, -7.4)을 쓰면 왼쪽은 모자라고 오른쪽은 남아서 좌우가 번갈아 멈칫 = 지그재그)
//         PRM_HIP_G0/G1/FRIC = 왼쪽, 새 PRM_HIP_G0_R/G1_R/FRIC_R = 오른쪽 (기본값은 왼쪽과 같음 -> 예전 파이썬이면 좌우 같게 동작)
//         패킷 200 B (f[46..47] 지금 힙 KP, KD = 실행 중 7 / 8 키로 바꾼 값이 로그에 남게)
//   v5.5: 바퀴 토크 피드포워드 (11-25 로그: 작은 속도 명령(<0.03 m/s)을 바퀴가 40% 만 따라감 -> 0.7 Hz 흔들림)
//         ODrive Set_Input_Vel 의 두 번째 칸(토크 FF, 지금까지 0)에 넣음 -> CAN 프레임 수 그대로 (v5.4 부하 실험과 충돌 없음)
//         바퀴마다  tff = WACC * a  +  WFRIC * tanh(v_cmd_바퀴 / WFRIC_V)   [N*m, 전진 +], |tff| <= 2 N*m
//           WFRIC : 정지 마찰만큼 명령 방향으로 미리 밀기 (힙 마찰 FF 와 같은 방식)
//           WACC  : 밸런싱이 계산한 가속도 a 만큼 미리 토크 (바퀴 지연 ~54 ms 줄이기)
//         기본값 0 = v5.4 와 똑같이 동작. 패킷 192 B (f[44..45] 바퀴 토크 FF L, R)
//   v5.4: CAN 버스 부하 줄이기 (11-25: ODrive 0.5.1 이 버스가 바빠진 직후 CAN 이 멈추고 재부팅 전까지 안 돌아옴 -> 부하 가설 확인용)
//         HIP_TX_DIV: 힙 MIT 명령을 N 주기마다 송신 (2 = 250 Hz. PD 는 DM 드라이버 안에서 돌아서 명령 주기와 무관)
//         IQ_EVERY : 바퀴 전류 요청을 밸런싱 N 주기마다 (좌우 번갈아. 25 = 합 10 Hz, 0 = 끔). 표시/로그용이라 제어 영향 없음
//         기본값(1, 1) = v5.3 과 같음. 파이썬 config 가 보냄. 패킷은 v5.3 과 같음 (187 B)
//   v5.3: 롤(좌우 들썩) 사인 왕복 ('L'): 왼쪽 다리 q + 롤, 오른쪽 다리 q - 롤 (+ = 왼쪽 다리 접힘 = 몸통이 왼쪽으로 기울어짐)
//         크기는 한 주기에 걸쳐 0 -> ROLL_AMP 로 키우고, 멈출 때도 한 주기에 걸쳐 0 으로 (꺾임 없음). 다리별 속도로 마찰 FF / MIT v_des
//         패킷 187 B (f[41..43] 롤 명령 / 롤 측정(다리) / 롤 상태)
//   v5.2: 힙 마찰/중력 피드포워드 (11-24 실측: 마찰 ~2.2 N*m, 중력 -7.4 - 0.075*q N*m) -> 반전할 때 1 s 씩 멈췄다 튀던 것(stick-slip) 제거
//         다리 궤적 가속도 제한 (선형 램프 -> 속도/가속도 제한, 꺾임 없음) / 사인 스쿼트를 Teensy 안에서 생성('S', 500 Hz, 속도 피드포워드)
//         힙 온도·피드포워드 토크 송신 (패킷 175 B)
//   v5.1: 힙 적분 한계 6 -> 12, FAULT_TAU 14 -> 18
//   v5: 다리 각도 q (절대각 기준, + = 접힘) / 다리 각도별 균형점 표 (6.19 모델 대신 실측) / 힙 목표각 램프 + 힙 적분(중력보상)
//       자동 일어서기('U') / 스쿼트 스윕 테스트('Y') / I_MAX 기본 4
//   v4: 힙 절대각, 바퀴 전류 Iq, 배터리 전압
//   CAN1 (1 Mbps) 하나에: 힙 DM4340P x2 (ID 0x01/0x02, MIT, 500 Hz 홀드) + ODrive 3.6 (노드 3 = 왼쪽 axis0, 노드 4 = 오른쪽 axis1)
//   BNO085 IMU (I2C)
//   밸런싱 제어기 (250 Hz) 가 Teensy 안에서 돈다. Khadas 파이썬은 키보드/로그/게인 설정만.
//   ('B' 를 안 보내면 v2 처럼 힙+IMU 브리지로만 동작 -> 예전 파이썬 USB 바퀴 방식도 그대로 쓸 수 있음)
//
// Teensy -> PC (250 Hz) : A5 5A | payload 200 B | sum8(payload)
//   payload = <uint32 t_us, float f[48], uint8 flags, imu_ok, bal_mode, bal_err>  (200 B, v5.7)
//   f[0..5]   roll, pitch, yaw, gx(roll율), gy(pitch율), gz   [rad, rad/s]  (센서 X축 회전 = 몸통 pitch, pitch<->gy 짝)
//   f[6..11]  hipL, hipR [deg, 목표 대비 오차], hipVL, hipVR [deg/s], hipTL, hipTR [N*m]   (dir 적용 = 다리 기준)
//   f[12..14] loopHz, imuUsMax, imuEvHz (1초 진단)
//   f[15..21] th_com [rad], w_com [rad/s], v_meas [m/s], v_cmd [m/s], x [m], th_ref [rad], trim [deg]
//   f[22..23] ODrive 하트비트 수신 Hz, 엔코더 응답 수신 Hz (두 바퀴 합, 정상 ~20 / ~500)
//   f[24..25] 힙 절대각 L, R [deg] (dir 적용, 모터 출력축 절대 엔코더 — 홀드 여부와 상관없이)
//   f[26..27] 바퀴 전류 Iq 측정값 L, R [A] (ODrive 원래 부호 x DIR = 전진 방향 +)  → 토크 = Kt x Iq
//   f[28]     배터리 전압 [V] (ODrive vbus)
//   f[29..31] 다리 각도 q 측정 / q 명령(램프 중) / q 목표 [deg]  (q = 힙 절대각 - REF, 좌우 평균, + = 접힘)
//   f[32]     지금 q 에서 표로 구한 균형 피치 [deg]
//   f[33..34] 힙 적분 토크 L, R [N*m] (중력보상이 자동으로 찾은 값, 다리 기준 부호)
//   f[35]     시퀀스 0 없음, 1 일어서기, 2 스윕 테스트, 3 사인 스쿼트
//   f[36..37] 힙 온도 L, R [C] (MOSFET, 로터 중 높은 값)
//   f[38..39] 힙 피드포워드 토크 L, R [N*m, 다리 기준] (중력 + 마찰)
//   f[40]     다리 명령 속도 [deg/s] (공통)
//   f[41..43] v5.3 롤 명령 [deg] / 롤 측정 [deg] (= (L q - R q)/2 에서 h 때 좌우 차이 뺀 값) / 롤 상태 0 꺼짐, 1 왕복 중, 2 멈추는 중
//   f[44..45] v5.5 바퀴 토크 FF L, R [N*m, 전진 방향 +] (밸런싱 중 ODrive 에 보낸 값)
//   f[46..47] v5.7 지금 힙 KP [N*m/rad], KD [N*m*s/rad] ('K' 로 받은 값)
//   flags: bit0 L_en, bit1 R_en, bit2 hold(둘다), bit3 힙fault, bit4 ODrv L 살아있음, bit5 ODrv R 살아있음, bit6 L closed-loop, bit7 R closed-loop
//   bal_mode: 0 IDLE, 1 BALANCE, 2 STOP(에러로 멈춤)      bal_err: 아래 ERR_*
// PC -> Teensy : 5A A5 | <char cmd, float a, float b> | sum8
//   'E' 힙 FREE   'H' 지금 자세로 홀드   'D' 전부 끄기 (힙 + 바퀴)   'K' kp kd   'T' tffL tffR   'W' heartbeat
//   'P' idx val  파라미터 설정 (아래 PRM_*)       'B' a  밸런싱 시작(a=1)/정지(a=0)
//   'V' v_ref[m/s] yaw_ref[rad/s]                 'Z' 지금 자세를 균형점으로 (trim 자동)    'R' trim_deg 직접 설정
//   'N' 균형점 표 비우기   'Q' q pitch  표에 점 추가 (최대 8개)
//   'G' q_goal rate  다리 목표각 [deg], 속도 [deg/s] (0 이면 STAND_RATE)   (힙 홀드 중에만)
//   'U' 자동 일어서기: STAND_Q 까지 다리 펴기 -> (밸런싱 꺼져 있고 AUTO_BAL=1 이면) 도착 후 밸런싱 자동 시작
//   'Y' a  스윕 테스트 시작(a=1)/정지(a=0): 밸런싱 중 SWEEP_LO <-> SWEEP_HI 를 SWEEP_RATE 로 SWEEP_N 번 왕복 후 원래 높이로
//   'L' a  v5.3 롤 사인 왕복 시작(a=1)/정지(a=0, 한 주기에 걸쳐 0 으로 줄이고 멈춤): ±ROLL_AMP 를 ROLL_PERIOD 주기로, ROLL_N 번 (0 = 멈출 때까지). 힙 홀드 중에만
//   'S' a  사인 스쿼트 시작(a=1)/정지(a=0, 지금 한 번은 끝까지 하고 시작 높이에서 멈춤): 지금 q <-> SQ_TO 를 SQ_PERIOD 주기로 SQ_N 번 (0 = 멈출 때까지)
// PC heartbeat 가 300 ms 끊기면: tff 0 + 밸런싱 정지(바퀴 IDLE). 힙 홀드는 유지.
//
// ODrive 0.5.1 CANSimple: ID = node<<5 | cmd.  Heartbeat(0x01) 100 ms 자동. 엔코더(0x09)는 RTR 로 요청해야 옴.
// 필요 라이브러리: FlexCAN_T4 (Teensyduino 포함), Adafruit BNO08x
// 배선: BNO085 SDA=18, SCL=19, 3.3V, GND (주소 0x4A, 안 되면 0x4B)

#include <FlexCAN_T4.h>
#include <Wire.h>
#include <Adafruit_BNO08x.h>

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_32> can1;   // pins 22 TX / 23 RX
Adafruit_BNO08x bno(-1);
sh2_SensorValue_t sv;

// ---- DM motor limits (모터 레지스터와 같아야 함) ----
const float V_REF_LIM = 0.8f;   // v5.8: 'V' 명령 앞뒤 목표 속도 제한 [m/s] (파이썬 FW_V_REF_MAX 와 같게)
const float P_MAX = 12.5f, V_MAX = 10.0f, T_MAX = 28.0f, KP_MAX = 500.0f, KD_MAX = 5.0f;
// ---- hip safety ----
const float    FAULT_TAU = 18.0f, FAULT_ERR_DEG = 10.0f;   // v5.1: 14 -> 18 (11-24 일어서기 q +15.5 에서 힙 12 N*m 필요. DM-J4340P 최대 27)
const float    HIP_I_TAU_MAX = 12.0f;                         // v5.1: 6 -> 12. 힙 적분 토크 한계 [N*m] (6 이면 접힌 자세에서 다리가 목표까지 못 펴짐)
const uint32_t FB_TIMEOUT_MS = 50, HB_TIMEOUT_MS = 300;
const int      FAULT_TEMP_C = 70;
const float    TFF_MAX = 9.0f;
const float    WFF_MAX = 2.0f;      // v5.5 바퀴 토크 FF 한계 [N*m] (WA172E 정격 토크보다 훨씬 작게)
// ---- timing ----
const uint32_t PERIOD_US = 2000;    // 500 Hz (힙)
const uint32_t TX_PERIOD_US = 4000; // 250 Hz (PC 송신)
const uint32_t BAL_EVERY = 2;       // 밸런싱/바퀴 = 500/2 = 250 Hz
const float    DEGf = 0.01745329f;

// ================= 힙 (DM) =================
struct Motor {
  uint8_t canId, masterId; float dir;
  bool enabled, holding; float base, tff;
  float pos, vel, tau; uint8_t state, tmos, trotor; uint32_t lastFbMs;
  float qOff, iacc;      // v5: 이 다리 q - 공통 q 명령 [deg] (h 누를 때 좌우 차이 유지), 힙 적분 [rad*s] (모터 기준)
};
Motor M[2] = {
  {0x01, 0x11, +1.0f, false, false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
  {0x02, 0x12, -1.0f, false, false, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
};
float holdKp = 60.0f, holdKd = 2.0f;
bool  fault = false;
uint32_t lastHbMs = 0, cyc = 0, imuUs = 0;
float diagLoopHz = 0, diagImuUsMax = 0, diagImuEvHz = 0; uint32_t winCyc = 0, winImuUsMax = 0, winEv = 0, winT0 = 0;
float qr = 1, qi = 0, qj = 0, qk = 0, gx = 0, gy = 0, gz = 0; uint32_t lastImuMs = 0;

// ================= 바퀴 (ODrive CANSimple) =================
enum { OD_HEARTBEAT = 0x01, OD_SET_STATE = 0x07, OD_GET_ENC = 0x09, OD_SET_MODES = 0x0B, OD_SET_VEL = 0x0D, OD_GET_IQ = 0x14, OD_GET_VBUS = 0x17, OD_CLEAR_ERR = 0x18 };
enum { AX_IDLE = 1, AX_CLOSED_LOOP = 8 };
struct Wheel {
  uint8_t node; uint32_t axisErr; uint8_t axState; uint32_t lastHbMs;
  float pos, vel; uint32_t lastEncMs;     // turns, turns/s (ODrive 원래 부호)
  uint32_t lastAnyMs, nHb, nEnc;          // 아무 메시지 마지막 시각, 하트비트/엔코더 수신 횟수 (진단)
  float iq;                               // 측정 전류 [A] (ODrive 원래 부호)
  float tff;                              // v5.5 보낸 토크 FF [N*m, 전진 +] (표시용)
};
Wheel W[2] = { {3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}, {4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0} };   // [0]=왼쪽 axis0, [1]=오른쪽 axis1
float vbus = 0;
float diagHbHz = 0, diagEncHz = 0; uint32_t winHb0 = 0, winEnc0 = 0;

// ================= 밸런싱 파라미터 ('P' idx val 로 PC 가 설정. 기본값 = config.py 와 같음) =================
enum {
  PRM_KTH, PRM_KW, PRM_KPV, PRM_KIV, PRM_GAIN, PRM_IMU_SIGN, PRM_IMU_MOUNT, PRM_REF_L, PRM_REF_R, PRM_HIP_KI,
  PRM_DIR_L, PRM_DIR_R, PRM_A_MAX, PRM_V_MAX, PRM_FALL_DEG, PRM_START_DEG, PRM_THREF_MAX, PRM_I_MAX, PRM_R_WHEEL, PRM_TRACK,
  PRM_Q_MIN, PRM_Q_MAX, PRM_Q_RATE_MAX, PRM_STAND_Q, PRM_STAND_RATE, PRM_SWEEP_LO, PRM_SWEEP_HI, PRM_SWEEP_RATE, PRM_SWEEP_N, PRM_AUTO_BAL,
  PRM_Q_ACC, PRM_SQ_TO, PRM_SQ_PERIOD, PRM_SQ_N, PRM_HIP_FF, PRM_HIP_G0, PRM_HIP_G1, PRM_HIP_FRIC, PRM_FRIC_V,
  PRM_ROLL_AMP, PRM_ROLL_PERIOD, PRM_ROLL_N,
  PRM_HIP_TX_DIV, PRM_IQ_EVERY,
  PRM_WFRIC, PRM_WFRIC_V, PRM_WACC,
  PRM_HIP_G0_R, PRM_HIP_G1_R, PRM_HIP_FRIC_R,   // v5.7 오른쪽 힙 FF (PRM_HIP_G0/G1/FRIC 는 왼쪽)
  PRM_COUNT
};
float prm[PRM_COUNT] = {
  27.9f, 4.65f, 0.078f, 0.036f, 1.0f, +1.0f, 0.0f, 45.5f, 99.7f, 0.0f,   // REF = q 0 일 때 힙 절대각 L/R (11-23 측정 가동범위 가운데). HIP_KI 기본 0 (파이썬이 보냄)
  -1.0f, -1.0f, 6.0f, 1.0f, 30.0f, 8.0f, 8.0f, 4.0f, 0.086f, 0.488f,     // 바퀴 방향 -1: 11-22 확인. I_MAX 4 (v5)
  -18.0f, 18.5f, 10.0f, 12.8f, 5.0f, -12.0f, 16.0f, 1.5f, 2.0f, 1.0f,
  20.0f, -2.0f, 8.0f, 0.0f, 0.0f, -7.4f, -0.075f, 2.2f, 1.0f,  // v5.2: 가속도 20 deg/s^2, 사인 스쿼트, 힙 FF(기본 꺼짐, 파이썬이 켬)
  3.0f, 4.0f, 0.0f,                                            // v5.3: 롤 ±3 deg, 주기 4 s, 멈출 때까지
  1.0f, 1.0f,                                                  // v5.4: 힙 송신 분주, 전류 요청 간격 (1, 1 = v5.3 과 같음)
  0.0f, 0.01f, 0.0f,                                           // v5.5: 바퀴 마찰 FF [N*m], 마찰 FF 폭 [m/s], 가속도 FF [N*m/(m/s^2)] (0 = 끔)
  -7.4f, -0.075f, 2.2f                                         // v5.7: 오른쪽 힙 중력 G0, G1, 마찰 (파이썬이 보냄)
};
// v5 균형점 표: 다리 각도 q [deg] -> 그 자세에서 똑바로 설 때 IMU 피치 [deg]  (11-23 실측. 파이썬이 config.BAL_TABLE 로 덮어씀)
const int TAB_MAX = 8;
float tabQ[TAB_MAX] = {-15.0f, 12.8f}, tabP[TAB_MAX] = {2.8f, 11.1f}; int tabN = 2;
// v5 다리 램프 / 시퀀스
enum { SEQ_NONE = 0, SEQ_STAND = 1, SEQ_SWEEP = 2, SEQ_SINE = 3 };
uint8_t seq = SEQ_NONE;
float qMeas = 0, qDot = 0, qCmd = 0, qGoal = 0, qRate = 5.0f, pBal = 0;
float sweepHome = 0; int sweepLegs = 0; uint32_t standOkMs = 0; bool balStartReq = false;
// v5.2 사인 스쿼트 / 궤적 / 피드포워드
float sqFrom = 0, sqTo = 0, sqT = 8.0f, sqTime = 0; int sqCycles = 0; bool sqStopReq = false;
float qVel = 0;            // 궤적 생성기 속도 상태 [deg/s]
float gBlend = 0;          // 중력 FF 섞는 비율 0..1 (바닥에 있을 때만 1 로 천천히)
float ffLeg[2] = {0, 0};   // 다리 기준 FF 토크 [N*m] (표시용)
// v5.3 롤 (좌우 들썩): 왼쪽 다리 목표 + rollCmd, 오른쪽 - rollCmd
bool  rollOn = false, rollStopReq = false;
float rollCmd = 0, rollVel = 0, rollAmp = 3.0f, rollT = 4.0f, rollTime = 0, rollU = 0;   // rollU = 크기 비율 0..1 (한 주기에 걸쳐 변함)
int   rollCycles = 0;
float legVel[2] = {0, 0};  // 다리별 명령 속도 [deg/s] = 공통 + 롤 -> MIT v_des, 마찰 FF
static void rollReset() { rollOn = false; rollStopReq = false; rollCmd = 0; rollVel = 0; rollU = 0; }
enum { BM_IDLE = 0, BM_BAL = 1, BM_STOP = 2 };
enum { ERR_NONE, ERR_IMU, ERR_HIP, ERR_FALL, ERR_ODRV, ERR_ODRV_NOT_READY, ERR_TILT_START, ERR_PC_LOST, ERR_ODRV_NO_CL, ERR_STOP_CMD };
uint8_t balMode = BM_IDLE, balErr = ERR_NONE;
float trimDeg = 0, vRef = 0, yawRef = 0;
float aFilt = 0;           // v5.5 바퀴 가속도 FF 용 필터된 가속도 [m/s^2]
float thCom = 0, wCom = 0, vMeas = 0, vCmd = 0, xMeas = 0, x0 = 0, iV = 0, thRef = 0;
uint32_t balStartMs = 0, balPrevUs = 0;
bool zeroTrimReq = false;

// ---------------- 공통 ----------------
static uint16_t f2u(float x, float a, float b, int bits) { x = constrain(x, a, b); return (uint16_t)((x - a) * (float)((1 << bits) - 1) / (b - a)); }
static float    u2f(uint16_t u, float a, float b, int bits) { return (float)u * (b - a) / (float)((1 << bits) - 1) + a; }
static float relDeg(const Motor& m) { return m.dir * (m.pos - m.base) * 57.29578f; }
static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// ---------------- DM ----------------
static void sendSpecial(const Motor& m, uint8_t code) {
  CAN_message_t msg; msg.id = m.canId; msg.len = 8;
  for (int i = 0; i < 7; i++) msg.buf[i] = 0xFF;
  msg.buf[7] = code; can1.write(msg);
}
static void sendMit(const Motor& m, float p, float v, float kp, float kd, float t) {
  uint16_t pu = f2u(p, -P_MAX, P_MAX, 16), vu = f2u(v, -V_MAX, V_MAX, 12), kpu = f2u(kp, 0, KP_MAX, 12),
           kdu = f2u(kd, 0, KD_MAX, 12), tu = f2u(t, -T_MAX, T_MAX, 12);
  CAN_message_t msg; msg.id = m.canId; msg.len = 8;
  msg.buf[0] = pu >> 8; msg.buf[1] = pu & 0xFF; msg.buf[2] = vu >> 4;
  msg.buf[3] = ((vu & 0x0F) << 4) | (kpu >> 8); msg.buf[4] = kpu & 0xFF;
  msg.buf[5] = kdu >> 4; msg.buf[6] = ((kdu & 0x0F) << 4) | (tu >> 8); msg.buf[7] = tu & 0xFF;
  can1.write(msg);
}

// ---------------- ODrive ----------------
static void odSend(const Wheel& w, uint8_t cmd, const void* data, uint8_t n, bool rtr = false) {
  CAN_message_t msg; msg.id = ((uint32_t)w.node << 5) | cmd; msg.len = 8; msg.flags.remote = rtr;
  memset(msg.buf, 0, 8); if (data && n) memcpy(msg.buf, data, n);
  can1.write(msg);
}
static void odSetState(const Wheel& w, int32_t st) { odSend(w, OD_SET_STATE, &st, 4); }
static void odSetVel(const Wheel& w, float tps, float tff = 0.0f) { float d[2] = {tps, tff}; odSend(w, OD_SET_VEL, d, 8); }  // v5.5: [1] = 토크 FF [N*m]
static void odVelMode(const Wheel& w)               { int32_t d[2] = {2, 1}; odSend(w, OD_SET_MODES, d, 8); }  // VELOCITY, PASSTHROUGH
static void odReqEnc(const Wheel& w)                { odSend(w, OD_GET_ENC, nullptr, 0, true); }
static void odReqIq(const Wheel& w)                 { odSend(w, OD_GET_IQ, nullptr, 0, true); }
static void odReqVbus(const Wheel& w)               { odSend(w, OD_GET_VBUS, nullptr, 0, true); }
static void odClear(const Wheel& w)                 { odSend(w, OD_CLEAR_ERR, nullptr, 0); }
// 살아있음 = 하트비트든 엔코더 응답이든 300 ms 안에 뭐라도 옴 (하트비트가 안 오는 경우가 있어서)
static bool odAlive(const Wheel& w)  { return millis() - w.lastAnyMs < 300; }
static bool odHbOk(const Wheel& w)   { return millis() - w.lastHbMs < 300; }
static bool odEncOk(const Wheel& w)  { return millis() - w.lastEncMs < 50; }
static void wheelsIdle() { for (Wheel& w : W) { odSetVel(w, 0); odSetState(w, AX_IDLE); w.tff = 0; } }

static void balStop(uint8_t err) {
  if (balMode == BM_BAL || err == ERR_STOP_CMD) wheelsIdle();
  balMode = err ? BM_STOP : BM_IDLE; balErr = err; vCmd = 0; iV = 0; thRef = 0; W[0].tff = W[1].tff = 0;
  if (seq == SEQ_SWEEP || err) { seq = SEQ_NONE; qGoal = qCmd; qVel = 0; }   // 밸런싱이 끝나면 다리는 그 자리에서 멈춤
  if (err && rollOn) rollStopReq = true;                                       // v5.3: 에러로 멈추면 롤은 한 주기에 걸쳐 0 으로 돌아가며 멈춤
}

// ---------------- CAN 수신 ----------------
static void onRx(const CAN_message_t& msg) {
  if (msg.flags.extended) return;
  if (msg.id >= 0x20) {                                     // ODrive (node 3,4)
    uint8_t node = msg.id >> 5, cmd = msg.id & 0x1F;
    for (Wheel& w : W) {
      if (node != w.node) continue;
      if (msg.flags.remote) return;
      w.lastAnyMs = millis();
      if (cmd == OD_HEARTBEAT && msg.len >= 5) {
        memcpy(&w.axisErr, &msg.buf[0], 4); w.axState = msg.buf[4]; w.lastHbMs = millis(); w.nHb++;
      } else if (cmd == OD_GET_ENC && msg.len >= 8) {
        memcpy(&w.pos, &msg.buf[0], 4); memcpy(&w.vel, &msg.buf[4], 4); w.lastEncMs = millis(); w.nEnc++;
      } else if (cmd == OD_GET_IQ && msg.len >= 8) {
        memcpy(&w.iq, &msg.buf[4], 4);                        // [0..3] setpoint, [4..7] measured
      } else if (cmd == OD_GET_VBUS && msg.len >= 4) {
        memcpy(&vbus, &msg.buf[0], 4);
      }
      return;
    }
    return;
  }
  if (msg.len < 8) return;                                  // DM 피드백 (0x00~0x1F)
  uint8_t esc = msg.buf[0] & 0x0F;
  for (Motor& m : M) {
    if (esc != m.canId) continue;
    m.state = msg.buf[0] >> 4;
    m.pos = u2f(((uint16_t)msg.buf[1] << 8) | msg.buf[2], -P_MAX, P_MAX, 16);
    m.vel = u2f(((uint16_t)msg.buf[3] << 4) | (msg.buf[4] >> 4), -V_MAX, V_MAX, 12);
    m.tau = u2f(((uint16_t)(msg.buf[4] & 0x0F) << 8) | msg.buf[5], -T_MAX, T_MAX, 12);
    m.tmos = msg.buf[6]; m.trotor = msg.buf[7]; m.lastFbMs = millis();
    return;
  }
}
static void disableAll() { for (Motor& m : M) { sendSpecial(m, 0xFD); m.enabled = m.holding = false; m.tff = 0; m.iacc = 0; } seq = SEQ_NONE; rollReset(); }

// ---------------- IMU ----------------
static void imuEnable() { bno.enableReport(SH2_GYRO_INTEGRATED_RV, 5000); }   // 200 Hz, 자세+각속도 한 리포트
static bool imuFound = false;
// I2C 버스 풀기: Teensy 만 리셋되고 BNO085 는 전원이 유지되면, BNO 가 SDA 를 잡고 있어서 초기화가 실패할 수 있음.
// SCL 을 9번 흔들어서 BNO 가 하던 전송을 끝내게 한 뒤 Wire 를 다시 시작
static void i2cBusClear() {
  pinMode(18, INPUT_PULLUP); pinMode(19, OUTPUT_OPENDRAIN);
  for (int i = 0; i < 9; i++) { digitalWrite(19, LOW); delayMicroseconds(5); digitalWrite(19, HIGH); delayMicroseconds(5); }
  pinMode(19, INPUT_PULLUP); delayMicroseconds(10);
}
static bool imuInit() {
  i2cBusClear();
  Wire.begin(); Wire.setClock(400000);
  if (!bno.begin_I2C(0x4A, &Wire) && !bno.begin_I2C(0x4B, &Wire)) return false;
  imuEnable(); return true;
}
static void imuPoll() {
  if (!imuFound) return;
  if (bno.wasReset()) imuEnable();
  if (bno.getSensorEvent(&sv)) {
    winEv++;
    if (sv.sensorId == SH2_GYRO_INTEGRATED_RV) {
      qr = sv.un.gyroIntegratedRV.real; qi = sv.un.gyroIntegratedRV.i;
      qj = sv.un.gyroIntegratedRV.j;    qk = sv.un.gyroIntegratedRV.k;
      gx = sv.un.gyroIntegratedRV.angVelX; gy = sv.un.gyroIntegratedRV.angVelY; gz = sv.un.gyroIntegratedRV.angVelZ;
      lastImuMs = millis();
    }
  }
}
static bool imuOk() { return imuFound && (millis() - lastImuMs < 50); }
// 몸통 기준 각도/각속도 (센서 X축 회전 = pitch)
static float bodyPitch()     { return -atan2f(2 * (qr * qi + qj * qk), 1 - 2 * (qi * qi + qj * qj)); }
static float bodyRoll()      { return asinf(constrain(2 * (qr * qj - qk * qi), -1.0f, 1.0f)); }
static float bodyYaw()       { return atan2f(2 * (qr * qk + qi * qj), 1 - 2 * (qj * qj + qk * qk)); }
static float bodyPitchRate() { return -gx; }
static float bodyRollRate()  { return gy; }

// ---------------- v5 균형점 표 (선형 보간, 양 끝은 직선 연장) ----------------
static int tabSeg(float q) { int i = 0; while (i < tabN - 2 && q > tabQ[i + 1]) i++; return i; }
static float tabPitch(float q) {
  if (tabN <= 0) return 0;
  if (tabN == 1) return tabP[0];
  q = clampf(q, prm[PRM_Q_MIN] - 5, prm[PRM_Q_MAX] + 5);
  int i = tabSeg(q); float d = tabQ[i + 1] - tabQ[i]; if (fabsf(d) < 1e-3f) return tabP[i];
  return tabP[i] + (tabP[i + 1] - tabP[i]) * (q - tabQ[i]) / d;
}
static float tabSlope(float q) {
  if (tabN <= 1) return 0;
  int i = tabSeg(q); float d = tabQ[i + 1] - tabQ[i]; return fabsf(d) < 1e-3f ? 0 : (tabP[i + 1] - tabP[i]) / d;
}
static void tabAdd(float q, float p) {        // q 순서대로 끼워 넣기
  if (tabN >= TAB_MAX || !isfinite(q) || !isfinite(p)) return;
  int i = tabN; while (i > 0 && tabQ[i - 1] > q) { tabQ[i] = tabQ[i - 1]; tabP[i] = tabP[i - 1]; i--; }
  tabQ[i] = q; tabP[i] = p; tabN++;
}

// ---------------- v5 다리 각도 q ----------------
static float absDeg(const Motor& m) { return m.dir * m.pos * 57.29578f; }
static float legQ(int i)            { return absDeg(M[i]) - prm[i == 0 ? PRM_REF_L : PRM_REF_R]; }
static void  updateLeg() {
  qMeas = 0.5f * (legQ(0) + legQ(1));
  qDot  = 0.5f * (M[0].dir * M[0].vel + M[1].dir * M[1].vel) * 57.29578f;
}
// q 명령 -> 각 모터 목표 위치 (모터 원래 단위 rad). dir 이 +-1 이라 역변환 = 곱하기
static void legBases() { for (int i = 0; i < 2; i++) { Motor& m = M[i]; float ref = prm[i == 0 ? PRM_REF_L : PRM_REF_R];
  float r = (i == 0) ? rollCmd : -rollCmd;                                   // v5.3 롤: 왼쪽 +, 오른쪽 -
  m.base = m.dir * (ref + qCmd + m.qOff + r) * DEGf; } }
// v5.3 롤이 다리 허용 범위(Q_MIN~Q_MAX)를 넘지 않게 하는 한계 [deg]
static float rollLimit() {
  float lim = 8.0f;
  for (int i = 0; i < 2; i++) { float q = qCmd + M[i].qOff;
    lim = fminf(lim, fminf(prm[PRM_Q_MAX] - q, q - prm[PRM_Q_MIN])); }
  return fmaxf(lim, 0.0f);
}
// v5.3 롤 사인: roll(t) = A * s(u) * sin(2 pi t/T),  s(u) = (1 - cos(pi u))/2 , u 는 한 주기 동안 0->1 (멈출 때 1->0)
//   -> 시작·끝에서 위치·속도 모두 0 에서 부드럽게. 속도는 미분값 그대로 (마찰 FF / v_des 용)
static void rollStep(float dt) {
  rollVel = 0;
  if (!rollOn) { rollCmd = 0; return; }
  float sgn = rollStopReq ? -1.0f : 1.0f;
  rollU = clampf(rollU + sgn * dt / rollT, 0.0f, 1.0f);
  float s  = 0.5f * (1 - cosf(PI * rollU));
  float sd = (rollU > 0 && rollU < 1) ? sgn * 0.5f * PI * sinf(PI * rollU) / rollT : 0.0f;
  rollTime += dt;
  if (rollTime >= rollT) {
    rollTime -= rollT; rollCycles++;
    int n = (int)(prm[PRM_ROLL_N] + 0.5f);
    if (n > 0 && rollCycles >= n) rollStopReq = true;
  }
  float w = 2 * PI / rollT, ph = w * rollTime;
  float A = fminf(rollAmp, rollLimit());
  rollCmd = A * s * sinf(ph);
  rollVel = A * (sd * sinf(ph) + s * w * cosf(ph));
  if (rollStopReq && rollU <= 0) { rollReset(); }
}
static float rollMeas() {   // 실제 롤 (다리): h 때 좌우 차이(qOff)를 뺀 (L - R)/2
  if (!(M[0].holding && M[1].holding)) return 0.0f;
  return 0.5f * ((legQ(0) - M[0].qOff) - (legQ(1) - M[1].qOff));
}
static float clampGoal(float g) { return clampf(g, prm[PRM_Q_MIN], prm[PRM_Q_MAX]); }
// 500 Hz: q 명령을 목표 쪽으로 이동 (v5.2: 속도 rate + 가속도 Q_ACC 제한 -> 출발/정지/방향 바뀔 때 꺾임 없음) + 시퀀스 진행
static float qVelCmd = 0;   // 다리 명령 속도 [deg/s, 부호 포함] -> MIT v_des, 마찰 FF
static void trajStep(float dt) {
  float acc = fmaxf(prm[PRM_Q_ACC], 1.0f);
  float vmax = clampf(qRate, 0.1f, prm[PRM_Q_RATE_MAX]);
  float d = qGoal - qCmd;
  if (fabsf(d) < 0.005f && fabsf(qVel) < acc * dt * 2) { qCmd = qGoal; qVel = 0; return; }
  float vt = (d > 0 ? 1 : -1) * fminf(vmax, sqrtf(2 * acc * fabsf(d)));   // 남은 거리에서 멈출 수 있는 속도
  qVel += clampf(vt - qVel, -acc * dt, acc * dt);
  float step = qVel * dt;
  if ((d > 0 && step >= d) || (d < 0 && step <= d)) { qCmd = qGoal; qVel = 0; }
  else qCmd += step;
}
// 사인 스쿼트: q(t) = from + (to-from) * (1 - cos(2 pi t/T)) / 2  -> 시작·끝·반전에서 속도 0, 속도는 미분값 그대로
static void sineStep(float dt) {
  sqTime += dt;
  float ph = sqTime / sqT;
  if (ph >= 1.0f) {                                  // 한 번 왕복 끝 (시작 높이)
    sqCycles++; sqTime -= sqT; ph = sqTime / sqT;
    int n = (int)(prm[PRM_SQ_N] + 0.5f);
    if (sqStopReq || (n > 0 && sqCycles >= n)) { seq = SEQ_NONE; qCmd = qGoal = sqFrom; qVel = 0; return; }
  }
  float w = 2 * PI * ph;
  qCmd = sqFrom + (sqTo - sqFrom) * 0.5f * (1 - cosf(w));
  qVel = (sqTo - sqFrom) * PI / sqT * sinf(w);
  qGoal = sqStopReq ? sqFrom : sqTo;                 // 상태줄 표시용
}
static void legStep(float dt) {
  qVelCmd = 0; legVel[0] = legVel[1] = 0;
  if (!(M[0].holding && M[1].holding) || fault) { seq = SEQ_NONE; qVel = 0; rollReset(); return; }
  if (seq == SEQ_SINE) sineStep(dt); else trajStep(dt);
  qVelCmd = qVel;
  rollStep(dt);
  legVel[0] = qVelCmd + rollVel; legVel[1] = qVelCmd - rollVel;
  legBases();
  if (seq == SEQ_STAND && qCmd == qGoal) {
    if (fabsf(qMeas - qGoal) < 3.0f) {
      if (!standOkMs) standOkMs = millis();
      if (millis() - standOkMs > 300) { seq = SEQ_NONE; if (prm[PRM_AUTO_BAL] > 0.5f && balMode != BM_BAL) balStartReq = true; }
    } else standOkMs = 0;
  }
  if (seq == SEQ_SWEEP && qCmd == qGoal) {
    sweepLegs++;
    int total = 2 * (int)(prm[PRM_SWEEP_N] + 0.5f);              // LO, HI 한 번씩 = 왕복 1번
    if (sweepLegs > total) { seq = SEQ_NONE; }                    // 원래 높이 도착 -> 끝
    else if (sweepLegs == total) { qGoal = clampGoal(sweepHome); }
    else qGoal = clampGoal((sweepLegs & 1) ? prm[PRM_SWEEP_HI] : prm[PRM_SWEEP_LO]);
  }
}
// v5.2 힙 피드포워드 (다리 기준 토크, + = 접히는 방향)
//   중력: G0 + G1*q  (11-24 스쿼트 로그: 올라갈 때와 내려갈 때 토크의 평균)  -> 바닥에서 몸을 받칠 때만 (밸런싱 중 / 일어서는 중), 1 s 동안 천천히 섞음
//   마찰: FRIC * tanh(명령 속도 / FRIC_V)  (올라갈 때와 내려갈 때 토크 차이의 절반 ~2.2 N*m) -> 움직이라고 할 때만
// v5.7: 다리별 (i = 0 왼쪽, 1 오른쪽)
static float gravLeg(int i, float q) { return i == 0 ? prm[PRM_HIP_G0] + prm[PRM_HIP_G1] * q : prm[PRM_HIP_G0_R] + prm[PRM_HIP_G1_R] * q; }
static float fricLeg(int i) { return i == 0 ? prm[PRM_HIP_FRIC] : prm[PRM_HIP_FRIC_R]; }
static void ffStep(float dt) {
  bool on = prm[PRM_HIP_FF] > 0.5f && M[0].holding && M[1].holding && !fault;
  bool loaded = on && (balMode == BM_BAL || seq == SEQ_STAND);
  float g0 = gBlend;
  gBlend = clampf(gBlend + (loaded ? dt : -dt), 0.0f, 1.0f);   // 1 s 에 걸쳐 켜고 끔
  float fv = fmaxf(prm[PRM_FRIC_V], 0.1f);
  float ki = prm[PRM_HIP_KI];
  for (int i = 0; i < 2; i++) {
    Motor& m = M[i];
    float g = gravLeg(i, legQ(i));
    // 적분이 이미 중력을 들고 있으면 그만큼 적분에서 빼서 두 번 더해지지 않게 (적분이 0 이면 FF 가 그대로 더해져서 처짐이 줄어듦)
    float dT = m.dir * g * (gBlend - g0);                       // 이번에 늘어난 FF (모터 기준)
    if (ki > 0 && m.holding && dT != 0) {
      float iT = ki * m.iacc;
      if (iT * dT > 0) { float take = fminf(fabsf(iT), fabsf(dT)); m.iacc -= (dT > 0 ? take : -take) / ki; }
    }
    float fr = on ? fricLeg(i) * tanhf(legVel[i] / fv) : 0.0f;   // v5.3: 다리별 속도 (롤이면 좌우 반대 방향)
    ffLeg[i] = on ? gBlend * g + fr : 0.0f;
  }
}

// ---------------- 밸런싱 (250 Hz) ----------------
static bool hipOk() { return !fault && M[0].holding && M[1].holding; }

static void balanceStep() {
  uint32_t nowUs = micros();
  float dt = (nowUs - balPrevUs) * 1e-6f; balPrevUs = nowUs;
  dt = clampf(dt, 0.001f, 0.012f);
  const float TPS_PER_MPS = 1.0f / (2.0f * PI * prm[PRM_R_WHEEL]);

  // 상태 추정
  float thBody = prm[PRM_IMU_SIGN] * bodyPitch() - prm[PRM_IMU_MOUNT] * DEGf;
  float wBody  = prm[PRM_IMU_SIGN] * bodyPitchRate();
  // v5: 무게중심 기울기 = 몸통 피치 - (지금 다리 각도에서 똑바로 설 때 피치, 실측 표) + trim(미세 보정)
  pBal  = tabPitch(qMeas);
  thCom = thBody - pBal * DEGf + trimDeg * DEGf;
  wCom  = wBody - tabSlope(qMeas) * qDot * DEGf;
  float vl = prm[PRM_DIR_L] * W[0].vel / TPS_PER_MPS, vr = prm[PRM_DIR_R] * W[1].vel / TPS_PER_MPS;
  vMeas = 0.5f * (vl + vr);
  xMeas = 0.5f * (prm[PRM_DIR_L] * W[0].pos + prm[PRM_DIR_R] * W[1].pos) / TPS_PER_MPS - x0;

  if (zeroTrimReq) { trimDeg -= thCom / DEGf; thCom = 0; zeroTrimReq = false; }

  // 바퀴 엔코더 요청 (다음 주기에 도착) + 전류는 좌우 번갈아 (각 125 Hz) + 전압 10 Hz
  odReqEnc(W[0]); odReqEnc(W[1]);
  static uint32_t nReq = 0; nReq++;
  int iqEvery = (int)(prm[PRM_IQ_EVERY] + 0.5f);                 // v5.4: 0 = 끔, N = N 주기마다 (좌우 번갈아)
  static uint32_t nIq = 0;
  if (iqEvery > 0 && nReq % iqEvery == 0) { odReqIq(W[nIq & 1]); nIq++; }
  if (nReq % 25 == 0) odReqVbus(W[0]);

  if (balMode != BM_BAL) return;

  // 안전
  bool odBad = !odAlive(W[0]) || !odAlive(W[1]) || (odHbOk(W[0]) && W[0].axisErr) || (odHbOk(W[1]) && W[1].axisErr) ||
               !odEncOk(W[0]) || !odEncOk(W[1]);
  // closed-loop 확인은 하트비트가 올 때만 가능 (안 오면 확인 생략 -> 넘어짐 감지가 대신 막음)
  bool notCl = (millis() - balStartMs > 400) &&
               ((odHbOk(W[0]) && W[0].axState != AX_CLOSED_LOOP) || (odHbOk(W[1]) && W[1].axState != AX_CLOSED_LOOP));
  if (!imuOk())                                 { balStop(ERR_IMU);  return; }
  if (fabsf(thCom) > prm[PRM_FALL_DEG] * DEGf)  { balStop(ERR_FALL); return; }
  if (!hipOk())                                 { balStop(ERR_HIP);  return; }
  if (odBad)                                    { balStop(ERR_ODRV); return; }
  if (notCl)                                    { balStop(ERR_ODRV_NO_CL); return; }

  // 두 겹 제어:  th_ref = -(KPV*(v-v_ref) + KIV*∫(v-v_ref)) ,  a = KTH*(th_com - th_ref) + KW*w_com ,  v_cmd += a*dt
  // (기본 게인은 LQR 과 같은 값: KPV = KV/KTH, KIV = KX/KTH)
  float vErr = vMeas - vRef;
  iV = clampf(iV + vErr * dt, -prm[PRM_I_MAX], prm[PRM_I_MAX]);
  float lim = prm[PRM_THREF_MAX] * DEGf;
  thRef = clampf(-(prm[PRM_KPV] * vErr + prm[PRM_KIV] * iV), -lim, lim);
  float a = prm[PRM_GAIN] * (prm[PRM_KTH] * (thCom - thRef) + prm[PRM_KW] * wCom);
  a = clampf(a, -prm[PRM_A_MAX], prm[PRM_A_MAX]);
  vCmd = clampf(vCmd + a * dt, -prm[PRM_V_MAX], prm[PRM_V_MAX]);
  float dv = yawRef * prm[PRM_TRACK] * 0.5f;
  float vw[2] = {vCmd - dv, vCmd + dv};                          // 바퀴별 속도 명령 [m/s, 전진 +]
  // v5.5 바퀴 토크 FF: 가속도 + 마찰 (명령 방향으로). 바퀴 기준 전진 + -> ODrive 부호는 DIR 곱하기
  float fw = fmaxf(prm[PRM_WFRIC_V], 0.002f);
  float wfr = clampf(prm[PRM_WFRIC], 0.0f, 1.0f), wacc = clampf(prm[PRM_WACC], 0.0f, 2.0f);
  aFilt += (a - aFilt) * dt / (0.01f + dt);                      // 가속도 FF 용 저역 필터 (~16 Hz, 자이로 노이즈가 바퀴 토크로 안 가게)
  for (int i = 0; i < 2; i++) {
    float dir = prm[i == 0 ? PRM_DIR_L : PRM_DIR_R];
    W[i].tff = clampf(wacc * aFilt + wfr * tanhf(vw[i] / fw), -WFF_MAX, WFF_MAX);
    odSetVel(W[i], dir * vw[i] * TPS_PER_MPS, dir * W[i].tff);
  }
}

static void balStart() {
  if (balMode == BM_BAL) return;
  uint8_t e = ERR_NONE;
  if (!imuOk()) e = ERR_IMU;
  else if (!hipOk()) e = ERR_HIP;
  else if (!odAlive(W[0]) || !odAlive(W[1]) || !odEncOk(W[0]) || !odEncOk(W[1])) e = ERR_ODRV_NOT_READY;
  else if (fabsf(thCom) > prm[PRM_START_DEG] * DEGf) e = ERR_TILT_START;
  if (e) { balMode = BM_STOP; balErr = e; return; }
  for (Wheel& w : W) { odClear(w); w.axisErr = 0; odVelMode(w); odSetVel(w, 0); odSetState(w, AX_CLOSED_LOOP); }
  const float TPS_PER_MPS = 1.0f / (2.0f * PI * prm[PRM_R_WHEEL]);
  x0 = 0.5f * (prm[PRM_DIR_L] * W[0].pos + prm[PRM_DIR_R] * W[1].pos) / TPS_PER_MPS;
  vCmd = 0; iV = 0; thRef = 0; vRef = 0; yawRef = 0; aFilt = 0;
  balStartMs = millis(); balMode = BM_BAL; balErr = ERR_NONE;
}

// ---------------- PC protocol ----------------
static uint8_t rxb[16]; static int rxn = 0;
static void handleCmd(char c, float a, float b) {
  uint32_t now = millis();
  switch (c) {
    case 'E': for (Motor& m : M) { sendSpecial(m, 0xFC); m.enabled = true; m.holding = false; m.tff = 0; m.iacc = 0; m.lastFbMs = now; }
              fault = false; seq = SEQ_NONE; rollReset(); break;
    case 'H': if (M[0].enabled && M[1].enabled) {                 // 지금 자세로 홀드: 공통 q 명령 = 지금 q, 좌우 차이는 qOff 로 유지
                updateLeg(); qCmd = qGoal = qMeas; seq = SEQ_NONE; qVel = 0; rollReset();
                for (int i = 0; i < 2; i++) { M[i].qOff = legQ(i) - qCmd; M[i].iacc = 0; M[i].holding = true; }
                legBases();
              } break;
    case 'N': tabN = 0; break;
    case 'Q': tabAdd(a, b); break;
    case 'G': if (M[0].holding && M[1].holding) { seq = SEQ_NONE; qGoal = clampGoal(a); qRate = b > 0 ? b : prm[PRM_STAND_RATE]; } break;
    case 'U': if (M[0].holding && M[1].holding && !fault) {
                seq = SEQ_STAND; standOkMs = 0; qGoal = clampGoal(prm[PRM_STAND_Q]); qRate = prm[PRM_STAND_RATE];
              } break;
    case 'S': if (a > 0.5f) {
                if (M[0].holding && M[1].holding && !fault && seq != SEQ_SINE) {
                  sqFrom = qCmd; sqTo = clampGoal(prm[PRM_SQ_TO]); sqT = fmaxf(prm[PRM_SQ_PERIOD], 2.0f);
                  float vpk = fabsf(sqTo - sqFrom) * PI / sqT;                       // 최고 속도가 Q_RATE_MAX 넘으면 주기를 늘림
                  if (vpk > prm[PRM_Q_RATE_MAX]) sqT = fabsf(sqTo - sqFrom) * PI / prm[PRM_Q_RATE_MAX];
                  sqTime = 0; sqCycles = 0; sqStopReq = false; qVel = 0;
                  if (fabsf(sqTo - sqFrom) > 0.5f) seq = SEQ_SINE;
                }
              } else if (seq == SEQ_SINE) sqStopReq = true;
              break;
    case 'L': if (a > 0.5f) {                                       // v5.3 롤 사인 왕복
                if (M[0].holding && M[1].holding && !fault && !rollOn) {
                  rollAmp = clampf(prm[PRM_ROLL_AMP], 0.0f, 8.0f); rollT = fmaxf(prm[PRM_ROLL_PERIOD], 1.5f);
                  float vmax = 0.8f * prm[PRM_Q_RATE_MAX];                  // 최고 속도 제한 (스쿼트와 같이 할 여유 20%)
                  if (rollAmp * 2 * PI / rollT > vmax) rollT = rollAmp * 2 * PI / vmax;
                  rollTime = 0; rollCycles = 0; rollU = 0; rollStopReq = false;
                  if (rollAmp > 0.2f) rollOn = true;
                }
              } else if (rollOn) rollStopReq = true;
              break;
    case 'Y': if (a > 0.5f) {
                if (balMode == BM_BAL && M[0].holding && M[1].holding) {
                  seq = SEQ_SWEEP; sweepHome = qCmd; sweepLegs = 0; qGoal = clampGoal(prm[PRM_SWEEP_LO]); qRate = prm[PRM_SWEEP_RATE];
                }
              } else if (seq == SEQ_SWEEP) { seq = SEQ_NONE; qGoal = qCmd; }
              break;
    case 'D': balStop(ERR_STOP_CMD); disableAll(); break;
    case 'K': holdKp = constrain(a, 0.0f, 150.0f); holdKd = constrain(b, 0.0f, KD_MAX); break;
    case 'T': M[0].tff = constrain(a, -TFF_MAX, TFF_MAX); M[1].tff = constrain(b, -TFF_MAX, TFF_MAX); break;
    case 'P': { int i = (int)(a + 0.5f); if (i >= 0 && i < PRM_COUNT && isfinite(b)) prm[i] = b; } break;
    case 'B': if (a > 0.5f) balStart(); else balStop(ERR_NONE); break;
    case 'V': vRef = clampf(a, -V_REF_LIM, V_REF_LIM); yawRef = clampf(b, -2.0f, 2.0f); break;   // v5.8: 0.5 -> V_REF_LIM
    case 'Z': zeroTrimReq = true; break;
    case 'R': if (isfinite(a)) trimDeg = clampf(a, -45.0f, 45.0f); break;
    case 'W': break;
  }
  lastHbMs = now;
}
static void readPc() {
  while (Serial.available()) {
    uint8_t ch = Serial.read();
    if (rxn == 0 && ch != 0x5A) continue;
    if (rxn == 1 && ch != 0xA5) { rxn = (ch == 0x5A); continue; }
    rxb[rxn++] = ch;
    if (rxn == 12) {
      uint8_t s = 0; for (int i = 2; i < 11; i++) s += rxb[i];
      if (s == rxb[11]) { float a, b; memcpy(&a, &rxb[3], 4); memcpy(&b, &rxb[7], 4); handleCmd((char)rxb[2], a, b); }
      rxn = 0;
    }
  }
}
struct __attribute__((packed)) StatePkt { uint32_t t; float f[48]; uint8_t flags, imuOk, balMode, balErr; };
static_assert(sizeof(StatePkt) == 200, "패킷 200 B (파이썬 RX_FMT <I48fBBBB 와 짝, v5.7)");
static void sendState() {
  StatePkt p;
  p.t = micros();
  p.f[0] = bodyRoll(); p.f[1] = bodyPitch(); p.f[2] = bodyYaw();
  p.f[3] = bodyRollRate(); p.f[4] = bodyPitchRate(); p.f[5] = gz;
  for (int i = 0; i < 2; i++) {
    const Motor& m = M[i];
    p.f[6 + i]  = m.holding ? relDeg(m) : 0.0f;
    p.f[8 + i]  = m.dir * m.vel * 57.29578f;
    p.f[10 + i] = m.dir * m.tau;
  }
  p.f[12] = diagLoopHz; p.f[13] = diagImuUsMax; p.f[14] = diagImuEvHz;
  p.f[15] = thCom; p.f[16] = wCom; p.f[17] = vMeas; p.f[18] = vCmd; p.f[19] = xMeas; p.f[20] = thRef; p.f[21] = trimDeg;
  p.f[22] = diagHbHz; p.f[23] = diagEncHz;                  // ODrive 하트비트/엔코더 수신 Hz (두 바퀴 합)
  p.f[24] = M[0].dir * M[0].pos * 57.29578f; p.f[25] = M[1].dir * M[1].pos * 57.29578f;   // 힙 절대각
  p.f[26] = prm[PRM_DIR_L] * W[0].iq; p.f[27] = prm[PRM_DIR_R] * W[1].iq;                 // 바퀴 전류 (전진 +)
  p.f[28] = vbus;
  p.f[29] = qMeas; p.f[30] = qCmd; p.f[31] = qGoal; p.f[32] = tabPitch(qMeas);
  p.f[33] = M[0].holding ? M[0].dir * prm[PRM_HIP_KI] * M[0].iacc : 0.0f;
  p.f[34] = M[1].holding ? M[1].dir * prm[PRM_HIP_KI] * M[1].iacc : 0.0f;
  p.f[35] = seq;
  p.f[36] = M[0].tmos > M[0].trotor ? M[0].tmos : M[0].trotor; p.f[37] = M[1].tmos > M[1].trotor ? M[1].tmos : M[1].trotor;
  p.f[38] = ffLeg[0]; p.f[39] = ffLeg[1]; p.f[40] = qVelCmd;
  p.f[41] = rollCmd; p.f[42] = rollMeas(); p.f[43] = rollOn ? (rollStopReq ? 2.0f : 1.0f) : 0.0f;
  p.f[44] = W[0].tff; p.f[45] = W[1].tff;                                                  // v5.5 바퀴 토크 FF
  p.f[46] = holdKp; p.f[47] = holdKd;                                                      // v5.7 지금 힙 KP, KD
  p.flags = (M[0].enabled ? 1 : 0) | (M[1].enabled ? 2 : 0) | ((M[0].holding && M[1].holding) ? 4 : 0) | (fault ? 8 : 0) |
            (odAlive(W[0]) ? 16 : 0) | (odAlive(W[1]) ? 32 : 0) |
            (W[0].axState == AX_CLOSED_LOOP ? 64 : 0) | (W[1].axState == AX_CLOSED_LOOP ? 128 : 0);
  p.imuOk = imuOk() ? 1 : 0; p.balMode = balMode; p.balErr = balErr;
  uint8_t s = 0; const uint8_t* q = (const uint8_t*)&p; for (unsigned i = 0; i < sizeof(p); i++) s += q[i];
  uint8_t hdr[2] = {0xA5, 0x5A};
  if (Serial.availableForWrite() < (int)(sizeof(p) + 3)) return;   // PC 가 안 읽으면 버림 (루프 멈춤 방지)
  Serial.write(hdr, 2); Serial.write(q, sizeof(p)); Serial.write(&s, 1);
}

// ---------------- 힙 안전 ----------------
static void safety() {
  uint32_t now = millis();
  for (Motor& m : M) {
    if (!m.enabled) continue;
    bool bad = (now - m.lastFbMs > FB_TIMEOUT_MS) || (m.state >= 8) || (fabsf(m.tau) > FAULT_TAU) ||
               (m.tmos > FAULT_TEMP_C) || (m.trotor > FAULT_TEMP_C) ||
               (m.holding && fabsf(relDeg(m)) > FAULT_ERR_DEG);
    if (bad) { if (balMode == BM_BAL) balStop(ERR_HIP); disableAll(); fault = true; return; }
  }
  if (now - lastHbMs > HB_TIMEOUT_MS) {                     // PC 끊김
    M[0].tff = M[1].tff = 0;
    if (balMode == BM_BAL) balStop(ERR_PC_LOST);
  }
}

void setup() {
  Serial.begin(115200);
  can1.begin(); can1.setBaudRate(1000000); can1.setMaxMB(16);
  can1.enableFIFO(); can1.enableFIFOInterrupt(); can1.onReceive(onRx);
  imuFound = imuInit();
  balPrevUs = micros();
}

void loop() {
  can1.events();
  readPc();
  static elapsedMicros t, tx;
  if (t < PERIOD_US) return;
  t = 0; cyc++;
  uint32_t t0 = micros();
  imuPoll();
  imuUs = micros() - t0;
  winCyc++; if (imuUs > winImuUsMax) winImuUsMax = imuUs;
  if (millis() - winT0 >= 1000) {
    float sec = (millis() - winT0) / 1000.0f;
    diagLoopHz = winCyc / sec; diagImuUsMax = winImuUsMax; diagImuEvHz = winEv / sec;
    uint32_t hb = W[0].nHb + W[1].nHb, en = W[0].nEnc + W[1].nEnc;
    diagHbHz = (hb - winHb0) / sec; diagEncHz = (en - winEnc0) / sec; winHb0 = hb; winEnc0 = en;
    winCyc = winImuUsMax = winEv = 0; winT0 = millis();
  }
  updateLeg();
  legStep(PERIOD_US * 1e-6f);
  ffStep(PERIOD_US * 1e-6f);
  int hipDiv = (int)clampf(prm[PRM_HIP_TX_DIV] + 0.5f, 1.0f, 4.0f);   // v5.4: 힙 MIT 송신 분주 (계산은 500 Hz 그대로)
  bool hipTx = ((cyc + 1) % hipDiv) == 0;                          // 밸런싱(짝수 주기)과 엇갈리게 -> 같은 2 ms 에 프레임이 몰리지 않음
  for (Motor& m : M) {
    if (!m.enabled) continue;
    if (m.holding) {
      // 힙 적분 (중력보상 자동): 모터 기준 오차를 쌓아서 토크로. 한계 HIP_I_TAU_MAX
      float ki = prm[PRM_HIP_KI];
      // v5.2: FF 켜져 있으면 움직이는 동안은 적분 멈춤 (반전 때 적분이 반대로 풀리느라 멈칫하던 것 방지)
      bool integ = !(prm[PRM_HIP_FF] > 0.5f && (fabsf(legVel[0]) > 0.05f || fabsf(legVel[1]) > 0.05f));
      if (ki > 0) { if (integ) m.iacc = clampf(m.iacc + (m.base - m.pos) * PERIOD_US * 1e-6f, -HIP_I_TAU_MAX / ki, HIP_I_TAU_MAX / ki); }
      else m.iacc = 0;
      if (!hipTx) continue;                                     // v5.4: 이번 주기는 송신 안 함 (적분은 계속)
      int i = (&m == &M[0]) ? 0 : 1;
      float vdes = m.dir * legVel[i] * DEGf;                    // 움직이는 중엔 목표 속도도 같이 (kd 가 움직임을 막지 않게). v5.3: 다리별
      sendMit(m, m.base, vdes, holdKp, holdKd, m.dir * (m.tff + ffLeg[i]) + ki * m.iacc);
    }
    else if (hipTx) sendMit(m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  }
  safety();
  if (balStartReq) { balStartReq = false; balStart(); }
  // IMU 를 못 찾았으면 1초마다 재시도. 초기화가 수십 ms 걸려서 루프가 멈추므로 힙/밸런싱이 꺼져 있을 때만
  static uint32_t imuRetryMs = 0; static int imuRetries = 0;   // (라이브러리가 begin 마다 메모리를 조금 잡아서 횟수 제한)
  if (!imuFound && imuRetries < 60 && !M[0].enabled && !M[1].enabled && balMode != BM_BAL && millis() - imuRetryMs > 1000) {
    imuRetryMs = millis(); imuRetries++; imuFound = imuInit();
  }
  if (cyc % BAL_EVERY == 0) balanceStep();
  if (tx >= TX_PERIOD_US) { tx = 0; sendState(); }
}
