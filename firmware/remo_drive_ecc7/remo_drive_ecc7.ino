// =============================================================
//  ReMO 구동모터 4개 + 편심모터(XL430) 4개 제어 코드
//  OpenCR + Cytron MDD10A x2 + JGB37-520 x4 + XL430-W250-T x4
//  (2026-12-03) 좌우 속도차 회전(스키드 스티어) 추가: a / d / aa / dd / m / v
//  (2026-12-03) 수평 유지 부호 수정 (경사를 더 키우던 문제) + cal(IMU 축·부호 자동 맞추기) 추가
//  (2026-12-03) ecc5: 배선 꼬임 방지 강화 (최대 170도, 모드4 확인, 배경 감시, 재부팅해도 회전수 유지, u 풀기)
//  (2026-12-04) +pi: 라즈베리파이(ReMO_UI) 통신 추가 — 기존 명령은 하나도 안 바뀜
//     lr 왼 오 (조용한 좌우 PWM) / hb (하트비트) / st (상태 한 줄) / id / host off
//     + 워치독 0.5초 + 시리얼 읽기 안 막히게 (readStringUntil 제거)
//     ※ 아래 [파이 통신] 주석 참고. 편심·자세·IMU 코드는 손 안 댐
//  (2026-12-08) ecc7: 자율주행(파이 연결) 중 수평 유지가 안 되던 문제 수정. 명령·st 형식은 그대로
//     ① ecc6 의 '설정 자동 저장'(z / cal / lz -> OpenCR 내부 메모리)이 파이 버전에서 빠져 있었음
//        -> 켤 때마다 IMU 축·부호·0점이 코드 기본값으로 돌아감. 실제와 다르면 수평 유지가
//           거꾸로(양의 되먹임) 돌아서 가만히 있어도 혼자 고꾸라짐
//        -> 다시 넣음. ecc6 와 저장 형식이 같아서 예전에 저장한 값이 남아 있으면 그대로 불러옴 (ee / ee clear)
//     ② 파이가 방향 보정으로 좌우 PWM 을 1만 달라도 '회전 중'으로 보고 수평 유지를 계속 멈췄음
//        -> 좌우 차이 LV_TURN_TH 이하 + 램프 남은 양 LV_RAMP_TH 이하면 계속 보정
//     ③ st 한 번에 편심 버스를 8번 읽어서 ~45ms 씩 멈췄음 -> 배경 감시가 읽어둔 값으로 답함 (버스 안 씀)
// -------------------------------------------------------------
//  모터 번호 (구동·편심 공통): 1 = FL(왼쪽 앞)  2 = FR(오른쪽 앞)
//                              3 = RL(왼쪽 뒤)  4 = RR(오른쪽 뒤)
//  편심모터 XL430 ID도 그대로 1~4 (FL=1, FR=2, RL=3, RR=4)
//
//  [배선]
//   구동: PWM  D5 / D6 / D9 / D10
//         DIR  D3 / D11 / D12 / D13   (D2 = FL 엔코더 A, 절대 쓰지 마)
//   편심: OpenCR의 Dynamixel TTL 포트(3핀)에 XL430 4개 데이지체인
//         ※ XL430 전원은 OpenCR 전원 입력(배터리)에서 나와.
//           USB만 꽂으면 XL430이 안 켜져서 "응답 없음" 떠!
//
//  시리얼 모니터: 115200 baud, 줄 끝: Newline
//   [구동]  (기존과 동일)
//    f        -> 전진 (DRIVE_SPEED)
//    b        -> 후진
//    s 또는 0 -> 정지
//    숫자     -> -255 ~ 255  (양수 = 전진, 음수 = 후진)
//   [회전]  스키드 스티어 = 좌우 바퀴 속도 차이로 회전 (조향 바퀴 없음)
//           ※ 같은 쪽 앞·뒤 바퀴는 항상 같은 속도! (FL = RL, FR = RR)
//    a        -> 좌회전 (피벗: 왼쪽 정지 + 오른쪽 전진)   회전 중심 = 왼쪽 바퀴 줄 가운데
//    d        -> 우회전 (피벗: 오른쪽 정지 + 왼쪽 전진)
//    aa       -> 제자리 좌회전 (스핀: 왼쪽 후진 + 오른쪽 전진)  회전 중심 = 차체 가운데
//    dd       -> 제자리 우회전
//    m 50 120 -> 왼쪽 50 / 오른쪽 120 직접 지정 (각각 -255~255)
//    v 100 30 -> 속도 100 + 회전 30 -> 왼쪽 70 / 오른쪽 130  (회전 + = 좌회전, - = 우회전)
//    ※ 회전도 s 또는 0 으로 정지
//   [편심]  각도 단위 = 도(deg), '홈(기준 위치)' 기준
//    e 30     -> 편심 4개 모두 +30도
//    e2 -15   -> 2번(FR)만 -15도
//    e 0      -> 모두 홈으로
//    p        -> 편심모터 현재 각도만 간단히
//    i        -> 편심모터 상세 정보 (토크/목표·현재 각도/이동/부하/온도/전압/에러)
//    r        -> 편심모터 재부팅 (과부하 등 에러로 토크 꺼졌을 때). 감긴 회전수는 유지됨
//    u        -> 편심 감김 확인 (홈에서 몇 도, 어느 방향으로 감겼는지 + 어떻게 풀지)
//    u go     -> 감긴 반대 방향으로 천천히 풀어서 홈(0도)으로 (바퀴 띄우고, 배선 눈으로 확인 후!)
//    off      -> 편심 토크 끄기 (힘 빠짐, 손으로 돌릴 수 있음)
//    on       -> 편심 토크 켜기 (지금 자리에서 버팀, 안 튐)
//    z        -> 지금 자세를 홈으로 저장 + 붙여넣기용 코드 출력
//   [자세]  pitch + = 앞이 숙여짐 / roll + = 왼쪽이 내려감  (단위 deg)
//    t 0 0    -> 기준 자세 (기본: 안 굽힌 상태 = 편심 0도, 차체 최고 높이)
//    t 5 0    -> 앞으로 5도 숙이기      t 0 -4 -> 오t 른쪽으로 4도 기울이기
//    h auto   -> (기본) 기울일 때 '높은 쪽만 내림' -> 차체는 항상 가능한 최고 높이
//    h 30     -> 기준 높이 고정(내려간 양, 0~59mm). 30 = 편심 90도, 위아래 ±30mm 여유
//    imu      -> IMU 값 계속 출력 켜기/끄기 (축·부호 확인용)
//    lz       -> 평평한 바닥에서 IMU 0점 잡기
//    cal      -> IMU 축·부호 자동 맞추기 (평지 + 바퀴 땅에 닿은 상태 + 정지, 약 13초)
//                편심으로 앞을 5도 숙여보고 / 왼쪽을 5도 내려보고 IMU가 어느 쪽으로 반응하는지 봄
//    lv on    -> IMU 수평 유지 켜기     lv off -> 끄기
//    ee       -> OpenCR 에 저장된 설정(z / cal / lz) 보기    ee clear -> 저장 지우기 (다음 부팅부터 코드 기본값)
//                ※ z / cal / lz 는 치는 순간 자동 저장되고, 켤 때 자동으로 불러옴 (붙여넣기 필요 없음)
//  ※ e / t 명령을 주면 수평 유지는 자동으로 꺼짐
//  ※ 경사 수평 주행 순서: (평지에서) lz -> cal (처음 한 번만, 자동 저장) -> lv on -> f
//  ※ 크게 가감속·회전할 땐 IMU가 가속도를 기울기로 착각해서, 그동안만 수평 보정을 잠깐 멈춤
//    (파이의 작은 방향 보정 정도는 멈추지 않음: LV_TURN_TH / LV_RAMP_TH)
//  ※ 처음엔 바퀴 띄우고, 편심은 e 15 같은 작은 각도부터!
//
//  [파이 통신]  라즈베리파이 ReMO_UI(remo_link.py)가 쓰는 명령. 응답은 머리말 붙은 한 줄
//    lr 120 -80 -> 왼쪽 120 / 오른쪽 -80 (m 과 같지만 출력 없음 = 초당 10번 와도 화면 안 넘침)
//    hb         -> 하트비트. lr / hb 를 한 번 받으면 '호스트 모드' -> 워치독 켜짐:
//                  0.5초 동안 아무 줄도 안 오면 구동 정지 (와이파이/파이 죽어도 계속 안 달림)
//    st         -> ST,ms,curL,curR,tgtL,tgtR,pitch,roll,cmdPitch,cmdRoll,lv,FL,FR,RL,RR,safe,online,err,host,yaw
//                  (편심 각도 deg = 배경 감시가 0.4초마다 읽어둔 값, 모르면 nan / safe·online·err = 비트마스크 FL=1 FR=2 RL=4 RR=8)
//                  ※ 수평 유지가 도는지 보려면: pitch 가 0에서 벗어났을 때 cmdPitch 가 따라 움직이면 정상
//    id         -> ID,ReMO,ecc5+pi   (파이가 연결 확인용)
//    host off   -> 워치독 끄기 (시리얼 모니터로 다시 손으로 쓸 때)
//   ※ 시리얼 모니터로 손으로 쓸 때는 예전과 똑같음 (hb 를 안 보내니 워치독도 안 걸림)
//   ※ cal / u go / r 처럼 몇 초 걸리는 명령 중엔 시리얼을 못 읽음 -> 끝나면 워치독이 한 번 정지시키고 정상 복귀
//
//  [ecc4 안전장치 — 편심 한 바퀴 돌아 배선 끊김 사고 대응]
//   1) 위치 읽기 실패 시 라이브러리가 0을 돌려줌 -> 예전엔 그 0을 목표로 넣고 토크 ON
//      -> 최대 거의 한 바퀴 회전. 이제 읽기 실패하면 토크를 안 켬.
//   2) 편심 각도 허용 창: ECC_MIN_DEG ~ ECC_MAX_DEG (홈 기준). 창 밖 목표는 잘라냄.
//   3) 토크 켜기 전(부팅 / on / r) 현재 위치가 창 밖이면 토크 안 켬 = 움직이지 않음.
//      -> 손으로 바퀴를 홈(아래) 쪽으로 돌려놓고 on.
//   4) 확장 위치제어(모드4)는 모터 자체 Min/Max 위치 제한이 안 먹음 -> 위 2·3이 유일한 안전망.
//   5) XL430 엔코더는 한 바퀴 안의 위치만 기억함. 전원 꺼진 상태에서 손으로 한 바퀴 돌리면
//      코드가 알 방법이 없음 -> 전원 켜기 전에 배선이 꼬여있지 않은지 눈으로 확인!
//
//  [ecc5 배선 꼬임 방지 — 편심이 한 방향으로 계속 돌지 않게]
//   6) 확장 위치제어는 '지금 값 -> 목표 값'을 직선으로 감 (최단거리로 질러가지 않음).
//      목표는 늘 홈 기준 창(-20 ~ 170도) 안 -> 170 갔다가 0으로 올 땐 반드시 왔던 길을 거꾸로 돌아옴.
//      창 밖(바퀴가 맨 위를 넘어가는 쪽)은 경로에 절대 안 들어감.
//   7) 부팅 때 모드4 설정을 '다시 읽어서' 확인. 4가 아니면 토크 안 켬
//      (모드3 위치제어는 0~4095 안에서만 움직여서 목표에 따라 반대쪽으로 크게 돌아감)
//   8) 최대 180 -> 170도. 180도(바퀴 맨 위)는 '앞으로 간 180'인지 '뒤로 간 180'인지 구별이 안 되는 점이고
//      무게에 밀려 넘어가기도 쉬움. 170도여도 내려가는 높이는 59.5mm (180도 60mm의 99%)
//   9) 배경 감시: 0.1초마다 1개씩(4개 = 0.4초) 위치·토크 확인
//      통신 끊김 / 과부하로 토크 꺼짐 / 밀려서 창 밖 -> 그 모터 잠금 + 수평 유지 끔
//  10) r(재부팅)을 해도 회전수 유지: 재부팅 전 위치를 읽어뒀다가 한 바퀴(4096) 단위로 이어붙임
//      (예전엔 재부팅하면 감긴 회전수가 지워져서 한 바퀴 감긴 걸 모를 수 있었음)
//  11) u / u go: 전원이 켜진 동안 모터가 센 회전수로 '얼마나, 어느 쪽으로 감겼나'를 보고 반대로 풀기
//      전원이 껐다 켜진 모터는 회전수를 믿을 수 없어서 자동으로 안 풂 (회전수 기준 없음)
// =============================================================

#include <Dynamixel2Arduino.h>
#include <IMU.h>          // OpenCR 내장 IMU (보드 패키지에 포함)
#include <EEPROM.h>       // z / cal / lz 결과 저장 (OpenCR 내부 플래시)

// ---------------- 구동모터 (기존 그대로) ----------------
const char* NAME[4]       = {"FL", "FR", "RL", "RR"};
const int   PIN_PWM[4]    = {5, 6, 9, 10};      // 아두이노 헤더 D5, D6, D9, D10
const int   PIN_DIR[4]    = {3, 11, 12, 13};    // #1 DIR1 = D3, #1 DIR2 = D11,
                                                // #2 DIR1 = D12, #2 DIR2 = D13
const int   MOTOR_SIGN[4] = {+1, -1, +1, -1};   // 실측: 4바퀴 다 반대로 돌아서 전체 부호 뒤집음 (2026-12-03)

const int DRIVE_SPEED = 100;          // f / b 명령 속도 (0~255)
const int TURN_SPEED  = 120;          // a / d / aa / dd 회전 속도 (0~255)
                                      // 회전할 땐 바퀴가 옆으로 미끄러져야 해서 직진보다 힘이 더 듦.
                                      // '웅-' 소리만 나고 안 돌면 150~200으로 올려
const int RAMP_STEP   = 5;            // 한 번에 바뀌는 PWM 양 (급출발 방지)
const unsigned long RAMP_MS = 10;     // RAMP_STEP을 적용하는 간격(ms)

// 왼쪽 = FL, RL  /  오른쪽 = FR, RR   (모터 번호 0~3 순서)
const bool IS_LEFT[4] = {true, false, true, false};

int   targetL = 0, targetR = 0;       // 목표 PWM (왼쪽 / 오른쪽)
float curL    = 0, curR    = 0;       // 지금 PWM (램프 중). float = 좌우가 같은 비율로 변하게
unsigned long lastRamp = 0;

// ---------------- 라즈베리파이 통신 ----------------
const char*         FW_VERSION = "ecc7+pi2";   // pi2: st 끝에 yaw 추가 (st 형식은 pi2 그대로)
const unsigned long WD_MS      = 500;   // 호스트 모드에서 이만큼 조용하면 구동 정지
bool                hostMode   = false;
unsigned long       lastHostMs = 0;

// ---------------- 편심모터 XL430 ----------------
#define DXL_SERIAL Serial3                // OpenCR 내장 Dynamixel 포트
const int      DXL_DIR_PIN  = 84;         // OpenCR 내부 방향 제어 핀 (헤더 핀 아님, 배선 X)
const uint32_t DXL_BAUD     = 57600;      // XL430 공장 기본값. Wizard에서 바꿨으면 여기도 바꿔
const float    DXL_PROTOCOL = 2.0;

const uint8_t ECC_ID[4]   = {1, 2, 3, 4};
const int     ECC_SIGN[4] = {+1, -1, +1, -1};  // + = 편심이 주행(전진) 방향으로 돌아감 (2026-12-03 실측 후 전체 반전)
                                               // e 15 줬을 때 바퀴가 뒤쪽으로 가면 그 칸 부호 수정
int32_t eccHome[4] = {1090, 76, 2049, 2055};   // 홈(바퀴가 아래) raw값(0~4095). z 결과를 여기 붙여넣기
                                               // 2026-12-03 캘리브레이션 값

// 허용 창 (홈 기준, deg). 자세제어는 0~180만 씀. 배선 여유를 실제로 재서 줄여도 됨
// (예전엔 -180~+180 = 총 360도 이동이 가능했음 -> e -180 후 e 180 이면 그대로 한 바퀴)
const float    ECC_MIN_DEG     = -20.0;   // 뒤쪽(-)으로 최대
const float    ECC_MAX_DEG     = 170.0;   // 앞쪽(+)으로 최대. 180(바퀴 맨 위 = 방향 구별 안 되는 점)은 안 감
const float    ECC_MARGIN_DEG  = 10.0;    // 토크 켤 때 현재 위치가 창 밖 이만큼까지는 봐줌 (손 위치 오차)
const uint32_t ECC_PROFILE_VEL = 50;      // 최대 속도  (단위 0.229rpm -> 50 ≈ 11rpm)
const uint32_t ECC_PROFILE_ACC = 20;      // 가속도     (단위 214.6 rev/min^2)

const float RAW_PER_DEG = 4096.0 / 360.0;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
bool eccOnline[4] = {false, false, false, false};
bool eccSafe[4]   = {false, false, false, false};   // 위치 확인 + 창 안 + 토크 ON 일 때만 true. false면 목표 안 보냄
bool eccTrusted[4] = {false, false, false, false};  // 모터가 센 회전수(멀티턴)를 믿을 수 있음 = 배선 꼬임 상태와 일치
                                                    // 부팅 때 창 안에서 시작했으면 true. 전원 재투입·통신 끊김이면 false
float   eccPosCache[4] = {NAN, NAN, NAN, NAN};      // 배경 감시가 읽어둔 편심 각도(deg). st 는 이걸 씀 (버스 안 막음)
uint8_t eccErrCache[4] = {0, 0, 0, 0};              // 마지막으로 본 하드웨어 에러
const uint32_t ECC_UNWIND_VEL = 20;       // u go 로 풀 때 속도 (≈4.6rpm, 평소의 절반 이하)
const unsigned long MON_MS = 100;         // 배경 감시: 이 간격마다 편심 1개씩 확인
unsigned long lastMon = 0;
int monIdx = 0;

// ---------------- 자세제어 (기구 치수) ----------------
const float ECC_E     = 30.0;    // 편심량 e (mm): 편심모터 축 ~ 바퀴 축
const float WHEELBASE = 280.0;   // 축간거리 L (mm)
const float TRACK     = 300.0;   // 윤거 W (mm)
//  모서리 내려간 높이 d = e(1 - cosθ)  ->  θ = acos(1 - d/e)
//  d_i = d0 + SX*(L/2)*tan(pitch) + SY*(W/2)*tan(roll)
//  최대 보정: pitch만 약 ±12도 / roll만 약 ±11도 (동시에 쓰면 나눠 씀)
const float ECC_D_MAX = ECC_E * (1.0f - cosf(ECC_MAX_DEG * 0.01745329f));   // 최대로 내려가는 양 (170도 -> 59.5mm)
const int POSE_SX[4] = {+1, +1, -1, -1};   // 앞바퀴 + / 뒷바퀴 -
const int POSE_SY[4] = {+1, -1, +1, -1};   // 왼쪽 +  / 오른쪽 -

bool  poseAutoH = true;   // true: 가장 낮게 가야 하는 바퀴를 0(안 굽힘)에 맞춤 = 최고 높이 유지
float poseD0    = 30.0;   // poseAutoH = false 일 때만 쓰는 고정 기준 높이 (mm). 30 = 편심 90도
float posePitch = 0.0;    // 지금 명령 중인 기울기 (deg)
float poseRoll  = 0.0;
float lastTheta[4] = {-999, -999, -999, -999};   // 마지막으로 보낸 편심 각도 (같은 값 반복 전송 방지)

// ---------------- IMU (OpenCR 내장) ----------------
cIMU IMU;
//  OpenCR 장착: USB 포트가 로봇 왼쪽(서쪽)을 봄 -> 보드가 90도 돌아가 있음
//  AXIS: 0 = rpy[0], 1 = rpy[1]   SIGN: 로봇 기준(아래 주석)에 맞추는 +1 / -1
//  [중요] 부호가 틀리면 수평 유지가 '양의 되먹임'이 돼서 경사를 오히려 더 키움
//   -> 2026-12-03 실측: 경사에서 앞뒤가 반대로 움직여서 pitch 부호를 +1 -> -1 로 뒤집음
//   -> 확실하게 하려면 cal 실행 후 출력되는 두 줄을 여기에 붙여넣기
int imuPitchAxis = 0, imuPitchSign = -1;   // 로봇 pitch (앞 숙임 +)
int imuRollAxis  = 1, imuRollSign  = +1;   // 로봇 roll  (왼쪽 내려감 +)
float imuOff[2] = {0.0, 0.0};              // lz 때의 raw rpy[0], rpy[1] (0점). raw로 저장해서 부호 바뀌어도 그대로 씀
bool  imuZeroed = false;

bool imuStream = false;
unsigned long lastImuPrint = 0;

// ---------------- 수평 유지 (IMU 폐루프) ----------------
bool  lvOn = false;
const unsigned long LV_MS = 50;      // 20Hz
const float LV_KI       = 1.5;       // 적분 게인: 기울기 1도당 초당 1.5도씩 보정
const float LV_DEADBAND = 0.5;       // 이 안쪽 오차는 무시 (모터 떨림 방지)
const unsigned long LV_SETTLE_MS = 400;   // 가감속·회전 끝나고 이만큼 기다린 뒤 보정 재개 (IMU 안정화)
unsigned long lastLv = 0;
unsigned long lvHoldUntil  = 0;
unsigned long lvLastSatMsg = 0;
//  '보정 잠깐 멈춤' 기준. 예전엔 좌우가 1만 달라도 멈춰서, 파이가 방향 보정(초당 10번)을 하는 동안 수평 유지가 아예 안 돌았음
const int     LV_TURN_TH   = 50;     // 좌우 PWM 차이가 이보다 크면 '진짜 회전'(피벗·제자리·큰 곡선) -> 멈춤
const float   LV_RAMP_TH   = 15.0;   // 램프로 아직 따라가는 양이 이보다 크면 '가감속 중' -> 멈춤
bool          lvBusy        = false;
unsigned long lvBusySince   = 0;
unsigned long lvLastHoldMsg = 0;

// ---------------- 설정 저장 (OpenCR 내부 플래시, ecc6 와 같은 형식) ----------------
//  z / cal / lz 를 치면 자동 저장 -> 켤 때 자동으로 불러옴. 저장값이 코드 기본값보다 우선
//  항목마다 따로 저장됨 (cal만 했으면 cal만)
//  ee clear 로 지우면 다음 부팅부터 다시 코드 기본값
struct Settings {
  uint32_t magic;                              // 우리 코드가 쓴 데이터인지 표시
  uint8_t  hasHome, hasAxes, hasZero, reserved;
  int32_t  home[4];                            // z  : 편심 홈 (0~4095)
  int8_t   pitchAxis, pitchSign, rollAxis, rollSign;   // cal: IMU 축·부호
  float    imuOff[2];                          // lz : IMU 0점 (raw rpy0, rpy1)
  uint32_t check;                              // 깨진 데이터 거르는 체크값 (맨 끝)
};
const uint32_t SETTINGS_MAGIC = 0x52654D31;    // "ReM1"
const int      SETTINGS_ADDR  = 0;
Settings saved;                                // 지금 저장된 내용의 RAM 복사본

uint32_t settingsCheck(const Settings &s) {    // FNV-1a 해시 (check 칸 빼고)
  const uint8_t *p = (const uint8_t *)&s;
  uint32_t h = 2166136261u;
  for (unsigned k = 0; k < sizeof(Settings) - sizeof(uint32_t); k++) { h ^= p[k]; h *= 16777619u; }
  return h;
}

// saved 를 플래시에 쓰고, 다시 읽어서 똑같은지 확인
bool settingsWrite() {
  saved.magic = SETTINGS_MAGIC;
  saved.check = settingsCheck(saved);
  EEPROM.put(SETTINGS_ADDR, saved);            // 바뀐 바이트만 씀 (플래시 수명 아낌)
  Settings back;
  EEPROM.get(SETTINGS_ADDR, back);
  bool ok = memcmp(&back, &saved, sizeof(Settings)) == 0;
  Serial.println(ok ? "  -> OpenCR에 자동 저장됨 (다음 부팅에도 유지)"
                    : "  -> 저장 실패! 아래 백업 줄을 코드에 붙여넣어");
  return ok;
}

// 부팅 때 한 번: 저장된 값이 멀쩡하면 불러와서 적용
void settingsLoad() {
  Settings s;
  EEPROM.get(SETTINGS_ADDR, s);
  if (s.magic != SETTINGS_MAGIC || s.check != settingsCheck(s)) {
    memset(&saved, 0, sizeof(Settings));
    Serial.println("저장된 설정 없음 -> 코드 기본값 사용 (평지에서 lz -> cal 한 번 하면 자동 저장됨)");
    return;
  }
  saved = s;
  Serial.print("저장된 설정 불러옴:");
  if (s.hasHome) {
    for (int i = 0; i < 4; i++) eccHome[i] = s.home[i];
    Serial.print(" [홈 z]");
  }
  bool axesOk = (s.pitchAxis == 0 || s.pitchAxis == 1) && (s.rollAxis == 0 || s.rollAxis == 1) &&
                s.pitchAxis != s.rollAxis && (s.pitchSign == 1 || s.pitchSign == -1) &&
                (s.rollSign == 1 || s.rollSign == -1);
  if (s.hasAxes && axesOk) {
    imuPitchAxis = s.pitchAxis;  imuPitchSign = s.pitchSign;
    imuRollAxis  = s.rollAxis;   imuRollSign  = s.rollSign;
    Serial.print(" [IMU 축·부호 cal]");
  }
  if (s.hasZero) {
    imuOff[0] = s.imuOff[0];  imuOff[1] = s.imuOff[1];
    imuZeroed = true;
    Serial.print(" [IMU 0점 lz]");
  }
  Serial.println("   (ee 로 확인 / ee clear 로 지우기)");
  if (!s.hasAxes) Serial.println("  ※ cal 저장 없음 -> IMU 부호는 코드 기본값. 수평 유지 켜면 혼자 기울어지면 평지에서 cal");
}

void saveHome() {
  for (int i = 0; i < 4; i++) saved.home[i] = ((eccHome[i] % 4096) + 4096) % 4096;   // 0~4095로 정리
  saved.hasHome = 1;
  settingsWrite();
}
void saveAxes() {
  saved.pitchAxis = imuPitchAxis;  saved.pitchSign = imuPitchSign;
  saved.rollAxis  = imuRollAxis;   saved.rollSign  = imuRollSign;
  saved.hasAxes = 1;
  settingsWrite();
}
void saveZero() {
  saved.imuOff[0] = imuOff[0];  saved.imuOff[1] = imuOff[1];
  saved.hasZero = 1;
  settingsWrite();
}

// ee : 저장된 내용 보기
void settingsShow() {
  Settings s;
  EEPROM.get(SETTINGS_ADDR, s);
  if (s.magic != SETTINGS_MAGIC || s.check != settingsCheck(s)) {
    Serial.println("저장된 설정 없음 (전부 코드 기본값 사용 중)");
    return;
  }
  Serial.print("홈(z)       : ");
  if (s.hasHome) { for (int i = 0; i < 4; i++) { Serial.print(NAME[i]); Serial.print(" "); Serial.print((int)s.home[i]); Serial.print("  "); } Serial.println(); }
  else Serial.println("저장 안 됨 (코드 기본값)");
  Serial.print("IMU 축(cal) : ");
  if (s.hasAxes) {
    Serial.print("pitch = rpy"); Serial.print((int)s.pitchAxis); Serial.print(s.pitchSign > 0 ? " x(+1)" : " x(-1)");
    Serial.print(" / roll = rpy"); Serial.print((int)s.rollAxis); Serial.println(s.rollSign > 0 ? " x(+1)" : " x(-1)");
  } else Serial.println("저장 안 됨 (코드 기본값)");
  Serial.print("IMU 0점(lz) : ");
  if (s.hasZero) { Serial.print("rpy0 "); Serial.print(s.imuOff[0], 2); Serial.print(" / rpy1 "); Serial.println(s.imuOff[1], 2); }
  else Serial.println("저장 안 됨 (lz 필요)");
}

// ee clear : 저장 지우기 (지금 돌아가는 값은 그대로, 다음 부팅부터 코드 기본값)
void settingsClear() {
  memset(&saved, 0, sizeof(Settings));
  EEPROM.put(SETTINGS_ADDR, saved);            // magic = 0 -> 다음 부팅 때 '저장 없음'
  Serial.println("저장된 설정 지움. 지금 값은 그대로 쓰고, 다음 부팅부터 코드 기본값 사용");
}

// =============================================================
//  구동모터
// =============================================================
void setMotor(int i, int cmd) {
  cmd = constrain(cmd, -255, 255);
  digitalWrite(PIN_DIR[i], cmd >= 0 ? HIGH : LOW);
  analogWrite(PIN_PWM[i], abs(cmd));
}

// 왼쪽 2개 / 오른쪽 2개에 각각 같은 값을 줌.
// 같은 쪽 앞·뒤를 따로 주면 안 되는 이유:
//  바퀴는 앞뒤로만 굴러서, 차체가 돌 때 같은 쪽 앞·뒤 바퀴의 '앞방향 속도'는 무조건 같음.
//  (밥캣 같은 스키드 스티어 로더는 아예 체인으로 묶여 있음 -> 여기선 코드로 묶은 것)
void driveLR(int left, int right) {
  for (int i = 0; i < 4; i++) {
    int cmd = IS_LEFT[i] ? left : right;
    setMotor(i, cmd * MOTOR_SIGN[i]);
  }
}

void drive(int speed) { driveLR(speed, speed); }

int roundToInt(float x) { return (int)(x >= 0 ? x + 0.5f : x - 0.5f); }

// 목표 속도 설정 (실제 모터는 loop()의 램프가 천천히 따라감)
void setTarget(int left, int right) {
  targetL = constrain(left,  -255, 255);
  targetR = constrain(right, -255, 255);
  Serial.print("target L = "); Serial.print(targetL);
  Serial.print("  R = ");      Serial.print(targetR);
  if (targetL == targetR) {
    if      (targetL == 0) Serial.println("  (정지)");
    else if (targetL > 0)  Serial.println("  (전진)");
    else                   Serial.println("  (후진)");
  }
  else if (targetL < targetR) Serial.println("  (좌회전)");
  else                        Serial.println("  (우회전)");
}

// 속도 + 회전량 -> 좌우 속도   (회전 + = 좌회전 / - = 우회전)
//  한쪽이 255를 넘으면 좌우를 같은 비율로 줄여서 '도는 정도'는 유지
void arcade(int speed, int turn) {
  long l = (long)speed - turn;
  long r = (long)speed + turn;
  long m = max(labs(l), labs(r));
  if (m > 255) { l = l * 255 / m; r = r * 255 / m; }
  setTarget((int)l, (int)r);
}

// =============================================================
//  편심모터
// =============================================================
float rawToDeg(int i, int32_t raw) {
  return ECC_SIGN[i] * (raw - eccHome[i]) / RAW_PER_DEG;
}

// 현재 위치 읽기 (확인 포함). 실패하면 false.
// ※ Dynamixel2Arduino는 읽기 실패 시 0을 돌려줌 -> 그걸 목표로 쓰면 크게 회전함. 절대 그냥 쓰지 말 것
bool eccReadPos(int i, int32_t &out) {
  for (int k = 0; k < 3; k++) {
    int32_t v = dxl.readControlTableItem(ControlTableItem::PRESENT_POSITION, ECC_ID[i]);
    if (dxl.getLastLibErrCode() == DXL_LIB_OK) { out = v; return true; }
    delay(5);
  }
  return false;
}

bool inWindow(float deg, float margin) {
  return deg >= ECC_MIN_DEG - margin && deg <= ECC_MAX_DEG + margin;
}

// 홈(deg) -> raw 목표값
int32_t degToGoal(int i, float deg) {
  float r = ECC_SIGN[i] * deg * RAW_PER_DEG;
  return eccHome[i] + (int32_t)(r >= 0 ? r + 0.5f : r - 0.5f);
}

// raw값을 -2048 ~ 2047 로 접기 (한 바퀴 = 4096)
int32_t wrap4096(int32_t v) {
  v %= 4096;
  if (v >= 2048) v -= 4096;
  if (v < -2048) v += 4096;
  return v;
}

// 전원 켜면(또는 재부팅하면) 현재 위치가 0~4095 안에서 다시 시작함.
// 홈을 4096 단위로 옮겨서 '현재 위치가 허용 창 안'이 되는 홈을 고름. 그런 홈이 없으면 false
bool eccAnchorHome(int i, int32_t now) {
  int32_t base = now + wrap4096(eccHome[i] - now);   // 가장 가까운 같은 각도
  for (int k = -1; k <= 1; k++) {
    int32_t h = base + k * 4096;
    float d = ECC_SIGN[i] * (now - h) / RAW_PER_DEG;
    if (inWindow(d, ECC_MARGIN_DEG)) { eccHome[i] = h; return true; }
  }
  eccHome[i] = base;
  return false;
}

// 지금 자리를 목표로 잡고 토크 ON. 현재 위치를 못 읽거나 창 밖이면 토크 안 켬 (= 안 움직임)
bool eccHoldHere(int i) {
  uint8_t id = ECC_ID[i];
  eccSafe[i] = false;
  int32_t now;
  if (!eccReadPos(i, now)) {
    Serial.print("ECC "); Serial.print(NAME[i]);
    Serial.println(" 위치 읽기 실패 -> 토크 안 켬 (배선/전원 확인 후 r)");
    return false;
  }
  float d = rawToDeg(i, now);
  if (!inWindow(d, ECC_MARGIN_DEG)) {
    Serial.print("ECC "); Serial.print(NAME[i]); Serial.print(" 현재 "); Serial.print(d, 1);
    Serial.print("도 = 허용 창("); Serial.print(ECC_MIN_DEG, 0); Serial.print("~"); Serial.print(ECC_MAX_DEG, 0);
    Serial.println(") 밖 -> 토크 안 켬");
    if (eccTrusted[i]) Serial.println("    -> u 로 감김 확인, u go 로 감긴 반대 방향으로 풀기");
    else               Serial.println("    -> 회전수 기준 없음: 배선 꼬임 없게 손으로 바퀴를 아래(홈)로 돌려놓고 r");
    return false;
  }
  if (!dxl.setGoalPosition(id, now)) {
    Serial.print("ECC "); Serial.print(NAME[i]); Serial.println(" 목표 쓰기 실패 -> 토크 안 켬");
    return false;
  }
  if (!dxl.torqueOn(id)) {
    Serial.print("ECC "); Serial.print(NAME[i]); Serial.println(" 토크 ON 실패");
    return false;
  }
  eccSafe[i] = true;
  lastTheta[i] = -999;
  return true;
}

// 모터 1개 초기 설정: 확장 위치제어 + 속도/가속 제한 + 홈 맞추기 + (안전하면) 제자리에서 토크 ON
//  keepTurns = true : 재부팅 전 위치(before)를 알고 있음 -> 회전수를 그대로 이어붙임 (r 명령)
//  keepTurns = false: 처음 켤 때 -> 현재 위치가 허용 창 안이라고 보고 홈을 맞춤
void eccSetupOne(int i, bool keepTurns, int32_t before) {
  uint8_t id = ECC_ID[i];
  eccSafe[i] = false;
  eccPosCache[i] = NAN;
  eccOnline[i] = dxl.ping(id);
  if (!eccOnline[i]) { eccTrusted[i] = false; return; }

  dxl.torqueOff(id);                                   // 설정 바꾸려면 토크 OFF 상태여야 함
  // 확장 위치제어(4): 0~4095 경계가 없어서 홈이 76처럼 끝에 붙어 있어도 양쪽으로 다 돌 수 있음
  // (EEPROM이라 이미 4면 다시 안 씀)
  if (dxl.readControlTableItem(ControlTableItem::OPERATING_MODE, id) != 4) {
    dxl.setOperatingMode(id, OP_EXTENDED_POSITION);
  }
  // 다시 읽어서 확인. 모드3(위치제어)이면 0~4095 안에서만 움직여서 목표에 따라 반대쪽으로 크게 돌아감
  if (dxl.readControlTableItem(ControlTableItem::OPERATING_MODE, id) != 4) {
    Serial.print("ECC "); Serial.print(NAME[i]);
    Serial.println(" 확장 위치제어(모드4) 설정 실패 -> 토크 안 켬 (다른 모드면 엉뚱한 방향으로 돌 수 있음)");
    return;
  }
  dxl.writeControlTableItem(ControlTableItem::PROFILE_ACCELERATION, id, ECC_PROFILE_ACC);
  dxl.writeControlTableItem(ControlTableItem::PROFILE_VELOCITY,     id, ECC_PROFILE_VEL);

  int32_t now;
  if (!eccReadPos(i, now)) {
    Serial.print("ECC "); Serial.print(NAME[i]);
    Serial.println(" 위치 읽기 실패 -> 토크 안 켬 (배선/전원 확인 후 r)");
    return;
  }
  if (keepTurns) {
    // 재부팅하면 위치값이 한 바퀴(0~4095) 안으로 리셋됨. 전후 차이는 4096의 배수 -> 그만큼 홈도 옮겨서 각도 유지
    long k = lroundf((float)(now - before) / 4096.0f);
    eccHome[i] += k * 4096;
    eccTrusted[i] = true;
  } else {
    eccTrusted[i] = eccAnchorHome(i, now);   // 창 밖이면 아래 eccHoldHere 가 토크를 안 켜고 경고함
  }
  eccPosCache[i] = rawToDeg(i, now);
  eccErrCache[i] = (uint8_t)dxl.readControlTableItem(ControlTableItem::HARDWARE_ERROR_STATUS, id);
  eccHoldHere(i);
}

void eccInit() {
#if defined(ARDUINO_OpenCR)
  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);   // OpenCR Dynamixel 포트 전원 ON
  delay(100);
#endif
  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(DXL_PROTOCOL);

  for (int i = 0; i < 4; i++) eccSetupOne(i, false, 0);
}

// ---- 상태 읽기 ----
int32_t eccRead(uint8_t item, int i) {
  return dxl.readControlTableItem(item, ECC_ID[i]);
}

// 하드웨어 에러 비트 -> 글자로
void printHwError(uint8_t err) {
  if (err == 0) { Serial.print("없음"); return; }
  if (err & 0x01) Serial.print("[전압이상] ");
  if (err & 0x04) Serial.print("[과열] ");
  if (err & 0x08) Serial.print("[엔코더] ");
  if (err & 0x10) Serial.print("[전기충격] ");
  if (err & 0x20) Serial.print("[과부하] ");
  Serial.print("-> 토크 꺼짐, r 로 재부팅");
}

// i : 편심모터 상세 정보
void infoEcc() {
  Serial.println("---------------- ECC info ----------------");
  for (int i = 0; i < 4; i++) {
    Serial.print(NAME[i]); Serial.print(" (ID "); Serial.print(ECC_ID[i]); Serial.print(") ");
    if (!eccOnline[i]) { Serial.println("응답 없음 X"); continue; }

    int32_t torque = eccRead(ControlTableItem::TORQUE_ENABLE, i);
    int32_t goal   = eccRead(ControlTableItem::GOAL_POSITION, i);
    int32_t pos    = 0;
    if (!eccReadPos(i, pos)) { Serial.println("위치 읽기 실패"); continue; }
    int32_t moving = eccRead(ControlTableItem::MOVING, i);
    int16_t load   = (int16_t)(uint16_t)eccRead(ControlTableItem::PRESENT_LOAD, i);   // 0.1% 단위, 부호 = 방향
    int32_t temp   = eccRead(ControlTableItem::PRESENT_TEMPERATURE, i);               // ℃
    int32_t volt   = eccRead(ControlTableItem::PRESENT_INPUT_VOLTAGE, i);             // 0.1V 단위
    uint8_t err    = (uint8_t)eccRead(ControlTableItem::HARDWARE_ERROR_STATUS, i);

    Serial.print("| 토크 "); Serial.print(torque ? "ON " : "OFF");
    Serial.print(" | 목표 "); Serial.print(rawToDeg(i, goal), 1);
    Serial.print("° 현재 "); Serial.print(rawToDeg(i, pos), 1);
    Serial.print("° (raw "); Serial.print(pos); Serial.print(", 홈 "); Serial.print(eccHome[i]);
    Serial.print(") | "); Serial.print(moving ? "이동중" : "정지");
    Serial.print(" | 부하 "); Serial.print(load / 10.0, 1);
    Serial.print("% | "); Serial.print(temp);
    Serial.print("℃ | "); Serial.print(volt / 10.0, 1);
    Serial.print("V | 에러 "); printHwError(err);
    Serial.print(eccSafe[i] ? " | 안전OK" : " | 잠금(on 필요)");
    Serial.print(eccTrusted[i] ? " | 회전수기준OK" : " | 회전수기준 없음");
    Serial.println();
  }
  Serial.println("------------------------------------------");
}

// r : 재부팅 (과부하 등 하드웨어 에러 풀기) 후 다시 설정
//  재부팅하면 모터가 센 회전수가 지워짐 -> 믿을 수 있는 모터는 재부팅 전 위치를 읽어뒀다가 이어붙임
void rebootEcc() {
  for (int i = 0; i < 4; i++) {
    Serial.print("ECC "); Serial.print(NAME[i]); Serial.print(" reboot ... ");
    int32_t before = 0;
    bool keep = eccOnline[i] && eccTrusted[i] && eccReadPos(i, before);
    dxl.reboot(ECC_ID[i]);
    delay(300);
    eccSetupOne(i, keep, before);
    Serial.print(!eccOnline[i] ? "응답 없음 X" : (eccSafe[i] ? "OK" : "응답은 OK, 안전 잠금 (위 메시지 확인)"));
    Serial.println(keep ? "  (회전수 유지)" : "");
  }
}

// 모터 하나 잠그기: 새 목표 안 보냄 + 수평 유지 끔 + 이유 출력
void eccLock(int i, const char* why) {
  eccSafe[i] = false;
  if (lvOn) { lvOn = false; Serial.println("수평 유지 OFF (편심 이상)"); }
  Serial.print("!! ECC "); Serial.print(NAME[i]); Serial.print(" : "); Serial.println(why);
}

// 배경 감시: MON_MS 마다 편심 1개씩 확인 (4개 한 바퀴 = 0.4초)
//  1) 통신 끊김 (편심 전원 빠짐?)            -> 잠금 + 회전수 기준 버림 (전원이 다시 들어오면 위치값이 리셋됨)
//  2) 토크가 혼자 꺼짐 + 하드웨어 에러        -> 잠금 (모터 전원은 살아 있어서 회전수는 유효)
//     토크가 혼자 꺼짐 + 에러 없음            -> 전원이 껐다 켜진 것으로 보고 회전수 기준 버림
//  3) 위치가 허용 창 밖 (무게에 밀려 넘어감)  -> 잠금 (모터는 창 안 목표로 '왔던 길'을 되돌아가려고 버팀)
void eccMonitorStep() {
  int i = monIdx;
  monIdx = (monIdx + 1) % 4;
  if (!eccOnline[i]) return;

  int32_t pos;
  if (!eccReadPos(i, pos)) {
    eccPosCache[i] = NAN;
    eccOnline[i]  = false;
    eccTrusted[i] = false;
    eccLock(i, "통신 끊김 (편심 전원/배선?) -> 회전수 기준 잃음. 배선 눈으로 확인 후 r");
    return;
  }
  eccPosCache[i] = rawToDeg(i, pos);    // st 용
  if (!eccSafe[i]) return;              // 일부러 토크 끈 상태(off 등)면 통신만 확인

  int32_t tq = eccRead(ControlTableItem::TORQUE_ENABLE, i);
  if (dxl.getLastLibErrCode() != DXL_LIB_OK) return;
  if (tq == 0) {
    uint8_t err = (uint8_t)eccRead(ControlTableItem::HARDWARE_ERROR_STATUS, i);
    eccErrCache[i] = err;
    if (err) {
      eccLock(i, "하드웨어 에러로 토크 꺼짐 -> r 로 재부팅 (회전수는 유지됨)");
      Serial.print("   "); printHwError(err); Serial.println();
    } else {
      eccTrusted[i] = false;
      eccLock(i, "토크가 혼자 꺼짐 = 편심 전원이 껐다 켜진 듯 -> 회전수 기준 잃음. 배선 확인 후 r");
    }
    return;
  }
  float d = rawToDeg(i, pos);
  if (!inWindow(d, ECC_MARGIN_DEG)) {
    eccLock(i, "허용 창 밖으로 밀려남 -> 잠금. u 로 감김 확인");
    Serial.print("   현재 "); Serial.print(d, 1); Serial.println("도");
  }
}

void waitImu(unsigned long ms);   // 아래(IMU 쪽)에 있음

// u / u go : 감김 확인 / 감긴 반대 방향으로 풀기
//  확장 위치제어에선 모터가 '지금 값 -> 목표 값'을 직선으로 감. 목표를 홈으로 주면
//  감긴 만큼 정확히 반대로 돌아옴 (전원이 켜진 동안 모터가 회전수를 계속 세고 있어서 가능)
void unwindEcc(bool go) {
  if (go && (targetL != 0 || targetR != 0 || curL != 0 || curR != 0)) {
    Serial.println("u go: 먼저 정지(s)하고 다시");
    return;
  }
  if (go) lvOn = false;
  bool any = false;
  for (int i = 0; i < 4; i++) {
    uint8_t id = ECC_ID[i];
    Serial.print("ECC "); Serial.print(NAME[i]); Serial.print(" : ");
    if (!eccOnline[i]) { Serial.println("응답 없음 (r 로 다시 연결)"); continue; }
    int32_t now;
    if (!eccReadPos(i, now)) { Serial.println("위치 읽기 실패"); continue; }
    float d = rawToDeg(i, now);
    Serial.print("홈에서 "); Serial.print(d, 0); Serial.print("도");
    if (inWindow(d, ECC_MARGIN_DEG)) { Serial.println(" -> 허용 범위 안 (풀 필요 없음)"); continue; }
    if (!eccTrusted[i]) {
      Serial.println(" -> 회전수 기준 없음(전원 재투입 등)이라 이 숫자를 못 믿음. 자동으로 안 풂 -> 배선 보고 손으로");
      continue;
    }
    Serial.print(d > 0 ? " (앞방향으로 감김) -> 뒷방향으로 " : " (뒷방향으로 감김) -> 앞방향으로 ");
    Serial.print(fabsf(d), 0); Serial.println("도 풀기");
    any = true;
    if (!go) continue;

    uint8_t err = (uint8_t)eccRead(ControlTableItem::HARDWARE_ERROR_STATUS, i);
    if (err) { Serial.println("   하드웨어 에러 있음 -> r 먼저 (회전수는 유지됨)"); continue; }
    dxl.writeControlTableItem(ControlTableItem::PROFILE_VELOCITY, id, ECC_UNWIND_VEL);
    if (!dxl.setGoalPosition(id, now) || !dxl.torqueOn(id)) {
      Serial.println("   토크 ON 실패");
      dxl.writeControlTableItem(ControlTableItem::PROFILE_VELOCITY, id, ECC_PROFILE_VEL);
      continue;
    }
    dxl.setGoalPosition(id, eccHome[i]);   // 지금 -> 홈 '직선' = 감긴 반대 방향
    float sec = fabsf(d) / (ECC_UNWIND_VEL * 0.229f * 6.0f) + 3.0f;   // 예상 시간 + 여유 (0.229rpm = 1.374도/s)
    unsigned long t0 = millis();
    bool ok = false;
    while (millis() - t0 < (unsigned long)(sec * 1000)) {
      waitImu(100);
      int32_t p;
      if (eccReadPos(i, p) && labs(p - eccHome[i]) < 23) { ok = true; break; }   // 2도 이내 도착
    }
    dxl.writeControlTableItem(ControlTableItem::PROFILE_VELOCITY, id, ECC_PROFILE_VEL);
    lastTheta[i] = -999;
    if (ok) { eccSafe[i] = true;  Serial.println("   풀기 완료 -> 홈(0도), 안전OK"); }
    else    { eccSafe[i] = false; Serial.println("   시간 안에 도착 못 함 -> 잠금. i 로 상태 확인"); }
  }
  if (!go && any) Serial.println("실제로 풀려면: 바퀴 띄우고, 배선이 위 방향대로 감겼는지 눈으로 확인한 뒤 u go");
}

void setEcc(int i, float deg) {
  Serial.print("ECC "); Serial.print(NAME[i]); Serial.print(" -> ");
  if (!eccOnline[i]) { Serial.println("응답 없음, 건너뜀"); return; }

  // 명령이 안 먹는 대표 원인 2개를 먼저 알려줌
  uint8_t err = (uint8_t)eccRead(ControlTableItem::HARDWARE_ERROR_STATUS, i);
  eccErrCache[i] = err;
  if (err) { Serial.print("하드웨어 에러 "); printHwError(err); Serial.println(); return; }
  if (!eccSafe[i]) { Serial.println("안전 잠금 상태 (토크 OFF / 위치 미확인) -> on 먼저"); return; }

  float want = deg;
  deg = constrain(deg, ECC_MIN_DEG, ECC_MAX_DEG);
  int32_t goal = degToGoal(i, deg);
  dxl.setGoalPosition(ECC_ID[i], goal);   // 확장 위치제어라 음수/4095 초과도 OK
  lastTheta[i] = deg;
  Serial.print(deg, 1); Serial.print(" deg (raw "); Serial.print(goal); Serial.print(")");
  Serial.println(want != deg ? "  <- 허용 창 밖이라 잘림" : "");
}

void eccTorque(bool on) {
  for (int i = 0; i < 4; i++) {
    if (!eccOnline[i]) continue;
    if (on) {
      // 토크 OFF 동안 손으로 돌린 양도 모터가 계속 세고 있음 (전원 켜져 있는 동안).
      // 그래서 한 바퀴 돌려놨으면 창 밖으로 나와서 여기서 거부됨 = 배선 꼬인 상태로 안 켬
      eccHoldHere(i);   // 실패 사유는 안에서 출력
    } else {
      eccSafe[i] = false;
      dxl.torqueOff(ECC_ID[i]);
    }
  }
  if (on) {
    Serial.print("ECC torque ON :");
    for (int i = 0; i < 4; i++) { Serial.print(" "); Serial.print(NAME[i]); Serial.print(eccSafe[i] ? "=OK" : "=X"); }
    Serial.println();
  } else {
    Serial.println("ECC torque OFF (손으로 돌릴 수 있음)");
  }
}

void printEcc() {
  for (int i = 0; i < 4; i++) {
    Serial.print("ECC "); Serial.print(NAME[i]);
    Serial.print(" (ID "); Serial.print(ECC_ID[i]); Serial.print(") : ");
    if (!eccOnline[i]) { Serial.println("응답 없음 X"); continue; }
    int32_t raw;
    if (!eccReadPos(i, raw)) { Serial.println("위치 읽기 실패"); continue; }
    Serial.print(rawToDeg(i, raw), 1);
    Serial.print(" deg  (raw "); Serial.print(raw); Serial.print(")");
    if (!inWindow(rawToDeg(i, raw), ECC_MARGIN_DEG)) Serial.print("  [창 밖! u 로 감김 확인]");
    Serial.println(eccSafe[i] ? "" : "  [잠금: on 필요]");
  }
}

void setHomeHere() {
  // ※ z 는 반드시 '배선이 안 꼬인 자세 + 바퀴가 아래' 에서! 이 자리가 허용 창의 기준(0도)이 됨
  for (int i = 0; i < 4; i++) {
    if (!eccOnline[i]) continue;
    int32_t now;
    if (eccReadPos(i, now)) { eccHome[i] = now; eccTrusted[i] = true; }   // 이 자리 = 꼬임 없음으로 선언
    else { Serial.print("ECC "); Serial.print(NAME[i]); Serial.println(" 위치 읽기 실패 -> 홈 안 바꿈"); }
  }
  Serial.println("홈 저장 완료");
  saveHome();
  Serial.println("  (백업용: 자동 저장이 안 될 때만 아래 줄을 코드에 붙여넣기)");
  Serial.print("int32_t eccHome[4] = {");
  for (int i = 0; i < 4; i++) {
    Serial.print(((eccHome[i] % 4096) + 4096) % 4096);   // 0~4095로 정리해서 출력
    Serial.print(i < 3 ? ", " : "};\n");
  }
}

// e 30 / e2 -15 형식 해석
void handleEcc(String s) {
  int sp = s.indexOf(' ');
  String cmd = (sp < 0) ? s : s.substring(0, sp);
  String arg = (sp < 0) ? String("") : s.substring(sp + 1);
  arg.trim();

  int target;   // -1 = 4개 전체
  if (cmd == "e") target = -1;
  else if (cmd.length() == 2 && cmd.charAt(1) >= '1' && cmd.charAt(1) <= '4') target = cmd.charAt(1) - '1';
  else { Serial.println("형식: e 30  (전체)  /  e2 -15  (2번만)"); return; }

  char c = arg.length() ? arg.charAt(0) : 0;
  if (!(isDigit(c) || c == '-' || c == '+' || c == '.')) {
    Serial.println("각도를 숫자로 줘. 예) e 30");
    return;
  }
  float deg = arg.toFloat();

  if (target < 0) { for (int i = 0; i < 4; i++) setEcc(i, deg); }
  else            { setEcc(target, deg); }
}

// =============================================================
//  자세제어
// =============================================================
// 체크/출력 없이 목표만 빠르게 전송 (수평 유지 루프용)
void eccGoalFast(int i, float deg) {
  if (!eccOnline[i] || !eccSafe[i]) return;      // 잠금 상태면 절대 안 보냄
  deg = constrain(deg, ECC_MIN_DEG, ECC_MAX_DEG);
  if (fabs(deg - lastTheta[i]) < 0.2) return;   // 거의 안 바뀌면 안 보냄 (버스 부하 줄이기)
  lastTheta[i] = deg;
  dxl.setGoalPosition(ECC_ID[i], degToGoal(i, deg));
}

// 기울기 -> 바퀴별 편심 각도. 한계(0 ~ 2e) 넘으면 true
bool poseToTheta(float pitchDeg, float rollDeg, float th[4]) {
  float tp = tan(pitchDeg * 0.01745329f);
  float tr = tan(rollDeg  * 0.01745329f);
  bool sat = false;
  float delta[4], dmin = 1e9;
  for (int i = 0; i < 4; i++) {
    delta[i] = POSE_SX[i] * (WHEELBASE / 2) * tp + POSE_SY[i] * (TRACK / 2) * tr;
    if (delta[i] < dmin) dmin = delta[i];
  }
  float base = poseAutoH ? -dmin : poseD0;   // auto: 제일 높이 있어야 할 바퀴가 딱 0도
  for (int i = 0; i < 4; i++) {
    float d = base + delta[i];
    if (d < 0)          { d = 0;          sat = true; }
    if (d > ECC_D_MAX)  { d = ECC_D_MAX;  sat = true; }   // 170도까지만 (180 사점 안 감)
    float c = constrain(1.0 - d / ECC_E, -1.0, 1.0);
    th[i] = acos(c) * 57.2957795f;      // 0 ~ 180도 (+ = 앞쪽으로 회전)
  }
  return sat;
}

// t 명령: 기울기 적용 + 결과 출력
void applyPose(float pitchDeg, float rollDeg) {
  float th[4];
  bool sat = poseToTheta(pitchDeg, rollDeg, th);
  posePitch = pitchDeg;
  poseRoll  = rollDeg;
  Serial.print("POSE pitch "); Serial.print(pitchDeg, 1);
  Serial.print(" roll "); Serial.print(rollDeg, 1);
  Serial.print(" h ");
  if (poseAutoH) Serial.print("auto -> "); else { Serial.print(poseD0, 0); Serial.print("mm -> "); }
  for (int i = 0; i < 4; i++) {
    lastTheta[i] = -999;               // 강제 전송
    eccGoalFast(i, th[i]);
    Serial.print(NAME[i]); Serial.print(" "); Serial.print(th[i], 1); Serial.print("  ");
  }
  Serial.println(sat ? "<- 한계 넘어서 잘림!" : "");
}

float robotPitch() { return imuPitchSign * (IMU.rpy[imuPitchAxis] - imuOff[imuPitchAxis]); }
float robotRoll()  { return imuRollSign  * (IMU.rpy[imuRollAxis]  - imuOff[imuRollAxis]);  }

// 수평 유지: 측정 기울기가 0이 되도록 명령 기울기를 천천히 적분
//  예) 오르막 = 앞이 들림 = 측정 pitch -  ->  명령 pitch 를 키움 -> 앞 편심을 굽혀 앞을 내리고 뒤는 폄
//  ※ 이게 '음의 되먹임'이 되려면 "명령 pitch + 를 주면 측정 pitch 도 +" 여야 함 = cal 이 확인하는 것
//    반대면 보정할수록 더 기울어짐 (예전 증상)
void levelStep() {
  // 크게 가감속·회전할 땐 가속도·진동이 기울기처럼 보임 -> 보정 멈추고, 끝난 뒤 LV_SETTLE_MS 기다렸다 재개
  //  ※ 예전 조건(좌우가 1만 달라도 멈춤)은 파이 자율주행의 방향 보정 때문에 거의 항상 '멈춤'이었음
  //    작은 방향 보정의 원심 가속도는 0.1도 수준이라 무시해도 됨
  int   turnAmt = abs(targetL - targetR);
  float rampAmt = fmaxf(fabsf(curL - targetL), fabsf(curR - targetR));
  bool  busy    = turnAmt > LV_TURN_TH || rampAmt > LV_RAMP_TH;
  if (busy) {
    if (!lvBusy) { lvBusy = true; lvBusySince = millis(); }
    lvHoldUntil = millis() + LV_SETTLE_MS;
    if (millis() - lvBusySince > 3000 && millis() - lvLastHoldMsg > 3000) {
      lvLastHoldMsg = millis();
      Serial.print("수평 유지 대기 중: 3초 넘게 회전/가감속 (좌우 차 "); Serial.print(turnAmt);
      Serial.println(") -> 경사 위에선 회전을 줄이거나 짧게");
    }
    return;
  }
  lvBusy = false;
  if ((long)(millis() - lvHoldUntil) < 0) return;

  float dt = LV_MS / 1000.0;
  float p = robotPitch(), r = robotRoll();
  float newP = posePitch, newR = poseRoll;
  if (fabs(p) > LV_DEADBAND) newP -= LV_KI * p * dt;
  if (fabs(r) > LV_DEADBAND) newR -= LV_KI * r * dt;

  // 한계 처리: 한 축이 한계에 닿아도 다른 축은 계속 보정 (예전엔 둘 다 멈춤)
  float th[4];
  if (poseToTheta(newP, newR, th)) {
    if      (newP != posePitch && !poseToTheta(newP, poseRoll, th)) newR = poseRoll;    // pitch만이라도
    else if (newR != poseRoll  && !poseToTheta(posePitch, newR, th)) newP = posePitch;  // roll만이라도
    else { newP = posePitch; newR = poseRoll; poseToTheta(newP, newR, th); }           // 둘 다 더 못 감
    if (millis() - lvLastSatMsg > 1000) {
      lvLastSatMsg = millis();
      Serial.print("수평 유지 한계! 남은 기울기 pitch "); Serial.print(p, 1);
      Serial.print(" roll "); Serial.print(r, 1);
      Serial.println("  (보정 범위 끝. 경사가 약 ±12도 넘음 / 계속 뜨면서 점점 더 기울면 IMU 부호 문제 -> cal)");
    }
  }
  posePitch = newP;
  poseRoll  = newR;
  for (int i = 0; i < 4; i++) eccGoalFast(i, th[i]);
}

// t 5 -3 / h 30 / lv on 등 해석
void handlePoseCmd(String s) {
  if (s == "lv on") {
    lvOn = true;
    Serial.println("수평 유지 ON (현재 명령 자세에서 시작)");
    if (!imuZeroed) Serial.println("  ※ lz 안 했음: 0점이 없어서 기울어진 걸 수평으로 착각할 수 있음. 평지에서 lz 먼저!");
    applyPose(posePitch, poseRoll);
    return;
  }
  if (s == "lv off") { lvOn = false; Serial.println("수평 유지 OFF (지금 자세 유지)"); return; }

  String arg = s.substring(2);
  arg.trim();
  if (s.charAt(0) == 't') {
    int sp = arg.indexOf(' ');
    float p = (sp < 0 ? arg : arg.substring(0, sp)).toFloat();
    float r = (sp < 0) ? 0.0 : arg.substring(sp + 1).toFloat();
    lvOn = false;
    applyPose(p, r);
  } else if (s.charAt(0) == 'h') {
    if (arg == "auto") poseAutoH = true;
    else { poseAutoH = false; poseD0 = constrain(arg.toFloat(), 0.0f, ECC_D_MAX); }
    applyPose(posePitch, poseRoll);
  }
}

// IMU를 계속 업데이트하면서 기다림 (그냥 delay 하면 IMU 필터가 멈춤)
void waitImu(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) IMU.update();
}

// rpy[0], rpy[1]을 ms 동안 평균 (한 번만 읽으면 값이 흔들림)
void readRpyAvg(float out[2], unsigned long ms) {
  double s0 = 0, s1 = 0;
  long n = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    IMU.update();
    s0 += IMU.rpy[0];
    s1 += IMU.rpy[1];
    n++;
    delay(1);
  }
  out[0] = s0 / n;
  out[1] = s1 / n;
}

void imuZero() {
  readRpyAvg(imuOff, 500);
  imuZeroed = true;
  Serial.print("IMU 0점 저장 (raw rpy0 "); Serial.print(imuOff[0], 2);
  Serial.print(" / rpy1 "); Serial.print(imuOff[1], 2);
  Serial.println(")  ※ 평평한 바닥에서 가만히 있을 때 해야 함");
  saveZero();
}

// cal : IMU 축·부호 자동 맞추기
//  편심으로 '명령 pitch +5도'를 줘보고 rpy0 / rpy1 중 어느 게 어느 방향으로 변하는지 봄 -> pitch 축·부호
//  roll 도 같은 방법. 수평 유지가 쓰는 관계("명령 + -> 측정 +")를 직접 재는 거라 제일 확실함
//  ※ 바퀴가 땅에 닿아 있어야 함! 띄워 놓으면 편심을 돌려도 차체가 안 기울어서 실패
void imuCalibrate() {
  if (targetL != 0 || targetR != 0 || curL != 0 || curR != 0) {
    Serial.println("cal: 먼저 정지(s)하고 다시");
    return;
  }
  for (int i = 0; i < 4; i++) {
    if (!eccOnline[i] || !eccSafe[i]) {
      Serial.println("cal: 편심모터 4개가 다 '안전OK'(토크 ON)여야 함 -> i 로 확인, 필요하면 on");
      return;
    }
  }
  lvOn = false;
  const float TEST = 5.0;
  float b1[2], tp[2], b2[2], tr[2];
  Serial.println("cal 시작: 평지 + 바퀴 땅에 닿은 상태로 건드리지 마 (약 13초)");
  Serial.println("  앞이 내려갔다 올라오고 -> 왼쪽이 내려갔다 올라오면 정상");
  applyPose(0, 0);     waitImu(2500); readRpyAvg(b1, 400);
  applyPose(TEST, 0);  waitImu(2500); readRpyAvg(tp, 400);
  applyPose(0, 0);     waitImu(2500); readRpyAvg(b2, 400);
  applyPose(0, TEST);  waitImu(2500); readRpyAvg(tr, 400);
  applyPose(0, 0);     waitImu(1500);

  float dP[2] = { tp[0] - b1[0], tp[1] - b1[1] };   // pitch +5 명령에 대한 IMU 반응
  float dR[2] = { tr[0] - b2[0], tr[1] - b2[1] };   // roll  +5 명령에 대한 IMU 반응
  Serial.print("pitch +5 명령 -> rpy0 "); Serial.print(dP[0], 2); Serial.print(" / rpy1 "); Serial.println(dP[1], 2);
  Serial.print("roll  +5 명령 -> rpy0 "); Serial.print(dR[0], 2); Serial.print(" / rpy1 "); Serial.println(dR[1], 2);

  int pa = fabsf(dP[0]) >= fabsf(dP[1]) ? 0 : 1;   // 더 크게 변한 축 = 그 방향 축
  int ra = fabsf(dR[0]) >= fabsf(dR[1]) ? 0 : 1;
  if (pa == ra || fabsf(dP[pa]) < 1.5f || fabsf(dR[ra]) < 1.5f) {
    Serial.println("cal 실패: 반응이 너무 작거나 두 축이 겹침 -> 바퀴가 땅에 닿았는지, 편심이 실제로 움직였는지 확인");
    return;
  }
  imuPitchAxis = pa;  imuPitchSign = dP[pa] > 0 ? +1 : -1;
  imuRollAxis  = ra;  imuRollSign  = dR[ra] > 0 ? +1 : -1;

  Serial.print("cal 완료: 실제로 기운 양 pitch "); Serial.print(fabsf(dP[pa]), 1);
  Serial.print("도 / roll "); Serial.print(fabsf(dR[ra]), 1); Serial.println("도 (명령 5도)");
  saveAxes();
  Serial.println("  (백업용: 자동 저장이 안 될 때만 아래 두 줄을 코드에 붙여넣기)");
  Serial.print("int imuPitchAxis = "); Serial.print(imuPitchAxis);
  Serial.print(", imuPitchSign = "); Serial.print(imuPitchSign > 0 ? "+1" : "-1"); Serial.println(";");
  Serial.print("int imuRollAxis  = "); Serial.print(imuRollAxis);
  Serial.print(", imuRollSign  = "); Serial.print(imuRollSign > 0 ? "+1" : "-1"); Serial.println(";");
  if (!imuZeroed) Serial.println("※ 아직 lz 안 했음 -> 평지에서 lz 한 다음 lv on");
}

void printImu() {
  Serial.print("IMU robot pitch "); Serial.print(robotPitch(), 1);
  Serial.print("  roll "); Serial.print(robotRoll(), 1);
  Serial.print("   | raw rpy0 "); Serial.print(IMU.rpy[0], 1);
  Serial.print(" rpy1 "); Serial.print(IMU.rpy[1], 1);
  Serial.print("   | cmd pitch "); Serial.print(posePitch, 1);
  Serial.print(" roll "); Serial.print(poseRoll, 1);
  Serial.println(lvOn ? (lvBusy ? "  [LV ON - 회전/가감속이라 잠깐 대기]" : "  [LV ON]") : "");
}

// =============================================================
//  시리얼 명령
// =============================================================
// m 50 120 (왼쪽 오른쪽) / v 100 30 (속도 회전) 해석
void handleLR(String s) {
  bool isV = (s.charAt(0) == 'v');
  String arg = s.substring(2);
  arg.trim();
  int sp = arg.indexOf(' ');
  if (sp < 0) {
    Serial.println(isV ? "형식: v 100 30  (속도 회전, 회전 + = 좌회전)"
                       : "형식: m 50 120  (왼쪽 오른쪽)");
    return;
  }
  int a = arg.substring(0, sp).toInt();
  int b = arg.substring(sp + 1).toInt();
  if (isV) arcade(a, b);
  else     setTarget(a, b);
}

// ---------------- 파이 통신 ----------------
// ST 한 줄. 필드 순서 바꾸면 파이 remo_link.py 의 Status.parse 도 같이 바꿀 것
void printStatus() {
  uint8_t safeMask = 0, onlineMask = 0, errMask = 0;
  Serial.print("ST,"); Serial.print(millis());
  Serial.print(","); Serial.print(roundToInt(curL)); Serial.print(","); Serial.print(roundToInt(curR));
  Serial.print(","); Serial.print(targetL);          Serial.print(","); Serial.print(targetR);
  Serial.print(","); Serial.print(robotPitch(), 2);  Serial.print(","); Serial.print(robotRoll(), 2);
  Serial.print(","); Serial.print(posePitch, 2);     Serial.print(","); Serial.print(poseRoll, 2);
  Serial.print(","); Serial.print(lvOn ? 1 : 0);
  for (int i = 0; i < 4; i++) {
    Serial.print(",");
    if (eccOnline[i]) onlineMask |= (1 << i);
    if (eccSafe[i])   safeMask   |= (1 << i);
    // 예전엔 여기서 버스를 8번 읽어서 st 한 번에 ~45ms 멈춤 -> 배경 감시가 읽어둔 값 사용
    if (eccOnline[i] && !isnan(eccPosCache[i])) Serial.print(eccPosCache[i], 1);
    else Serial.print("nan");
    if (eccOnline[i] && eccErrCache[i]) errMask |= (1 << i);
  }
  Serial.print(","); Serial.print(safeMask);
  Serial.print(","); Serial.print(onlineMask);
  Serial.print(","); Serial.print(errMask);
  Serial.print(","); Serial.print(hostMode ? 1 : 0);
  Serial.print(","); Serial.println(IMU.rpy[2], 2);   // 20번째: yaw raw (deg). 자율주행 방향 유지용 (부호는 파이 config 에서)
}

// lr 120 -80 : 왼쪽/오른쪽 PWM. setTarget 과 같지만 출력 없음 (파이가 초당 10번 보냄)
void handleLRQuiet(String s) {
  String arg = s.substring(3);
  arg.trim();
  int sp = arg.indexOf(' ');
  if (sp < 0) { Serial.println("ERR,형식: lr 왼쪽 오른쪽  (예: lr 100 -100)"); return; }
  String r = arg.substring(sp + 1); r.trim();
  targetL = constrain(arg.substring(0, sp).toInt(), -255, 255);
  targetR = constrain(r.toInt(), -255, 255);
}

// 한 줄 처리 (시리얼 모니터 / 라즈베리파이 공통)
void handleLine(String s) {
  s.trim();
  if (s.length() == 0) return;
  if (hostMode) lastHostMs = millis();   // 호스트 모드에선 어떤 줄이든 '살아있음' 신호

  // ---- 파이 통신 (먼저 처리: 아래 마지막 else 의 toInt() 로 빠지면 정지 명령이 돼버림) ----
  if (s == "hb")          { hostMode = true; lastHostMs = millis(); return; }
  if (s.startsWith("lr ")){ hostMode = true; lastHostMs = millis(); handleLRQuiet(s); return; }
  if (s == "st")          { printStatus(); return; }
  if (s == "id")          { Serial.print("ID,ReMO,"); Serial.println(FW_VERSION); return; }
  if (s == "host off")    { hostMode = false; Serial.println("OK,host off (워치독 끔)"); return; }

  if      (s == "f")   setTarget( DRIVE_SPEED,  DRIVE_SPEED);
  else if (s == "b")   setTarget(-DRIVE_SPEED, -DRIVE_SPEED);
  else if (s == "s")   setTarget(0, 0);
  // ---- 회전 (스키드 스티어) ----
  else if (s == "a")   setTarget(0, TURN_SPEED);             // 피벗 좌회전: 왼쪽 정지, 오른쪽(FR+RR) 전진
  else if (s == "d")   setTarget(TURN_SPEED, 0);             // 피벗 우회전: 오른쪽 정지, 왼쪽(FL+RL) 전진
  else if (s == "aa")  setTarget(-TURN_SPEED, TURN_SPEED);   // 제자리 좌회전
  else if (s == "dd")  setTarget(TURN_SPEED, -TURN_SPEED);   // 제자리 우회전
  else if (s.startsWith("m ") || s.startsWith("v ")) handleLR(s);
  else if (s == "ee")  { settingsShow();    return; }   // ※ 아래 'e' 편심 명령보다 먼저 확인해야 함
  else if (s == "ee clear") { settingsClear(); return; }
  else if (s == "p")   { printEcc();        return; }
  else if (s == "i")   { infoEcc();         return; }
  else if (s == "r")   { rebootEcc();       return; }
  else if (s == "u")   { unwindEcc(false);  return; }
  else if (s == "u go"){ unwindEcc(true);   return; }
  else if (s == "z")   { setHomeHere();     return; }
  else if (s == "on")  { eccTorque(true);   return; }
  else if (s == "off") { lvOn = false; eccTorque(false); return; }
  else if (s == "imu") { imuStream = !imuStream; return; }
  else if (s == "lz")  { imuZero();         return; }
  else if (s == "cal") { imuCalibrate();    return; }
  else if (s.startsWith("lv ") || s.startsWith("t ") || s.startsWith("h ")) { handlePoseCmd(s); return; }
  else if (s.charAt(0) == 'e') {
    if (lvOn) { lvOn = false; Serial.println("수평 유지 OFF (수동 편심 명령)"); }
    for (int i = 0; i < 4; i++) lastTheta[i] = -999;
    handleEcc(s);
    return;
  }
  else {
    int v = constrain(s.toInt(), -255, 255);   // 이상한 입력은 0(정지)
    setTarget(v, v);
  }
}

// 막히지 않는 줄 읽기
//  readStringUntil 은 줄이 덜 오면 최대 1초 멈춤 -> 그동안 램프·수평 유지·배경 감시가 멈춤
char   lineBuf[96];
size_t lineLen = 0;
void handleSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = 0;
      lineLen = 0;
      handleLine(String(lineBuf));
      continue;
    }
    if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
    else lineLen = 0;   // 너무 긴 줄은 버림
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 4; i++) {
    pinMode(PIN_PWM[i], OUTPUT);
    pinMode(PIN_DIR[i], OUTPUT);
  }
  drive(0);

  settingsLoad();   // 저장된 홈(z)·IMU 축(cal)·0점(lz) 먼저 불러옴 (편심 설정에 홈이 필요)
  IMU.begin();
  eccInit();

  Serial.print("ReMO ready "); Serial.println(FW_VERSION);
  Serial.println(" 구동: f / b / s / -255~255");
  Serial.println(" 파이: lr 왼 오 / hb / st / id / host off");
  Serial.println(" 회전: a / d (피벗) / aa / dd (제자리) / m 50 120 / v 100 30");
  Serial.println(" 편심: e 30 / e2 -15 / p / i / on / off / z / r / u / u go");
  Serial.println(" 자세: t 0 0 / t 5 -3 / h auto / h 30 / imu / lz / cal / lv on / lv off");
  Serial.println(" 저장: ee / ee clear  (z / cal / lz 는 자동 저장)");
  Serial.println(" 경사 수평 주행: (평지) lz -> cal (처음 한 번) -> lv on -> f");
  printEcc();
}

void loop() {
  handleSerial();
  IMU.update();

  // 수평 유지 (20Hz)
  if (lvOn && millis() - lastLv >= LV_MS) {
    lastLv = millis();
    levelStep();
  }

  // 편심 배경 감시 (0.1초마다 1개씩)
  if (millis() - lastMon >= MON_MS) {
    lastMon = millis();
    eccMonitorStep();
  }

  // IMU 값 출력 (5Hz)
  if (imuStream && millis() - lastImuPrint >= 200) {
    lastImuPrint = millis();
    printImu();
  }

  // 워치독: 파이 연결이 끊기면 구동 정지 (편심은 그 자리 유지)
  if (hostMode && millis() - lastHostMs > WD_MS) {
    if (targetL != 0 || targetR != 0) Serial.println("WD,STOP (파이 응답 끊김 -> 정지)");
    targetL = targetR = 0;
    lastHostMs = millis();   // 메시지 반복 방지
  }

  // 구동모터: 목표 속도까지 조금씩 올리고 내림 (전진 <-> 후진 전환 때도 0을 거쳐서 감)
  //  좌우 중 변화량이 큰 쪽이 RAMP_STEP씩, 작은 쪽은 비율대로 -> 둘이 '동시에' 목표 도착
  //  (따로따로 올리면 m 50 150 출발 때 처음엔 둘 다 50까지 직진하다가 나중에 꺾임)
  if (millis() - lastRamp >= RAMP_MS) {
    lastRamp = millis();
    float dL  = targetL - curL;
    float dR  = targetR - curR;
    float big = fmaxf(fabsf(dL), fabsf(dR));
    if (big <= RAMP_STEP) { curL = targetL; curR = targetR; }
    else { curL += dL * RAMP_STEP / big; curR += dR * RAMP_STEP / big; }
    driveLR(roundToInt(curL), roundToInt(curR));
  }
}