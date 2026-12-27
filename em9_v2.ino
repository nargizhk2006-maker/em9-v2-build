// EM9 v2 base - MODIFIED for DRV8871 (no nSLEEP, no VISEN) + GA12-N20 motor
// Seeed XIAO RP2350 (Earle Philhower Arduino-Pico core)
#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>
#include <hardware/gpio.h>
#include <hardware/watchdog.h>
#include <pico/time.h>
extern "C" {
#include "em9_controller.h"
#include "em9_board.h"
#include "em9_count_flag.h"
}
#include "em9_hw.h"
#include "em9_app_types.h"
#include "em9_cal.h"

struct Cartridge { const char *name; int pockets; double lo, hi; };
static const Cartridge CARTS[] = {
  {"10x4", 10, -8.25, 18.25},
  {"8x3.2", 10, -8.0, 18.0},
};
constexpr int N_CARTS = sizeof(CARTS) / sizeof(CARTS[0]);

struct NvRecord {
  uint32_t magic, version;
  int32_t cart, motor_sign, enc_sign;
  double cpr_disc, fwd_assign_deg, rev_assign_deg, stall_nm, back_emf_nms, visen_mv_per_a;
  int32_t calibrated, phase_valid;
  double stored_phase_deg;
  double entry_assign_deg;
  double scale_counts_per_g;
  double unit_mg[2];
  int32_t unit_n[2];
  uint32_t crc;
};
static NvRecord nv;
static_assert(sizeof(NvRecord) <= 256, "NvRecord must fit the EEPROM.begin(256) area");
constexpr uint32_t NV_MAGIC = 0x454D3943;

static uint32_t crc32(const uint8_t *p, size_t n) {
  uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; i++) { c ^= p[i]; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
  return ~c;
}
static void nvDefaults() {
  memset(&nv, 0, sizeof nv);
  nv.magic = NV_MAGIC; nv.version = 3; nv.cart = 0; nv.motor_sign = 1; nv.enc_sign = 1;
  nv.cpr_disc = hw::CPR_DISC_NOMINAL;
  nv.fwd_assign_deg = NAN; nv.rev_assign_deg = NAN; nv.entry_assign_deg = NAN;
  nv.stall_nm = hw::STALL_NM_NOMINAL; nv.back_emf_nms = hw::BACK_EMF_NOMINAL;
  nv.scale_counts_per_g = 0.0; nv.unit_mg[0] = 0.0; nv.unit_mg[1] = 0.0; nv.unit_n[0] = 0; nv.unit_n[1] = 0;
  nv.visen_mv_per_a = 0.0; nv.calibrated = 0; nv.phase_valid = 0; nv.stored_phase_deg = 0.0;
}
static bool nvSave() {
  nv.crc = crc32((const uint8_t *)&nv, offsetof(NvRecord, crc));
  EEPROM.put(0, nv);
  return EEPROM.commit();
}
static bool nvLoad() {
  EEPROM.get(0, nv);
  return nv.magic == NV_MAGIC && nv.version == 3 && nv.crc == crc32((const uint8_t *)&nv, offsetof(NvRecord, crc));
}

volatile Job job = JOB_NONE;
volatile bool jobDone = false, cancelReq = false;
volatile int target = 10;
volatile int32_t encRaw = 0;
volatile uint32_t vbatMv = 3700, visenMv = 0;
volatile bool overcurrent = false;
volatile int liveCount = 0, liveBState = 0, liveCState = 0, liveReason = 0, liveBReason = 0;
volatile unsigned liveMask = 0;
volatile int liveHall = 0;
volatile double liveEstDeg = 0.0, jobResult[8];
volatile bool logEnabled = false;
volatile uint32_t logDropped = 0;
volatile int stopReason = 0;
volatile uint32_t maxTickUs = 0, tickOverruns = 0;
volatile uint32_t hb = 0;
volatile int bootSeekReq = 0;
static em9b_t board;
static em9_flag_t rowFlag;
volatile int liveFlag = 0, liveRowA = 0, liveRowB = 0;

static volatile uint8_t encPrev = 0;
static void encISR() {
  static const int8_t T[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
  uint32_t g = gpio_get_all();
  uint8_t s = (uint8_t)((((g >> hw::ENC_A) & 1u) << 1) | ((g >> hw::ENC_B) & 1u));
  encRaw += T[(encPrev << 2) | s];
  encPrev = s;
}
static inline long encCount() { noInterrupts(); long v = encRaw; interrupts(); return v * nv.enc_sign; }

static void motorSleep() {
  analogWrite(hw::IN1, 0);
  analogWrite(hw::IN2, 0);
  if (!hw::USE_DRV8871) digitalWrite(hw::NSLEEP, LOW);
}
static void motorDuty(double d) {
  d *= nv.motor_sign;
  d = d > 1.0 ? 1.0 : (d < -1.0 ? -1.0 : d);
  int v = (int)lround(fabs(d) * hw::PWM_RANGE);
  if (!hw::USE_DRV8871) digitalWrite(hw::NSLEEP, HIGH);
  if (d >= 0) { analogWrite(hw::IN1, hw::PWM_RANGE); analogWrite(hw::IN2, hw::PWM_RANGE - v); }
  else        { analogWrite(hw::IN2, hw::PWM_RANGE); analogWrite(hw::IN1, hw::PWM_RANGE - v); }
}
static double batteryComp(double duty) {
  double v = vbatMv * 1e-3;
  if (v < 3.0) v = 3.0;
  return duty * hw::V_NOMINAL / v;
}

static unsigned readCurtain() {
  gpio_put(hw::LED_A, 1); busy_wait_us_32(hw::LED_SETTLE_US); uint32_t ga = gpio_get_all(); gpio_put(hw::LED_A, 0);
  gpio_put(hw::LED_B, 1); busy_wait_us_32(hw::LED_SETTLE_US); uint32_t gb = gpio_get_all(); gpio_put(hw::LED_B, 0);
  unsigned mask = 0;
  for (int k = 0; k < 7; k++) {
    uint32_t g = (k % 2 == 0) ? ga : gb;
    if ((g >> hw::RX[k]) & 1u) mask |= 1u << k;
  }
  return mask;
}
static bool curtainSelfTest(unsigned *darkMask, unsigned *litMask) {
  unsigned dark = 0x7F, lit = 0;
  for (int i = 0; i < 20; i++) {
    uint32_t g = gpio_get_all();
    unsigned d = 0; for (int k = 0; k < 7; k++) if ((g >> hw::RX[k]) & 1u) d |= 1u << k;
    dark &= d; lit |= readCurtain(); busy_wait_us_32(200);
  }
  *darkMask = dark; *litMask = lit;
  return dark == 0x7F && lit == 0;
}

static void coreConfig(em9_config_t *c) {
  em9_default_config(c);
  const Cartridge &k = CARTS[nv.cart];
  c->pocket_count = k.pockets; c->release_lo_deg = k.lo; c->release_hi_deg = k.hi;
  c->park_forward = 1; c->park_speed_rpm = 20.0;
  c->speed_fast_rpm = hw::SPEED_FAST_RPM; c->slow_last = hw::SLOW_LAST;
  c->breaker_empty_pockets = hw::BREAKER_EMPTY_POCKETS; c->breaker_reverse_deg = hw::BREAKER_REVERSE_DEG;
  c->breaker_timeout_s = hw::BREAKER_TIMEOUT_S; c->breaker_max = hw::BREAKER_MAX;
  c->recover_escalate_deg = hw::RECOVER_ESCALATE_DEG; c->recover_max_deg = hw::RECOVER_MAX_DEG; c->recover_same_deg = hw::RECOVER_SAME_DEG;
  c->motor_full_duty_torque_nm = nv.stall_nm; c->motor_back_emf_nms = nv.back_emf_nms;
}
static void boardConfig(em9b_config_t *b) {
  em9b_default_config(b);
  b->cpr_disc = nv.cpr_disc;
  b->boot_home = 1;
  b->seek_fwd_deg = bootSeekReq ? hw::SEEK_FWD_DEG : 0.0;
  b->sync_max_deg = hw::SYNC_MAX_DEG;
  if (!isnan(nv.fwd_assign_deg)) { b->has_fwd_assign = 1; b->hall_fwd_assign_deg = nv.fwd_assign_deg; }
  if (!isnan(nv.rev_assign_deg)) { b->has_rev_assign = 1; b->hall_rev_assign_deg = nv.rev_assign_deg; }
  if (!isnan(nv.entry_assign_deg)) { b->has_entry_assign = 1; b->hall_entry_assign_deg = nv.entry_assign_deg; }
}

struct __attribute__((packed)) LogFrame { uint8_t sync; uint32_t tick; int32_t q; uint8_t hall, mask, bstate, cstate, count; double duty; };
static void logTick(uint32_t tick, long q, int hall, unsigned mask, double duty) {
  if (!logEnabled) return;
  LogFrame f{0xA5, tick, (int32_t)q, (uint8_t)hall, (uint8_t)mask, (uint8_t)board.state, (uint8_t)board.core.state, (uint8_t)board.core.count, duty};
  if (Serial.availableForWrite() >= (int)sizeof f) Serial.write((const uint8_t *)&f, sizeof f); else logDropped++;
}
struct __attribute__((packed)) FlagFrame { uint8_t sync, flagged; int32_t row_a, row_b, count; double rearm_s; };
static void logFlag() {
  if (!logEnabled) return;
  FlagFrame f{0x5B, (uint8_t)liveFlag, (int32_t)liveRowA, (int32_t)liveRowB, (int32_t)board.core.count, rowFlag.a.rearm_s};
  if (Serial.availableForWrite() >= (int)sizeof f) Serial.write((const uint8_t *)&f, sizeof f); else logDropped++;
}

void setup1() {}
static double q_now_est() { return fmod((double)encCount() * board.k + board.offset, 6.283185307179586) * (180.0 / 3.141592653589793); }

static void runDispense() {
  em9_config_t cc; coreConfig(&cc);
  em9b_config_t bc; boardConfig(&bc);
  if (em9b_init(&board, &cc, &bc, target) != 0) { stopReason = 4; return; }
  em9_flag_init(&rowFlag, EM9_FLAG_ROW_A_BITS, EM9_FLAG_ROW_B_BITS, cc.beam_on_s, EM9_FLAG_REARM_S);
  liveFlag = 0; liveRowA = 0; liveRowB = 0;
  uint64_t next = time_us_64();
  uint32_t tick = 0;
  maxTickUs = 0; tickOverruns = 0;
  double blockedSince = -1.0, doneAt = -1.0;
  uint32_t ocSince = 0;
  for (;;) {
    while (time_us_64() < next) {}
    uint64_t tickStart = time_us_64();
    next += hw::TICK_US;
    double t = tick * (hw::TICK_US * 1e-6);
    unsigned mask = readCurtain();
    long q = encCount();
    int hall = gpio_get(hw::HALL) ? 0 : 1;
    double duty = em9b_step(&board, t, q, hall, mask);
    em9_flag_step(&rowFlag, t, mask, board.state == EM9B_CORE);
    if (cancelReq) { stopReason = 1; break; }
    if (mask) { if (blockedSince < 0) blockedSince = t; else if (t - blockedSince > hw::CURTAIN_STUCK_S) { stopReason = 2; break; } }
    else blockedSince = -1.0;
    if (overcurrent) { if (!ocSince) ocSince = millis(); else if (millis() - ocSince > hw::OVERCURRENT_MS) { stopReason = 3; break; } }
    else ocSince = 0;
    if (board.state == EM9B_FAULT || board.core.state == EM9_FAULT) {
      if (doneAt < 0) doneAt = t;
      if (t - doneAt > 0.5) { stopReason = 4; break; }
    }
    if (board.core.state == EM9_DONE) {
      if (doneAt < 0) doneAt = t;
      if (t - doneAt >= hw::TAIL_S) break;
    }
    motorDuty(batteryComp(duty));
    logTick(tick, q, hall, mask, duty);
    liveCount = board.core.count; liveBState = board.state; liveCState = board.core.state; liveMask = mask; liveHall = hall;
    liveEstDeg = fmod((double)q * board.k + board.offset, 6.283185307179586) * (180.0 / 3.141592653589793);
    tick++; hb++;
    uint64_t now = time_us_64();
    uint32_t used = (uint32_t)(now - tickStart);
    if (used > maxTickUs) maxTickUs = used;
    if (now > next) { tickOverruns++; if (tickOverruns > 40) { stopReason = 5; break; } }
  }
  motorSleep();
  liveCount = board.core.count; liveBState = board.state; liveCState = board.core.state;
  liveReason = board.core.reason; liveBReason = board.reason;
  liveRowA = rowFlag.a.count; liveRowB = rowFlag.b.count; liveFlag = em9_flag_raised(&rowFlag, board.core.count);
  logFlag();
  jobResult[0] = (double)q_now_est();
}

static double speedOver(double seconds, double duty) {
  long q0 = 0; uint32_t t0 = millis(), half = (uint32_t)(seconds * 500);
  while (millis() - t0 < (uint32_t)(seconds * 1000)) {
    if (cancelReq) break;
    motorDuty(batteryComp(duty));
    if (millis() - t0 == half && q0 == 0) q0 = encCount();
    hb++;
  }
  long q1 = encCount();
  motorSleep();
  return (double)(q1 - q0) * 6.283185307179586 / nv.cpr_disc / (seconds * 0.5);
}

static void runJob(Job j) {
  stopReason = 0;
  switch (j) {
    case JOB_DISPENSE: runDispense(); break;
    case JOB_JOG: { long a = encCount(); speedOver(0.6, jobResult[1]); jobResult[0] = (double)(encCount() - a); break; }
    case JOB_TORQUE: {
      uint32_t t0 = millis();
      while (millis() - t0 < 3000 && !cancelReq) { motorDuty(batteryComp(jobResult[1] / nv.stall_nm)); hb++; }
      motorSleep(); break; }
    case JOB_SPEED: jobResult[0] = speedOver(3.0, 0.6); break;
    case JOB_PIN: {
      double d = 0.005 / nv.stall_nm;
      uint32_t t0 = millis(); while (millis() - t0 < 600) { motorDuty(batteryComp(d)); hb++; }
      jobResult[0] = (double)encCount();
      t0 = millis(); while (millis() - t0 < 600) { motorDuty(batteryComp(-d)); hb++; }
      jobResult[1] = (double)encCount();
      motorSleep(); break; }
    case JOB_SWEEP: {
      static long fx[16], rx[16], fe[16]; int nf = 0, nr = 0, ne = 0; int prev = gpio_get(hw::HALL) ? 0 : 1;
      long start = encCount();
      long skip = (long)(nv.cpr_disc * 8.0 / 360.0);
      double d = 0.35;
      while (encCount() - start < (long)(1.25 * nv.cpr_disc) && !cancelReq) {
        motorDuty(batteryComp(d)); int h = gpio_get(hw::HALL) ? 0 : 1;
        bool settled = encCount() - start > skip;
        if (settled && !prev && h && ne < 16) fe[ne++] = encCount();
        if (settled && prev && !h && nf < 16) fx[nf++] = encCount(); prev = h; hb++; }
      motorSleep(); { uint32_t tw = millis(); while (millis() - tw < 300) hb++; }
      start = encCount();
      while (start - encCount() < (long)(1.25 * nv.cpr_disc) && !cancelReq) {
        motorDuty(batteryComp(-d)); int h = gpio_get(hw::HALL) ? 0 : 1;
        if (start - encCount() > skip && prev && !h && nr < 16) rx[nr++] = encCount(); prev = h; hb++; }
      motorSleep();
      jobResult[4] = nf; jobResult[5] = nr;
      if (nf >= 11) jobResult[2] = (double)(fx[10] - fx[0]);
      jobResult[0] = (double)fx[0]; jobResult[1] = (double)rx[0];
      double spread = 0; for (int i = 1; i < nf && i < 11; i++) { double s = (double)(fx[i] - fx[i - 1]) - nv.cpr_disc / 10; spread = fmax(spread, fabs(s)); }
      jobResult[3] = spread;
      { double pitch = nv.cpr_disc / 10.0, wsum = 0; int wn = 0;
        for (int i = 0; i < nf; i++) for (int j = 0; j < ne; j++) { double d2 = (double)(fx[i] - fe[j]); if (d2 > 0 && d2 < pitch * 0.9) { wsum += d2; wn++; } }
        jobResult[6] = wn ? wsum / wn : 0.0;
        double diff = (nr && ne) ? fmod((double)(rx[0] - fe[0]), pitch) : 0.0;
        if (diff > pitch / 2) diff -= pitch;
        if (diff <= -pitch / 2) diff += pitch;
        jobResult[7] = diff; }
      break; }
    case JOB_REPARK: {
      em9_config_t cc; coreConfig(&cc);
      em9b_config_t bc; boardConfig(&bc);
      bc.seek_fwd_deg = 0.0; bc.settle_s = 0.10;
      if (em9b_init(&board, &cc, &bc, 1) != 0) { stopReason = 4; break; }
      uint64_t next = time_us_64(); uint32_t tick = 0;
      while (!cancelReq && tick < 12000) {
        while (time_us_64() < next) {}
        next += hw::TICK_US;
        unsigned mask = readCurtain();
        double duty = em9b_step(&board, tick * (hw::TICK_US * 1e-6), encCount(), gpio_get(hw::HALL) ? 0 : 1, mask);
        if (board.state == EM9B_CORE || board.state == EM9B_FAULT) break;
        motorDuty(batteryComp(duty));
        tick++; hb++;
      }
      motorSleep();
      liveBState = board.state; liveBReason = board.reason;
      break; }
    case JOB_COUNT: {
      em9_config_t cc; coreConfig(&cc);
      uint64_t next = time_us_64(); double t = 0, since = -1, clear = 0; bool armed = true; int n = 0;
      while (!cancelReq) {
        while (time_us_64() < next) {}
        next += hw::TICK_US; t += hw::TICK_US * 1e-6;
        unsigned m = readCurtain();
        if (m) { if (since < 0) since = t; if (armed && t - since >= cc.beam_on_s) { n++; armed = false; } clear = -1; }
        else { since = -1; if (clear < 0) clear = t; if (!armed && t - clear >= cc.beam_rearm_s) armed = true; }
        liveCount = n; liveMask = m; hb++;
      }
      break; }
    default: break;
  }
}

void loop1() {
  if (job == JOB_NONE || jobDone) { motorSleep(); hb++; return; }
  runJob(job);
  jobDone = true;
}

static uint8_t fb[512];
static const uint8_t FONT[][5] = {
  {0,0,0,0,0},{0,0,95,0,0},{0,7,0,7,0},{20,127,20,127,20},{36,42,127,42,18},{35,19,8,100,98},{54,73,85,34,80},{0,5,3,0,0},
  {0,28,34,65,0},{0,65,34,28,0},{20,8,62,8,20},{8,8,62,8,8},{0,80,48,0,0},{8,8,8,8,8},{0,96,96,0,0},{32,16,8,4,2},
  {62,81,73,69,62},{0,66,127,64,0},{66,97,81,73,70},{33,65,69,75,49},{24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},{1,113,9,5,3},
  {54,73,73,73,54},{6,73,73,41,30},{0,54,54,0,0},{0,86,54,0,0},{8,20,34,65,0},{20,20,20,20,20},{0,65,34,20,8},{2,1,81,9,6},
  {50,73,121,65,62},{126,17,17,17,126},{127,73,73,73,54},{62,65,65,65,34},{127,65,65,34,28},{127,73,73,73,65},{127,9,9,9,1},{62,65,73,73,122},
  {127,8,8,8,127},{0,65,127,65,0},{32,64,65,63,1},{127,8,20,34,65},{127,64,64,64,64},{127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},
  {127,9,9,9,6},{62,65,81,33,94},{127,9,25,41,70},{70,73,73,73,49},{1,1,127,1,1},{63,64,64,64,63},{31,32,64,32,31},{63,64,56,64,63},
  {99,20,8,20,99},{7,8,112,8,7},{97,81,73,69,67}};
static bool oledCmd(uint8_t c) { Wire1.beginTransmission(hw::OLED_ADDR); Wire1.write(0x00); Wire1.write(c); return Wire1.endTransmission() == 0; }
static void oledInit() {
  static const uint8_t init[] = {0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x02, 0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF};
  for (uint8_t c : init) oledCmd(c);
}
static void text(int col, int row, const char *s) {
  for (; *s && col < 21; s++, col++) {
    char ch = *s; if (ch >= 'a' && ch <= 'z') ch -= 32; if (ch < 32 || ch > 90) ch = '?';
    for (int i = 0; i < 5; i++) fb[row * 128 + col * 6 + i] = FONT[ch - 32][i];
    fb[row * 128 + col * 6 + 5] = 0;
  }
}
static void oledShow() {
  oledCmd(0x21); oledCmd(0); oledCmd(127); oledCmd(0x22); oledCmd(0); oledCmd(3);
  for (int i = 0; i < 512; i += 16) { Wire1.beginTransmission(hw::OLED_ADDR); Wire1.write(0x40); Wire1.write(fb + i, 16); Wire1.endTransmission(); }
}

static Btn readButtonsRaw() {
  int v = analogRead(hw::BTN_ADC);
  if (v < 600) return B_START;
  if (v < 1700) return B_MINUS;
  if (v < 3000) return B_PLUS;
  return B_NONE;
}
static Btn lastBtn = B_NONE; static uint32_t btnSince = 0;
static Btn buttonEvent(bool *longPress) {
  Btn b = readButtonsRaw(); *longPress = false;
  if (b != lastBtn) { Btn released = lastBtn; uint32_t held = millis() - btnSince; lastBtn = b; btnSince = millis();
    if (released != B_NONE && b == B_NONE && held > 30) { *longPress = held > 1500; return released; } }
  return B_NONE;
}
static void sampleAdc() {
  vbatMv = (uint32_t)analogRead(hw::BAT_ADC) * 6600u / 4095u;
  uint32_t mv = (uint32_t)analogRead(hw::VISEN) * 3300u / 4095u;
  visenMv = hw::ENABLE_OVERCURRENT ? mv : 0;
  overcurrent = hw::ENABLE_OVERCURRENT && (mv > hw::OVERCURRENT_MV);
}
static void kick() {
  static uint32_t lastHb = 0, lastChange = 0;
  uint32_t now = millis();
  if (job != JOB_NONE && !jobDone) { if (hb != lastHb) { lastHb = hb; lastChange = now; } else if (now - lastChange > 50) return; }
  else { lastHb = hb; lastChange = now; }
  watchdog_update();
}
static void pause(uint32_t ms) { uint32_t t0 = millis(); while (millis() - t0 < ms) { kick(); delay(5); } }
static bool startJob(Job j) { jobDone = false; cancelReq = false; job = j; return true; }
static void waitJob() { while (!jobDone) { sampleAdc(); bool lp; if (buttonEvent(&lp) == B_START) cancelReq = true; kick(); delay(1); } job = JOB_NONE; }

static const char *REASONS_CORE[] = {"", "OVERCOUNT", "DEADLINE", "JAM", "SINGULATION"};
static const char *REASONS_BOARD[] = {"", "PASSAGE", "NO INDEX", "INDEX SLIP"};
static const char *STOPS[] = {"", "CANCELLED", "CURTAIN STUCK", "OVERCURRENT", "FAULT", "TICK OVERRUN"};

static char line[24];
static void screen(const char *a, const char *b, const char *c, const char *d) {
  memset(fb, 0, sizeof fb); text(0, 0, a); text(0, 1, b); text(0, 2, c); text(0, 3, d); oledShow();
}

static bool scaleOk = false;
static bool scaleWrite(uint8_t reg, uint8_t v) {
  Wire1.beginTransmission(hw::SCALE_ADDR); Wire1.write(reg); Wire1.write(v); return Wire1.endTransmission() == 0;
}
static bool scaleRead(uint8_t reg, uint8_t *buf, int n) {
  Wire1.beginTransmission(hw::SCALE_ADDR); Wire1.write(reg);
  if (Wire1.endTransmission(false) != 0) return false;
  if ((int)Wire1.requestFrom((int)hw::SCALE_ADDR, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = (uint8_t)Wire1.read();
  return true;
}
static bool scaleInit() {
  uint8_t r = 0;
  if (!scaleWrite(0x00, 0x01)) return false;
  delay(2);
  if (!scaleWrite(0x00, 0x06)) return false;
  uint32_t t0 = millis();
  do { if (!scaleRead(0x00, &r, 1) || millis() - t0 > 300) return false; delay(2); } while (!(r & 0x08));
  scaleWrite(0x00, 0x86);
  scaleWrite(0x01, 0x2F);
  scaleWrite(0x02, 0x30);
  scaleWrite(0x15, 0x30);
  scaleWrite(0x1C, 0x80);
  scaleWrite(0x00, 0x96);
  scaleWrite(0x02, 0x34);
  t0 = millis();
  do { if (!scaleRead(0x02, &r, 1) || millis() - t0 > 1500) return false; delay(5); kick(); } while (r & 0x04);
  return !(r & 0x08);
}
static bool scaleAverage(int n, double *avg) {
  double sum = 0; uint8_t b[3], r;
  for (int i = 0; i < n; i++) {
    uint32_t t0 = millis();
    do { if (!scaleRead(0x00, &r, 1) || millis() - t0 > 60) return false; kick(); } while (!(r & 0x20));
    if (!scaleRead(0x12, b, 3)) return false;
    int32_t v = ((int32_t)b[0] << 16) | ((int32_t)b[1] << 8) | b[2];
    if (v & 0x800000) v -= 0x1000000;
    sum += v;
  }
  *avg = sum / n;
  return true;
}
static bool scaleSteady(double *counts) {
  double a, b; double tol = nv.scale_counts_per_g > 0 ? fabs(nv.scale_counts_per_g) * hw::SCALE_STEADY_MG * 1e-3 : 1e9;
  for (int tries = 0; tries < 20; tries++) {
    if (!scaleAverage(8, &a) || !scaleAverage(8, &b)) return false;
    if (fabs(a - b) <= tol) { *counts = (a + b) / 2; return true; }
  }
  return false;
}

static void repark() {
  screen("RE-PARKING", "KEEP THE HEAD DOCKED", "", "");
  bootSeekReq = 0;
  startJob(JOB_REPARK); waitJob();
  if (liveBState == EM9B_CORE) { nv.phase_valid = 1; nvSave(); screen("PARKED", "START = DISPENSE", "", ""); }
  else screen("RE-PARK FAILED", liveBReason == EM9B_PASSAGE_BEFORE_CORE ? "PIECE FELL: CHECK CUP" : "CLEAR JAM / CHECK HEAD", "", "");
  pause(2000);
}

static void dispense() {
  unsigned dark, lit;
  if (vbatMv < hw::BATTERY_MIN_MV) { screen("LOW BATTERY", "CHARGE VIA USB", "", ""); pause(1500); return; }
  if (!nv.calibrated) { screen("NOT COMMISSIONED", "HOLD - FOR", "SERVICE MENU", ""); pause(1500); return; }
  if (!curtainSelfTest(&dark, &lit)) { snprintf(line, sizeof line, "DARK %02X LIT %02X", dark, lit); screen("CURTAIN FAULT", line, "CLEAN/CHECK OPTICS", ""); pause(2500); return; }
  if (!nv.phase_valid) { repark(); return; }
  bool weigh = scaleOk && nv.scale_counts_per_g != 0 && nv.unit_mg[nv.cart] > 0;
  double tare = 0;
  if (weigh && !scaleSteady(&tare)) { screen("SCALE UNSTEADY", "CHECK CUP AND STAND", "", ""); pause(2000); return; }
  bootSeekReq = 1;
  nv.phase_valid = 0;
  if (!nvSave()) { screen("STORAGE FAULT", "", "", ""); pause(1500); return; }
  startJob(JOB_DISPENSE);
  while (!jobDone) {
    sampleAdc(); bool lp; if (buttonEvent(&lp) == B_START) cancelReq = true;
    snprintf(line, sizeof line, "DISPENSING %2d/%2d", liveCount, target);
    screen(line, "START = CANCEL", "", "");
    kick(); delay(40);
  }
  job = JOB_NONE;
  bool done = liveCState == EM9_DONE && stopReason == 0;
  if (done) { nv.phase_valid = 1; nvSave(); }
  snprintf(line, sizeof line, "%s %d OF %d", done ? "DONE" : "STOPPED", liveCount, target);
  const char *why = stopReason ? STOPS[stopReason] : (liveBReason ? REASONS_BOARD[liveBReason] : REASONS_CORE[liveReason]);
  char tk[24]; snprintf(tk, sizeof tk, "TICK %luUS OR %lu", (unsigned long)maxTickUs, (unsigned long)tickOverruns);
  char wl[24] = "NO WEIGHT CHECK"; int verdict = 0; bool weighed = false;
  if (weigh) {
    pause(400);
    double after, est;
    if (scaleSteady(&after)) {
      double mg = (after - tare) / nv.scale_counts_per_g * 1000.0;
      verdict = em9_weight_verdict(mg, liveCount, nv.unit_mg[nv.cart], hw::WEIGHT_TOL_UNITS, &est);
      weighed = true;
      if (verdict == 0) snprintf(wl, sizeof wl, "WEIGHT OK %.2f G", mg * 1e-3);
      else snprintf(wl, sizeof wl, "WEIGHT SAYS %.1f PCS", est);
    } else snprintf(wl, sizeof wl, "SCALE UNSTEADY");
  }
  bool weightOff = weighed && verdict != 0;
  if (done && liveFlag && !weightOff) snprintf(wl, sizeof wl, "ROWS %d/%d DISAGREE", liveRowA, liveRowB);
  bool mismatch = weightOff || liveFlag;
  screen(line, done ? wl : why, mismatch ? "COUNT THE CUP BY HAND" : (done ? "" : "CHECK CUP COUNT"), mismatch ? "START = ACKNOWLEDGE" : tk);
  if (mismatch) { for (;;) { bool lp; if (buttonEvent(&lp) == B_START) break; kick(); delay(20); } }
  else pause(3000);
}

static int askStep(const char *title, int v, int lo, int hi, int step) {
  for (;;) { snprintf(line, sizeof line, "%d", v); screen(title, line, "-/+ ADJUST", "START = OK");
    bool lp; Btn b = buttonEvent(&lp); if (b == B_MINUS && v - step >= lo) v -= step; if (b == B_PLUS && v + step <= hi) v += step; if (b == B_START) return v;
    kick(); delay(20); }
}
static int askNumber(const char *title, int v, int lo, int hi) { return askStep(title, v, lo, hi, 1); }
static bool askYes(const char *a, const char *b) {
  for (;;) { screen(a, b, "START = YES", "- = NO"); bool lp; Btn k = buttonEvent(&lp); if (k == B_START) return true; if (k == B_MINUS) return false; kick(); delay(20); }
}
static void service() {
  static const char *items[] = {"CURTAIN TEST", "SENSORS", "MOTOR DIRECTION", "SPEED CAL", "INDEX CAL", "CARTRIDGE", "SCALE CAL", "PIECE MASS",
                                "LOG TOGGLE", "CURTAIN COUNT", "SAVE + EXIT"};
  constexpr int N_ITEMS = 11;
  int sel = 0;
  for (;;) {
    snprintf(line, sizeof line, "> %s", items[sel]);
    screen("SERVICE (EMPTY HOPPER)", line, "-/+ MOVE  START OK", "");
    bool lp; Btn b = buttonEvent(&lp);
    if (b == B_MINUS) sel = (sel + N_ITEMS - 1) % N_ITEMS;
    if (b == B_PLUS) sel = (sel + 1) % N_ITEMS;
    if (b != B_START) { kick(); delay(20); continue; }
    switch (sel) {
      case 0: { unsigned d, l; bool ok = curtainSelfTest(&d, &l); snprintf(line, sizeof line, "DARK %02X LIT %02X", d, l);
                screen(ok ? "CURTAIN OK" : "CURTAIN FAULT", line, "EXPECT 7F / 00", ""); pause(2500); break; }
      case 1: { uint32_t t0 = millis(); while (millis() - t0 < 8000) { snprintf(line, sizeof line, "Q %ld HALL %d", encCount(), gpio_get(hw::HALL) ? 0 : 1);
                screen("SENSORS (TURN BY MOTOR)", line, "", ""); pause(100); } break; }
      case 2: { jobResult[1] = 0.3; startJob(JOB_JOG); waitJob();
                if (!askYes("DID POCKETS RISE", "TOWARD THE SLOT?")) { nv.motor_sign = -nv.motor_sign; jobResult[1] = 0.3; startJob(JOB_JOG); waitJob(); }
                if (jobResult[0] < 0) nv.enc_sign = -nv.enc_sign;
                snprintf(line, sizeof line, "M %ld E %ld", (long)nv.motor_sign, (long)nv.enc_sign); screen("DIRECTION SET", line, "", ""); pause(1500); break; }
      case 3: { startJob(JOB_SPEED); waitJob(); double w = jobResult[0];
                if (w > 0.2) nv.back_emf_nms = nv.stall_nm * 0.6 / w;
                snprintf(line, sizeof line, "W %.2f KE %.5f", w, nv.back_emf_nms); screen("SPEED CAL", line, "", ""); pause(2000); break; }
      case 4: { if (!askYes("ANY HEAD DOCKED,", "HOPPER EMPTY?")) break;
                startJob(JOB_SWEEP); waitJob();
                if (jobResult[4] >= 11 && jobResult[2] > 0) nv.cpr_disc = jobResult[2];
                double k = 360.0 / nv.cpr_disc;
                em9_config_t cc; coreConfig(&cc);
                double centre = em9b_park_phase_deg(&cc) + hw::HALL_CENTRE_AFTER_PARK_DEG, e, f2, r, bl;
                int ok = em9_index_cal(jobResult[6] * k, jobResult[7] * k, centre, hw::HALL_HYST_DEG, &e, &f2, &r, &bl);
                ok = ok && jobResult[4] >= 11 && jobResult[5] >= 1 && jobResult[3] < 0.005 * nv.cpr_disc;
                if (ok) { nv.entry_assign_deg = e; nv.fwd_assign_deg = f2; nv.rev_assign_deg = r; }
                nv.calibrated = ok ? 1 : 0;
                nv.phase_valid = 0;
                snprintf(line, sizeof line, "BAND %.1f BL %.2f DEG", jobResult[6] * k, bl);
                screen(ok ? "INDEX CAL OK" : "INDEX CAL REJECTED", line, "", ""); pause(3000); break; }
      case 5: nv.cart = askNumber("CARTRIDGE 0=10X4 1=8X3.2", nv.cart, 0, N_CARTS - 1); break;
      case 6: { if (!scaleOk) { screen("NO SCALE FOUND", "CHECK STAND CABLE", "", ""); pause(2000); break; }
                if (!askYes("EMPTY CUP ON STAND", "")) break;
                double z, w; nv.scale_counts_per_g = 0;
                if (!scaleSteady(&z)) { screen("SCALE UNSTEADY", "", "", ""); pause(1500); break; }
                int g = askNumber("ADD REFERENCE MASS G", 20, 1, 100);
                if (!scaleSteady(&w) || fabs(w - z) < 1000) { screen("SCALE CAL FAILED", "", "", ""); pause(1500); break; }
                nv.scale_counts_per_g = (w - z) / g;
                snprintf(line, sizeof line, "%.0f COUNTS/G", nv.scale_counts_per_g); screen("SCALE CAL OK", line, "", ""); pause(2000); break; }
      case 7: { if (!scaleOk || nv.scale_counts_per_g == 0) { screen("DO SCALE CAL FIRST", "", "", ""); pause(1500); break; }
                if (nv.unit_mg[nv.cart] > 0) { snprintf(line, sizeof line, "%.1f MG FROM %ld", nv.unit_mg[nv.cart], (long)nv.unit_n[nv.cart]);
                                               screen("PIECE MASS NOW", line, CARTS[nv.cart].name, ""); pause(2000); }
                int pcs = askStep("PIECES TO WEIGH", EM9_PIECE_CAL_DEFAULT, EM9_PIECE_CAL_MIN, EM9_PIECE_CAL_MAX, EM9_PIECE_CAL_STEP);
                if (!askYes("EMPTY CUP ON STAND", "")) break;
                double z, w, unit;
                if (!scaleSteady(&z)) { screen("SCALE UNSTEADY", "", "", ""); pause(1500); break; }
                char put[24]; snprintf(put, sizeof put, "PUT %d PIECES IN CUP", pcs);
                if (!askYes(put, "COUNTED BY HAND")) break;
                if (!scaleSteady(&w)) { screen("SCALE UNSTEADY", "", "", ""); pause(1500); break; }
                if (!em9_piece_mass((w - z) / nv.scale_counts_per_g * 1000.0, pcs, &unit)) {
                  screen("PIECE MASS REJECTED", "CHECK COUNT AND CUP", "NOTHING CHANGED", ""); pause(2500); break; }
                nv.unit_mg[nv.cart] = unit; nv.unit_n[nv.cart] = pcs;
                snprintf(line, sizeof line, "%.1f MG FROM %d", unit, pcs); screen("PIECE MASS SET", line, CARTS[nv.cart].name, ""); pause(2500); break; }
      case 8: logEnabled = !logEnabled; screen(logEnabled ? "USB LOG ON" : "USB LOG OFF", "", "", ""); pause(1000); break;
      case 9: { startJob(JOB_COUNT);
                while (!jobDone) { sampleAdc(); bool lp2; if (buttonEvent(&lp2) == B_START) cancelReq = true;
                  snprintf(line, sizeof line, "COUNT %d  MASK %02X", liveCount, liveMask); screen("CURTAIN COUNT", line, "DROP PIECES IN CHUTE", "START = END"); kick(); delay(40); }
                job = JOB_NONE; pause(1500); break; }
      case 10: nvSave(); return;
    }
  }
}

void setup() {
  if (!hw::USE_DRV8871) { pinMode(hw::NSLEEP, OUTPUT); digitalWrite(hw::NSLEEP, LOW); }
  analogWriteFreq(hw::PWM_HZ); analogWriteRange(hw::PWM_RANGE);
  pinMode(hw::IN1, OUTPUT); pinMode(hw::IN2, OUTPUT); motorSleep();
  pinMode(hw::LED_A, OUTPUT); pinMode(hw::LED_B, OUTPUT); digitalWrite(hw::LED_A, LOW); digitalWrite(hw::LED_B, LOW);
  for (uint8_t p : hw::RX) pinMode(p, INPUT);
  pinMode(hw::HALL, INPUT); pinMode(hw::ENC_A, INPUT); pinMode(hw::ENC_B, INPUT);
  pinMode(hw::BAT_EN, OUTPUT); digitalWrite(hw::BAT_EN, HIGH);
  analogReadResolution(12);
  attachInterrupt(digitalPinToInterrupt(hw::ENC_A), encISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(hw::ENC_B), encISR, CHANGE);
  Wire1.setSDA(hw::OLED_SDA); Wire1.setSCL(hw::OLED_SCL); Wire1.begin(); Wire1.setClock(400000);
  Serial.begin(921600);
  EEPROM.begin(256);
  if (!nvLoad()) nvDefaults();
  oledInit();
  scaleOk = scaleInit();
  watchdog_enable(500, true);
}

void loop() {
  sampleAdc();
  bool lp; Btn b = buttonEvent(&lp);
  if (b == B_MINUS && lp) { service(); return; }
  if (b == B_MINUS && target > 1) target = target - 1;
  if (b == B_PLUS && target < 20) target = target + 1;
  if (b == B_START) { dispense(); return; }
  snprintf(line, sizeof line, "TARGET %2d", target);
  char bat[24]; snprintf(bat, sizeof bat, "BAT %.2fV %s", vbatMv * 1e-3, CARTS[nv.cart].name);
  bool weigh = scaleOk && nv.scale_counts_per_g != 0 && nv.unit_mg[nv.cart] > 0;
  screen(weigh ? "EM9 V2  WEIGHT CHECK ON" : "EM9 V2  NO WEIGHT CHECK", line, bat,
         nv.calibrated ? (nv.phase_valid ? "READY" : "START = RE-PARK") : "NEEDS COMMISSIONING");
  pause(30);
}
