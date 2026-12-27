// EM9 v2 base - MODIFIED for Chinese DRV8871 + GA12-N20 motor
// Original pin map: Seeed XIAO RP2350
#pragma once
#include <stdint.h>

namespace hw {
// --- MODIFICATION FLAGS FOR YOUR HARDWARE ---
constexpr bool USE_DRV8871 = true;         // DRV8871 has NO nSLEEP and NO VISEN
constexpr bool ENABLE_OVERCURRENT = false; // Disabled because DRV8871 has no VISEN output

// motor driver (DRV8871: IN1/IN2 PWM only)
constexpr uint8_t IN1 = 4;        // [D9]  PWM
constexpr uint8_t IN2 = 3;        // [D10] PWM
constexpr uint8_t NSLEEP = 21;    // [D11] NOT CONNECTED on DRV8871
constexpr uint8_t VISEN = 26;     // [D0/A0] NOT CONNECTED on DRV8871

// gearmotor encoder (GA12-N20 with quadrature encoder, 3V3 supply)
constexpr uint8_t ENC_A = 16;     // [D14]
constexpr uint8_t ENC_B = 17;     // [D13]

// hall index switch (TI DRV5023, open drain, 10 k pull-up)
constexpr uint8_t HALL = 28;      // [D2]

// light curtain: receivers k = 0..6 (even = row A, odd = row B). HIGH = blocked.
constexpr uint8_t RX[7] = {5, 0, 1, 2, 12, 10, 9};   // [D3, D6, D7, D8, D16, D17, D18]
constexpr uint8_t LED_A = 20;     // [D12] row A emitters via 2N3904
constexpr uint8_t LED_B = 11;     // [D15] row B emitters via 2N3904

// user interface
constexpr uint8_t BTN_ADC = 27;   // [D1/A1] three buttons on resistor ladder
constexpr uint8_t OLED_SDA = 6;   // [D4] I2C1 (Wire1) SDA (OLED + NAU7802)
constexpr uint8_t OLED_SCL = 7;   // [D5] I2C1 (Wire1) SCL (OLED + NAU7802)
constexpr uint8_t OLED_ADDR = 0x3C;

// on-board battery divider (XIAO RP2350)
constexpr uint8_t BAT_EN = 19;
constexpr uint8_t BAT_ADC = 29;

constexpr uint32_t TICK_US = 250;
constexpr uint32_t LED_SETTLE_US = 80;
constexpr int PWM_RANGE = 1000;
constexpr uint32_t PWM_HZ = 20000;

// safety layers
constexpr double CURTAIN_STUCK_S = 0.50;
constexpr uint32_t OVERCURRENT_MV = 1500;
constexpr uint32_t OVERCURRENT_MS = 60;
constexpr uint32_t BATTERY_MIN_MV = 3400;
constexpr double V_NOMINAL = 3.7;
constexpr double TAIL_S = 2.0;

// controller options
constexpr double SPEED_FAST_RPM = 32.0;
constexpr int SLOW_LAST = 3;
constexpr int BREAKER_EMPTY_POCKETS = 4;
constexpr double BREAKER_REVERSE_DEG = 15.0;
constexpr double BREAKER_TIMEOUT_S = 0.3;
constexpr int BREAKER_MAX = 20;
constexpr double RECOVER_ESCALATE_DEG = 15.0;
constexpr double RECOVER_MAX_DEG = 60.0;
constexpr double RECOVER_SAME_DEG = 6.0;

// Nominal estimate; INDEX CAL in the service menu measures the real CPR of your GA12-N20.
constexpr double CPR_DISC_NOMINAL = 12 * 4.995 * 52 * 10.0 / 14.0;
constexpr double STALL_NM_NOMINAL = 0.0577;
constexpr double BACK_EMF_NOMINAL = 0.00511;
constexpr double SEEK_FWD_DEG = 4.5;
constexpr double SYNC_MAX_DEG = 4.0;
constexpr double HALL_CENTRE_AFTER_PARK_DEG = 3.0;
constexpr double HALL_HYST_DEG = 0.25;

// weigh stand: NAU7802 (0x2A) + TAL221 100 g load cell
constexpr uint8_t SCALE_ADDR = 0x2A;
constexpr double WEIGHT_TOL_UNITS = 0.45;
constexpr double SCALE_STEADY_MG = 30.0;
}  // namespace hw
