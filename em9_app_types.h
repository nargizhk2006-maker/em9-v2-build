// Application types used in function signatures.
#pragma once
#include <stdint.h>

enum Job : uint8_t { JOB_NONE, JOB_DISPENSE, JOB_JOG, JOB_TORQUE, JOB_SPEED, JOB_PIN, JOB_SWEEP, JOB_COUNT, JOB_REPARK };
enum Btn { B_NONE, B_START, B_MINUS, B_PLUS };
