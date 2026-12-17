#include <Arduino.h>
#include <avr/interrupt.h>
#include <math.h>
#include <stdlib.h>
#include <ctype.h>
#include <string.h>
#include <stdint.h>

// ================================================================
// KB CNC AVR - clean Mega2560 motion core
// VM18L wiring confirmed by user:
// STEP X/Y/Z = D4/D6/D12; DIR X/Y/Z = D2/D7/D10.
// D8 ENABLE: configured active HIGH. LOW at boot = disabled.
// Timer5 CTC: 100 kHz service tick, 10 us STEP pulse.
// ================================================================

namespace Hw {
constexpr uint8_t ENABLE_PIN = 8;
constexpr uint8_t STEP_X = 4;
constexpr uint8_t STEP_Y = 6;
constexpr uint8_t STEP_Z = 12;
constexpr uint8_t DIR_X = 2;
constexpr uint8_t DIR_Y = 7;
constexpr uint8_t DIR_Z = 10;

constexpr bool DIR_INVERT_X = false;
constexpr bool DIR_INVERT_Y = false;
constexpr bool DIR_INVERT_Z = true;

constexpr double FULL_STEPS_PER_REV = 200.0;
constexpr double MICROSTEP = 16.0;
constexpr double LEAD_MM = 1;
constexpr double STEPS_PER_MM = FULL_STEPS_PER_REV * MICROSTEP / LEAD_MM;

constexpr uint32_t TIMER_TICK_HZ = 100000UL;
constexpr uint32_t MAX_STEP_RATE = 45000UL;
constexpr double DEFAULT_FEED_MM_MIN = 100.0;
constexpr double MAX_FEED_MM_MIN = 100.0;
}

struct MotionBlock {
    int32_t delta[3];
    uint32_t masterSteps;
    uint32_t stepRate;
    bool direction[3];
};

static volatile bool g_motionActive = false;
static volatile bool g_motionDone = false;
static volatile bool g_pulseHigh = false;
static volatile uint32_t g_masterDone = 0;
static volatile uint32_t g_error[3] = {0, 0, 0};
static volatile uint32_t g_axisSteps[3] = {0, 0, 0};
static volatile uint32_t g_stepAccumulator = 0;
static volatile uint32_t g_stepRate = 0;
static volatile int32_t g_position[3] = {0, 0, 0}; // completed commanded position, steps

static int32_t g_plannedPosition[3] = {0, 0, 0};
static bool g_absoluteMode = true;
static double g_feed = Hw::DEFAULT_FEED_MM_MIN;
static bool g_driversEnabled = false;
static char g_line[96];
static uint8_t g_lineLength = 0;

static inline void stepPinsLow() {
    // Mega2560 direct port mapping: D4=PG5, D6=PH3, D12=PB6.
    PORTG &= (uint8_t)~_BV(PG5);
    PORTH &= (uint8_t)~_BV(PH3);
    PORTB &= (uint8_t)~_BV(PB6);
}

static inline void setStepMask(bool x, bool y, bool z) {
    if (x) PORTG |= _BV(PG5); else PORTG &= (uint8_t)~_BV(PG5);
    if (y) PORTH |= _BV(PH3); else PORTH &= (uint8_t)~_BV(PH3);
    if (z) PORTB |= _BV(PB6); else PORTB &= (uint8_t)~_BV(PB6);
}

static void setDirections(const bool positive[3]) {
    // D2=PE4, D7=PH4, D10=PB4.
    const bool xLevel = positive[0] ^ Hw::DIR_INVERT_X;
    const bool yLevel = positive[1] ^ Hw::DIR_INVERT_Y;
    const bool zLevel = positive[2] ^ Hw::DIR_INVERT_Z;

    if (xLevel) PORTE |= _BV(PE4); else PORTE &= (uint8_t)~_BV(PE4);
    if (yLevel) PORTH |= _BV(PH4); else PORTH &= (uint8_t)~_BV(PH4);
    if (zLevel) PORTB |= _BV(PB4); else PORTB &= (uint8_t)~_BV(PB4);
}

static void timerStop() {
    TIMSK5 &= (uint8_t)~_BV(OCIE5A);
    TCCR5B = 0;
    stepPinsLow();
    g_pulseHigh = false;
    g_motionActive = false;
}

static void timerStart(const MotionBlock &b) {
    noInterrupts();
    timerStop();

    g_masterDone = 0;
    g_stepAccumulator = 0;
    g_stepRate = b.stepRate;
    for (uint8_t i = 0; i < 3; ++i) {
        g_axisSteps[i] = (uint32_t)labs((long)b.delta[i]);
        g_error[i] = 0;
    }

    bool dirs[3] = {
        b.delta[0] >= 0,
        b.delta[1] >= 0,
        b.delta[2] >= 0
    };
    setDirections(dirs);

    // Timer5 runs at 16 MHz / 8 = 2 MHz.
    // OCR5A=19 -> 20 timer counts = 10 us service interval.
    TCCR5A = 0;
    TCCR5B = 0;
    TCNT5 = 0;
    OCR5A = 19;
    TIFR5 = _BV(OCF5A);
    g_pulseHigh = false;
    g_motionDone = false;
    g_motionActive = true;
    TIMSK5 |= _BV(OCIE5A);
    TCCR5B = _BV(WGM52) | _BV(CS51);
    interrupts();
}

ISR(TIMER5_COMPA_vect) {
    if (!g_motionActive) return;

    // Always lower the previous pulse before another pulse can be emitted.
    if (g_pulseHigh) {
        stepPinsLow();
        g_pulseHigh = false;
        if (g_masterDone >= g_axisSteps[0] &&
            g_masterDone >= g_axisSteps[1] &&
            g_masterDone >= g_axisSteps[2]) {
            // Completion is checked against the master count below as well.
        }
        return;
    }

    g_stepAccumulator += g_stepRate;
    if (g_stepAccumulator < Hw::TIMER_TICK_HZ) return;
    g_stepAccumulator -= Hw::TIMER_TICK_HZ;

    // master step count is the largest axis count; stored in a safe bound
    // computed by the foreground before the timer starts.
    extern volatile uint32_t g_masterTarget;
    if (g_masterDone >= g_masterTarget) {
        g_motionActive = false;
        g_motionDone = true;
        TIMSK5 &= (uint8_t)~_BV(OCIE5A);
        return;
    }

    bool sx = false, sy = false, sz = false;
    ++g_masterDone;

    g_error[0] += g_axisSteps[0];
    if (g_error[0] >= g_masterTarget) {
        g_error[0] -= g_masterTarget;
        sx = true;
    }
    g_error[1] += g_axisSteps[1];
    if (g_error[1] >= g_masterTarget) {
        g_error[1] -= g_masterTarget;
        sy = true;
    }
    g_error[2] += g_axisSteps[2];
    if (g_error[2] >= g_masterTarget) {
        g_error[2] -= g_masterTarget;
        sz = true;
    }
    setStepMask(sx, sy, sz);
    g_pulseHigh = true;

    if (g_masterDone >= g_masterTarget) {
        // Keep the last pulse high for one complete 10 us tick.
        // Completion is finalized on the next ISR after lowering it.
    }
}

volatile uint32_t g_masterTarget = 0;

static bool parseNumber(const char *&p, double &value) {
    while (*p == ' ' || *p == '\t') ++p;
    char *end = nullptr;
    value = strtod(p, &end);
    if (end == p) return false;
    p = end;
    return true;
}

static bool parseWord(const char *&p, char &letter, double &value) {
    while (*p == ' ' || *p == '\t') ++p;
    if (!*p) return false;
    if ((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z')) {
        letter = (char)toupper((unsigned char)*p++);
        return parseNumber(p, value);
    }
    return false;
}

static void printPosition() {
    int32_t pos[3];
    noInterrupts();
    pos[0] = g_position[0];
    pos[1] = g_position[1];
    pos[2] = g_position[2];
    interrupts();

    Serial.print(F("MPos X"));
    Serial.print((double)pos[0] / Hw::STEPS_PER_MM, 3);
    Serial.print(F(" Y"));
    Serial.print((double)pos[1] / Hw::STEPS_PER_MM, 3);
    Serial.print(F(" Z"));
    Serial.println((double)pos[2] / Hw::STEPS_PER_MM, 3);
}

static bool startLinearMove(double x, double y, double z, bool rapid, const bool hasAxis[3]) {
    if (g_motionActive) {
        Serial.println(F("error:busy"));
        return false;
    }
    if (!g_driversEnabled) {
        Serial.println(F("error:drivers-disabled (send M17)"));
        return false;
    }

    double targetMm[3] = {x, y, z};
    int32_t targetSteps[3];
    int32_t current[3];
    for (uint8_t i = 0; i < 3; ++i) {
        current[i] = g_plannedPosition[i];
        double raw;
        if (!hasAxis[i]) {
            raw = (double)current[i];
        } else if (g_absoluteMode) {
            raw = targetMm[i] * Hw::STEPS_PER_MM;
        } else {
            raw = (double)current[i] + targetMm[i] * Hw::STEPS_PER_MM;
        }
        if (raw > 2000000000.0 || raw < -2000000000.0) {
            Serial.println(F("error:coordinate-range"));
            return false;
        }
        targetSteps[i] = (int32_t)(raw >= 0.0 ? raw + 0.5 : raw - 0.5);
    }

    MotionBlock b;
    uint32_t master = 0;
    double distance2 = 0.0;
    for (uint8_t i = 0; i < 3; ++i) {
        b.delta[i] = targetSteps[i] - current[i];
        uint32_t a = (uint32_t)labs((long)b.delta[i]);
        if (a > master) master = a;
        double mm = (double)b.delta[i] / Hw::STEPS_PER_MM;
        distance2 += mm * mm;
    }
    if (master == 0) {
        Serial.println(F("ok"));
        return true;
    }

    const double distance = sqrt(distance2);
    double feed = rapid ? Hw::MAX_FEED_MM_MIN : g_feed;
    if (feed < 1.0) feed = 1.0;
    if (feed > Hw::MAX_FEED_MM_MIN) feed = Hw::MAX_FEED_MM_MIN;
    double stepsPerSecond = (feed / 60.0) * ((double)master / distance);
    if (stepsPerSecond < 1.0) stepsPerSecond = 1.0;
    if (stepsPerSecond > Hw::MAX_STEP_RATE) stepsPerSecond = Hw::MAX_STEP_RATE;

    b.masterSteps = master;
    b.stepRate = (uint32_t)(stepsPerSecond + 0.5);
    g_masterTarget = master;

    timerStart(b);
    for (uint8_t i = 0; i < 3; ++i) g_plannedPosition[i] = targetSteps[i];
    Serial.println(F("ok:started"));
    return true;
}

static void finishMotionIfNeeded() {
    if (!g_motionDone) return;
    noInterrupts();
    g_motionDone = false;
    g_motionActive = false;
    g_position[0] = g_plannedPosition[0];
    g_position[1] = g_plannedPosition[1];
    g_position[2] = g_plannedPosition[2];
    interrupts();
    Serial.println(F("ok:done"));
}

static void executeLine(char *line) {
    // Strip comments.
    char *comment = strchr(line, ';');
    if (comment) *comment = '\0';
    comment = strchr(line, '(');
    if (comment) *comment = '\0';

    const char *p = line;
    while (*p == ' ' || *p == '\t') ++p;
    if (!*p) return;

    char command = 0;
    double commandValue = 0;
    if (!parseWord(p, command, commandValue)) {
        Serial.println(F("error:bad-command"));
        return;
    }

    if (command == 'M') {
        const int m = (int)commandValue;
        if (m == 17) {
            digitalWrite(Hw::ENABLE_PIN, HIGH);
            g_driversEnabled = true;
            Serial.println(F("ok:drivers-enabled"));
        } else if (m == 18 || m == 84) {
            digitalWrite(Hw::ENABLE_PIN, LOW);
            g_driversEnabled = false;
            Serial.println(F("ok:drivers-disabled"));
        } else if (m == 112) {
            timerStop();
            noInterrupts();
            g_plannedPosition[0] = g_position[0];
            g_plannedPosition[1] = g_position[1];
            g_plannedPosition[2] = g_position[2];
            interrupts();
            digitalWrite(Hw::ENABLE_PIN, LOW);
            g_driversEnabled = false;
            Serial.println(F("ALARM:EMERGENCY-STOP"));
        } else if (m == 114) {
            printPosition();
        } else {
            Serial.println(F("error:unsupported-M"));
        }
        return;
    }

    if (command == 'G') {
        const int g = (int)commandValue;
        if (g == 90) {
            g_absoluteMode = true;
            Serial.println(F("ok"));
            return;
        }
        if (g == 91) {
            g_absoluteMode = false;
            Serial.println(F("ok"));
            return;
        }
        if (g != 0 && g != 1) {
            Serial.println(F("error:unsupported-G"));
            return;
        }

        double axis[3] = {0, 0, 0};
        bool hasAxis[3] = {false, false, false};
        while (*p) {
            char letter;
            double value;
            if (!parseWord(p, letter, value)) {
                if (*p == ' ' || *p == '\t') { ++p; continue; }
                Serial.println(F("error:bad-word"));
                return;
            }
            if (letter == 'X') { axis[0] = value; hasAxis[0] = true; }
            else if (letter == 'Y') { axis[1] = value; hasAxis[1] = true; }
            else if (letter == 'Z') { axis[2] = value; hasAxis[2] = true; }
            else if (letter == 'F') {
                if (value <= 0.0) { Serial.println(F("error:bad-feed")); return; }
                g_feed = value;
                if (g_feed > Hw::MAX_FEED_MM_MIN) g_feed = Hw::MAX_FEED_MM_MIN;
            }
        }

        startLinearMove(axis[0], axis[1], axis[2], g == 0, hasAxis);
        return;
    }

    Serial.println(F("error:unknown-command"));
}

static void receiveSerial() {
    while (Serial.available() > 0) {
        const char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            g_line[g_lineLength] = '\0';
            executeLine(g_line);
            g_lineLength = 0;
        } else if (g_lineLength < sizeof(g_line) - 1) {
            g_line[g_lineLength++] = c;
        } else {
            g_lineLength = 0;
            Serial.println(F("error:line-too-long"));
        }
    }
}

void setup() {
    pinMode(Hw::ENABLE_PIN, OUTPUT);
    digitalWrite(Hw::ENABLE_PIN, LOW); // active-HIGH enable: safe disabled state

    pinMode(Hw::STEP_X, OUTPUT);
    pinMode(Hw::STEP_Y, OUTPUT);
    pinMode(Hw::STEP_Z, OUTPUT);
    pinMode(Hw::DIR_X, OUTPUT);
    pinMode(Hw::DIR_Y, OUTPUT);
    pinMode(Hw::DIR_Z, OUTPUT);
    stepPinsLow();

    Serial.begin(115200);
    timerStop();
    Serial.println(F("KB AVR READY"));
    Serial.println(F("VM18L: STEP 4/6/12 DIR 2/7/10 ENABLE 8 active-HIGH"));
    Serial.println(F("Drivers are DISABLED. Send M17 to enable."));
    Serial.println(F("Supported: G0/G1, G90/G91, M17/M18/M84/M112/M114"));
}

void loop() {
    finishMotionIfNeeded();
    receiveSerial();
}
