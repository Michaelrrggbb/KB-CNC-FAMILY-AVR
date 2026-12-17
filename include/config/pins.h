#pragma once

#include <Arduino.h>

namespace KB { namespace Config { namespace Pins {
    // ========================================================
    // Шаговые сигналы осей X, Y, Z.
    // Соответствуют рабочей распиновке KB CNC v2.3.
    // ========================================================

    constexpr uint8_t STEP_X = 4;
    constexpr uint8_t STEP_Y = 6;
    constexpr uint8_t STEP_Z = 10;

    // ========================================================
    // Направление движения осей X, Y, Z.
    // ========================================================

    constexpr uint8_t DIR_X = 2;
    constexpr uint8_t DIR_Y = 7;
    constexpr uint8_t DIR_Z = 12;

    // ========================================================
    // Общее разрешение драйверов.
    // Активный уровень — HIGH.
    // ========================================================

    constexpr uint8_t ENABLE = 8;
    constexpr uint8_t ENABLE_ON = HIGH;
    constexpr uint8_t ENABLE_OFF = LOW;

    // Массивы для универсального доступа по номеру оси:
    // 0 — X, 1 — Y, 2 — Z.
    constexpr uint8_t STEP[3] = {
        STEP_X, STEP_Y, STEP_Z
    };

    constexpr uint8_t DIR[3] = {
        DIR_X, DIR_Y, DIR_Z
    };

    constexpr bool DIR_INVERT[3] = {
        false, false, true
    };
}
}}
