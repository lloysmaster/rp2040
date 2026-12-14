/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef FOUR_WAY_PINS_CHECK_H
#define FOUR_WAY_PINS_CHECK_H
#include "config/config.h"
#define MOTOR_COUNT 4
#define MOTOR1_PIN (MOTOR_BASE_PIN)
#define MOTOR2_PIN (MOTOR_BASE_PIN + 1)
#define MOTOR3_PIN (MOTOR_BASE_PIN + 2)
#define MOTOR4_PIN (MOTOR_BASE_PIN + 3)
#define LED_PIN (-1)
_Static_assert(MOTOR_BASE_PIN >= 0 && MOTOR_BASE_PIN <= 26,
               "MOTOR_BASE_PIN debe permitir cuatro GPIO consecutivos");
#endif
