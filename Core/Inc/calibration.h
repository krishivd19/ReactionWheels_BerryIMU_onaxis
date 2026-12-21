/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    calibration.h
 * @brief   Ground calibration and axis alignment
 * @details STM32G474RE, single-axis ground test.
 ******************************************************************************
 */
/* USER CODE END Header */

#pragma once
#include "madgwick.h"
/* USER CODE BEGIN Defines */
/* First build runs the wizard. Replace all four lines with its output. */
#define CALIBRATE 1
#define ACC_BIAS {0, 0, 0}
#define ACC_SCALE {1, 1, 1}
#define MAG_BIAS {0, 0, 0}
#define MAG_SCALE {1, 1, 1}
/* Signed 1-based LIS3MDL axes corresponding to LSM6DSL XYZ.
   Verify on the actual PCB before enabling the motor. */
#define MAG_MAP {1, 2, 3}
#define BETA 0.05f
/* USER CODE END Defines */
void serialPrintf(const char *fmt, ...);
bool wizard(void);
bool gyro_zero(void);
bool calibrated(Sample *s);
