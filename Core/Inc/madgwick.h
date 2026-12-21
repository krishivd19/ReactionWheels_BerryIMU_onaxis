/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    madgwick.h
 * @brief   Nine-axis quaternion attitude estimation
 * @details STM32G474RE, single-axis ground test.
 ******************************************************************************
 */
/* USER CODE END Header */

#pragma once
/* USER CODE BEGIN Private defines */
#include <stdbool.h>
typedef struct
{
  float a[3], g[3], m[3];
} Sample; /* g, degrees/s, uT */
float norm3(const float v[3]);
bool seed(float q[4], const Sample *s);
bool madgwick(float q[4], const Sample *s, float dt, float beta);

/* USER CODE END Private defines */
