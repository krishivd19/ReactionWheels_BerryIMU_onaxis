/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    berry.h
 * @brief   LSM6DSL and LIS3MDL I2C acquisition
 * @details STM32G474RE, single-axis ground test.
 ******************************************************************************
 */
/* USER CODE END Header */

#pragma once
/* USER CODE BEGIN Private defines */
#include "main.h"
#include "madgwick.h"
bool berry_init(I2C_HandleTypeDef *bus);
bool berry_read(Sample *s);

/* USER CODE END Private defines */
