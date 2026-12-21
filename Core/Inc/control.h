/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    control.h
 * @brief   Original BNO quaternion error and wheel command
 * @details STM32G474RE, single-axis ground test.
 ******************************************************************************
 */
/* USER CODE END Header */

#pragma once

/* USER CODE BEGIN Private defines */

/* ============================================================
 * REACTION WHEEL AXIS SELECTION
 *
 * ACTIVE_AXIS = 0 -> X-axis -> TIM3_CH1 -> PA6
 * ACTIVE_AXIS = 1 -> Y-axis -> TIM3_CH2 -> PA7
 * ACTIVE_AXIS = 2 -> Z-axis -> TIM3_CH3 -> PB0
 * ============================================================ */

#define ACTIVE_AXIS          2

/* ============================================================
 * REACTION WHEEL DIRECTION
 *
 * +1 = Normal direction
 * -1 = Reverse direction
 * ============================================================ */

#define WHEEL_SIGN           1

/* Check axis and direction configuration */

#if ACTIVE_AXIS < 0 || ACTIVE_AXIS > 2 || WHEEL_SIGN * WHEEL_SIGN != 1
#error Invalid axis or polarity
#endif

/* ============================================================
 * ESC CONFIGURATION
 *
 * Bidirectional / 3D mode
 * PWM frequency = 50 Hz
 * Pulse width in microseconds
 * ============================================================ */

#define PWM_STOP             1500
#define PWM_MIN              1000
#define PWM_MAX              2000
#define PWM_DEADZONE_US      50

/* ============================================================
 * ORIENTATION ERROR TOLERANCE
 * ============================================================ */

#define ERROR_TOLERANCE_DEG      0.5f

#define ORIENTATION_LED_TOL_DEG  ERROR_TOLERANCE_DEG

/* ============================================================
 * ESC ARMING TIME
 * ============================================================ */

#define PWM_ARM_HOLD_MS      5000

/* ============================================================
 * CONTROL LOOP CONFIGURATION
 * ============================================================ */

#define CTRL_DT_MS           100

#define INTEGRAL_LIMIT       50.0f

#define NUM_AXES             3

#define RAD2DEG              57.29577951f

/* ============================================================
 * AXIS CONTROL STRUCTURE
 *
 * name       -> Axis name
 * tim_ch     -> TIM3 PWM channel
 * dir_sign   -> Wheel direction
 * Kp         -> Proportional gain
 * Kd         -> Angular velocity gain
 * Ki         -> Integral gain
 * out_to_pwm -> Controller output to PWM gain
 * integral   -> Accumulated orientation error
 * ============================================================ */

typedef struct
{
  const char *name;

  uint32_t tim_ch;

  int dir_sign;

  float Kp;

  float Kd;

  float Ki;

  float out_to_pwm;

  float integral;

} Axis_t;

/* ============================================================
 * ORIGINAL BNO08x CONTROLLER PARAMETERS
 *
 * Kp = 2.0
 * Kd = 0.0
 * Ki = 0.0
 *
 * OUTPUT_TO_PWM_GAIN = 12.5
 *
 * All three channel definitions are retained.
 * Only ACTIVE_AXIS receives a non-neutral command.
 * ============================================================ */

static Axis_t ax[NUM_AXES] =
{
  /* Name  Channel        Direction   Kp    Kd    Ki    Gain   Integral */

  {
    "X",
    TIM_CHANNEL_1,
    WHEEL_SIGN,
    2.0f,
    0.0f,
    0.0f,
    12.5f,
    0.0f
  },

  {
    "Y",
    TIM_CHANNEL_2,
    WHEEL_SIGN,
    2.0f,
    0.0f,
    0.0f,
    12.5f,
    0.0f
  },

  {
    "Z",
    TIM_CHANNEL_3,
    WHEEL_SIGN,
    2.0f,
    0.0f,
    0.0f,
    12.5f,
    0.0f
  }
};

/* ============================================================
 * QUATERNION ERROR CALCULATION
 *
 * Original BNO08x control algorithm
 *
 * Inputs:
 *
 * q[4]  -> Current quaternion
 * qd[4] -> Desired quaternion
 *
 * Output:
 *
 * e_deg[0] -> X-axis error in degrees
 * e_deg[1] -> Y-axis error in degrees
 * e_deg[2] -> Z-axis error in degrees
 *
 * Quaternion convention:
 *
 * [w, x, y, z]
 *
 * Error quaternion:
 *
 * q_error = conjugate(q_desired) * q_current
 * ============================================================ */

static void quatError(const float q[4],
                      const float qd[4],
                      float e_deg[3])
{
  /* ==========================================================
   * STEP 1: CONJUGATE OF DESIRED QUATERNION
   * ========================================================== */

  const float aw = qd[0];

  const float ax_ = -qd[1];

  const float ay = -qd[2];

  const float az = -qd[3];

  /* ==========================================================
   * STEP 2: QUATERNION MULTIPLICATION
   * ========================================================== */

  float w =
      aw * q[0]
      - ax_ * q[1]
      - ay * q[2]
      - az * q[3];

  float x =
      aw * q[1]
      + ax_ * q[0]
      + ay * q[3]
      - az * q[2];

  float y =
      aw * q[2]
      - ax_ * q[3]
      + ay * q[0]
      + az * q[1];

  float z =
      aw * q[3]
      + ax_ * q[2]
      - ay * q[1]
      + az * q[0];

  /* ==========================================================
   * STEP 3: SELECT SHORTEST ROTATION
   *
   * q and -q represent the same physical orientation.
   * Select the quaternion with a nonnegative scalar component.
   * ========================================================== */

  if (w < 0.0f)
  {
    w = -w;

    x = -x;

    y = -y;

    z = -z;
  }

  /* ==========================================================
   * STEP 4: MAGNITUDE OF QUATERNION VECTOR COMPONENT
   * ========================================================== */

  float v = sqrtf(
      x * x +
      y * y +
      z * z);

  /* ==========================================================
   * STEP 5: SMALL-ANGLE APPROXIMATION
   *
   * Prevent division by zero when the current orientation
   * is close to the desired orientation.
   * ========================================================== */

  if (v < 1e-6f)
  {
    e_deg[0] = 2.0f * x * RAD2DEG;

    e_deg[1] = 2.0f * y * RAD2DEG;

    e_deg[2] = 2.0f * z * RAD2DEG;

    return;
  }

  /* ==========================================================
   * STEP 6: CALCULATE ROTATION ANGLE
   * ========================================================== */

  float angle_deg =
      2.0f * atan2f(v, w) * RAD2DEG;

  /* ==========================================================
   * STEP 7: CALCULATE INDIVIDUAL AXIS ERRORS
   * ========================================================== */

  e_deg[0] = (x / v) * angle_deg;

  e_deg[1] = (y / v) * angle_deg;

  e_deg[2] = (z / v) * angle_deg;
}

/* ============================================================
 * CONTROLLER OUTPUT TO PWM CONVERSION
 *
 * Original BNO08x PWM algorithm
 *
 * Inputs:
 *
 * control_out -> PID controller output
 * error_deg   -> Orientation error
 * a           -> Selected axis parameters
 *
 * Output:
 *
 * PWM pulse width in microseconds
 * ============================================================ */

static int controlToPWM(float control_out,
                        float error_deg,
                        const Axis_t *a)
{
  /* ==========================================================
   * STEP 1: ORIENTATION ERROR DEADBAND
   *
   * Return neutral PWM when error is below 0.5 degree.
   * ========================================================== */

  if (fabsf(error_deg) < ERROR_TOLERANCE_DEG)
  {
    return PWM_STOP;
  }

  /* ==========================================================
   * STEP 2: CALCULATE PWM DEVIATION FROM NEUTRAL
   * ========================================================== */

  float raw_dev =
      (float)a->dir_sign *
      control_out *
      a->out_to_pwm;

  int dev = (int)raw_dev;

  int max_dev = PWM_MAX - PWM_STOP;

  /* ==========================================================
   * STEP 3: LIMIT PWM DEVIATION
   * ========================================================== */

  if (dev > max_dev)
  {
    dev = max_dev;
  }

  if (dev < -max_dev)
  {
    dev = -max_dev;
  }

  /* ==========================================================
   * STEP 4: ESC DEADZONE COMPENSATION
   *
   * Minimum nonzero deviation = 50 us
   * ========================================================== */

  if (dev > 0 && dev < PWM_DEADZONE_US)
  {
    dev = PWM_DEADZONE_US;
  }
  else if (dev < 0 && dev > -PWM_DEADZONE_US)
  {
    dev = -PWM_DEADZONE_US;
  }

  /* ==========================================================
   * STEP 5: ADD DEVIATION TO NEUTRAL PWM
   * ========================================================== */

  int pwm = PWM_STOP + dev;

  /* ==========================================================
   * STEP 6: FINAL PWM SATURATION
   * ========================================================== */

  if (pwm < PWM_MIN)
  {
    pwm = PWM_MIN;
  }

  if (pwm > PWM_MAX)
  {
    pwm = PWM_MAX;
  }

  return pwm;
}

/* USER CODE END Private defines */
