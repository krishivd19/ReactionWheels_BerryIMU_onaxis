/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    madgwick.c
 * @brief   Nine-axis quaternion attitude estimation
 * @details STM32G474RE, single-axis ground test.
 ******************************************************************************
 */
/* USER CODE END Header */

#include "madgwick.h"
#include <math.h>

/* USER CODE BEGIN 0 */

/* ============================================================
 * THREE-DIMENSIONAL VECTOR MAGNITUDE
 *
 * magnitude = sqrt(x*x + y*y + z*z)
 * ============================================================ */

float norm3(const float v[3])
{
  return sqrtf(v[0] * v[0] +
               v[1] * v[1] +
               v[2] * v[2]);
}

/* ============================================================
 * INITIAL QUATERNION ESTIMATION
 *
 * Initialize roll and pitch using accelerometer.
 *
 * Initialize heading using tilt-compensated magnetometer.
 *
 * Quaternion convention:
 *
 * q[0] = qw
 * q[1] = qx
 * q[2] = qy
 * q[3] = qz
 *
 * Earth +Z = Up
 * Earth +X = Magnetic north
 * ============================================================ */

bool seed(float q[4], const Sample *s)
{
  const float *a = s->a;

  const float *m = s->m;

  /* Calculate initial roll angle */

  float r = atan2f(a[1], a[2]);

  /* Calculate initial pitch angle */

  float p = atan2f(-a[0],
                   hypotf(a[1], a[2]));

  /* Tilt-compensated magnetic field */

  float north =
      cosf(p) * m[0] +
      sinf(p) * (sinf(r) * m[1] +
                 cosf(r) * m[2]);

  float west =
      cosf(r) * m[1] -
      sinf(r) * m[2];

  /* Check validity of initial measurements */

  if (!(norm3(a) > 0.1f &&
        hypotf(north, west) > 3))
  {
    return false;
  }

  /* Calculate half heading angle */

  float h = -0.5f * atan2f(west, north);

  /* Calculate half-angle trigonometric terms */

  float cr = cosf(r / 2);

  float sr = sinf(r / 2);

  float cp = cosf(p / 2);

  float sp = sinf(p / 2);

  /* Convert Euler angles to quaternion */

  q[0] = cr * cp * cosf(h)
       + sr * sp * sinf(h);

  q[1] = sr * cp * cosf(h)
       - cr * sp * sinf(h);

  q[2] = cr * sp * cosf(h)
       + sr * cp * sinf(h);

  q[3] = cr * cp * sinf(h)
       - sr * sp * cosf(h);

  return true;
}

/* ============================================================
 * MADGWICK 9-AXIS SENSOR FUSION
 *
 * Inputs:
 *
 * q    -> Previous quaternion
 * s    -> Calibrated sensor data
 * dt   -> Sample interval in seconds
 * beta -> Madgwick correction gain
 *
 * Output:
 *
 * q    -> Updated normalized quaternion
 *
 * The gradient is calculated using J^T f for both gravity
 * and magnetic field measurements.
 * ============================================================ */

bool madgwick(float q[4],
              const Sample *s,
              float dt,
              float beta)
{
  /* ==========================================================
   * STEP 1: SENSOR VECTOR MAGNITUDES
   * ========================================================== */

  float an = norm3(s->a);

  float mn = norm3(s->m);

  /* Reject invalid measurements or timing */

  if (!(an > 0 &&
        mn > 0 &&
        dt > 0 &&
        dt < 0.05f))
  {
    return false;
  }

  /* ==========================================================
   * STEP 2: CURRENT QUATERNION COMPONENTS
   * ========================================================== */

  float w = q[0];

  float x = q[1];

  float y = q[2];

  float z = q[3];

  /* ==========================================================
   * STEP 3: NORMALIZE MAGNETOMETER MEASUREMENTS
   * ========================================================== */

  float mx = s->m[0] / mn;

  float my = s->m[1] / mn;

  float mz = s->m[2] / mn;

  /* ==========================================================
   * STEP 4: ESTIMATED REFERENCE DIRECTIONS
   *
   * X = Earth X-axis expressed in body coordinates
   * Z = Earth Z-axis expressed in body coordinates
   * ========================================================== */

  float X[] =
  {
    1 - 2 * (y * y + z * z),

    2 * (x * y - w * z),

    2 * (x * z + w * y)
  };

  float Z[] =
  {
    2 * (x * z - w * y),

    2 * (y * z + w * x),

    1 - 2 * (x * x + y * y)
  };

  /* ==========================================================
   * STEP 5: EARTH MAGNETIC FIELD REFERENCE
   * ========================================================== */

  float hx =
      X[0] * mx +
      X[1] * my +
      X[2] * mz;

  float hy =
      2 * (x * y + w * z) * mx +
      (1 - 2 * (x * x + z * z)) * my +
      2 * (y * z - w * x) * mz;

  /* Horizontal magnetic field component */

  float bx = hypotf(hx, hy);

  /* Vertical magnetic field component */

  float bz =
      Z[0] * mx +
      Z[1] * my +
      Z[2] * mz;

  /* ==========================================================
   * STEP 6: ACCELEROMETER AND MAGNETOMETER RESIDUALS
   * ========================================================== */

  float u[3];

  float v[3];

  for (int i = 0; i < 3; i++)
  {
    /* Magnetometer residual */

    float f =
        bx * X[i] +
        bz * Z[i] -
        s->m[i] / mn;

    u[i] = bx * f;

    /* Combined gravity and magnetic residual */

    v[i] =
        Z[i] -
        s->a[i] / an +
        bz * f;
  }

  /* ==========================================================
   * STEP 7: GRADIENT DESCENT CORRECTION
   *
   * A common factor of two cancels during normalization.
   * ========================================================== */

  float d[] =
  {
    -z * u[1]
    + y * u[2]
    - y * v[0]
    + x * v[1],

    y * u[1]
    + z * u[2]
    + z * v[0]
    + w * v[1]
    - 2 * x * v[2],

    -2 * y * u[0]
    + x * u[1]
    + w * u[2]
    - w * v[0]
    + z * v[1]
    - 2 * y * v[2],

    -2 * z * u[0]
    - w * u[1]
    + x * u[2]
    + x * v[0]
    + y * v[1]
  };

  /* Calculate gradient magnitude */

  float n = sqrtf(
      d[0] * d[0] +
      d[1] * d[1] +
      d[2] * d[2] +
      d[3] * d[3]);

  /* Normalize gradient and apply Madgwick beta gain */

  float k = n > 1e-6f ? beta / n : 0;

  /* ==========================================================
   * STEP 8: GYROSCOPE QUATERNION DERIVATIVE
   *
   * Gyroscope input is in degrees/second.
   *
   * Conversion:
   * 0.5 * PI / 180 = 0.00872664626
   * ========================================================== */

  float a = s->g[0] * 0.00872664626f;

  float b = s->g[1] * 0.00872664626f;

  float c = s->g[2] * 0.00872664626f;

  float dq[] =
  {
    -x * a - y * b - z * c,

     w * a + y * c - z * b,

     w * b - x * c + z * a,

     w * c + x * b - y * a
  };

  /* ==========================================================
   * STEP 9: QUATERNION INTEGRATION
   *
   * q_dot = gyro derivative - beta * normalized gradient
   *
   * q_new = q_old + q_dot * dt
   * ========================================================== */

  n = 0;

  for (int i = 0; i < 4; i++)
  {
    q[i] += dt * (dq[i] - k * d[i]);

    n += q[i] * q[i];
  }

  /* Reject invalid quaternion magnitude */

  if (!(n > 0.25f && n < 4))
  {
    return false;
  }

  /* ==========================================================
   * STEP 10: NORMALIZE UPDATED QUATERNION
   * ========================================================== */

  for (int i = 0; i < 4; i++)
  {
    q[i] /= sqrtf(n);
  }

  return true;
}

/* USER CODE END 0 */
