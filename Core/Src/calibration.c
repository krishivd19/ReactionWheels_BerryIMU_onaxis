/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    calibration.c
 * @brief   Ground calibration and axis alignment
 * @details STM32G474RE, single-axis ground test.
 ******************************************************************************
 */
/* USER CODE END Header */

#include "calibration.h"
#include "berry.h"
#include <math.h>
#include <stdlib.h>

/* USER CODE BEGIN 0 */

/* ============================================================
 * GYROSCOPE ZERO-RATE BIAS
 * ============================================================ */

static float bias[3];

/* ============================================================
 * PRINT CALIBRATION CONSTANTS OVER UART
 * ============================================================ */

static void report(const char *name, float v[3])
{
  serialPrintf("#define %s {%.7f,%.7f,%.7f}\r\n",
               name,
               v[0],
               v[1],
               v[2]);
}

/* ============================================================
 * ACCELEROMETER AND MAGNETOMETER CALIBRATION WIZARD
 *
 * Accelerometer:
 *   Six-position calibration
 *
 * Magnetometer:
 *   Rotation through all orientations for 60 seconds
 * ============================================================ */

bool wizard(void)
{
  Sample s;

  float ab[3];
  float as[3];

  float mb[3];
  float ms[3];

  float lo[3] = {999, 999, 999};

  float hi[3] = {-999, -999, -999};

  /* ==========================================================
   * ACCELEROMETER CALIBRATION
   *
   * Position sequence:
   *
   * +X upward
   * -X upward
   * +Y upward
   * -Y upward
   * +Z upward
   * -Z upward
   *
   * 104 samples are averaged for each position.
   * ========================================================== */

  for (int i = 0; i < 3; i++)
  {
    float face[2] = {0};

    for (int j = 0; j < 2; j++)
    {
      serialPrintf(
          "Point %c%c UP. Position within 8 s, "
          "then hold still.\r\n",
          j ? '-' : '+',
          'X' + i);

      /* Allow time to position the IMU */

      HAL_Delay(8000);

      /* Discard first measurement */

      if (!berry_read(&s))
      {
        return false;
      }

      /* Collect 104 stationary measurements */

      for (int k = 0; k < 104; k++)
      {
        if (!berry_read(&s) ||
            norm3(s.g) > 8)
        {
          return false;
        }

        face[j] += s.a[i] / 104;
      }

      /* Check accelerometer orientation and magnitude */

      if ((j ? -1 : 1) * face[j] < 0.85f ||
          fabsf(face[j]) > 1.15f)
      {
        return false;
      }
    }

    /* Accelerometer offset */

    ab[i] = (face[0] + face[1]) / 2;

    /* Accelerometer scale factor */

    as[i] = 2 / (face[0] - face[1]);
  }

  /* Print accelerometer calibration constants */

  report("ACC_BIAS", ab);

  report("ACC_SCALE", as);

  /* ==========================================================
   * MAGNETOMETER CALIBRATION
   *
   * Rotate sensor through all possible orientations.
   *
   * Measure minimum and maximum magnetic field
   * along each axis.
   * ========================================================== */

  serialPrintf(
      "Rotate through ALL orientations for 60 s, "
      "away from motors and steel.\r\n");

  uint32_t t = HAL_GetTick();

  while (HAL_GetTick() - t < 60000)
  {
    if (!berry_read(&s))
    {
      return false;
    }

    for (int i = 0; i < 3; i++)
    {
      lo[i] = fminf(lo[i], s.m[i]);

      hi[i] = fmaxf(hi[i], s.m[i]);
    }
  }

  /* ==========================================================
   * HARD-IRON AND DIAGONAL SOFT-IRON CORRECTION
   * ========================================================== */

  float avg = 0;

  for (int i = 0; i < 3; i++)
  {
    /* Hard-iron offset */

    mb[i] = (hi[i] + lo[i]) / 2;

    /* Magnetic field radius for each axis */

    ms[i] = (hi[i] - lo[i]) / 2;

    /* Reject insufficient or excessive magnetic range */

    if (ms[i] < 12 || ms[i] > 100)
    {
      return false;
    }

    avg += ms[i] / 3;
  }

  /* Calculate diagonal soft-iron scale factors */

  for (int i = 0; i < 3; i++)
  {
    ms[i] = avg / ms[i];
  }

  /* Print magnetometer calibration constants */

  report("MAG_BIAS", mb);

  report("MAG_SCALE", ms);

  return true;
}

/* ============================================================
 * AUTOMATIC GYROSCOPE CALIBRATION
 *
 * Keep CubeSat stationary.
 *
 * Sampling frequency = 104 Hz
 * Number of samples = 312
 * Approximate duration = 3 seconds
 * ============================================================ */

bool gyro_zero(void)
{
  Sample s;

  float ss[3] = {0};

  /* Discard first measurement */

  if (!berry_read(&s))
  {
    return false;
  }

  /* Collect stationary gyroscope measurements */

  for (int k = 0; k < 312; k++)
  {
    if (!berry_read(&s) ||
        fabsf(norm3(s.a) - 1) > 0.15f)
    {
      return false;
    }

    for (int i = 0; i < 3; i++)
    {
      /* Calculate mean angular velocity */

      bias[i] += s.g[i] / 312;

      /* Calculate mean square angular velocity */

      ss[i] += s.g[i] * s.g[i] / 312;
    }
  }

  /* ==========================================================
   * CHECK GYROSCOPE BIAS AND VARIANCE
   * ========================================================== */

  for (int i = 0; i < 3; i++)
  {
    if (fabsf(bias[i]) > 5 ||
        ss[i] - bias[i] * bias[i] > 0.25f)
    {
      return false;
    }
  }

  return true;
}

/* ============================================================
 * APPLY SENSOR CALIBRATION
 *
 * Accelerometer:
 *   corrected = (raw - bias) * scale
 *
 * Gyroscope:
 *   corrected = raw - bias
 *
 * Magnetometer:
 *   corrected = (raw - bias) * scale
 * ============================================================ */

bool calibrated(Sample *s)
{
  const float ab[] = ACC_BIAS;

  const float as[] = ACC_SCALE;

  const float mb[] = MAG_BIAS;

  const float ms[] = MAG_SCALE;

  const int map[] = MAG_MAP;

  float m[3];

  /* Read raw sensor measurements */

  if (!berry_read(s))
  {
    return false;
  }

  /* Apply calibration to each axis */

  for (int i = 0; i < 3; i++)
  {
    /* Accelerometer correction */

    s->a[i] = (s->a[i] - ab[i]) * as[i];

    /* Gyroscope correction */

    s->g[i] -= bias[i];

    /* Magnetometer correction */

    m[i] = (s->m[i] - mb[i]) * ms[i];
  }

  /* ==========================================================
   * MAGNETOMETER AXIS ALIGNMENT
   *
   * MAG_MAP is defined in calibration.h
   *
   * Example:
   * {1, 2, 3}  -> X, Y, Z
   * {2, -1, 3} -> Y, -X, Z
   * ========================================================== */

  unsigned mask = 0;

  for (int i = 0; i < 3; i++)
  {
    int j = abs(map[i]) - 1;

    if (j < 0 || j > 2)
    {
      return false;
    }

    mask |= 1u << j;

    s->m[i] = map[i] < 0 ? -m[j] : m[j];
  }

  /* Calculate magnetic field magnitude */

  float field = norm3(s->m);

  /* Validate sensor measurements for ground testing */

  return mask == 7 &&
         fabsf(norm3(s->a) - 1) < 0.20f &&
         field > 12 &&
         field < 90;
}

/* USER CODE END 0 */
