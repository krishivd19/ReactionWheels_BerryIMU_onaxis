/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    berry.c
 * @brief   LSM6DSL and LIS3MDL I2C acquisition
 * @details STM32G474RE, single-axis ground test.
 ******************************************************************************
 */
/* USER CODE END Header */

#include "berry.h"

static I2C_HandleTypeDef *bus;
static uint16_t addr;

static bool read_reg(uint8_t reg, uint8_t *data, uint16_t n)
{
  return HAL_I2C_Mem_Read(bus,
                          addr,
                          reg,
                          I2C_MEMADD_SIZE_8BIT,
                          data,
                          n,
                          5) == HAL_OK;
}

static bool write_reg(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(bus,
                           addr,
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &value,
                           1,
                           5) == HAL_OK;
}

/* USER CODE BEGIN 0 */

/* ============================================================
 * SENSOR I2C ADDRESSES
 * ============================================================ */

static uint16_t imu, mag;

/* ============================================================
 * SENSOR IDENTIFICATION
 *
 * Check WHO_AM_I register at possible I2C addresses.
 * ============================================================ */

static uint16_t probe(int first, int last, uint8_t id)
{
  uint8_t who;

  for (int i = first; i <= last; i += last - first)
  {
    addr = i << 1;

    if (read_reg(0x0f, &who, 1) && who == id)
    {
      return addr;
    }
  }

  return 0;
}

/* ============================================================
 * REGISTER CONFIGURATION AND VERIFICATION
 * ============================================================ */

static bool config(uint8_t reg, uint8_t value)
{
  uint8_t check;

  return write_reg(reg, value) &&
         read_reg(reg, &check, 1) &&
         check == value;
}

/* ============================================================
 * BERRYGPS-IMUV4 INITIALIZATION
 *
 * LSM6DSL:
 *   Accelerometer and gyroscope
 *
 * LIS3MDL:
 *   Magnetometer
 * ============================================================ */

bool berry_init(I2C_HandleTypeDef *i2c)
{
  bus = i2c;

  HAL_Delay(50);

  /* Detect LSM6DSL */

  imu = probe(0x6a, 0x6b, 0x6a);

  /* Detect LIS3MDL */

  mag = probe(0x1c, 0x1e, 0x3d);

  if (!imu || !mag)
  {
    return false;
  }

  /* ==========================================================
   * LSM6DSL CONFIGURATION
   * ========================================================== */

  addr = imu;

  /* Software reset */

  if (!write_reg(0x12, 1))
  {
    return false;
  }

  HAL_Delay(30);

  /*
   * CTRL3_C = 0x44
   * Block data update enabled
   * Register auto-increment enabled
   *
   * CTRL1_XL = 0x40
   * Accelerometer = 104 Hz
   * Full scale = +/-2 g
   *
   * CTRL2_G = 0x44
   * Gyroscope = 104 Hz
   * Full scale = +/-500 degrees/second
   */

  if (!config(0x12, 0x44) ||
      !config(0x10, 0x40) ||
      !config(0x11, 0x44))
  {
    return false;
  }

  /* ==========================================================
   * LIS3MDL CONFIGURATION
   * ========================================================== */

  addr = mag;

  /*
   * Ultra-high performance mode
   * Sampling frequency = 80 Hz
   * Full scale = +/-4 gauss
   * Continuous conversion mode
   * Block data update enabled
   */

  if (!config(0x20, 0x7c) ||
      !config(0x21, 0) ||
      !config(0x23, 0x0c) ||
      !config(0x24, 0x40) ||
      !config(0x22, 0))
  {
    return false;
  }

  HAL_Delay(100);

  return true;
}

/* ============================================================
 * CONVERT TWO BYTES INTO SIGNED 16-BIT INTEGER
 * ============================================================ */

static int16_t word(const uint8_t *p)
{
  return (int16_t)(p[0] | (p[1] << 8));
}

/* ============================================================
 * READ ACCELEROMETER, GYROSCOPE AND MAGNETOMETER
 *
 * Output units:
 *
 * Accelerometer -> g
 * Gyroscope     -> degrees/second
 * Magnetometer  -> microtesla
 * ============================================================ */

bool berry_read(Sample *s)
{
  static uint32_t updated;
  static float field[3];
  static bool valid;

  uint32_t start = HAL_GetTick();

  uint8_t status;
  uint8_t b[12];

  /* ==========================================================
   * READ LSM6DSL
   * ========================================================== */

  addr = imu;

  /* Wait for fresh accelerometer and gyroscope data */

  do
  {
    if (!read_reg(0x1e, &status, 1))
    {
      return false;
    }

    if ((status & 3) == 3)
    {
      break;
    }

    HAL_Delay(1);

  } while (HAL_GetTick() - start < 30);

  /* Read 12 consecutive bytes starting from OUTX_L_G */

  if ((status & 3) != 3 ||
      !read_reg(0x22, b, 12))
  {
    return false;
  }

  /* Convert raw measurements into physical units */

  for (int i = 0; i < 3; i++)
  {
    int g = word(b + 2 * i);

    int a = word(b + 6 + 2 * i);

    /* Reject near-saturation measurements */

    if (g > 28000 ||
        g < -28000 ||
        a > 32500 ||
        a < -32500)
    {
      return false;
    }

    /* Gyroscope sensitivity:
     * 17.5 mdps/LSB at +/-500 dps
     */

    s->g[i] = g * 0.0175f;

    /* Accelerometer sensitivity:
     * 0.061 mg/LSB at +/-2 g
     */

    s->a[i] = a * 0.000061f;
  }

  /* ==========================================================
   * READ LIS3MDL MAGNETOMETER
   * ========================================================== */

  addr = mag;

  /* Check magnetometer data-ready status */

  if (!read_reg(0x27, &status, 1))
  {
    return false;
  }

  if (status & 8)
  {
    /* Read XYZ magnetic field measurements */

    if (!read_reg(0x28 | 0x80, b, 6))
    {
      return false;
    }

    for (int i = 0; i < 3; i++)
    {
      int m = word(b + 2 * i);

      /* Reject near-saturation measurements */

      if (m > 27000 || m < -27000)
      {
        return false;
      }

      /*
       * Sensitivity = 6842 LSB/gauss
       * 1 gauss = 100 microtesla
       */

      field[i] = m * (100.0f / 6842);
    }

    updated = HAL_GetTick();

    valid = true;
  }

  /* Magnetometer operates at 80 Hz.
   * Reuse the most recent measurement between conversions.
   * Reject measurements older than 40 ms.
   */

  if (!valid || HAL_GetTick() - updated > 40)
  {
    return false;
  }

  for (int i = 0; i < 3; i++)
  {
    s->m[i] = field[i];
  }

  return true;
}

/* USER CODE END 0 */
