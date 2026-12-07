#include "mpu6050.h"
#include "main.h"
#include <math.h>

#define MPU6050_I2C_TIMEOUT 100U
#define RAD_TO_DEG 57.29577951308232f

/* 启动校准的初始判据，实际噪声较大时应根据静止测量结果调整。 */
#define CALIBRATION_ATTEMPTS 1000U
#define CALIBRATION_MIN_SAMPLES 900U
#define CALIBRATION_GYRO_STDDEV_DPS 0.25f
#define CALIBRATION_ACCEL_STDDEV_G 0.02f
#define CALIBRATION_MAX_BIAS_DPS 25.0f

/* 245 ms starting value documented in docs, section 3.2. */
static const float tau = 0.245f;

MPU6050_Data MyData = {0};
static volatile MPU6050_ControlSample control_sample = {0};

static MPU6050_StartupDiagnostic startup_diagnostic = {
  .reason = "not_started", .who_am_i = 0xFF, .axis = '-'
};

MPU6050_StartupDiagnostic MPU6050_GetStartupDiagnostic(void)
{
  return startup_diagnostic;
}

static void MPU6050_RecordI2CFailure(uint8_t reg, HAL_StatusTypeDef status)
{
  startup_diagnostic.reg = reg;
  startup_diagnostic.hal_status = status;
  startup_diagnostic.i2c_error = HAL_I2C_GetError(&hi2c1);
}

static HAL_StatusTypeDef MPU6050_WriteInitRegister(uint8_t reg, uint8_t data)
{
  HAL_StatusTypeDef status = HAL_I2C_Mem_Write(
      &hi2c1, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &data, 1,
      MPU6050_I2C_TIMEOUT);
  if (status != HAL_OK)
  {
    startup_diagnostic.reason = "register_write";
    MPU6050_RecordI2CFailure(reg, status);
  }
  return status;
}

static void MPU6050_PublishControlSample(const MPU6050_ControlSample *next)
{
  uint32_t saved_mask = __get_PRIMASK();
  __disable_irq();
  control_sample = *next;
  __set_PRIMASK(saved_mask);
}

static void MPU6050_InvalidateControlSample(void)
{
  uint32_t saved_mask = __get_PRIMASK();
  __disable_irq();
  control_sample.valid = 0;
  __set_PRIMASK(saved_mask);
}

MPU6050_ControlSample MPU6050_GetControlSample(void)
{
  MPU6050_ControlSample snapshot;
  uint32_t saved_mask = __get_PRIMASK();
  __disable_irq();
  snapshot = control_sample;
  __set_PRIMASK(saved_mask);
  return snapshot;
}

HAL_StatusTypeDef MPU6050_Init(void)
{
  uint8_t who_am_i = 0xFF;
  HAL_StatusTypeDef status;
  startup_diagnostic = (MPU6050_StartupDiagnostic){
    .reason = "ok", .who_am_i = 0xFF, .axis = '-'
  };

  status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, WHO_AM_I_REG,
                            I2C_MEMADD_SIZE_8BIT, &who_am_i, 1,
                            MPU6050_I2C_TIMEOUT);
  if (status != HAL_OK)
  {
    startup_diagnostic.reason = "who_am_i_read";
    MPU6050_RecordI2CFailure(WHO_AM_I_REG, status);
    return HAL_ERROR;
  }
  startup_diagnostic.who_am_i = who_am_i;
  if (who_am_i != 0x68)
  {
    startup_diagnostic.reason = "who_am_i_mismatch";
    startup_diagnostic.reg = WHO_AM_I_REG;
    startup_diagnostic.value = (float)who_am_i;
    startup_diagnostic.limit = 0x68;
    return HAL_ERROR;
  }

  status = MPU6050_WriteInitRegister(PWR_MGMT_1_REG, 0x01);
  if (status != HAL_OK)
  {
    return status;
  }

  status = MPU6050_WriteInitRegister(SMPLRT_DIV_REG, 0x07);
  if (status != HAL_OK)
  {
    return status;
  }

  /* 0x00 selects +/-2g, matching the 16384 LSB/g conversion below. */
  status = MPU6050_WriteInitRegister(ACCEL_CONFIG_REG, 0x00);
  if (status != HAL_OK)
  {
    return status;
  }

  return MPU6050_WriteInitRegister(GYRO_CONFIG_REG, 0x00);
}

float pitch = 0.0f;
float roll = 0.0f;
uint32_t prev_tick = 0;
static uint8_t filter_initialized = 0;

static float MPU6050_DecodeAxis(const uint8_t *bytes, float scale)
{
  return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]) / scale;
}

HAL_StatusTypeDef MPU6050_ReadData(void)
{
  uint8_t buffer[14];
  HAL_StatusTypeDef status;

  status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, ACCEL_XOUT_H_REG,
                            I2C_MEMADD_SIZE_8BIT, buffer, sizeof(buffer),
                            MPU6050_I2C_TIMEOUT);
  if (status != HAL_OK)
  {
    MPU6050_InvalidateControlSample();
    filter_initialized = 0;
    return status;
  }

  MyData.Accel_X = (int16_t)((buffer[0] << 8) | buffer[1]) / 16384.0f;
  MyData.Accel_Y = (int16_t)((buffer[2] << 8) | buffer[3]) / 16384.0f;
  MyData.Accel_Z = (int16_t)((buffer[4] << 8) | buffer[5]) / 16384.0f;
  MyData.Temp = (int16_t)((buffer[6] << 8) | buffer[7]) / 340.0f + 36.53f;
  MyData.Gyro_X = (int16_t)((buffer[8] << 8) | buffer[9]) / 131.0f;
  MyData.Gyro_Y = (int16_t)((buffer[10] << 8) | buffer[11]) / 131.0f;
  MyData.Gyro_Z = (int16_t)((buffer[12] << 8) | buffer[13]) / 131.0f;

    float accel_norm_sq = MyData.Accel_X * MyData.Accel_X +
                          MyData.Accel_Y * MyData.Accel_Y +
                          MyData.Accel_Z * MyData.Accel_Z;
    /* 当前安装约定：直立时传感器 Z 轴读数为正。
       不把倒置、零加速度或明显异常的加速度发布为有效控制姿态。 */
    if (!isfinite(accel_norm_sq) || accel_norm_sq < 0.25f ||
        accel_norm_sq > 2.25f || MyData.Accel_Z <= 0.0f)
    {
      MPU6050_InvalidateControlSample();
      filter_initialized = 0;
      return HAL_ERROR;
    }

    // 1. 原始值已按 ±250 dps 换算，此处只减去零偏。
    float gx_dps = (MyData.Gyro_X - gyro_bias[0]);
    float gy_dps = (MyData.Gyro_Y - gyro_bias[1]);
    // 2. 由加速度计计算角度（当前量程 ±2g）。
    float accPitch = atan2f((float)MyData.Accel_Y, sqrtf((float)MyData.Accel_X*MyData.Accel_X + (float)MyData.Accel_Z*MyData.Accel_Z)) * RAD_TO_DEG;
    float accRoll  = atan2f((float)MyData.Accel_X, sqrtf((float)MyData.Accel_Y*MyData.Accel_Y + (float)MyData.Accel_Z*MyData.Accel_Z)) * RAD_TO_DEG;

    // 3. 实际 dt
    uint32_t now = HAL_GetTick();
    if (!filter_initialized)
    {
      // 首次有效采样用实测角度初始化，不能把初始 0 度当作测量值。
      pitch = accPitch;
      roll = accRoll;
      filter_initialized = 1;
    }
    else
    {
      float dt = (now - prev_tick) / 1000.0f;
      if (dt <= 0.0f || dt > 0.1f)
      {
        MPU6050_InvalidateControlSample();
        filter_initialized = 0;
        return HAL_ERROR;
      }
      float alpha = tau / (tau + dt);
      pitch = alpha * (pitch + gx_dps * dt) + (1.0f - alpha) * accPitch;
      roll  = alpha * (roll  + gy_dps * dt) + (1.0f - alpha) * accRoll;
    }
    prev_tick = now;

    // I2C 和滤波均完成后，才在短临界区内发布同一轮控制输入。
    MPU6050_ControlSample next = {
      .pitch_deg = pitch,
      .gyro_dps = gx_dps,
      .sample_tick = now,
      .valid = 1
    };
    MPU6050_PublishControlSample(&next);
  return HAL_OK;
}

float gyro_bias[3] = {0.0f, 0.0f, 0.0f};

HAL_StatusTypeDef MPU6050_CalibrateGyro(void)
{
  uint8_t buffer[14];
  uint32_t sample_count = 0;
  float gyro_mean[3] = {0};
  float gyro_m2[3] = {0};
  float accel_mean[3] = {0};
  float accel_m2[3] = {0};
  uint8_t accel_invalid = 0;
  uint32_t start_tick = HAL_GetTick();
  startup_diagnostic = (MPU6050_StartupDiagnostic){
    .reason = "ok", .who_am_i = startup_diagnostic.who_am_i, .axis = '-'
  };
  MPU6050_InvalidateControlSample();
  filter_initialized = 0;
  HAL_Delay(50); /* 等待唤醒后的陀螺仪稳定，电机此时尚未使能。 */
  for (uint32_t attempt = 0; attempt < CALIBRATION_ATTEMPTS; attempt++)
  {
    startup_diagnostic.attempts = attempt + 1U;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(
        &hi2c1, MPU6050_ADDR, ACCEL_XOUT_H_REG, I2C_MEMADD_SIZE_8BIT,
        buffer, sizeof(buffer), MPU6050_I2C_TIMEOUT);
    HAL_Delay(1);
    if (status != HAL_OK)
    {
      startup_diagnostic.read_failures++;
      MPU6050_RecordI2CFailure(ACCEL_XOUT_H_REG, status);
      continue;
    }

    float accel[3];
    float gyro[3];
    float norm_sq = 0.0f;
    for (int axis = 0; axis < 3; axis++)
    {
      accel[axis] = MPU6050_DecodeAxis(&buffer[axis * 2], 16384.0f);
      gyro[axis] = MPU6050_DecodeAxis(&buffer[8 + axis * 2], 131.0f);
      startup_diagnostic.last_accel_g[axis] = accel[axis];
      norm_sq += accel[axis] * accel[axis];
    }
    if (norm_sq < 0.64f || norm_sq > 1.44f)
    {
      startup_diagnostic.reason = "accel_norm_g";
      startup_diagnostic.value = sqrtf(norm_sq);
      startup_diagnostic.limit = norm_sq < 0.64f ? 0.8f : 1.2f;
      accel_invalid = 1;
      break; /* 静止时合加速度应接近 1g。 */
    }

    sample_count++;
    for (int axis = 0; axis < 3; axis++)
    {
      /* Welford 算法：逐步计算均值和波动，保留负数与小数精度。 */
      float delta = gyro[axis] - gyro_mean[axis];
      gyro_mean[axis] += delta / (float)sample_count;
      gyro_m2[axis] += delta * (gyro[axis] - gyro_mean[axis]);
      delta = accel[axis] - accel_mean[axis];
      accel_mean[axis] += delta / (float)sample_count;
      accel_m2[axis] += delta * (accel[axis] - accel_mean[axis]);
    }
  }
  startup_diagnostic.sample_count = sample_count;
  startup_diagnostic.elapsed_ms = (uint32_t)(HAL_GetTick() - start_tick);
  for (int axis = 0; axis < 3; axis++)
  {
    startup_diagnostic.last_accel_norm_g +=
        startup_diagnostic.last_accel_g[axis] * startup_diagnostic.last_accel_g[axis];
    startup_diagnostic.gyro_mean_dps[axis] = gyro_mean[axis];
    if (sample_count >= 2U)
    {
      startup_diagnostic.gyro_stddev_dps[axis] =
          sqrtf(gyro_m2[axis] / (float)(sample_count - 1U));
      startup_diagnostic.accel_stddev_g[axis] =
          sqrtf(accel_m2[axis] / (float)(sample_count - 1U));
    }
  }
  startup_diagnostic.last_accel_norm_g = sqrtf(startup_diagnostic.last_accel_norm_g);
  if (accel_invalid)
  {
    return HAL_ERROR;
  }
  if (sample_count < CALIBRATION_MIN_SAMPLES)
  {
    startup_diagnostic.reason = "too_few_samples";
    startup_diagnostic.value = (float)sample_count;
    startup_diagnostic.limit = (float)CALIBRATION_MIN_SAMPLES;
    return HAL_ERROR;
  }

  for (int axis = 0; axis < 3; axis++)
  {
    float gyro_variance = gyro_m2[axis] / (float)(sample_count - 1U);
    float accel_variance = accel_m2[axis] / (float)(sample_count - 1U);
    if (fabsf(gyro_mean[axis]) > CALIBRATION_MAX_BIAS_DPS)
    {
      startup_diagnostic.reason = "gyro_bias_dps";
      startup_diagnostic.axis = "XYZ"[axis];
      startup_diagnostic.value = gyro_mean[axis];
      startup_diagnostic.limit = CALIBRATION_MAX_BIAS_DPS;
      return HAL_ERROR;
    }
    if (gyro_variance > CALIBRATION_GYRO_STDDEV_DPS * CALIBRATION_GYRO_STDDEV_DPS)
    {
      startup_diagnostic.reason = "gyro_stddev_dps";
      startup_diagnostic.axis = "XYZ"[axis];
      startup_diagnostic.value = startup_diagnostic.gyro_stddev_dps[axis];
      startup_diagnostic.limit = CALIBRATION_GYRO_STDDEV_DPS;
      return HAL_ERROR;
    }
    if (accel_variance > CALIBRATION_ACCEL_STDDEV_G * CALIBRATION_ACCEL_STDDEV_G)
    {
      startup_diagnostic.reason = "accel_stddev_g";
      startup_diagnostic.axis = "XYZ"[axis];
      startup_diagnostic.value = startup_diagnostic.accel_stddev_g[axis];
      startup_diagnostic.limit = CALIBRATION_ACCEL_STDDEV_G;
      return HAL_ERROR;
    }
  }
  /* 整次校准通过后才提交，失败时保留原零偏。 */
  for (int axis = 0; axis < 3; axis++)
  {
    gyro_bias[axis] = gyro_mean[axis];
  }
  return HAL_OK;
}
                                                                   
