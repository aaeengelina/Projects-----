#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f1xx_hal.h"

#define MPU6050_ADDR         0xD0
#define WHO_AM_I_REG         0x75
#define PWR_MGMT_1_REG       0x6B
#define SMPLRT_DIV_REG       0x19
#define ACCEL_CONFIG_REG     0x1C
#define GYRO_CONFIG_REG      0x1B
#define ACCEL_XOUT_H_REG     0x3B
#define GYRO_XOUT_H_REG      0x43

typedef struct {
    float Accel_X;
    float Accel_Y;
    float Accel_Z;
    float Gyro_X;
    float Gyro_Y;
    float Gyro_Z;
    float Temp;
} MPU6050_Data;

/* 同一轮采样产生的直立环输入，供 TIM4 整组读取。 */
typedef struct {
    float pitch_deg;
    float gyro_dps;
    uint32_t sample_tick;
    uint8_t valid;
} MPU6050_ControlSample;

#define MPU6050_CONTROL_TIMEOUT_MS 50U

/* Startup diagnostics, read from main after init/calibration returns.
 * hal_status/i2c_error describe the last failed I2C transaction, or HAL_OK/0.
 * Standard deviations are meaningful when sample_count >= 2. */
typedef struct {
    const char *reason;
    HAL_StatusTypeDef hal_status;
    uint32_t i2c_error;
    uint32_t attempts;
    uint32_t sample_count;
    uint32_t read_failures;
    uint32_t elapsed_ms;
    uint8_t reg;
    uint8_t who_am_i;
    char axis;
    float value;
    float limit;
    float last_accel_g[3];
    float last_accel_norm_g;
    float gyro_mean_dps[3];
    float gyro_stddev_dps[3];
    float accel_stddev_g[3];
} MPU6050_StartupDiagnostic;

extern MPU6050_Data MyData;
extern float pitch;
extern float roll;
extern float gyro_bias[3];
/* Keep the sensor stationary until startup calibration completes. */
HAL_StatusTypeDef MPU6050_CalibrateGyro(void);
HAL_StatusTypeDef MPU6050_Init(void);
HAL_StatusTypeDef MPU6050_ReadData(void);
MPU6050_ControlSample MPU6050_GetControlSample(void);
MPU6050_StartupDiagnostic MPU6050_GetStartupDiagnostic(void);

#endif
