#include "balance.h"
#include "main.h"
#define DEG_TO_PWM_GAIN 11.0f /* °→PWM 的换算，原因见下方 */
/**
 * @brief 直立环 PD
 * @param theta_deg 融合角度（°），来自 
 * @param gyro_dps 俯仰角速度（°/s），来自陀螺仪
 * @param theta_ref 目标倾角（°），= ANGLE_TRIM_DEG + Δθ*
 * @retval uθ（PWM 计数，±PWM_MAX）
 */
Balance_t g_bal;
static volatile BalanceTelemetry_t control_telemetry = {0};

const char *Balance_StopReasonName(BalanceStopReason_t reason)
{
 switch (reason)
 {
  case BALANCE_STOP_NONE: return "none";
  case BALANCE_STOP_DISABLED: return "disabled";
  case BALANCE_STOP_IMU_INVALID: return "imu_invalid";
  case BALANCE_STOP_IMU_TIMEOUT: return "imu_timeout";
  case BALANCE_STOP_ANGLE: return "angle";
  default: return "unknown";
 }
}

/* 由 TIM4 在完成控制或执行刹车后调用。 */
void Balance_PublishTelemetry(float pitch_deg, float gyro_dps,
                              uint32_t sample_tick, uint8_t valid)
{
 BalanceTelemetry_t next = {
  .pitch_deg = pitch_deg,
  .gyro_dps = gyro_dps,
  .theta_ref = g_bal.theta_ref,
  .pwm_cmd = g_bal.u_theta,
  .sample_tick = sample_tick,
  .valid = valid,
  .run = g_bal.upright.flag,
  .stop_reason = g_bal.stop_reason,
  .stop_pitch_deg = g_bal.stop_pitch_deg,
  .stop_sample_age_ms = g_bal.stop_sample_age_ms
 };
 uint32_t saved_mask = __get_PRIMASK();
 __disable_irq();
 control_telemetry = next;
 __set_PRIMASK(saved_mask);
}

BalanceTelemetry_t Balance_GetTelemetry(void)
{
 BalanceTelemetry_t snapshot;
 uint32_t saved_mask = __get_PRIMASK();
 __disable_irq();
 snapshot = control_telemetry;
 __set_PRIMASK(saved_mask);
 return snapshot;
}

int32_t Balance_Upright_Update(float theta_deg, float gyro_dps, float theta_ref)
{
 float e = theta_ref - theta_deg; /* 角度误差，° */
 /* P：按约定方向出力。e>0 表示"车比目标更后倾"，需要往前追 */
 float p = g_bal.upright.kp * DEG_TO_PWM_GAIN * e;
 /* D：直接用角速度，见 4.2.2 */
 float d = -g_bal.upright.kd * DEG_TO_PWM_GAIN * gyro_dps;
 float u = p + d;
 /* 输出限幅：留 5% 余量给转向环，见第 1 章 1.4 节 */
 const float UMAX = PWM_MAX * 0.95f;
 if (u > UMAX) u = UMAX;
 if (u < -UMAX) u = -UMAX;
 g_bal.u_theta = (int32_t)u;
 return u;
}
