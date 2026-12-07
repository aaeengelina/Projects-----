#ifndef __BALANCE_H
#define __BALANCE_H
#include <stdint.h>
#define PWM_MAX 7200 /* 与 TIM1 的 ARR+1 一致 */
#define ANGLE_TRIM_DEG 0.0f /* 机械中值：车真正站直时角度读数 */

typedef enum {
 BALANCE_STOP_NONE = 0,
 BALANCE_STOP_DISABLED,
 BALANCE_STOP_IMU_INVALID,
 BALANCE_STOP_IMU_TIMEOUT,
 BALANCE_STOP_ANGLE
} BalanceStopReason_t;

typedef struct {
 /* ---- 可在线整定的参数 ---- */
 float kp;
 float ki;
 float kd;
 /* ---- 内部状态（由 Reset 清零） ---- */
 float integral; /* 积分累加器 */
 float prev_error; /* 上一拍误差，用于 D 项 */
 float prev_measure; /* 上一拍测量值，见 4.2.2 的"测量微分" */ 
 /* ---- 限幅保护 ---- */
 //float D;
 float integral_max; /* 积分限幅（绝对值），防止积分饱和 */
 float output_max; /* 输出限幅（绝对值） */
 uint8_t use_measure_deriv; /* 1: D 项作用于 -测量值变化；0: 作用于误差变化 */
 uint8_t flag;
} PID_t;


typedef struct {
 PID_t upright; /* PD */
 PID_t speed; /* PI */
 PID_t turn; /* PD */
 float theta_ref; /* 直立环目标 = 机械中值 + 速度环修正 */
 float u_theta; /* 直立环输出（PWM 计数） */
 float v_filtered; /* 低通后的车速 m/s */
 uint32_t last_update_time; /* 上次更新时间 */
 BalanceStopReason_t stop_reason;
 float stop_pitch_deg;
 uint32_t stop_sample_age_ms;
} Balance_t;

/* TIM4 实际使用的输入与它产生的输出，始终属于同一次控制执行。 */
typedef struct {
 float pitch_deg;
 float gyro_dps;
 float theta_ref;
 float pwm_cmd;
 uint32_t sample_tick;
 uint8_t valid;
 uint8_t run;
 BalanceStopReason_t stop_reason;
 float stop_pitch_deg;
 uint32_t stop_sample_age_ms;
} BalanceTelemetry_t;

extern Balance_t g_bal;
int32_t Balance_Upright_Update(float theta_deg, float gyro_dps, float theta_ref);
void Balance_PublishTelemetry(float pitch_deg, float gyro_dps,
                              uint32_t sample_tick, uint8_t valid);
BalanceTelemetry_t Balance_GetTelemetry(void);
const char *Balance_StopReasonName(BalanceStopReason_t reason);
#endif /* __BALANCE_H */
