#include <encoder.h>
#include<stdint.h>
#include "main.h"
#include "mpu6050.h"
#include "balance.h"
#include "tb6612.h"
volatile uint32_t tim4_callback_count = 0;
volatile int32_t encoder_left_total_count = 0;
volatile int32_t encoder_right_total_count = 0;
volatile int16_t encoder_left_delta = 0;
volatile int16_t encoder_right_delta = 0;
volatile int32_t encoder_left_speed_cps = 0;
volatile int32_t encoder_right_speed_cps = 0;

static uint16_t last_left_counter = 0;
static uint16_t last_right_counter = 0;

void Encoder_Speed_Init(void)
{
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_SET_COUNTER(&htim3, 0);

    last_left_counter = 0;
    last_right_counter = 0;
    tim4_callback_count = 0;
    encoder_left_total_count = 0;
    encoder_right_total_count = 0;
    encoder_left_delta = 0;
    encoder_right_delta = 0;
    encoder_left_speed_cps = 0;
    encoder_right_speed_cps = 0;
}

static int16_t Encoder_CounterDelta(uint16_t current, uint16_t previous)
{
    /* Signed subtraction also handles one 16-bit counter wrap-around. */
    return (int16_t)(current - previous);
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    uint16_t current_left;
    uint16_t current_right;

    if (htim->Instance != TIM4)
    {
        return;
    }
    tim4_callback_count++;
    
    current_left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    current_right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

    encoder_left_delta = Encoder_CounterDelta(current_left, last_left_counter);
    encoder_right_delta = Encoder_CounterDelta(current_right, last_right_counter);

    last_left_counter = current_left;
    last_right_counter = current_right;

    encoder_left_total_count += encoder_left_delta;
    encoder_right_total_count += encoder_right_delta;

    /* One delta is the count in 10 ms; multiply by 100 to get counts/s. */
    encoder_left_speed_cps = (int32_t)encoder_left_delta * ENCODER_SAMPLE_HZ;
    encoder_right_speed_cps = (int32_t)encoder_right_delta * ENCODER_SAMPLE_HZ;
    
    // PD 和角度保护都只使用这一份快照，不再分别读取全局姿态。
    MPU6050_ControlSample sample = MPU6050_GetControlSample();
    uint32_t sample_age = HAL_GetTick() - sample.sample_tick;
    if (!g_bal.upright.flag || !sample.valid ||
        sample_age > MPU6050_CONTROL_TIMEOUT_MS ||
        sample.pitch_deg > 10.0f || sample.pitch_deg < -10.0f)
    {
        /* Preserve the first cause even when later samples recover. */
        if (g_bal.stop_reason == BALANCE_STOP_NONE)
        {
            if (!g_bal.upright.flag)
                g_bal.stop_reason = BALANCE_STOP_DISABLED;
            else if (!sample.valid)
                g_bal.stop_reason = BALANCE_STOP_IMU_INVALID;
            else if (sample_age > MPU6050_CONTROL_TIMEOUT_MS)
                g_bal.stop_reason = BALANCE_STOP_IMU_TIMEOUT;
            else
                g_bal.stop_reason = BALANCE_STOP_ANGLE;
            g_bal.stop_pitch_deg = sample.pitch_deg;
            g_bal.stop_sample_age_ms = sample_age;
        }
        g_bal.u_theta = 0;
        // 故障停止后保持禁止输出，重启并校准后才重新允许运行。
        g_bal.upright.flag = 0;
        TB6612_Stop(&g_tb6612, TB6612_MOTOR_A, TB6612_BRAKE);
        TB6612_Stop(&g_tb6612, TB6612_MOTOR_B, TB6612_BRAKE);
        Balance_PublishTelemetry(sample.pitch_deg, sample.gyro_dps,
                                 sample.sample_tick, sample.valid);
        return;
    }

    g_bal.u_theta = Balance_Upright_Update(sample.pitch_deg, sample.gyro_dps,
                                          g_bal.theta_ref);
    TB6612_SetSpeed(&g_tb6612, TB6612_MOTOR_A, g_bal.u_theta);
    TB6612_SetSpeed(&g_tb6612, TB6612_MOTOR_B, g_bal.u_theta);
    TB6612_Enable(&g_tb6612, 1);
    Balance_PublishTelemetry(sample.pitch_deg, sample.gyro_dps,
                             sample.sample_tick, sample.valid);
}



static const int8_t trans_table[16] = {
     0, +1, -1,  0,
    -1,  0,  0, +1,
    +1,  0,  0, -1,
     0, -1, +1,  0
};

static uint8_t Encoder_ReadState(const Encoder_t *enc)
{
    uint8_t a = HAL_GPIO_ReadPin(enc->portA, enc->pinA) ? 1U : 0U;
    uint8_t b = HAL_GPIO_ReadPin(enc->portB, enc->pinB) ? 1U : 0U;

    return (uint8_t)((a << 1) | b);
}

void Encoder_Init(Encoder_t *enc)
{
    enc->last_state = Encoder_ReadState(enc);
    enc->count = 0;
    enc->delta = 0;
    enc->last_time = 0;
}

Encoder_t enc_right = {
    GPIOA, GPIO_PIN_6, GPIOA, GPIO_PIN_7, 0, 0, 0, 0
};

Encoder_t enc_left = {
    GPIOA, GPIO_PIN_0, GPIOA, GPIO_PIN_1, 0, 0, 0, 0
};

static void Encoder_ISR(Encoder_t *enc)
{
    uint32_t now = HAL_GetTick();
    uint8_t current_state;
    uint8_t index;
    int8_t step;

    if ((now - enc->last_time) < DEBOUNCE_MS)
    {
        return;
    }

    enc->last_time = now;
    current_state = Encoder_ReadState(enc);
    index = (uint8_t)((enc->last_state << 2) | current_state);
    step = trans_table[index];

    if (step != 0)
    {
        enc->count += step;
        enc->delta += step;
    }

    enc->last_state = current_state;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if ((GPIO_Pin == enc_left.pinA) || (GPIO_Pin == enc_left.pinB))
    {
        Encoder_ISR(&enc_left);
    }

    if ((GPIO_Pin == enc_right.pinA) || (GPIO_Pin == enc_right.pinB))
    {
        Encoder_ISR(&enc_right);
    }
}
