#ifndef ENCODER_H
#define ENCODER_H

#include <main.h>

#define DEBOUNCE_MS 3U

typedef struct
{
    GPIO_TypeDef *portA;
    uint16_t pinA;
    GPIO_TypeDef *portB;
    uint16_t pinB;
    volatile int32_t count;
    volatile int16_t delta;
    uint8_t last_state;
    uint32_t last_time;
} Encoder_t;

void Encoder_Init(Encoder_t *enc);
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);

extern Encoder_t enc_right;
extern Encoder_t enc_left;

/* TIM4 is configured for 100 Hz, so each sample period is 10 ms. */
#define ENCODER_SAMPLE_HZ 100U

extern volatile uint32_t tim4_callback_count;
extern volatile int32_t encoder_left_total_count;
extern volatile int32_t encoder_right_total_count;
extern volatile int16_t encoder_left_delta;
extern volatile int16_t encoder_right_delta;
extern volatile int32_t encoder_left_speed_cps;
extern volatile int32_t encoder_right_speed_cps;

void Encoder_Speed_Init(void);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);

#endif
