#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "balance.h"
#include "tb6612.h"
#include "encoder.h"
UART_HandleTypeDef huart3;
TIM_HandleTypeDef htim1;
GPIO_TypeDef test_gpioa, test_gpiob;
TB6612_Device_t g_tb6612 = {
 .stby_port=GPIOA, .stby_pin=GPIO_PIN_10,
 .motor_a={.htim=&htim1,.channel=TIM_CHANNEL_1},
 .motor_b={.htim=&htim1,.channel=TIM_CHANNEL_2}
};
volatile uint32_t tim4_callback_count;
static uint32_t tick,mask;
static unsigned sends;
static uint8_t *active_buffer;
static uint16_t active_length;
static char sent_text[320];
int HAL_GPIO_ReadPin(GPIO_TypeDef *port,uint16_t pin){return (port->output&pin)!=0;}
uint32_t HAL_GetTick(void){return tick;}
uint32_t __get_PRIMASK(void){return mask;}
void __disable_irq(void){mask=1;}
void __set_PRIMASK(uint32_t value){mask=value;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,uint8_t *data,uint16_t len){
 assert(!mask && uart->gState==HAL_UART_STATE_READY && len<sizeof(sent_text));
 active_buffer=data;active_length=len;memcpy(sent_text,data,len);sent_text[len]=0;
 uart->gState=1;sends++;return HAL_OK;
}
