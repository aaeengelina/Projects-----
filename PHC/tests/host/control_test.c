#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "mpu6050.h"
#include "balance.h"
#include "encoder.h"
#include "tb6612.h"
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim1, htim2, htim3, htim4={.Instance=TIM4};
GPIO_TypeDef test_gpioa, test_gpiob;
TB6612_Device_t g_tb6612;
static uint32_t tick, irq_mask;
static int calibrating, cal_mode, cal_reads, read_fail, inject_before_publish;
static uint8_t who_am_i=0x68, write_fail_reg;
static HAL_StatusTypeDef read_status=HAL_ERROR;
static int16_t accel_y=1638, accel_z=16384, gyro_x=131;
static int32_t pwm[2];
static unsigned speed_calls;
static MPU6050_ControlSample old_sample;
static void near(float a,float b){assert(fabsf(a-b)<0.0002f);}
uint32_t __get_PRIMASK(void){return irq_mask;}
void __disable_irq(void){irq_mask=1;}
void __set_PRIMASK(uint32_t value){irq_mask=value;}
uint32_t HAL_GetTick(void){
 if(inject_before_publish){
  inject_before_publish=0; assert(irq_mask==0);
  MPU6050_ControlSample s=MPU6050_GetControlSample();
  near(s.pitch_deg,old_sample.pitch_deg); near(s.gyro_dps,old_sample.gyro_dps);
  assert(s.sample_tick==old_sample.sample_tick);
  HAL_TIM_PeriodElapsedCallback(&htim4);
  BalanceTelemetry_t t=Balance_GetTelemetry();
  near(t.pitch_deg,old_sample.pitch_deg); near(t.gyro_dps,old_sample.gyro_dps);
 }
 return tick;
}
void HAL_Delay(uint32_t ms){assert(!irq_mask);tick+=ms;}
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *b){(void)b;return 4U;}
int HAL_GPIO_ReadPin(GPIO_TypeDef *p,uint16_t pin){(void)p;(void)pin;return 0;}
static void put16(uint8_t *p,int16_t v){p[0]=(uint16_t)v>>8;p[1]=(uint8_t)v;}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *b,uint16_t a,uint16_t reg,
 uint16_t as,uint8_t *d,uint16_t n,uint32_t timeout){
 (void)b;(void)a;(void)as;(void)timeout;assert(!irq_mask);
 if(read_fail)return read_status;
 memset(d,0,n);
 if(reg==WHO_AM_I_REG){d[0]=who_am_i;return HAL_OK;}
 assert(reg==ACCEL_XOUT_H_REG && n==14);
 if(calibrating){
  cal_reads++;
  if(cal_mode==1 || (cal_mode==2 && cal_reads<=100) ||
     (cal_mode==3 && cal_reads<=101) || (cal_mode==4 && cal_reads>1))return HAL_ERROR;
  put16(d+4,(cal_mode==9 || (cal_mode==12 && cal_reads==10))?0:16384);
  if(cal_mode==11)put16(d+4,32767);
  put16(d+8,(cal_reads&1)?-65:-66);
  if(cal_mode==5)put16(d+8,262);
  if(cal_mode==6)put16(d+8,(cal_reads&1)?-131:131);
  if(cal_mode==7)put16(d+2,(cal_reads&1)?-1638:1638);
  if(cal_mode==8)put16(d+12,(cal_reads&1)?-131:131);
  if(cal_mode==10)put16(d+8,4000);
 }else{put16(d+2,accel_y);put16(d+4,accel_z);put16(d+8,gyro_x);}
 return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *b,uint16_t a,uint16_t r,
 uint16_t as,uint8_t *d,uint16_t n,uint32_t t){
 (void)b;(void)a;(void)as;(void)d;(void)n;(void)t;assert(!irq_mask);
 return r==write_fail_reg?HAL_ERROR:HAL_OK;
}
void TB6612_SetSpeed(TB6612_Device_t *d,TB6612_Channel_t ch,int32_t value){(void)d;pwm[ch]=value;speed_calls++;}
void TB6612_Stop(TB6612_Device_t *d,TB6612_Channel_t ch,TB6612_StopMode_t m){(void)d;assert(m==TB6612_BRAKE);pwm[ch]=0;}
void TB6612_Enable(TB6612_Device_t *d,uint8_t e){(void)d;assert(e==1);}
static HAL_StatusTypeDef calibrate(int mode){calibrating=1;cal_mode=mode;cal_reads=0;
 HAL_StatusTypeDef s=MPU6050_CalibrateGyro();calibrating=0;return s;}
static MPU6050_StartupDiagnostic expect_reason(const char *reason){
 MPU6050_StartupDiagnostic d=MPU6050_GetStartupDiagnostic();
 assert(strcmp(d.reason,reason)==0);return d;}
int main(void){
 Encoder_Speed_Init();g_bal.upright.kp=20;g_bal.upright.kd=.5f;g_bal.upright.flag=1;
 HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag);
 assert(tim4_callback_count==1 && g_bal.stop_reason==BALANCE_STOP_IMU_INVALID);
 g_bal.stop_reason=BALANCE_STOP_NONE; /* Simulate a fresh, armed startup. */
 read_fail=1;read_status=HAL_TIMEOUT;
 assert(MPU6050_Init()==HAL_ERROR);
 MPU6050_StartupDiagnostic d=expect_reason("who_am_i_read");
 assert(d.hal_status==HAL_TIMEOUT && d.i2c_error==4U && d.reg==WHO_AM_I_REG && d.who_am_i==0xFF);
 read_fail=0;read_status=HAL_ERROR;who_am_i=0x70;
 assert(MPU6050_Init()==HAL_ERROR);d=expect_reason("who_am_i_mismatch");
 assert(d.hal_status==HAL_OK && d.who_am_i==0x70);near(d.limit,0x68);
 who_am_i=0x68;
 const uint8_t init_regs[]={PWR_MGMT_1_REG,SMPLRT_DIV_REG,ACCEL_CONFIG_REG,GYRO_CONFIG_REG};
 for(unsigned i=0;i<sizeof(init_regs)/sizeof(init_regs[0]);i++){
  write_fail_reg=init_regs[i];assert(MPU6050_Init()==HAL_ERROR);
  d=expect_reason("register_write");assert(d.reg==write_fail_reg && d.i2c_error==4U);
 }
 write_fail_reg=0;assert(MPU6050_Init()==HAL_OK);expect_reason("ok");
 assert(calibrate(0)==HAL_OK);near(gyro_bias[0],-.5f);
 assert(calibrate(1)==HAL_ERROR);near(gyro_bias[0],-.5f);
 d=expect_reason("too_few_samples");assert(d.sample_count==0 && d.hal_status==HAL_ERROR && d.i2c_error==4U);
 assert(d.attempts==1000 && d.read_failures==1000 && d.elapsed_ms==1050);
 assert(calibrate(2)==HAL_OK);near(gyro_bias[0],-.5f); /* 900 valid. */
 d=expect_reason("ok");assert(d.sample_count==900 && d.read_failures==100 && d.hal_status==HAL_ERROR);
 near(d.gyro_mean_dps[0],-.5f);assert(d.gyro_stddev_dps[0]>0 && d.gyro_stddev_dps[0]<.25f);
 assert(calibrate(3)==HAL_ERROR); /* 899 valid. */
 d=expect_reason("too_few_samples");assert(d.sample_count==899 && d.read_failures==101);near(d.limit,900);
 assert(calibrate(4)==HAL_ERROR); /* One valid. */
 d=expect_reason("too_few_samples");assert(d.sample_count==1);near(d.gyro_stddev_dps[0],0);
 assert(calibrate(5)==HAL_OK);near(gyro_bias[0],2.0f); /* Stable non-zero bias. */
 assert(calibrate(6)==HAL_ERROR);near(gyro_bias[0],2.0f);
 d=expect_reason("gyro_stddev_dps");assert(d.axis=='X');near(d.limit,.25f);assert(d.value>d.limit);
 assert(d.sample_count==1000 && d.read_failures==0 && d.hal_status==HAL_OK && d.i2c_error==0);
 assert(calibrate(7)==HAL_ERROR);
 d=expect_reason("accel_stddev_g");assert(d.axis=='Y');near(d.limit,.02f);assert(d.value>d.limit);
 assert(calibrate(8)==HAL_ERROR);
 d=expect_reason("gyro_stddev_dps");assert(d.axis=='Z');assert(d.gyro_stddev_dps[2]>.25f);
 assert(calibrate(9)==HAL_ERROR);
 d=expect_reason("accel_norm_g");near(d.value,0);near(d.limit,.8f);
 assert(d.attempts==1 && d.sample_count==0 && d.elapsed_ms==51);
 assert(calibrate(10)==HAL_ERROR);
 d=expect_reason("gyro_bias_dps");assert(d.axis=='X');near(d.limit,25);assert(d.value>d.limit);
 assert(calibrate(11)==HAL_ERROR);d=expect_reason("accel_norm_g");
 near(d.limit,1.2f);assert(d.value>1.2f);near(d.last_accel_g[2],32767.0f/16384.0f);
 assert(calibrate(12)==HAL_ERROR);d=expect_reason("accel_norm_g");
 assert(d.attempts==10 && d.sample_count==9 && d.elapsed_ms==60);
 near(d.last_accel_norm_g,0);near(gyro_bias[0],2.0f);assert(d.gyro_stddev_dps[0]>0);
 assert(calibrate(0)==HAL_OK);
 d=expect_reason("ok");assert(d.sample_count==1000 && d.hal_status==HAL_OK && d.i2c_error==0U && d.who_am_i==0x68);
 assert(d.attempts==1000 && d.read_failures==0 && d.elapsed_ms==1050);
 near(d.last_accel_norm_g,1.0f);near(d.gyro_mean_dps[0],-.5f);near(d.accel_stddev_g[2],0);
 tick=10000;assert(MPU6050_ReadData()==HAL_OK);
 old_sample=MPU6050_GetControlSample();assert(old_sample.valid);
 near(old_sample.pitch_deg,atan2f(1638.0f,16384.0f)*57.29577951308232f);
 near(old_sample.gyro_dps,1.5f);
 irq_mask=1;MPU6050_GetControlSample();Balance_GetTelemetry();assert(irq_mask==1);irq_mask=0;
 g_bal.upright.flag=1;HAL_TIM_PeriodElapsedCallback(&htim4);
 BalanceTelemetry_t t=Balance_GetTelemetry();near(t.pitch_deg,old_sample.pitch_deg);
 near(t.pwm_cmd,(float)pwm[0]);assert(t.run);
 pitch=-88;MyData.Gyro_X=999;HAL_TIM_PeriodElapsedCallback(&htim4);
 t=Balance_GetTelemetry();near(t.pitch_deg,old_sample.pitch_deg);
 pitch=old_sample.pitch_deg;tick+=10;accel_y=1200;gyro_x=262;inject_before_publish=1;
 assert(MPU6050_ReadData()==HAL_OK);
 MPU6050_ControlSample s=MPU6050_GetControlSample();near(s.gyro_dps,2.5f);
 t=Balance_GetTelemetry();assert(t.sample_tick==old_sample.sample_tick); /* New sample cannot alter prior control record. */
 HAL_TIM_PeriodElapsedCallback(&htim4);t=Balance_GetTelemetry();
 assert(t.sample_tick==s.sample_tick);near(t.pitch_deg,s.pitch_deg);near(t.gyro_dps,s.gyro_dps);near(t.pwm_cmd,(float)pwm[0]);
 tick=s.sample_tick+MPU6050_CONTROL_TIMEOUT_MS;HAL_TIM_PeriodElapsedCallback(&htim4);assert(g_bal.upright.flag);
 tick++;HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag&&!pwm[0]&&!pwm[1]);
 t=Balance_GetTelemetry();assert(!t.run&&t.pwm_cmd==0);
 assert(t.stop_reason==BALANCE_STOP_IMU_TIMEOUT && t.stop_sample_age_ms==51);
 float first_stop_pitch=t.stop_pitch_deg;
 tick+=10;assert(MPU6050_ReadData()==HAL_OK);
 unsigned before=speed_calls;HAL_TIM_PeriodElapsedCallback(&htim4);assert(speed_calls==before);
 t=Balance_GetTelemetry();assert(t.stop_reason==BALANCE_STOP_IMU_TIMEOUT);near(t.stop_pitch_deg,first_stop_pitch);
 read_fail=1;assert(MPU6050_ReadData()==HAL_ERROR);read_fail=0;
 accel_y=0;accel_z=-16384;tick+=10;
 assert(MPU6050_ReadData()==HAL_ERROR);assert(!MPU6050_GetControlSample().valid);
 g_bal.stop_reason=BALANCE_STOP_NONE;g_bal.upright.flag=1;
 HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag);
 assert(Balance_GetTelemetry().stop_reason==BALANCE_STOP_IMU_INVALID);
 accel_z=0;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);
 accel_z=32767;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);
 accel_y=0;accel_z=16384;tick+=10;assert(MPU6050_ReadData()==HAL_OK);
 read_fail=1;tick+=10;assert(MPU6050_ReadData()==HAL_ERROR);read_fail=0;
 g_bal.upright.flag=1;HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag);
 tick=UINT32_MAX-5U;assert(MPU6050_ReadData()==HAL_OK);g_bal.upright.flag=1;tick=4;
 HAL_TIM_PeriodElapsedCallback(&htim4);assert(g_bal.upright.flag);
 assert(MPU6050_ReadData()==HAL_OK); /* 10 ms across wrap. */
 assert(MPU6050_ReadData()==HAL_ERROR); /* Zero dt. */
 accel_y=6000;tick+=10;assert(MPU6050_ReadData()==HAL_OK);g_bal.upright.flag=1;
 g_bal.stop_reason=BALANCE_STOP_NONE;
 HAL_TIM_PeriodElapsedCallback(&htim4);assert(!g_bal.upright.flag&&!pwm[0]);
 t=Balance_GetTelemetry();assert(!t.run&&t.pwm_cmd==0);near(t.pitch_deg,MPU6050_GetControlSample().pitch_deg);
 assert(t.stop_reason==BALANCE_STOP_ANGLE);near(t.stop_pitch_deg,t.pitch_deg);assert(t.stop_sample_age_ms==0);
 uint32_t callbacks_before=tim4_callback_count;
 TIM_HandleTypeDef unrelated={.Instance=(void*)1};before=speed_calls;
 HAL_TIM_PeriodElapsedCallback(&unrelated);assert(speed_calls==before);
 assert(tim4_callback_count==callbacks_before);
 puts("PASS: sample coherence; matching control telemetry; calibration count, bias, gyro/accel variance; inverted/zero/abnormal frames; fault latch; timeouts; tick wrap");
}
