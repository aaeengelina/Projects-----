int main(void){
 g_bal.theta_ref=.5f;g_bal.u_theta=-123;g_bal.upright.flag=1;
 htim1.ccr[0]=htim1.ccr[1]=123;test_gpioa.output=GPIO_PIN_10;tim4_callback_count=9;
 Balance_PublishTelemetry(-1.25f,2.5f,80,1);
 tick=99;UART_Debug_Update();assert(!sends);
 tick=100;UART_Debug_Update();assert(sends==1);
 assert(strcmp(sent_text,"pitch=-1.25,gyro=2.50,ref=0.50,pwm_cmd=-123,run=1,valid=1,age_ms=20,stop=none,trip_pitch=0.00,trip_age_ms=0,tim4=9,pwm_a=123,pwm_b=123,stby=1\r\n")==0);
 /* Even direct changes to g_bal must not rewrite the published control record. */
 g_bal.theta_ref=9;g_bal.u_theta=999;g_bal.upright.flag=0;
 tick=200;UART_Debug_Update();assert(sends==1);assert(!memcmp(active_buffer,sent_text,active_length));
 huart3.gState=HAL_UART_STATE_READY;tick=300;UART_Debug_Update();assert(sends==2);
 assert(strstr(sent_text,"ref=0.50,pwm_cmd=-123,run=1")!=NULL);
 g_bal.u_theta=0;g_bal.stop_reason=BALANCE_STOP_ANGLE;g_bal.stop_pitch_deg=12;
 g_bal.stop_sample_age_ms=10;htim1.ccr[0]=htim1.ccr[1]=0;
 Balance_PublishTelemetry(12.0f,1.0f,350,1);
 huart3.gState=HAL_UART_STATE_READY;tick=400;UART_Debug_Update();assert(sends==3);
 assert(strstr(sent_text,"pitch=12.00,gyro=1.00,ref=9.00,pwm_cmd=0,run=0,valid=1,age_ms=50")!=NULL);
 assert(strstr(sent_text,"stop=angle,trip_pitch=12.00,trip_age_ms=10,tim4=9,pwm_a=0,pwm_b=0,stby=1")!=NULL);
 g_bal.stop_reason=BALANCE_STOP_NONE; /* Live state must not overwrite the published trip. */
 huart3.gState=HAL_UART_STATE_READY;tick=UINT32_MAX-10U;UART_Debug_Update();assert(sends==4);
 assert(strstr(sent_text,"stop=angle,trip_pitch=12.00")!=NULL);
 huart3.gState=HAL_UART_STATE_READY;tick=88;UART_Debug_Update();assert(sends==4);
 tick=89;UART_Debug_Update();assert(sends==5);
 puts("PASS: serial uses one recorded control cycle; 100ms rate; buffer lifetime; stopped telemetry; tick wraparound");
}
