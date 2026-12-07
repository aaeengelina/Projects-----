#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "oled.h"
I2C_HandleTypeDef hi2c1;
unsigned mock_bus_busy;
static unsigned bus_state, transfers, fail_at, page, column;
static unsigned one_count,nine_count;
const uint8_t OLED_F8x16[95][16]={['1'-' ']={[0]=0x80},['9'-' ']={[0]=0x40}};
void HAL_Delay(uint32_t t){(void)t;assert(!"Background display must not delay");}
unsigned HAL_I2C_GetState(I2C_HandleTypeDef *bus){(void)bus;return bus_state;}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus,uint16_t addr,uint16_t reg,
 uint16_t as,uint8_t *data,uint16_t size,uint32_t timeout){
 (void)bus;assert(!mock_bus_busy && bus_state==HAL_I2C_STATE_READY);
 assert(addr==OLED_I2C_ADDR && as==I2C_MEMADD_SIZE_8BIT && timeout==1);
 transfers++;
 if(transfers==fail_at)return HAL_ERROR;
 if(reg==OLED_CMD){
  assert(size==3);assert((data[0]&0xF8)==0xB0);assert((data[1]&0xF0)==0x10);
  page=data[0]&7;column=((data[1]&15)<<4)|(data[2]&15);
 }else{
  assert(reg==OLED_DATA && size==8);
  if(page==0 && column==64){
   if(data[0]==1 && data[1]==0)one_count++;
   if(data[0]==0 && data[1]==1)nine_count++;
  }
 }
 return HAL_OK;
}
int main(int argc,char **argv){
 if(argc>1){
  fail_at=(unsigned)atoi(argv[1]);
  OLED_QueueFloat(0,4,1.2f,1);
  OLED_Process();assert(transfers==fail_at);
  for(int n=0;n<100;n++){OLED_QueueFloat(1,4,2.0f,1);OLED_Process();}
  assert(transfers==fail_at);puts("PASS: OLED stops background traffic after a transfer failure");return 0;
 }
 OLED_QueueFloat(4,0,0,1);OLED_QueueFloat(0,16,0,1);OLED_Process();assert(!transfers);
 for(unsigned line=0;line<4;line++)OLED_QueueFloat(line,4,1.2f,1);
 OLED_QueueFloat(0,4,9.9f,1); /* Pending text must not be overwritten. */
 mock_bus_busy=1;OLED_Process();assert(!transfers);mock_bus_busy=0;
 bus_state=1;OLED_Process();assert(!transfers);bus_state=0;
 for(int n=0;n<72;n++){
  unsigned before=transfers;OLED_Process();assert(transfers-before==2);
 }
 assert(transfers==144 && one_count==1 && !nine_count);
 OLED_Process();assert(transfers==144);
 OLED_QueueFloat(0,4,9.9f,1);
 for(int n=0;n<18;n++){OLED_Process();}
 assert(nine_count==1);
 unsigned before=transfers;
 OLED_QueueFloat(0,15,1.2f,1); /* Right edge: display only one character. */
 OLED_Process();OLED_Process();OLED_Process();assert(transfers-before==4);
 puts("PASS: OLED bounded half-character steps; BUSY skip; pending-frame stability; completion; right-edge clipping");
}
