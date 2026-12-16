#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "vision.h"
static uint8_t img[240][320]; static uint8_t fifo[400000]; static uint8_t raw[CAM_BYTES];
static void make(int pigs, double px[], double py[], int t){
  for(int y=0;y<240;y++)for(int x=0;x<320;x++){ double v=70+15*sin(x*0.15)*cos(y*0.11)+ (rand()%7-3);
    for(int k=0;k<pigs;k++){double d=hypot(x-px[k],y-py[k]); if(d<14) v=200;} img[y][x]=(uint8_t)v; }
  /* FIFO bytes with drops: in the first half of each line every other chroma byte lost, plus jitter */
  int n=0;
  for(int y=0;y<240;y++){
    for(int x=0;x<320;x+=2){
      uint8_t b[4]={128,img[y][x],128,img[y][x+1]};
      for(int k=0;k<4;k++){ int drop = (x<160 && (k==0||k==2)) || (rand()%300==0); if(!drop) fifo[n++]=b[k]; }
    }
  }
  while(n<400000) fifo[n++]=0;
  for(int i=0;i<CAM_BYTES;i++){int s=0; for(int k=0;k<8;k++) s+=fifo[8*i+k]; raw[i]=(uint8_t)((s+4)>>3);}
}
static uint8_t temp[VISION_TEMP_BYTES] __attribute__((aligned(4)));

int main(){
  Scene sc; memset(&sc,0,sizeof sc);
  double px[3]={60,200,280}, py[3]={50,120,200};
  uint32_t now=0;
  for(int f=0;f<25;f++){ make(0,px,py,f); vision_process(raw,temp,now,&sc); now+=100; }
  for(int f=0;f<315;f++){ make(3,px,py,f); vision_process(raw,temp,now,&sc); now+=100;
    if(f%15==0){ printf("f%3d:",f); for(int i=0;i<sc.count;i++) printf(" [%d %.1f,%.1f c%d i%d]",sc.pigs[i].id,sc.pigs[i].x_cm,sc.pigs[i].y_cm,sc.pigs[i].cells,sc.pigs[i].immobile); printf("\n");} }
}
