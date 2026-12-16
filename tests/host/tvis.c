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
  printf("line_len estimate = %.2f samples (expect ~%.2f)\n", sc.line_x100/100.0, (160*1+160*2)/8.0*1.0 /*bytes/8*/ );
  for(int f=0;f<5;f++){ make(3,px,py,f); vision_process(raw,temp,now,&sc); now+=100; }
  printf("pigs=%d smoke_level=%d motion=%d\n",sc.count,sc.smoke_level,sc.motion_cells);
  for(int i=0;i<sc.count;i++) printf(" id %d at (%.1f,%.1f) cm cells %d\n",sc.pigs[i].id,sc.pigs[i].x_cm,sc.pigs[i].y_cm,sc.pigs[i].cells);
  for(int k=0;k<3;k++) printf(" truth (%.1f,%.1f)\n",px[k]/320*40,py[k]/240*60);
  /* immobile after 30 s */
  for(int f=0;f<310;f++){ make(3,px,py,f); vision_process(raw,temp,now,&sc); now+=100; }
  for(int i=0;i<sc.count;i++) printf("after 31s: id %d (%.1f,%.1f) immobile %d\n",sc.pigs[i].id,sc.pigs[i].x_cm,sc.pigs[i].y_cm,sc.pigs[i].immobile);
  /* smoke: raise floor brightness (haze) */
  for(int f=0;f<8;f++){ make(3,px,py,f); for(int i=0;i<CAM_BYTES;i++){int v=raw[i]+25; raw[i]=v>255?255:v;} vision_process(raw,temp,now,&sc); now+=100; }
  printf("haze: smoke=%d level=%d\n",sc.smoke,sc.smoke_level);
  /* print grid ascii */
  const uint8_t *g=vision_grid(); const char *r=" .:-=+*#%@";
  for(int y=0;y<60;y+=4){for(int x=0;x<80;x++) putchar(r[g[y*80+x]*9/253]); putchar('\n');}
}
