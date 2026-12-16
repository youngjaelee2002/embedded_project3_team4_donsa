#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "tdoa.h"
#include "config.h"
static double rn(){return rand()/(double)RAND_MAX*2-1;}
static int16_t snap[TDOA_N][3]; static float scratch[4*TDOA_N*2];
int main(){
  const double mic[3][2]={{MIC1_X_CM,MIC1_Y_CM},{MIC2_X_CM,MIC2_Y_CM},{MIC3_X_CM,MIC3_Y_CM}};
  double pts[][2]={{8,8},{20,30},{30,50},{10,45},{35,10},{5,55},{20,5}};
  int OS=16, L=TDOA_N*OS+4000; static double src[TDOA_N*16+4000];
  double worst=0;
  for(int p=0;p<7;p++){
    srand(p+3);
    /* band-limited burst at oversampled rate */
    double lp=0; for(int i=0;i<L;i++){ double v=rn(); lp=lp*0.9+v*0.1; src[i]=lp*(i>1500&&i<6500?1:0.02);}
    for(int m=0;m<3;m++){
      double dx=pts[p][0]-mic[m][0], dy=pts[p][1]-mic[m][1], dz=SOURCE_Z_CM-MIC_Z_CM;
      double r=sqrt(dx*dx+dy*dy+dz*dz); double dsamp=r/34300.0*AUDIO_HZ*OS;
      for(int i=0;i<TDOA_N;i++){ double pos=i*OS+1000-dsamp; int k=(int)pos; double f=pos-k; double v=src[k]*(1-f)+src[k+1]*f; snap[i][m]=(int16_t)(v*20000+rn()*300);}
    }
    TdoaResult r; tdoa_locate(snap,scratch,sizeof scratch,&r);
    double e=hypot(r.x_cm-pts[p][0],r.y_cm-pts[p][1]); if(e>worst)worst=e;
    printf("true (%4.1f,%4.1f) -> est (%4.1f,%4.1f) err %.1f cm  fit %.2f\n",pts[p][0],pts[p][1],r.x_cm,r.y_cm,e,r.error_cm);
  }
  printf("worst %.1f cm\n",worst);
}
