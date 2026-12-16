#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
float cough_probability(const int16_t *x);
float cough16(const int16_t *x);
static int16_t w[16000];
int main(){ double md=0; srand(1);
 for(int k=0;k<20;k++){ double a=(k+1)*1500; for(int i=0;i<16000;i++) w[i]=(int16_t)(a*sin(i*0.01*(k+1))*exp(-((i-8000)*(i-8000))/(2e6*(k%5+1)))+ (rand()%200-100));
   float p=cough_probability(w), q=cough16(w); if(fabs(p-q)>md) md=fabs(p-q);}
 printf("max diff %g\n",md);}
