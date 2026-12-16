#include <stdio.h>
#include "donsa.h"
#include "mq5.h"
int main(){ Mq5Reading r={0}; DsParser ps={0}; int fails=0;
 unsigned seq[]={300,480,484,450,428,427,600,1023,1024};
 int expect[]={0,0,1,1,1,0,1,1,1};
 for(int i=0;i<9;i++){ DsPacket p={DS_MQ5,(uint8_t)i,2,{(uint8_t)seq[i],(uint8_t)(seq[i]>>8)}}, q; uint8_t f[DS_FRAME]; size_t n=ds_encode(&p,f);
   for(size_t k=0;k<n;k++) if(ds_rx(&ps,f[k],&q)==1){ mq5_receive(&r,&q,1000u*i);} 
   int got=r.active; if(got!=expect[i]){printf("raw %u active %d expect %d\n",seq[i],got,expect[i]);fails++;} }
 printf("fresh@8000=%d fresh@9600=%d (expect 1 0)\n",mq5_fresh(&r,8000),mq5_fresh(&r,8600));
 printf("urgent bit=%d raw kept=%u fails=%d\n",!!(DS_MQ5&DS_URGENT),r.raw,fails);}
