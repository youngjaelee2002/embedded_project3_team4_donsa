#pragma once
#include <stdint.h>
#include <string.h>
enum { PROBE=4, N=256, CH=3 };
typedef struct { uint32_t level[3],clip[3],peak[3]; } Meter;
typedef struct { Meter early; unsigned choice; uint32_t noise[3]; } Selector;

/* 24-bit signed I2S -> centered mean square in 16-bit units. */
static Meter measure(const int32_t p[N][CH]){
    Meter m={0};
    for(unsigned c=0;c<CH;c++){
        int32_t sum=0;
        uint64_t sq=0;
        for(unsigned i=0;i<N;i++){
            int32_t x=p[i][c],v=x/256;
            unsigned a=x<0?(unsigned)(-x):(unsigned)x;
            if(a>m.peak[c]) m.peak[c]=a;
            m.clip[c]+=a>=8300000;
            sum+=v;
            sq+=(int64_t)v*v;
        }
        m.level[c]=(sq-((int64_t)sum*sum)/N)/N;
    }
    return m;
}
static void add_meter(Meter *a,const Meter *b){
    for(unsigned c=0;c<CH;c++){
        a->level[c]+=b->level[c]/PROBE;
        a->clip[c]+=b->clip[c];
        if(a->peak[c]<b->peak[c]) a->peak[c]=b->peak[c];
    }
}
static unsigned choose(Selector *s){
    uint64_t best=0;
    unsigned pick=s->choice;
    for(unsigned c=0;c<CH;c++){
        uint32_t v=s->early.level[c],n=s->noise[c];
        /* Penalize persistent noise, limit gain for quiet or missing inputs. */
        uint64_t q=((uint64_t)v<<20)/(64+n);
        if(s->early.clip[c]>=10) q=0;
        if(q>best){best=q;pick=c;}
    }
    return s->choice=pick;
}
static void update_floor(Selector *s,const Meter *m){
    for(unsigned c=0;c<CH;c++){
        uint32_t v=m->level[c],n=s->noise[c];
        if(v<n) n-=(n-v+3)/4;
        else {uint32_t step=(v-n)/128,cap=1+n/32;n+=step<cap?step:cap;}
        s->noise[c]=n;
    }
}
