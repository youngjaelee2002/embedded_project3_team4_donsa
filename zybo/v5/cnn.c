#include "cnn.h"
#include "trained_weights.h"
#include <math.h>

enum { F=512, TIME=97, MEL=40 };
/* The second layer starts after the first has consumed all input features. */
static union {
    float features[MEL*TIME];
    float second[8*22*16];
} workspace;
/* Big scratch (28,576 B), shared in time - only one user holds it (big-buffer mutex):
 *   CNN front end: FFT real/imag/power, then the first layer output
 *   TDoA after a cough, and the camera DMA frame + vision temporaries */
static float first[19*47*8] __attribute__((aligned(64)));
#define real  (first)
#define imag  (first + F)
#define power (first + 2*F)
_Static_assert(2*F + F/2 + 1 <= 19*47*8, "FFT scratch must fit in the first layer buffer");

/* Scratch shared with the TDoA code. Only valid while the caller owns the CNN
   (the cough task runs CNN and TDoA one after the other). */
void *cnn_scratch(unsigned *bytes) { *bytes = sizeof first; return first; }

/* Radix-2 forward FFT of one Hann-windowed frame. */
static void spectrum(const int16_t *x, float mean) {
    unsigned j=0;
    for(unsigned i=0;i<F;i++){
        real[j]=((float)x[i]*(1.0f/32768.0f)-mean)*hann[i];
        imag[j]=0;
        unsigned bit=F/2;
        while(bit && (j&bit)){j^=bit;bit>>=1;}
        j^=bit;
    }
    for(unsigned len=2;len<=F;len*=2){
        for(unsigned k=0;k<len/2;k++){
            float phase=-6.283185307179586f*k/len;
            float c=cosf(phase), s=sinf(phase);
            for(unsigned a=k;a<F;a+=len){
                unsigned b=a+len/2;
                float r=c*real[b]-s*imag[b], im=s*real[b]+c*imag[b];
                real[b]=real[a]-r; imag[b]=imag[a]-im;
                real[a]+=r; imag[a]+=im;
            }
        }
    }
    for(unsigned i=0;i<=F/2;i++) power[i]=real[i]*real[i]+imag[i]*imag[i];
}

/* NHWC valid convolution. Fuse ReLU and optional 2x2 max pooling
   to avoid storing unpooled activation maps in OCM. */
static void layer(const float *in,int height,int width,int channels,
                  const float *kernel,const float *bias,int filters,
                  int pool,float *out) {
    int h=(height-2)/pool, w=(width-2)/pool;
    for(int y=0;y<h*pool;y++) for(int x=0;x<w*pool;x++){
        float acc[32];
        for(int f=0;f<filters;f++) acc[f]=bias[f];
        const float *weight=kernel;
        for(int dy=0;dy<3;dy++){
            const float *src=in+((y+dy)*width+x)*channels;
            for(int k=0;k<3*channels;k++)
                for(int f=0;f<filters;f++) acc[f]+=src[k]*(*weight++);
        }
        if(pool==1){
            for(int f=0;f<filters;f++) out[f]+=fmaxf(0,acc[f]);
        } else {
            float *dst=out+((y/2)*w+x/2)*filters;
            for(int f=0;f<filters;f++){
                float prev=((x|y)&1)?dst[f]:0;
                dst[f]=fmaxf(prev,acc[f]);
            }
        }
    }
}
float cough_probability(const int16_t x[CNN_SAMPLES]){
    int64_t sum=0;
    for(int i=0;i<CNN_SAMPLES;i++) sum+=x[i];
    float mean=(float)sum/(32768.0f*CNN_SAMPLES);
    float peak=-100;
    for(int t=0;t<TIME;t++){
        spectrum(x+t*160,mean);
        int offset=0;
        for(int m=0;m<MEL;m++){
            float energy=0;
            for(int k=0;k<mel_count[m];k++)
                energy+=power[mel_start[m]+k]*mel_values[offset++];
            float db=10*log10f(fmaxf(energy,1.e-10f));
            workspace.features[m*TIME+t]=db;
            peak=fmaxf(peak,db);
        }
    }
    for(int i=0;i<MEL*TIME;i++)
        workspace.features[i]=(fmaxf(workspace.features[i],peak-80)+31.247591018676758f)/19.71320152282715f;
    layer(workspace.features,40,97,1,arr_0,arr_1,8,2,first);
    layer(first,19,47,8,arr_2,arr_3,16,2,workspace.second);
    float sums[32]={0},logit=arr_7[0];
    layer(workspace.second,8,22,16,arr_4,arr_5,32,1,sums);
    for(int f=0;f<32;f++) logit+=arr_6[f]*(sums[f]/120.0f);
    return 1.0f/(1.0f+expf(-logit));
}

