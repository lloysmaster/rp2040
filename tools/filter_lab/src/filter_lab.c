#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <math.h>
#include "control/gyro_filter.h"
#include "control/dynamic_sdft.h"
typedef struct { int type; float fs,cutoff,center,q; pt1_t pt1; biquad_t biquad; dyn_sdft_axis_t sdft; } filter_lab_t;
/* 0 bypass, 1 PT1 LPF, 2 biquad LPF, 3 biquad notch, 4 SDFT detector */
void *filter_lab_create(int type,float fs,float cutoff,float center,float q) {
 if (!(fs>0.0f)||!isfinite(fs)) return NULL;
 filter_lab_t *f=calloc(1,sizeof(*f)); if(!f)return NULL;
 f->type=type;f->fs=fs;f->cutoff=cutoff;f->center=center;f->q=q;
 if(type==1)pt1_init(&f->pt1,cutoff,fs);
 if(type==2){biquad_reset(&f->biquad);biquad_set_lowpass(&f->biquad,cutoff,fs);}
 if(type==3){biquad_reset(&f->biquad);biquad_set_notch(&f->biquad,center,q,fs);}
 if(type==4)dyn_sdft_init(&f->sdft,(uint32_t)lrintf(fs));
 return f;
}
void filter_lab_destroy(void *p){free(p);}
void filter_lab_reset(void *p){filter_lab_t*f=p;if(!f)return;
 if(f->type==1)pt1_init(&f->pt1,f->cutoff,f->fs);
 if(f->type==2||f->type==3)biquad_reset(&f->biquad);
 if(f->type==4)dyn_sdft_init(&f->sdft,(uint32_t)lrintf(f->fs));
}
float filter_lab_process(void*p,float input){filter_lab_t*f=p;if(!f||!isfinite(input))return 0;
 const q16_16 x=(q16_16)lrintf(input*65536.0f*100.0f);q16_16 y=x;
 if(f->type==1)y=pt1_apply(&f->pt1,x);
 else if(f->type==2||f->type==3)y=biquad_apply(&f->biquad,x);
 else if(f->type==4)dyn_sdft_push(&f->sdft,x);
 return (float)y/(65536.0f*100.0f);
}
int filter_lab_sdft_peak(void*p,float*hz,float*mag){filter_lab_t*f=p;if(!f||f->type!=4)return 0;
 dyn_sdft_peak_t peak;if(!dyn_sdft_get_peak(&f->sdft,&peak,NULL,NULL))return 0;
 if(hz)*hz=(float)peak.frequency_q16/65536.0f;
 if(mag)*mag=sqrtf((float)peak.magnitude_squared)/(65536.0f*100.0f);return 1;
}
