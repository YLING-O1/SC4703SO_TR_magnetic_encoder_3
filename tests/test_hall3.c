#include "hall3_encoder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#undef assert
#define assert(x) do { if(!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); exit(1); } } while(0)
#define PI 3.14159265358979323846f
static unsigned tests;
static void wave(const hall3_config_t *c,float deg,uint16_t raw[3])
{
    unsigned i;
    for(i=0;i<3;++i) raw[i]=(uint16_t)lroundf(c->offset[i]+c->cosine[i]*cosf(deg*PI/180)+c->sine[i]*sinf(deg*PI/180));
}
static float angle_error(float a,float b)
{
    float d=fmodf(a-b+540,360)-180; return fabsf(d);
}
static void near(float a,float b,float eps) { if(fabsf(a-b)>=eps) fprintf(stderr,"near: %.6f vs %.6f (eps %.6f), group %u\n",a,b,eps,tests); assert(fabsf(a-b)<eps); }
int main(void)
{
    hall3_config_t c;
    hall3_encoder_t e;
    hall3_result_t r,old;
    hall3_cal_t cal;
    uint16_t raw[3];
    unsigned i;
    hall3_default_config(&c);
    assert(hall3_init(&e,&c)==HALL3_OK);
    wave(&c,0,raw);
    assert(hall3_update(&e,raw,1000,&r)==HALL3_UNCALIBRATED); ++tests;
    c.calibrated=true;
    assert(hall3_init(&e,&c)==HALL3_OK);
    for(i=0;i<3600;++i) {
        wave(&c,(float)i*0.1f,raw);
        assert(hall3_update(&e,raw,(i+1)*1000,&r)==HALL3_OK);
        assert(angle_error(r.magnetic_deg,(float)i*0.1f)<0.05f);
    } ++tests;
    hall3_reset_tracking(&e);
    wave(&c,359,raw); assert(hall3_update(&e,raw,1000,&r)==HALL3_OK);
    wave(&c,1,raw); assert(hall3_update(&e,raw,2000,&r)==HALL3_OK);
    assert(r.magnetic_turns==1); near(r.rpm,333.333f,12); ++tests;
    wave(&c,359,raw); assert(hall3_update(&e,raw,3000,&r)==HALL3_OK);
    assert(r.magnetic_turns==0); assert(r.rpm<0); ++tests;
    old=r; raw[0]=0;
    assert(hall3_update(&e,raw,4000,&r)==HALL3_ADC_RANGE);
    assert(memcmp(&r,&old,sizeof(r))==0); ++tests;
    for(i=0;i<3;++i) raw[i]=2048;
    assert(hall3_update(&e,raw,4000,&r)==HALL3_BAD_FIELD); ++tests;
    wave(&c,359,raw); for(i=0;i<3;++i) raw[i]+=400;
    assert(hall3_update(&e,raw,4000,&r)==HALL3_BAD_MODEL); ++tests;
    wave(&c,180,raw); assert(hall3_update(&e,raw,4000,&r)==HALL3_JUMP); ++tests;
    wave(&c,359,raw); assert(hall3_update(&e,raw,3000,&r)==HALL3_BAD_TIME); ++tests;
    assert(hall3_update(&e,raw,13000,&r)==HALL3_TRACK_LOST);
    assert(hall3_update(&e,raw,14000,&r)==HALL3_TRACK_LOST);
    assert(isnan(hall3_position_mechanical_turns(&e))); ++tests;
    hall3_reset_tracking(&e);
    wave(&c,10,raw); assert(hall3_update(&e,raw,0xFFFFFF00UL,&r)==HALL3_OK);
    wave(&c,11,raw); assert(hall3_update(&e,raw,744,&r)==HALL3_OK);
    near(r.rpm,166.6667f,12); ++tests;
    assert(hall3_zero_here(&e,raw)==HALL3_OK);
    assert(hall3_update(&e,raw,1744,&r)==HALL3_OK);
    assert(angle_error(r.magnetic_deg,0)<0.05f); ++tests;
    c.direction=-1; assert(hall3_init(&e,&c)==HALL3_OK);
    wave(&c,45,raw); assert(hall3_update(&e,raw,1000,&r)==HALL3_OK);
    assert(angle_error(r.magnetic_deg,315)<0.05f); ++tests;
    c.direction=1; c.magnet_pole_pairs=2; assert(hall3_init(&e,&c)==HALL3_OK);
    wave(&c,10,raw); assert(hall3_update(&e,raw,1000,&r)==HALL3_OK);
    wave(&c,12,raw); assert(hall3_update(&e,raw,2000,&r)==HALL3_OK);
    near(r.rpm,166.6667f,12); assert(!r.absolute_mechanical_valid && isnan(r.mechanical_deg)); ++tests;
    hall3_default_config(&c); c.calibrated=true;
    for(i=0;i<3;++i) {
        float phase=(float)i*117+7;
        c.offset[i]=1800+(float)i*90;
        c.cosine[i]=(700+(float)i*130)*cosf(phase*PI/180);
        c.sine[i]=(700+(float)i*130)*sinf(phase*PI/180);
    }
    assert(hall3_init(&e,&c)==HALL3_OK);
    for(i=0;i<720;++i) {
        wave(&c,(float)i*0.5f,raw);
        assert(hall3_update(&e,raw,(i+1)*1000,&r)==HALL3_OK);
        assert(angle_error(r.magnetic_deg,(float)i*0.5f)<0.08f);
    } ++tests;
    /* Min/max calibration with unequal offset/amplitude, nominal phase geometry. */
    for(i=0;i<3;++i) {
        c.cosine[i]=(700+(float)i*130)*cosf((float)i*120*PI/180);
        c.sine[i]=(700+(float)i*130)*sinf((float)i*120*PI/180);
    }
    hall3_cal_begin(&cal);
    for(i=0;i<720;++i) { wave(&c,(float)i*0.5f,raw); hall3_cal_add(&cal,raw); }
    {
        hall3_config_t fitted;
        const float phases[3]={0,120,240};
        hall3_default_config(&fitted);
        assert(hall3_cal_finish(&cal,phases,&fitted)==HALL3_OK);
        assert(fitted.calibrated);
        for(i=0;i<3;++i) near(fitted.offset[i],c.offset[i],1);
        assert(hall3_init(&e,&fitted)==HALL3_OK);
        wave(&c,63,raw); assert(hall3_update(&e,raw,1000,&r)==HALL3_OK);
        assert(angle_error(r.magnetic_deg,63)<0.1f);
        hall3_cal_begin(&cal);
        assert(hall3_cal_finish(&cal,phases,&fitted)==HALL3_BAD_CONFIG);
    } ++tests;
    hall3_default_config(&c); c.calibrated=true;
    c.sine[0]=c.sine[1]=c.sine[2]=0;
    assert(hall3_init(&e,&c)==HALL3_BAD_CONFIG);
    c.max_mechanical_rpm=NAN;
    assert(hall3_init(&e,&c)==HALL3_BAD_CONFIG); ++tests;
    hall3_default_config(&c); c.calibrated=true;
    assert(hall3_init(&e,&c)==HALL3_OK);
    /* 100 revolutions: no accumulating float position drift. */
    for(i=0;i<=36000;++i) {
        wave(&c,(float)(i%360),raw);
        assert(hall3_update(&e,raw,(i+1)*1000,&r)==HALL3_OK);
    }
    assert(fabs(hall3_position_mechanical_turns(&e)-100.0)<0.001); ++tests;
    hall3_reset_tracking(&e);
    wave(&c,0,raw); assert(hall3_update(&e,raw,1000,&r)==HALL3_OK);
    wave(&c,1,raw); assert(hall3_update(&e,raw,2000,&r)==HALL3_OK);
    {
        float previous=r.rpm_filtered;
        assert(hall3_update(&e,raw,3000,&r)==HALL3_OK);
        near(r.rpm,0,0.001f);
        assert(r.rpm_filtered>0 && r.rpm_filtered<previous);
        near(r.rpm_filtered,previous*(20.0f/21.0f),0.01f);
    } ++tests;
    printf("PASS: %u test groups (including 40,000+ synthetic samples)\n",tests);
    return 0;
}
