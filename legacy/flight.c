#include "flight.h"
#include <math.h>

static float limit(float v,float m) {return v>m?m:v< -m?-m:v;}
static float absf(float v) { return v < 0.0f ? -v : v; }

static void zero(FC *f) {
    f->integral=(Vec){0,0,0};
    for(int i=0;i<4;i++) f->motor[i]=0;
}

void stop(FC *f) { f->mode=LOCKED; zero(f); }

uint8_t crc8(const uint8_t *p,int n) {
    uint8_t c=0;
    while(n--) {
        c^=*p++;
        for(int i=0;i<8;i++) c=(uint8_t)((c<<1)^((c&128)?7:0));
    }
    return c;
}

bool receive(FC *f,const uint8_t p[PACKET_SIZE],uint32_t now) {
    if(p[0]!=0xa5 || p[1]!=0x51 || crc8(p,8)!=p[8]) return false;
    Command c={p[2],p[3],(int8_t)p[4],(int8_t)p[5],(int8_t)p[6],false};
    if(p[7]>1 || c.throttle>100 ||
       c.roll < -100 || c.roll>100 ||
       c.pitch < -100 || c.pitch>100 ||
       c.yaw < -100 || c.yaw>100) return false;
    c.arm = p[7] != 0;
    if(f->have_rx && now-f->last_rx>=RX_TIMEOUT_US) { stop(f); f->have_rx=false; }
    uint8_t advance=(uint8_t)(c.seq-f->cmd.seq);
    if(f->have_rx && (!advance || advance>127)) return false;
    f->have_rx=true; f->last_rx=now; f->cmd=c;
    if(!c.arm) stop(f);
    return true;
}

static float rate_pi(float e,float *i,float kp,float ki,float dt) {
    *i=limit(*i+ki*e*dt,RATE_INTEGRAL_LIMIT);
    return limit(kp*e+*i,RATE_OUTPUT_LIMIT);
}

void update(FC *f,Sample s,bool healthy,uint32_t now,uint32_t dt_us) {
    if(!healthy || dt_us>8000 || dt_us<2000) { stop(f); return; }
    float dt=dt_us*1e-6f;
    Vec a=s.a, g=s.g;
    float n=a.x*a.x+a.y*a.y+a.z*a.z;
    if(!(n>0.02f && n<IMU_MAX_ABS_G*IMU_MAX_ABS_G) ||
       !(absf(g.x)<IMU_MAX_ABS_GYRO_DPS &&
         absf(g.y)<IMU_MAX_ABS_GYRO_DPS &&
         absf(g.z)<IMU_MAX_ABS_GYRO_DPS)) {stop(f);return;}

    /*
     * Complementary attitude filter. Body X is forward, Y is left, Z is up.
     * Gyro Y is positive for nose-down, so the nose-up pitch estimate uses
     * -g.y. Under high acceleration the accelerometer correction is skipped.
     */
    f->roll+=g.x*dt;
    f->pitch-=g.y*dt;
    if(n>0.72f && n<1.32f) {
        float k=dt/(IMU_FILTER_TAU_S+dt);
        f->roll+=k*(57.29578f*atan2f(a.y,a.z)-f->roll);
        f->pitch+=k*(-57.29578f*atan2f(a.x,sqrtf(a.y*a.y+a.z*a.z))-f->pitch);
    }
    if(!f->have_rx || now-f->last_rx>=RX_TIMEOUT_US) {stop(f); f->have_rx=false; return;}
    if(!(absf(f->roll)<IMU_TILT_LIMIT_DEG && absf(f->pitch)<IMU_TILT_LIMIT_DEG && a.z>0)) {stop(f);return;}

    Command c=f->cmd;
    bool level_ok=absf(f->roll)<8.0f && absf(f->pitch)<8.0f && a.z>IMU_ARM_Z_MIN;
    bool neutral=c.throttle==0 && !c.roll && !c.pitch && !c.yaw && level_ok;
    if(!c.arm) {stop(f); if(neutral) f->mode=READY; return;}

    if(f->mode!=ARMED) {
        zero(f);
        if(!neutral) {stop(f);return;}
        if(f->mode==READY) {f->mode=HOLD; f->hold_start=now;}
        if(f->mode==HOLD && now-f->hold_start>=ARM_HOLD_US) f->mode=ARMED;
        return;
    }

    if(c.throttle<=2) {zero(f);return;}
    float t=c.throttle*0.01f*MAX_THROTTLE;
    float max_angle=MAX_TILT_DEG*0.01f;
    float roll_des=ANGLE_P*(max_angle*c.roll-f->roll);
    float pitch_des=ANGLE_P*(max_angle*c.pitch-f->pitch);
    float roll_err=roll_des-g.x;
    float pitch_err=pitch_des+g.y; // nose-up rate is -gyro.y
    float yaw_err=YAW_RATE_MAX_DPS*0.01f*c.yaw+g.z; // yaw-right rate is -gyro.z

    float r=rate_pi(roll_err,&f->integral.x,ROLL_PITCH_RATE_KP,ROLL_PITCH_RATE_KI,dt);
    float p=rate_pi(pitch_err,&f->integral.y,ROLL_PITCH_RATE_KP,ROLL_PITCH_RATE_KI,dt);
    float y=rate_pi(yaw_err,&f->integral.z,YAW_RATE_KP,YAW_RATE_KI,dt);

    /*
     * Positive commands are: roll right, pitch nose-up, yaw nose-right.
     * Looking down, props turn FL=CW, FR=CCW, RR=CW, RL=CCW.
     * Mixer outputs: r>0 raises left pair, p>0 raises front pair (nose up),
     * y>0 raises the CCW pair (clockwise reaction, nose right).
     */
    float mix[]={r+p-y, -r+p+y, -r-p-y, r-p+y};
    float scale=1.0f;
    for(int i=0;i<4;i++) {
        if(mix[i]*scale < -t) scale=-t/mix[i];
        if(mix[i]*scale > MAX_OUTPUT-t) scale=(MAX_OUTPUT-t)/mix[i];
    }
    for(int i=0;i<4;i++) {
        float v=t+scale*mix[i];
        f->motor[i]=(uint16_t)(v>0 ? v*1000.0f+0.5f : 0);
    }
}
