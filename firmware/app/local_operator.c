#include "local_operator.h"
#include "companionbot/wire.h"
#include <math.h>
#include <string.h>

#define LOCAL_DURATION 1000u /* 2s at the unchanged 500Hz control clock */
static void put_double(uint8_t *p,double value) {
    uint64_t bits;unsigned i;memcpy(&bits,&value,8);
    for(i=0;i<8;i++)p[i]=(uint8_t)(bits>>(8*i));
}
void cb_local_operator_init(cb_local_operator *s) { memset(s,0,sizeof(*s)); }
/* Half-second smoothstep ramp, one second cruise, half-second ramp down.
 * The analytic integral gives a continuous p/v/a reference, bounded at3cm/s.
 * No payload, oracle pose, measured output, or alternate control law enters. */
static void profile(double t,double *distance,double *velocity,double *accel) {
    const double vmax=.03,ramp=.5,cruise=1.;double x;
    if(t<=0){*distance=*velocity=*accel=0;return;}
    if(t<ramp){x=t/ramp;*velocity=vmax*x*x*(3-2*x);*accel=vmax*6*x*(1-x)/ramp;*distance=vmax*ramp*(x*x*x-.5*x*x*x*x);return;}
    if(t<ramp+cruise){*velocity=vmax;*accel=0;*distance=vmax*(ramp*.5+t-ramp);return;}
    if(t<2*ramp+cruise){x=(t-ramp-cruise)/ramp;*velocity=vmax*(1-x*x*(3-2*x));*accel=-vmax*6*x*(1-x)/ramp;*distance=vmax*(ramp*.5+cruise+ramp*(x-x*x*x+.5*x*x*x*x));return;}
    *distance=vmax*(cruise+ramp);*velocity=*accel=0;
}
static int block(cb_local_operator *s,cb_mcu *m,uint32_t session,uint32_t tick,uint32_t start) {
    cb_frame f;unsigned i;memset(&f,0,sizeof(f));f.type=CB_MSG_REFERENCE;f.length=640;
    f.session=session;f.tick=tick;f.sequence=++s->reference_sequence;
    cb_put_u32(f.payload,1);cb_put_u32(f.payload+4,m->epoch);cb_put_u32(f.payload+8,f.sequence);
    cb_put_u32(f.payload+12,start);put_double(f.payload+16,tick*CB_DT);put_double(f.payload+24,CB_DT);
    cb_put_u32(f.payload+32,CB_BLOCK_SAMPLES);
    for(i=0;i<CB_BLOCK_SAMPLES;i++) {
        double distance=0,velocity=0,accel=0;
        if(s->task_active&&s->task_button==1u)profile(((int64_t)start+i-(int64_t)s->task_start)*CB_DT,&distance,&velocity,&accel);
        cb_put_f32(f.payload+40+24*i,(float)(s->hold_position+distance));
        cb_put_f32(f.payload+44+24*i,(float)velocity);cb_put_f32(f.payload+48+24*i,(float)accel);
    }
    return cb_mcu_dispatch(m,&f,session,tick);
}
static int stop(cb_local_operator *s,cb_mcu *m,uint32_t tick) {
    s->task_active=0;s->hold_position=m->has_last?m->output.reference.p:s->hold_position;
    return cb_mcu_safety(m,++s->sequence,CB_LONGITUDINAL,CB_REASON_PI,tick);
}
int cb_local_operator_tick(cb_local_operator *s,cb_mcu *m,uint32_t session,
    uint32_t tick,unsigned buttons,int armed,int healthy,double initial_position) {
    unsigned rising=(buttons&3u)&~s->previous_buttons;int result;
    s->previous_buttons=buttons&3u;
    if(!healthy||!isfinite(initial_position)) {
        if(s->task_active)(void)stop(s,m,tick);
        return CB_OK; /* No source heartbeat: original timeout/IWDG remains. */
    }
    if(!s->started){s->started=1;s->hold_position=initial_position;}
    if(tick>=UINT32_MAX-1100u||s->sequence>=UINT32_MAX-4u)return CB_STALE;
    /* Original receiver faults own HARD stops. Restoring this source never
     * retries an expired local task or downgrades the independent stop. */
    if(s->task_active&&m->state!=CB_NORMAL&&m->authority==CB_HARD)s->task_active=0;
    if((result=cb_mcu_heartbeat(m,++s->sequence,tick))!=CB_OK)return result;
    if(s->task_active&&((buttons&s->task_button)==0u||buttons==3u||tick>=s->task_deadline)) {
        if((result=stop(s,m,tick))!=CB_OK)return result;
    }
    /* A press before physical arm, a held button after expiry, and a new press
     * while braking never start a delayed task. A fresh post-stop edge is needed. */
    if(!s->task_active&&armed&&(rising==1u||rising==2u)&&buttons!=3u&&
       (m->state==CB_NORMAL||m->state==CB_LONGITUDINAL_STOP)) {
        s->hold_position=m->has_last?m->output.reference.p:initial_position;
        s->task_active=1;s->task_button=rising;
        s->task_deadline=tick+LOCAL_DURATION;
        s->task_start=m->state==CB_NORMAL?(m->has_next?m->next.start_tick+CB_BLOCK_SAMPLES:m->active.start_tick+CB_BLOCK_SAMPLES):tick+1u;
        if(m->state==CB_LONGITUDINAL_STOP) {
            if((result=block(s,m,session,tick,tick+1u))!=CB_OK)return result;
            if((result=cb_mcu_resume(m,++s->sequence,m->epoch,CB_LONGITUDINAL,tick))!=CB_OK)return result;
        }
    }
    if((result=cb_mcu_yaw(m,++s->sequence,s->task_active&&s->task_button==2u?.12:0.,tick))!=CB_OK)return result;
    if(m->state!=CB_NORMAL)return CB_OK;
    if(!m->has_active&&((result=block(s,m,session,tick,tick))!=CB_OK))return result;
    if(!m->has_next)return block(s,m,session,tick,m->active.start_tick+CB_BLOCK_SAMPLES);
    return CB_OK;
}
