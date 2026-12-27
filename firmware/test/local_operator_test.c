/* Explicit local-button/receiver fixture, not a physical motion test. */
#include "local_operator.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
int main(int argc,char **argv) {
    const char *mode=argc>1?argv[1]:"forward";cb_local_operator source;cb_mcu m;cb_mcu_output out;
    const cb_mcu_config c={{CB_DT,.5,.8,1.},.15,.012,0.,.2,.8};
    uint32_t tick;double maximum_velocity=0,maximum_yaw=0,maximum_position=0;unsigned epoch_after_stop=0;
    assert(cb_mcu_init(&m,&c,0)==CB_OK);cb_local_operator_init(&source);
    for(tick=1;tick<=2200;tick++) {
        unsigned buttons=tick>=100?(!strcmp(mode,"turn")?2u:1u):0u;
        int enabled=tick>=100;
        if(!strcmp(mode,"prearm")) {buttons=tick<200?1u:tick==200?0u:1u;enabled=tick>=100;}
        if(!strcmp(mode,"release")&&tick>=300)buttons=0;
        if(!strcmp(mode,"prearm")&&tick==199)assert(!source.task_active);
        if(strcmp(mode,"source_loss")||tick<300||tick>600)
            assert(cb_local_operator_tick(&source,&m,77,tick,buttons,enabled,1,0.)==CB_OK);
        assert(cb_mcu_step(&m,tick,0.,0.,0.,&out)==CB_OK);
        if(tick==1100&&strcmp(mode,"prearm")&&strcmp(mode,"source_loss"))assert(!source.task_active);
        maximum_velocity=fmax(maximum_velocity,fabs(out.reference.v));
        maximum_yaw=fmax(maximum_yaw,fabs(out.yaw_rate));maximum_position=fmax(maximum_position,fabs(out.reference.p));
        assert(fabs(out.reference.v)<=.030001&&fabs(out.reference.a)<=.090001&&fabs(out.yaw_rate)<=.120001);
        if(tick==1800)epoch_after_stop=m.epoch;
    }
    if(!strcmp(mode,"turn"))assert(maximum_yaw>.119&&maximum_velocity==0&&maximum_position==0);
    else assert(maximum_velocity>.02&&maximum_position>0);
    if(!strcmp(mode,"source_loss")) {
        assert(m.state==CB_SAFE_HOLD&&m.authority==CB_HARD);
        assert(m.reason==CB_REASON_STARVATION||m.reason==CB_REASON_HEARTBEAT||m.reason==CB_REASON_UNDERRUN);
    } else assert(m.state==CB_LONGITUDINAL_STOP&&m.epoch==epoch_after_stop);
    assert(!source.task_active||!strcmp(mode,"source_loss"));
    puts("Finite local source uses original receiver/Safety; held/expired/released commands do not repeat");return 0;
}
