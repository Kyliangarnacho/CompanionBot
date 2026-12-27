/* Same app and original receiver with explicit fake HAL/board at the edge. */
#define main inherited_app_fixture_main
#include "app_host_test.c"
#undef main
static unsigned buttons;
unsigned cb_board_local_buttons(void) {return buttons;}
int main(void) {
    unsigned i,before;cb_frame f={0};
    test_arm=0;cb_app_init();
    for(i=0;i<20;i++)release();
    assert(!armed&&!writes&&mcu.has_active&&mcu.has_next&&mcu.has_heartbeat);
    test_arm=1;release();assert(armed);
    buttons=1;
    for(i=0;i<300;i++)release();
    assert(command.reference.v>.02&&armed&&writes>0);
    buttons=0;release();assert(mcu.state==CB_BRAKING&&mcu.authority==CB_LONGITUDINAL);
    for(i=0;i<900;i++)release();
    assert(mcu.state==CB_LONGITUDINAL_STOP&&fabs(command.reference.v)<1e-9);
    before=rejections;f.type=CB_MSG_HEARTBEAT;f.sequence=50000;ingress(&f);
    assert(rejections==before+1&&last_result==CB_INVALID);
    memset(&f,0,sizeof(f));f.type=CB_MSG_SAFETY;f.length=3;f.sequence=50001;
    f.payload[0]=CB_HARD;cb_put_u16(f.payload+1,CB_REASON_PI);ingress(&f);
    assert(mcu.authority==CB_HARD&&mcu.state==CB_SAFE_HOLD);
    buttons=2;
    for(i=0;i<200;i++)release();
    assert(mcu.state==CB_SAFE_HOLD&&!local_operator.task_active);
    puts("Plan B same app: local bounded motion/STOP, UART motion rejected, independent HARD stop retained");return 0;
}
