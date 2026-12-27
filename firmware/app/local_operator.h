#ifndef CB_LOCAL_OPERATOR_H
#define CB_LOCAL_OPERATOR_H
#include "companionbot/control.h"
/* Plan B's explicitly selected local command source. It feeds the existing
 * receiver/Safety; it is neither an arm authority nor a second controller. */
typedef struct {
    uint32_t sequence, reference_sequence, task_start, task_deadline;
    unsigned previous_buttons, task_button;
    double hold_position;
    int started, task_active;
} cb_local_operator;
void cb_local_operator_init(cb_local_operator *);
int cb_local_operator_tick(cb_local_operator *,cb_mcu *,uint32_t session,
    uint32_t tick,unsigned buttons,int armed,int healthy,double initial_position);
#endif
