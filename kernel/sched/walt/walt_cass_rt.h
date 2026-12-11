#ifndef WALT_CASS_RT_H
#define WALT_CASS_RT_H

#include "walt_direct.h"

/* Mirror cass_rt.h: redirect select_task_rq_rt to the WALT handler. */
static inline int walt_cass_select_task_rq_rt(struct task_struct *p,
                              int prev_cpu, int wake_flags)
{
    int new_cpu = prev_cpu;

    walt_select_task_rq_rt(NULL, p, prev_cpu, 0, wake_flags, &new_cpu);
    return new_cpu;
}

#define select_task_rq_rt walt_cass_select_task_rq_rt

#endif /* WALT_CASS_RT_H */
