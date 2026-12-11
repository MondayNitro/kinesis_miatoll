#ifndef WALT_CASS_H
#define WALT_CASS_H

#include "walt_direct.h"

/* CASS-style replacement for select_task_rq_fair(): call original logic via
 * WALT's placement hook handler, which writes the chosen CPU to *new_cpu. */
static inline int walt_cass_select_task_rq_fair(struct task_struct *p,
                        int prev_cpu, int sd_flag, int wake_flags)
{
    int new_cpu = prev_cpu;

    walt_select_task_rq_fair(NULL, p, prev_cpu, sd_flag, wake_flags, &new_cpu);
    return new_cpu;
}

#endif /* WALT_CASS_H */
