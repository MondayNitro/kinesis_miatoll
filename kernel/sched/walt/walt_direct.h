#ifndef WALT_DIRECT_H
#define WALT_DIRECT_H

/* Direct-call declarations for the CASS-style standalone port. */

extern void long_running_rt_task_notifier(void *unused, struct rq *rq);
extern void walt_account_irq(void *unused, struct task_struct *curr, int cpu, s64 delta, bool start);
extern void walt_build_perf_domains(void *unused, bool *eas_check);
extern void walt_can_migrate_task(void *unused, struct task_struct *p, int dst_cpu, int *can_migrate);
extern void walt_cfs_replace_next_task_fair(void *unused, struct rq *rq, struct task_struct **p, struct sched_entity **se, bool *repick, bool simple, struct task_struct *prev);
extern void walt_cpu_capacity_show(void *unused, unsigned long *capacity, int cpu);
extern void walt_cpu_cgroup_attach(void *unused, struct cgroup_taskset *tset);
extern void walt_cpu_cgroup_online(void *unused, struct cgroup_subsys_state *css);
extern void walt_dequeue_task(void *unused, struct rq *rq, struct task_struct *p, int flags);
extern void walt_do_sched_yield(void *unused, struct rq *rq);
extern void walt_do_sched_yield_before(void *unused, long *skip);
extern void walt_enqueue_task(void *unused, struct rq *rq, struct task_struct *p, int flags);
extern void walt_find_busiest_queue(void *unused, int dst_cpu, struct sched_group *group, struct cpumask *env_cpus, struct rq **busiest, int *done);
extern void walt_find_new_ilb(void *unused, struct cpumask *nohz_idle_cpus_mask, int *ilb);
extern void walt_flush_task(void *unused, struct task_struct *p);
extern void walt_get_nohz_timer_target(void *unused, int *cpu, bool *done);
extern void walt_is_cpu_allowed(void *unused, struct task_struct *p, int cpu, bool *allowed);
extern void walt_new_task_stats(void *unused, struct task_struct *p);
extern void walt_nohz_balancer_kick(void *unused, struct rq *rq, unsigned int *flags, int *done);
extern void walt_rt_find_lowest_rq(void *unused, struct task_struct *task, struct cpumask *lowest_mask, int ret, int *best_cpu);
extern void walt_rto_next_cpu(void *unused, int rto_cpu, struct cpumask *rto_mask, int *cpu);
extern void walt_sched_cpu_dying(void *unused, int cpu);
extern void walt_sched_cpu_starting(void *unused, int cpu);
extern void walt_sched_exec(void *unused, bool *cond);
extern void walt_sched_fork_init(void *unused, struct task_struct *p);
extern void walt_sched_newidle_balance(void *unused, struct rq *this_rq, struct rq_flags *rf, int *pulled_task, int *done);
extern void walt_schedule(void *unused, struct task_struct *prev, struct task_struct *next, struct rq *rq);
extern void walt_scheduler_tick(void *unused, struct rq *rq);
extern void walt_select_task_rq_fair(void *unused, struct task_struct *p, int prev_cpu, int sd_flag, int wake_flags, int *target_cpu);
extern void walt_select_task_rq_rt(void *unused, struct task_struct *task, int cpu, int sd_flag, int wake_flags, int *new_cpu);
extern void walt_set_cpus_allowed_by_task(void *unused, const struct cpumask *cpu_valid_mask, const struct cpumask *new_mask, struct task_struct *p, unsigned int *dest_cpu);
extern void walt_set_task_cpu(void *unused, struct task_struct *p, unsigned int new_cpu);
extern void walt_show_max_freq(void *unused, struct cpufreq_policy *policy, unsigned int *max_freq);
extern void walt_tick_entry(void *unused, struct rq *rq);
extern void walt_try_to_wake_up(void *unused, struct task_struct *p);
extern void walt_ttwu_cond(void *unused, int cpu, bool *cond);
extern void walt_update_cpu_capacity(void *unused, int cpu, unsigned long *capacity);
extern void walt_update_misfit_status(void *unused, struct task_struct *p, struct rq *rq, bool *need_update);
extern void walt_update_thermal_stats(void *unused, int cpu);
extern void walt_wake_up_new_task(void *unused, struct task_struct *new);

#endif /* WALT_DIRECT_H */
