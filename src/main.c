/* jitlab - how much does timing jitter hurt a real control loop?
 *
 * Two drivers around the same plant + PI controller:
 *
 *   jitlab sim ...  Offline, deterministic. Sampling instants are
 *                   perturbed with synthetic jitter and a fixed
 *                   input-output latency. Reproducible, used for sweeps.
 *
 *   jitlab rt  ...  Real-time. A periodic POSIX thread (clock_nanosleep,
 *                   absolute deadlines, optional SCHED_FIFO + mlockall)
 *                   runs the controller against the plant simulated to
 *                   wall-clock time. The jitter is whatever the OS gives
 *                   you; optional CPU-hog threads make it worse.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>

#include "experiment.h"
#include "pi.h"

/* ---------------------------------------------------------------- */
/* options                                                           */

typedef enum { DIST_UNIFORM, DIST_GAUSS, DIST_BURST } dist_t;

typedef struct {
    double ts, jitter, delay, kp, ki;
    dist_t dist;
    int aware, header, fifo_prio, load_threads;
    unsigned long seed;
    const char *trace_path, *lat_path, *label;
} opts_t;

static void usage(void)
{
    fprintf(stderr,
"usage: jitlab sim|rt [options]\n"
"  --ts S         nominal sampling period          (default 1e-3)\n"
"  --jitter S     max sampling jitter, sim only    (default 0)\n"
"  --dist D       uniform|gauss|burst, sim only    (default uniform)\n"
"  --delay S      input->output latency            (default 0)\n"
"  --aware        PI integrates with measured dt   (default nominal Ts)\n"
"  --kp K --ki K  PI gains                         (default 0.2, 25) \n"
"  --seed N       PRNG seed, sim only              (default 1)\n"
"  --fifo P       SCHED_FIFO priority P, rt only   (needs privileges)\n"
"  --load N       N CPU-hog threads, rt only\n"
"  --trace F      write time trace CSV to F\n"
"  --lat F        write per-sample latency CSV to F (rt only)\n"
"  --label TXT    label column in the metrics line\n"
"  --header       print the CSV header first\n");
    exit(2);
}

static opts_t parse(int argc, char **argv, int start)
{
    opts_t o = { .ts = 1e-3, .kp = 0.2, .ki = 25.0, .seed = 1,
                 .dist = DIST_UNIFORM, .label = "-" };
    for (int i = start; i < argc; i++) {
        const char *a = argv[i];
#define NEED() do { if (i + 1 >= argc) usage(); } while (0)
        if      (!strcmp(a, "--ts"))     { NEED(); o.ts = atof(argv[++i]); }
        else if (!strcmp(a, "--jitter")) { NEED(); o.jitter = atof(argv[++i]); }
        else if (!strcmp(a, "--delay"))  { NEED(); o.delay = atof(argv[++i]); }
        else if (!strcmp(a, "--kp"))     { NEED(); o.kp = atof(argv[++i]); }
        else if (!strcmp(a, "--ki"))     { NEED(); o.ki = atof(argv[++i]); }
        else if (!strcmp(a, "--seed"))   { NEED(); o.seed = strtoul(argv[++i], 0, 10); }
        else if (!strcmp(a, "--fifo"))   { NEED(); o.fifo_prio = atoi(argv[++i]); }
        else if (!strcmp(a, "--load"))   { NEED(); o.load_threads = atoi(argv[++i]); }
        else if (!strcmp(a, "--trace"))  { NEED(); o.trace_path = argv[++i]; }
        else if (!strcmp(a, "--lat"))    { NEED(); o.lat_path = argv[++i]; }
        else if (!strcmp(a, "--label"))  { NEED(); o.label = argv[++i]; }
        else if (!strcmp(a, "--dist")) {
            NEED(); const char *d = argv[++i];
            if      (!strcmp(d, "uniform")) o.dist = DIST_UNIFORM;
            else if (!strcmp(d, "gauss"))   o.dist = DIST_GAUSS;
            else if (!strcmp(d, "burst"))   o.dist = DIST_BURST;
            else usage();
        }
        else if (!strcmp(a, "--aware"))  o.aware = 1;
        else if (!strcmp(a, "--header")) o.header = 1;
        else usage();
#undef NEED
    }
    return o;
}

static void print_metrics(const opts_t *o, const metrics_t *m,
                          double lat_mean, double lat_p99, double lat_max)
{
    if (o->header)
        printf("label,ts,jitter,delay,aware,iae,iae_track,iae_reject,"
               "overshoot_pct,t_settle,load_dip,samples,"
               "lat_mean_us,lat_p99_us,lat_max_us\n");
    printf("%s,%g,%g,%g,%d,%.5f,%.5f,%.5f,%.2f,%.5f,%.3f,%ld,%.1f,%.1f,%.1f\n",
           o->label, o->ts, o->jitter, o->delay, o->aware,
           m->iae, m->iae_track, m->iae_reject, m->overshoot,
           m->t_settle, m->load_dip, m->samples,
           lat_mean * 1e6, lat_p99 * 1e6, lat_max * 1e6);
}

/* ---------------------------------------------------------------- */
/* offline driver                                                    */

static uint64_t rng_state;
static double urand(void)              /* xorshift64*, [0,1) */
{
    rng_state ^= rng_state >> 12;
    rng_state ^= rng_state << 25;
    rng_state ^= rng_state >> 27;
    return (double)((rng_state * 2685821657736338717ULL) >> 11) / 9007199254740992.0;
}

static double draw_jitter(const opts_t *o)
{
    if (o->jitter <= 0)
        return 0;
    switch (o->dist) {
    case DIST_GAUSS: {                 /* |N(0, J/3)| clipped to J */
        double u1 = urand() + 1e-12, u2 = urand();
        double g = sqrt(-2 * log(u1)) * cos(2 * M_PI * u2);
        double j = fabs(g) * o->jitter / 3.0;
        return j > o->jitter ? o->jitter : j;
    }
    case DIST_BURST:                   /* mostly quiet, 5% full hit */
        return urand() < 0.05 ? o->jitter : urand() * 0.1 * o->jitter;
    default:
        return urand() * o->jitter;
    }
}

static int run_sim(const opts_t *o)
{
    if (o->jitter + o->delay >= o->ts) {
        fprintf(stderr, "jitter + delay must be < ts (one sample in flight)\n");
        return 1;
    }
    rng_state = o->seed ? o->seed : 1;

    FILE *tr = o->trace_path ? fopen(o->trace_path, "w") : NULL;
    scenario_t sc = default_scenario();
    sim_ctx_t c;
    ctx_init(&c, &sc, tr, 1e-4);
    pi_ctrl_t pi;
    pi_init(&pi, o->kp, o->ki, o->ts, -12.0, 12.0, o->aware);

    double s_prev = 0.0;
    for (long k = 0; ; k++) {
        double s = k * o->ts + draw_jitter(o);   /* sampling instant  */
        double a = s + o->delay;                 /* actuation instant */
        if (a > sc.duration)
            break;
        ctx_advance(&c, s);
        double dt = (k == 0) ? o->ts : s - s_prev;
        double u_new = pi_update(&pi, sc.ref, c.x.w, dt);
        ctx_advance(&c, a);
        c.u = u_new;
        s_prev = s;
        c.m.samples++;
    }
    ctx_advance(&c, sc.duration);
    ctx_finish(&c);
    if (tr)
        fclose(tr);
    print_metrics(o, &c.m, 0, 0, 0);
    return 0;
}

/* ---------------------------------------------------------------- */
/* real-time driver                                                  */

static atomic_int hog_stop;
static void *hog(void *arg)
{
    (void)arg;
    volatile double x = 1.0;
    static char buf[1 << 22];                  /* thrash caches too */
    size_t p = 0;
    while (!atomic_load(&hog_stop)) {
        for (int i = 0; i < 10000; i++)
            x = x * 1.0000001 + 1e-9;
        buf[p] ^= 1;
        p = (p + 4096 + 64) & (sizeof(buf) - 1);
    }
    return NULL;
}

static double ts_sec(const struct timespec *t)
{
    return t->tv_sec + t->tv_nsec * 1e-9;
}

static void ts_add(struct timespec *t, double s)
{
    long long ns = t->tv_nsec + (long long)llround(s * 1e9);
    t->tv_sec += ns / 1000000000LL;
    t->tv_nsec = ns % 1000000000LL;
}

static int cmp_d(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static int run_rt(const opts_t *o)
{
    if (o->delay >= o->ts) {
        fprintf(stderr, "delay must be < ts\n");
        return 1;
    }
    if (o->fifo_prio > 0) {
        if (mlockall(MCL_CURRENT | MCL_FUTURE))
            perror("mlockall (continuing)");
        struct sched_param sp = { .sched_priority = o->fifo_prio };
        if (sched_setscheduler(0, SCHED_FIFO, &sp)) {
            perror("SCHED_FIFO (run as root or set rtprio limits)");
            return 1;
        }
    }

    pthread_t hogs[64];
    int nh = o->load_threads > 64 ? 64 : o->load_threads;
    /* Hogs must NOT inherit SCHED_FIFO from us: a FIFO busy-loop
     * would starve the machine (learned the hard way). */
    pthread_attr_t ha;
    pthread_attr_init(&ha);
    pthread_attr_setinheritsched(&ha, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&ha, SCHED_OTHER);
    struct sched_param hp = { .sched_priority = 0 };
    pthread_attr_setschedparam(&ha, &hp);
    for (int i = 0; i < nh; i++)
        pthread_create(&hogs[i], &ha, hog, NULL);
    pthread_attr_destroy(&ha);

    FILE *tr = o->trace_path ? fopen(o->trace_path, "w") : NULL;
    scenario_t sc = default_scenario();
    sim_ctx_t c;
    ctx_init(&c, &sc, tr, 1e-4);
    pi_ctrl_t pi;
    pi_init(&pi, o->kp, o->ki, o->ts, -12.0, 12.0, o->aware);

    long nmax = (long)(sc.duration / o->ts) + 2;
    double *lat = calloc(nmax, sizeof(double));
    long nl = 0;

    struct timespec t0, next, now;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    ts_add(&t0, 0.01);                       /* start 10 ms from now */
    next = t0;
    double s_prev = 0.0;

    for (long k = 0; ; k++) {
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL) == EINTR)
            ;
        clock_gettime(CLOCK_MONOTONIC, &now);
        double s = ts_sec(&now) - ts_sec(&t0);       /* actual sample time */
        if (s + o->delay > sc.duration)
            break;
        if (nl < nmax)
            lat[nl++] = s - k * o->ts;               /* wake-up latency  */

        ctx_advance(&c, s);
        double dt = (k == 0) ? o->ts : s - s_prev;
        double u_new = pi_update(&pi, sc.ref, c.x.w, dt);

        if (o->delay > 0) {                          /* emulate I/O path */
            struct timespec act = t0;
            ts_add(&act, s + o->delay);
            while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &act, NULL) == EINTR)
                ;
        }
        clock_gettime(CLOCK_MONOTONIC, &now);
        double a = ts_sec(&now) - ts_sec(&t0);
        ctx_advance(&c, a);
        c.u = u_new;
        s_prev = s;
        c.m.samples++;

        ts_add(&next, o->ts);
        /* overrun: if we are already late for the next period, skip
         * ahead instead of firing a burst of catch-up samples */
        double t_next = ts_sec(&next) - ts_sec(&t0);
        if (a > t_next) {
            long skip = (long)ceil((a - t_next) / o->ts);
            ts_add(&next, skip * o->ts);
            k += skip;
        }
    }
    ctx_advance(&c, sc.duration);
    ctx_finish(&c);

    atomic_store(&hog_stop, 1);
    for (int i = 0; i < nh; i++)
        pthread_join(hogs[i], NULL);
    if (tr)
        fclose(tr);

    if (o->lat_path) {
        FILE *lf = fopen(o->lat_path, "w");
        if (lf) {
            fprintf(lf, "k,latency_us\n");
            for (long i = 0; i < nl; i++)
                fprintf(lf, "%ld,%.2f\n", i, lat[i] * 1e6);
            fclose(lf);
        }
    }

    double mean = 0;
    for (long i = 0; i < nl; i++)
        mean += lat[i];
    mean = nl ? mean / nl : 0;
    qsort(lat, nl, sizeof(double), cmp_d);
    double p99 = nl ? lat[(long)(0.99 * (nl - 1))] : 0;
    double mx  = nl ? lat[nl - 1] : 0;
    free(lat);

    opts_t o2 = *o;
    o2.jitter = mx;                 /* report observed max jitter */
    print_metrics(&o2, &c.m, mean, p99, mx);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 2)
        usage();
    opts_t o = parse(argc, argv, 2);
    if (!strcmp(argv[1], "sim")) return run_sim(&o);
    if (!strcmp(argv[1], "rt"))  return run_rt(&o);
    usage();
    return 2;
}
