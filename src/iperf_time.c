/*
 * iperf, Copyright (c) 2014-2018, The Regents of the University of
 * California, through Lawrence Berkeley National Laboratory (subject
 * to receipt of any required approvals from the U.S. Dept. of
 * Energy).  All rights reserved.
 *
 * If you have questions about your rights to use or distribute this
 * software, please contact Berkeley Lab's Technology Transfer
 * Department at TTD@lbl.gov.
 *
 * NOTICE.  This software is owned by the U.S. Department of Energy.
 * As such, the U.S. Government has been granted for itself and others
 * acting on its behalf a paid-up, nonexclusive, irrevocable,
 * worldwide license in the Software to reproduce, prepare derivative
 * works, and perform publicly and display publicly.  Beginning five
 * (5) years after the date permission to assert copyright is obtained
 * from the U.S. Department of Energy, and subject to any subsequent
 * five (5) year renewals, the U.S. Government is granted for itself
 * and others acting on its behalf a paid-up, nonexclusive,
 * irrevocable, worldwide license in the Software to reproduce,
 * prepare derivative works, distribute copies to the public, perform
 * publicly and display publicly, and to permit others to do so.
 *
 * This code is distributed under a BSD style license, see the LICENSE
 * file for complete information.
 */


#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "iperf_config.h"
#include "iperf_time.h"

#ifdef HAVE_CLOCK_GETTIME

#include <time.h>

int
clock_gettime_helper(struct iperf_time *now, clockid_t clk_id)
{
    struct timespec ts;
    int result;
    result = clock_gettime(clk_id, &ts);
    if (result == 0) {
        now->secs = (uint32_t) ts.tv_sec;
        now->usecs = (uint32_t) ts.tv_nsec / 1000;
    }
    return result;
}

int
iperf_time_now(struct iperf_time *now)
{
    return clock_gettime_helper(now, CLOCK_MONOTONIC);
}

int
iperf_time_now_wallclock(struct iperf_time *now)
{
    return clock_gettime_helper(now, CLOCK_REALTIME);
}

uint64_t
iperf_now_ns(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0;
    return (uint64_t) ts.tv_sec * 1000000000ULL + (uint64_t) ts.tv_nsec;
}

#else

#include <sys/time.h>

int
iperf_time_now_wallclock(struct iperf_time *now)
{
    struct timeval tv;
    int result;
    // Returns the non monotonic local wallclock time.
    result = gettimeofday(&tv, NULL);
    now->secs = (uint32_t) tv.tv_sec;
    now->usecs = (uint32_t) tv.tv_usec;
    return result;
}

int
iperf_time_now(struct iperf_time *now)
{
    return iperf_time_now_wallclock(now);
}

uint64_t
iperf_now_ns(void)
{
    struct timeval tv;

    if (gettimeofday(&tv, NULL) != 0)
        return 0;
    return (uint64_t) tv.tv_sec * 1000000000ULL + (uint64_t) tv.tv_usec * 1000ULL;
}

#endif

/*
 * Low-overhead monotonic clock for pacing loops.
 *
 * clock_gettime(CLOCK_MONOTONIC) costs roughly 20-25ns per call through the
 * vDSO, which is 4-5% of a CPU at ~900k datagrams per second.  On x86 with an
 * invariant TSC we can instead read the TSC (a few cycles) and convert it to
 * nanoseconds with a fixed-point multiplier that is calibrated once against
 * CLOCK_MONOTONIC (or gettimeofday) at start-up.
 *
 * All spin-clock values share one epoch; they are only meaningful inside this
 * process and must not be mixed with iperf_now_ns() values.
 */
#if defined(__x86_64__) && (defined(__GNUC__) || defined(__clang__))

#define IPERF_SPIN_TSC 1
#define SPIN_FRAC_BITS 32
#define SPIN_CALIBRATE_NS 2000000ULL	/* 2ms of busy calibration */

static int	spin_tsc_ok;
static uint64_t	spin_tsc_base;
static uint64_t	spin_ns_base;
static uint64_t	spin_mult;	/* ns = (tsc_delta * mult) >> 32 */

static inline uint64_t
spin_rdtsc(void)
{
    uint32_t lo, hi;

    __asm__ __volatile__("rdtsc" : "=a" (lo), "=d" (hi));
    return ((uint64_t) hi << 32) | (uint64_t) lo;
}

/* An invariant (constant_tsc + nonstop_tsc) TSC runs at a fixed rate
 * regardless of P/C states, which is what makes it usable as a clock.
 */
static int
spin_tsc_invariant(void)
{
    FILE *fp;
    char line[512];
    int constant = 0, nonstop = 0;

    if ((fp = fopen("/proc/cpuinfo", "r")) == NULL)
	return 0;
    while (fgets(line, sizeof(line), fp) != NULL) {
	if (strncmp(line, "flags", 5) != 0)
	    continue;
	if (strstr(line, " constant_tsc") != NULL)
	    constant = 1;
	if (strstr(line, " nonstop_tsc") != NULL)
	    nonstop = 1;
	break;
    }
    fclose(fp);
    return constant && nonstop;
}

void
iperf_spin_clock_init(void)
{
    uint64_t t0, t1, n0, n1, dt, dn;
    unsigned __int128 m;

    if (spin_tsc_ok)
	return;
    if (!spin_tsc_invariant())
	return;

    /* Warm up the clock read path, then calibrate over a short interval. */
    t0 = spin_rdtsc();
    n0 = iperf_now_ns();
    do {
	t1 = spin_rdtsc();
	n1 = iperf_now_ns();
    } while (n1 - n0 < SPIN_CALIBRATE_NS);

    dt = t1 - t0;
    dn = n1 - n0;
    if (dt == 0 || dn == 0)
	return;

    m = ((unsigned __int128) dn << SPIN_FRAC_BITS) / dt;
    if (m < 1 || m > (unsigned __int128) UINT64_MAX)
	return;

    spin_mult = (uint64_t) m;
    spin_tsc_base = t1;
    spin_ns_base = n1;
    spin_tsc_ok = 1;
}

uint64_t
iperf_spin_now_ns(void)
{
    uint64_t tsc;

    if (!spin_tsc_ok)
	return iperf_now_ns();
    tsc = spin_rdtsc();
    return spin_ns_base +
	(uint64_t) (((unsigned __int128) (tsc - spin_tsc_base) * spin_mult) >> SPIN_FRAC_BITS);
}

int
iperf_spin_clock_is_tsc(void)
{
    return spin_tsc_ok;
}

#else /* !(x86_64 with gcc/clang) */

void
iperf_spin_clock_init(void)
{
}

uint64_t
iperf_spin_now_ns(void)
{
    return iperf_now_ns();
}

int
iperf_spin_clock_is_tsc(void)
{
    return 0;
}

#endif /* x86_64 */

/* iperf_time_add_usecs
 *
 * Add a number of microseconds to a iperf_time.
 */
void
iperf_time_add_usecs(struct iperf_time *time1, uint64_t usecs)
{
    uint64_t total_usecs;

    total_usecs = time1->usecs + usecs;
    time1->secs += total_usecs / 1000000L;
    time1->usecs = total_usecs % 1000000L;
}

uint64_t
iperf_time_in_usecs(struct iperf_time *time)
{
    return time->secs * 1000000LL + time->usecs;
}

double
iperf_time_in_secs(struct iperf_time *time)
{
    return time->secs + time->usecs / 1000000.0;
}

/* iperf_time_compare
 *
 * Compare two timestamps
 *
 * Returns -1 if time1 is earlier, 1 if time1 is later,
 * or 0 if the timestamps are equal.
 */
int
iperf_time_compare(struct iperf_time *time1, struct iperf_time *time2)
{
    if (time1->secs < time2->secs)
        return -1;
    if (time1->secs > time2->secs)
        return 1;
    if (time1->usecs < time2->usecs)
        return -1;
    if (time1->usecs > time2->usecs)
        return 1;
    return 0;
}

/* iperf_time_diff
 *
 * Calculates the time from time2 to time1, assuming time1 is later than time2.
 * The diff will always be positive, so the return value should be checked
 * to determine if time1 was earlier than time2.
 *
 * Returns 1 if the time1 is less than or equal to time2, otherwise 0.
 */
int
iperf_time_diff(struct iperf_time *time1, struct iperf_time *time2, struct iperf_time *diff)
{
    int past = 0;
    int cmp = 0;

    cmp = iperf_time_compare(time1, time2);
    if (cmp == 0) {
        diff->secs = 0;
        diff->usecs = 0;
        past = 1;
    }
    else if (cmp == 1) {
        diff->secs = time1->secs - time2->secs;
        diff->usecs = time1->usecs;
        if (diff->usecs < time2->usecs) {
            diff->secs -= 1;
            diff->usecs += 1000000;
        }
        diff->usecs = diff->usecs - time2->usecs;
    } else {
        diff->secs = time2->secs - time1->secs;
        diff->usecs = time2->usecs;
        if (diff->usecs < time1->usecs) {
            diff->secs -= 1;
            diff->usecs += 1000000;
        }
        diff->usecs = diff->usecs - time1->usecs;
        past = 1;
    }

    return past;
}
