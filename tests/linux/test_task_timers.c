// SPDX-License-Identifier: MIT
// Copyright Kebag-Logic, 2026
//
// test_task_timers.c - the lifetime of the Pdelay timer (task_ptp.c, Linux). Only the PTP task arms it, and the task
// runs on while unreg_task_ptp() de-initialises the network stack driver: it stops only when it takes the
// TERMINATE event after that. A request held then arms the timer once more. Here that arm is made from the driver's
// de-initialisation, where the task could make it; no timer may outlive unreg_task_ptp().

#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "flexptp/network_stack_driver.h"
#include "flexptp/task_ptp.h"

static int failures = 0;

#define CHECK(cond, ...)                                              \
    do {                                                              \
        char what_[200];                                              \
        snprintf(what_, sizeof(what_), __VA_ARGS__);                  \
        if (cond) {                                                   \
            printf("[PASS] %s\n", what_);                             \
        } else {                                                      \
            printf("[FAIL] %s (%s:%d)\n", what_, __FILE__, __LINE__); \
            failures++;                                               \
        }                                                             \
    } while (0)

// ---- what unreg_task_ptp() calls outside task_ptp.c ----

static unsigned sArms;

void ptp_nsd_init(const NsdInitSettings *pSettings) {
    // de-initialisation: the task, not stopped yet, holds a request
    if ((int)pSettings->tp == -1) {
        sArms += ptp_pdelay_timer_set(ptp_monotonic_ns() + 1000000000);
    }
}

void ptp_deinit(void) {
}

int flexptpd_printf(const char *fmt, ...) {
    (void)fmt;
    return 0;
}

// ---- the timers the process holds ----

// POSIX timers (timer_create)
static int posix_timers(void) {
    FILE *f = fopen("/proc/self/timers", "r");
    if (f == NULL) {
        return -1;
    }

    int n = 0;
    char line[256];
    while (fgets(line, sizeof(line), f) != NULL) {
        n += (strncmp(line, "ID:", 3) == 0);
    }
    fclose(f);

    return n;
}

// timerfds
static int timer_fds(void) {
    DIR *d = opendir("/proc/self/fd");
    if (d == NULL) {
        return -1;
    }

    int n = 0;
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        char path[300];
        char target[64];
        snprintf(path, sizeof(path), "/proc/self/fd/%s", e->d_name);
        ssize_t len = readlink(path, target, sizeof(target) - 1);
        if (len > 0) {
            target[len] = '\0';
            n += (strcmp(target, "anon_inode:[timerfd]") == 0);
        }
    }
    closedir(d);

    return n;
}

int main(void) {
    // a request held while the task runs
    bool armed = ptp_pdelay_timer_set(ptp_monotonic_ns() + 1000000000);
    CHECK(armed && (posix_timers() + timer_fds() == 1), "timers: a held request arms one timer");

    unreg_task_ptp();
    CHECK(sArms == 1, "timers: the task armed it again while unreg_task_ptp() ran");
    CHECK(posix_timers() == 0 && timer_fds() == 0,
          "timers: none outlives unreg_task_ptp() (%d POSIX timers, %d timerfds)", posix_timers(), timer_fds());

    printf("test_task_timers: %s (%d failed)\n", failures ? "FAIL" : "PASS", failures);

    return failures ? 1 : 0;
}
