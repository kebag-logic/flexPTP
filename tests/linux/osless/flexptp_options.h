/**
 * flexPTP options of an OS-less platform, for the units the Linux tests build that way (task_ptp.c's clock): no
 * clock but the heartbeat ticks, at the library's default tick of 31 ms.
 */

#ifndef FLEXPTP_OPTIONS_H
#define FLEXPTP_OPTIONS_H

#include <stdio.h>

#define FLEXPTP_OSLESS
#define FLEXPTP_OSLESS_LOCK NULL

#define MSG(...) printf(__VA_ARGS__)
#define CLILOG(en, ...) \
    {                   \
        if (en)         \
            printf(__VA_ARGS__); \
    }
#define FLEXPTP_SNPRINTF(...) snprintf(__VA_ARGS__)

#endif
