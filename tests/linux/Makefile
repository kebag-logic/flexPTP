# SPDX-License-Identifier: MIT
# Copyright Kebag-Logic, 2026
#
# Tests of the Linux platform (the network stack driver and flexptpd).
#
#   make -C tests/linux check     the unit tests, then the netns smoke test
#   make -C tests/linux unit      the transmit timestamp matcher, and a negative
#                                 link delay through the peer delay path
#   make -C tests/linux netns     the two-daemon smoke test alone
#
# The netns test runs build/flexptpd at the top of the tree, built first with
# cmake -S linux -B build (it does so itself when missing). BUILD=... points
# elsewhere.

TOP := $(abspath ../..)
BUILD ?= $(TOP)/build
O ?= $(BUILD)/tests-linux
CC ?= cc

CFLAGS := -std=gnu11 -O2 -Wall -Wextra -I$(TOP)/src

TXTS := $(TOP)/src/flexptp/port/example_netstack_drivers/nsd_linux_txts.c

# the core's units on the peer delay path, built as the library is, with the
# daemon's options (linux/flexptp_options.h)
PDELAY_UNITS := $(addprefix $(TOP)/src/flexptp/,gptp_pdelay.c clock_steps.c msg_utils.c timeutils.c gptp_status.c format_utils.c)
PDELAY_FLAGS := -std=gnu11 -O2 -D_GNU_SOURCE=1 -I$(TOP)/src -I$(TOP)/linux

all: check

check: unit netns

unit: $(O)/test_txts $(O)/test_pdelay_negative $(O)/test_gmchange $(O)/test_servo_transient $(O)/test_servo_boot $(O)/test_lock_phase $(O)/test_lock_gm_change
	$(O)/test_txts
	$(O)/test_pdelay_negative
	$(O)/test_gmchange

	$(O)/test_servo_transient

	$(O)/test_servo_boot

	$(O)/test_lock_phase

	$(O)/test_lock_gm_change

$(O)/test_lock_gm_change: test_lock_gm_change.c $(TOP)/src/flexptp/stats.c $(wildcard $(TOP)/src/flexptp/*.[ch])
	@mkdir -p $(O)
	$(CC) $(PDELAY_FLAGS) -I$(TOP)/src/flexptp -ffunction-sections -fdata-sections \
		-o $@ test_lock_gm_change.c $(TOP)/src/flexptp/stats.c \
		$(TOP)/src/flexptp/format_utils.c -Wl,--gc-sections -lm

$(O)/test_lock_phase: test_lock_phase.c $(TOP)/src/flexptp/stats.c $(TOP)/linux/flexptpd_print.c
	@mkdir -p $(O)
	$(CC) $(PDELAY_FLAGS) -o $@ $^ -lm

$(O)/test_servo_boot: test_servo_boot.c $(TOP)/src/flexptp/servo/kalman_filter.c $(TOP)/linux/cli/cli.c $(TOP)/linux/flexptpd_print.c
	@mkdir -p $(O)
	$(CC) $(PDELAY_FLAGS) -o $@ $^ -lm

$(O)/test_servo_transient: test_servo_transient.c $(TOP)/src/flexptp/servo/kalman_filter.c $(TOP)/linux/cli/cli.c $(TOP)/linux/flexptpd_print.c
	@mkdir -p $(O)
	$(CC) $(PDELAY_FLAGS) -o $@ $^ -lm

$(O)/test_gmchange: test_gmchange.c gmchange_bench.h $(wildcard $(TOP)/src/flexptp/*.[ch])
	@mkdir -p $(O)
	$(CC) $(PDELAY_FLAGS) -I$(TOP)/src/flexptp -ffunction-sections -fdata-sections \
		-o $@ test_gmchange.c $(TOP)/src/flexptp/timeutils.c \
		$(TOP)/src/flexptp/format_utils.c -Wl,--gc-sections -lm

$(O)/test_txts: test_txts.c $(TXTS) $(TOP)/src/flexptp/port/example_netstack_drivers/nsd_linux_txts.h
	@mkdir -p $(O)
	$(CC) $(CFLAGS) -o $@ test_txts.c $(TXTS)

# task_ptp.c's units, which unit runs first
unit: task-units

task-units: $(O)/test_tick_clock $(O)/test_task_timers
	$(O)/test_tick_clock
	$(O)/test_task_timers

.PHONY: task-units

# task_ptp.c's clock as a platform without a monotonic one builds it (osless/flexptp_options.h); only the clock is
# linked
$(O)/test_tick_clock: test_tick_clock.c osless/flexptp_options.h $(TOP)/src/flexptp/task_ptp.c
	@mkdir -p $(O)/osless
	cd $(O)/osless && $(CC) -std=gnu11 -O2 -I$(TOP)/src -I$(CURDIR)/osless -ffunction-sections -fdata-sections \
		-c $(TOP)/src/flexptp/task_ptp.c
	$(CC) -std=gnu11 -O2 -Wall -Wextra -I$(TOP)/src -Iosless -o $@ test_tick_clock.c $(O)/osless/task_ptp.o \
		-Wl,--gc-sections

# task_ptp.c as the daemon builds it, for the Pdelay timer's lifetime; only what unreg_task_ptp() needs is linked
$(O)/test_task_timers: test_task_timers.c $(TOP)/src/flexptp/task_ptp.c
	@mkdir -p $(O)/linux
	cd $(O)/linux && $(CC) $(PDELAY_FLAGS) -ffunction-sections -fdata-sections -c $(TOP)/src/flexptp/task_ptp.c
	$(CC) $(PDELAY_FLAGS) -Wall -Wextra -o $@ test_task_timers.c $(O)/linux/task_ptp.o -Wl,--gc-sections -lpthread -lrt

# with the Signaling that changes the interval of the requests
REQUESTER_UNITS := $(PDELAY_UNITS) $(addprefix $(TOP)/src/flexptp/,gptp_msg.c gptp_signaling.c)

$(O)/test_pdelay_negative: test_pdelay_negative.c $(REQUESTER_UNITS)
	@mkdir -p $(O)/pdelay
	cd $(O)/pdelay && $(CC) $(PDELAY_FLAGS) -c $(REQUESTER_UNITS)
	$(CC) $(PDELAY_FLAGS) -Wall -Wextra -o $@ test_pdelay_negative.c \
		$(addprefix $(O)/pdelay/,$(notdir $(REQUESTER_UNITS:.c=.o))) -lm -lpthread

netns: $(BUILD)/flexptpd
	./run-netns-smoke.sh $(BUILD)

$(BUILD)/flexptpd:
	cmake -S $(TOP)/linux -B $(BUILD)
	cmake --build $(BUILD)

.PHONY: all check unit netns

# the link delay floor, which unit runs too: the peer delay path, and the settings of the floor and the latencies
unit: floor-units

floor-units: $(O)/test_pdelay_floor
	$(O)/test_pdelay_floor

.PHONY: floor-units

FLOOR_UNITS := $(PDELAY_UNITS) $(addprefix $(TOP)/src/flexptp/,gptp_settings.c settings_interface.c)

$(O)/test_pdelay_floor: test_pdelay_floor.c $(FLOOR_UNITS)
	@mkdir -p $(O)/floor
	cd $(O)/floor && $(CC) $(PDELAY_FLAGS) -ffunction-sections -fdata-sections -c $(FLOOR_UNITS)
	$(CC) $(PDELAY_FLAGS) -Wall -Wextra -o $@ test_pdelay_floor.c \
		$(addprefix $(O)/floor/,$(notdir $(FLOOR_UNITS:.c=.o))) -Wl,--gc-sections -lm -lpthread

# the flags of every message an 802.1AS port sends, which unit runs too: the senders are built into the test itself
unit: header-units

header-units: $(O)/test_header_flags
	$(O)/test_header_flags

.PHONY: header-units

HEADER_UNITS := $(addprefix $(TOP)/src/flexptp/,clock_steps.c msg_utils.c timeutils.c format_utils.c gptp.c)

$(O)/test_header_flags: test_header_flags.c $(wildcard $(TOP)/src/flexptp/*.[ch])
	@mkdir -p $(O)/header
	cd $(O)/header && $(CC) $(PDELAY_FLAGS) -ffunction-sections -fdata-sections -c $(HEADER_UNITS)
	$(CC) $(PDELAY_FLAGS) -I$(TOP)/src/flexptp -Wall -Wextra -ffunction-sections -fdata-sections -o $@ \
		test_header_flags.c $(addprefix $(O)/header/,$(notdir $(HEADER_UNITS:.c=.o))) -Wl,--gc-sections -lm

# our clock stepped during a peer delay exchange, which unit runs too: both sides of it are built into the test itself
unit: step-units

step-units: $(O)/test_pdelay_step $(O)/test_driver_steps
	$(O)/test_pdelay_step
	$(O)/test_driver_steps

.PHONY: step-units

STEP_UNITS := $(addprefix $(TOP)/src/flexptp/,clock_steps.c msg_utils.c timeutils.c format_utils.c gptp.c)

$(O)/test_pdelay_step: test_pdelay_step.c $(wildcard $(TOP)/src/flexptp/*.[ch]) \
		$(TOP)/src/flexptp/port/example_netstack_drivers/nsd_linux.h
	@mkdir -p $(O)/step
	cd $(O)/step && $(CC) $(PDELAY_FLAGS) -ffunction-sections -fdata-sections -c $(STEP_UNITS)
	$(CC) $(PDELAY_FLAGS) -I$(TOP)/src/flexptp -Wall -Wextra -ffunction-sections -fdata-sections -o $@ \
		test_pdelay_step.c $(addprefix $(O)/step/,$(notdir $(STEP_UNITS:.c=.o))) -Wl,--gc-sections -lm

# the driver itself, its system calls answered by the test
DRIVER_DIR := $(TOP)/src/flexptp/port/example_netstack_drivers

$(O)/test_driver_steps: test_driver_steps.c $(wildcard $(DRIVER_DIR)/nsd_linux*.[ch]) $(TOP)/src/flexptp/clock_steps.c
	@mkdir -p $(O)
	$(CC) $(PDELAY_FLAGS) -I$(DRIVER_DIR) -Wall -Wextra -ffunction-sections -fdata-sections \
		-o $@ test_driver_steps.c $(TOP)/src/flexptp/clock_steps.c -Wl,--gc-sections -lm -lpthread

# every step the slave makes is said, with the logging channels off, which unit runs too: slave.c is built into the test
unit: step-log-units

step-log-units: $(O)/test_step_log
	$(O)/test_step_log

.PHONY: step-log-units

$(O)/test_step_log: test_step_log.c $(wildcard $(TOP)/src/flexptp/*.[ch])
	@mkdir -p $(O)
	$(CC) $(PDELAY_FLAGS) -I$(TOP)/src/flexptp -ffunction-sections -fdata-sections -o $@ \
		test_step_log.c $(TOP)/src/flexptp/timeutils.c $(TOP)/src/flexptp/format_utils.c -Wl,--gc-sections -lm
