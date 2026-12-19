# SPDX-License-Identifier: Apache-2.0

if(CONFIG_FLEXPTP)

set(src ${CMAKE_CURRENT_SOURCE_DIR}/../src)

zephyr_include_directories(${src} ${CMAKE_CURRENT_SOURCE_DIR})
zephyr_library_named(flexptp)
zephyr_library_include_directories(${src}/flexptp)

# Its log statements are compiled out, which leaves their variables unused.
zephyr_library_compile_options(
    -Wno-unused-variable -Wno-unused-function -Wno-empty-body
    -Wno-double-promotion -Wno-missing-braces)

zephyr_library_sources(
    ${src}/flexptp/bmca.c
    ${src}/flexptp/clock_utils.c
    ${src}/flexptp/common.c
    ${src}/flexptp/event.c
    ${src}/flexptp/format_utils.c
    ${src}/flexptp/gptp.c
    ${src}/flexptp/gptp_bmca.c
    ${src}/flexptp/gptp_bridge.c
    ${src}/flexptp/gptp_msg.c
    ${src}/flexptp/gptp_pdelay.c
    ${src}/flexptp/gptp_signaling.c
    ${src}/flexptp/master.c
    ${src}/flexptp/msg_utils.c
    ${src}/flexptp/ptp_core.c
    ${src}/flexptp/ptp_profile_presets.c
    ${src}/flexptp/servo/kalman_filter.c
    ${src}/flexptp/settings_interface.c
    ${src}/flexptp/slave.c
    ${src}/flexptp/stats.c
    ${src}/flexptp/timeutils.c
    ${src}/flexptp/tlv.c
    unused.c
)

endif()
