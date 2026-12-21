#include "cli_cmds.h"

#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "clock_utils.h"
#include "gptp.h"
#include "gptp_settings.h"
#include "gptp_status.h"
#include "logging.h"
#include "profiles.h"
#include "ptp_core.h"
#include "ptp_profile_presets.h"
#include "ptp_types.h"
#include "settings_interface.h"

#include "minmax.h"

// #define S (gPtpCoreState)

// ---- COMPILE ONLY IF CLI_REG_CMD is provided ----

#ifdef CLI_REG_CMD

#ifndef CMD_FUNCTION
#error "No CMD_FUNCTION macro has been defined, cannot register CLI functions!"
#endif

static CMD_FUNCTION(CB_reset) {
    ptp_reset();
    MSG("> PTP reset!\n");
    return 0;
}

static CMD_FUNCTION(CB_offset) {
    if (argc > 0) {
        ptp_set_clock_offset(atoi(ppArgs[0]));
    }

    MSG("> PTP clock offset: %d ns\n", ptp_get_clock_offset());
    return 0;
}

static CMD_FUNCTION(CB_latency) {
    if (argc == 2) {
        ptp_set_latency(atoi(ppArgs[0]), atoi(ppArgs[1]));
    } else if (argc == 3) {
        int speed = atoi(ppArgs[2]);
        if ((speed <= 0) || !ptp_set_speed_latency((uint32_t)speed, atoi(ppArgs[0]), atoi(ppArgs[1]))) {
            return -1;
        }
    } else if (argc != 0) {
        return -1;
    }

    PtpLinkLatency l;
    for (uint32_t i = 0; ptp_get_set_latency(i, &l); i++) {
        if (l.speed_mbps == 0) {
            MSG("> ingressLatency %" PRId32 " ns, egressLatency %" PRId32 " ns", l.ingress_ns, l.egress_ns);
        } else {
            MSG(", at %" PRIu32 " Mb/s %" PRId32 " ns and %" PRId32 " ns", l.speed_mbps, l.ingress_ns, l.egress_ns);
        }
    }

    int32_t ingress, egress;
    uint32_t speed = ptp_get_latency(&ingress, &egress);
    MSG("; in use at %" PRIu32 " Mb/s: %" PRId32 " ns and %" PRId32 " ns\n", speed, ingress, egress);
    return 0;
}

static CMD_FUNCTION(CB_log) {
    bool logEn = false;

    if (argc > 1) {
        if (!strcmp(ppArgs[1], "on")) {
            logEn = true;
        } else if (!strcmp(ppArgs[1], "off")) {
            logEn = false;
        } else {
            return -1;
        }

        if (!strcmp(ppArgs[0], "def")) {
            ptp_log_enable(PTP_LOG_DEF, logEn);
        } else if (!strcmp(ppArgs[0], "corr")) {
            ptp_log_enable(PTP_LOG_CORR_FIELD, logEn);
        } else if (!strcmp(ppArgs[0], "ts")) {
            ptp_log_enable(PTP_LOG_TIMESTAMPS, logEn);
        } else if (!strcmp(ppArgs[0], "info")) {
            ptp_log_enable(PTP_LOG_INFO, logEn);
        } else if (!strcmp(ppArgs[0], "locked")) {
            ptp_log_enable(PTP_LOG_LOCKED_STATE, logEn);
        } else if (!strcmp(ppArgs[0], "bmca")) {
            ptp_log_enable(PTP_LOG_BMCA, logEn);
        } else if (!strcmp(ppArgs[0], "logid")) {
            ptp_log_enable(PTP_LOG_LOGID, logEn);
        } else {
            return -1;
        }

    } else {
        return -1;
    }

    return 0;
}

static CMD_FUNCTION(CB_time) {
    char datetime[24];
    TimestampU t;
    ptp_time(&t);

    if (argc > 0 && !strcmp(ppArgs[0], "ns")) {
        MSG("%" __PRI64_PREFIX "u %u\n", t.sec, t.nanosec);
    } else {
        tsPrint(datetime, (const TimestampI *)&t);
        MSG("%s\n", datetime);
    }

    return 0;
}

static CMD_FUNCTION(CB_master) {
    if (argc > 0) {
        if (!strcmp(ppArgs[0], "prefer")) {
            uint64_t idM = ptp_get_current_master_clock_identity();
            if (argc > 1) {
                idM = hextoclkid(ppArgs[1]);
            }
            ptp_prefer_master_clock(idM);
        } else if (!strcmp(ppArgs[0], "unprefer")) {
            ptp_unprefer_master_clock();
        }
    }

    MSG("Master clock ID: ");
    ptp_print_clock_identity(ptp_get_current_master_clock_identity());
    MSG("\n");
    return 0;
}

static CMD_FUNCTION(CB_ptpinfo) {
    MSG("Own clock ID: ");
    ptp_print_clock_identity(ptp_get_own_clock_identity());
    MSG("\nMaster clock ID: ");
    ptp_print_clock_identity(ptp_get_current_master_clock_identity());
    MSG("\n");
    return 0;
}

static CMD_FUNCTION(CB_ptpdomain) {
    if (argc > 0) {
        ptp_set_domain(atoi(ppArgs[0]));
    }
    MSG("PTP domain: %d\n", (int)ptp_get_domain());
    return 0;
}

#ifdef PTP_ADDEND_INTERFACE
static CMD_FUNCTION(CB_addend) {
    if (argc > 0) {
        ptp_set_addend((uint32_t)atoll(ppArgs[0]));
    }
    MSG("Addend: %u\n", ptp_get_addend());
    return 0;
}
#elif defined(PTP_HLT_INTERFACE)
static CMD_FUNCTION(CB_tuning) {
    if (argc > 0) {
        ptp_set_tuning((uint32_t)atof(ppArgs[0]));
    }
    MSG("Tuning: %.4f\n", ptp_get_tuning());
    return 0;
}
#endif

static CMD_FUNCTION(CB_transportType) {
    if (argc > 0) {
        if (!strcmp(ppArgs[0], "ipv4")) {
            ptp_set_transport_type(PTP_TP_IPv4);
        } else if (!strcmp(ppArgs[0], "802.3")) {
            ptp_set_transport_type(PTP_TP_802_3);
        }
    }

    MSG("Transport layer: %s\n", PTP_TRANSPORT_TYPE_HINT[ptp_get_transport_type()]);
    return 0;
}

static CMD_FUNCTION(CB_delayMechanism) {
    if (argc > 0) { // If changing delay mechanism, PTP will be inherently reset!
        if (!strcmp(ppArgs[0], "e2e")) {
            ptp_set_delay_mechanism(PTP_DM_E2E);
        } else if (!strcmp(ppArgs[0], "p2p")) {
            ptp_set_delay_mechanism(PTP_DM_P2P);
        }
    }

    MSG("Delay mechanism: %s\n", PTP_DELMECH_HINT[(int)ptp_get_delay_mechanism()]);
    return 0;
}

static CMD_FUNCTION(CB_transpec) {
    if (argc > 0) { // ...inherent reset!
        if (!strcmp(ppArgs[0], "def") || !strcmp(ppArgs[0], "unknown")) {
            ptp_set_transport_specific(PTP_TSPEC_UNKNOWN_DEF);
        } else if (!strcmp(ppArgs[0], "gPTP")) {
            ptp_set_transport_specific(PTP_TSPEC_GPTP_8021AS);
        }
    }

    MSG("PTP transport specific: %s\n", PTP_TRANSPEC_HINT[(int)ptp_get_transport_specific()]);
    return 0;
}

static CMD_FUNCTION(CB_profile) {
    bool printProfileSummary = true;
    if (argc > 0 && !strcmp(ppArgs[0], "preset")) {
        if (argc > 1) {
            const PtpProfile *pProf = ptp_profile_preset_get(ppArgs[1]);
            if (pProf) {
                MSG("Loading preset '%s'...\n\n", ppArgs[1]);
                ptp_load_profile(pProf); // ...inherent reset!
            } else {
                MSG("Profile preset '%s' is unknown, settings untouched!\n", ppArgs[1]);
            }
        } else {
            MSG("PTP profile presets: ");
            size_t N = ptp_profile_preset_cnt();
            size_t i;
            for (i = 0; i < N; i++) {
                MSG("%s", ptp_profile_preset_get_name(i));
                if ((i + 1) != N) {
                    MSG(", ");
                }
            }
            MSG("\n");
            printProfileSummary = false;
        }
    }

    if (printProfileSummary) {
        ptp_print_profile();
    }
    return 0;
}

static CMD_FUNCTION(CB_tlv) {
    bool printLoadedTlvPresetChain = true;
    if (argc > 0) {
        if (!strcmp(ppArgs[0], "preset")) {
            if (argc > 1) {
                const PtpProfileTlvElement *pTlv = ptp_tlv_chain_preset_get(ppArgs[1]);
                if (pTlv) {
                    MSG("Loading TLV-chain '%s'...\n\n", ppArgs[1]);
                    ptp_set_tlv_chain_by_name(ppArgs[1]); // ...inherent reset!
                } else {
                    MSG("TLV-chain preset '%s' is unknown, settings are not tampered with!\n", ppArgs[1]);
                }
                printLoadedTlvPresetChain = false;

            } else {
                MSG("TLV-chain presets: ");
                size_t N = ptp_tlv_chain_preset_cnt();
                size_t i;
                for (i = 0; i < N; i++) {
                    MSG("%s", ptp_tlv_chain_preset_get_name(i));
                    if ((i + 1) != N) {
                        MSG(", ");
                    }
                }
                MSG("\n");

                printLoadedTlvPresetChain = false;
            }
        } else if (!strcmp(ppArgs[0], "unload")) {
            MSG("Unloading any TLV-chain...\n\n");
            ptp_set_tlv_chain_by_name("");
            printLoadedTlvPresetChain = false;
        }
    }

    if (printLoadedTlvPresetChain) {
        MSG("Loaded TLV-chain: ");
        const char *tlvSet = ptp_get_loaded_tlv_chain();
        if (!strcmp(tlvSet, "")) {
            MSG("none\n\n");
        } else {
            MSG("'%s'\n\n", tlvSet);
        }
    }

    return 0;
}

static CMD_FUNCTION(CB_profile_flags) {
    if (argc > 0) { // set profile flags
        uint8_t pf = atoi(ppArgs[0]);
        ptp_set_profile_flags(pf);
    }

    MSG("Profile flags: %X\n", ptp_get_profile_flags());

    return 0;
}

static CMD_FUNCTION(CB_logPeriod) {
    if (argc > 1) {
        if (!strcmp(ppArgs[0], "delreq")) {
            if (!strcmp(ppArgs[1], "match")) {
                ptp_set_delay_req_log_period(PTP_LOGPER_SYNCMATCHED);
            } else {
                int8_t lp = atoi(ppArgs[1]);
                lp = MIN(MAX(PTP_LOGPER_MIN, lp), PTP_LOGPER_MAX);
                ptp_set_delay_req_log_period(lp);
            }
        } else if (!strcmp(ppArgs[0], "sync")) {
            int8_t lp = atoi(ppArgs[1]);
            lp = MIN(MAX(PTP_LOGPER_MIN, lp), PTP_LOGPER_MAX);
            ptp_set_sync_log_period(lp);
        } else if (!strcmp(ppArgs[0], "ann")) {
            int8_t lp = atoi(ppArgs[1]);
            lp = MIN(MAX(PTP_LOGPER_MIN, lp), PTP_LOGPER_MAX);
            ptp_set_announce_log_period(lp);
        }
    }

    MSG("(P)Delay_Req log. period: ");
    int8_t drlp = ptp_get_delay_req_log_period();
    if (drlp != PTP_LOGPER_SYNCMATCHED) {
        MSG("%d\n", drlp);
    } else {
        MSG("MATCHED\n");
    }

    MSG("Sync log. period: %d\n", ptp_get_sync_log_period());
    MSG("Announce log. period: %d\n", ptp_get_announce_log_period());

    return 0;
}

static CMD_FUNCTION(CB_coarseThreshold) {
    if (argc > 0) {
        ptp_set_coarse_threshold(atoi(ppArgs[0]));
    }

    MSG("PTP coarse correction threshold: %" __PRI64_PREFIX "u ns\n", ptp_get_coarse_threshold());
    return 0;
}

static CMD_FUNCTION(CB_priority) {
    if (argc >= 2) {
        ptp_set_priority1(atoi(ppArgs[0]));
        ptp_set_priority2(atoi(ppArgs[1]));
    }

    MSG("PTP priorities: priority1: %u, priority2: %u\n", ptp_get_priority1(), ptp_get_priority2());
    return 0;
}

static const char *GPTP_PORT_STATES[] = {
    "INITIALIZING",
    "LISTENING",
    "PRE_MASTER",
    "MASTER",
    "SLAVE",
    "PASSIVE",
    "UNCALIBRATED",
    "FAULTY",
    "DISABLED"};

static void print_identity(const char *label, uint64_t id) {
    MSG("%s%02x%02x%02x.%02x%02x.%02x%02x%02x\n",
        label,
        (unsigned)(id >> 56) & 0xFF, (unsigned)(id >> 48) & 0xFF, (unsigned)(id >> 40) & 0xFF,
        (unsigned)(id >> 32) & 0xFF, (unsigned)(id >> 24) & 0xFF,
        (unsigned)(id >> 16) & 0xFF, (unsigned)(id >> 8) & 0xFF, (unsigned)id & 0xFF);
}

/**
 * on/off: 1, 0, or -1 for anything else.
 */
static int on_off(const char *s) {
    if (!strcmp(s, "on")) {
        return 1;
    }

    if (!strcmp(s, "off")) {
        return 0;
    }

    return -1;
}

/**
 * A whole decimal integer: false for an empty string, trailing characters, or a value strtoll() saturates to
 * (INT64_MIN, INT64_MAX: what an overflow reads as, and no bound in nanoseconds).
 */
static bool parse_int64(const char *s, int64_t *pValue) {
    char *end;

    long long v = strtoll(s, &end, 10);
    if ((end == s) || (*end != '\0') || (v <= INT64_MIN) || (v >= INT64_MAX)) {
        return false;
    }

    *pValue = v;
    return true;
}

static CMD_FUNCTION(CB_gptp) {
    if (argc >= 2) {
        int64_t ns;

        if (!strcmp(ppArgs[0], "nbthresh")) {
            if (!parse_int64(ppArgs[1], &ns)) {
                return -1;
            }
            ptp_gptp_set_neighbor_prop_delay_thresh(ns);
        } else if (!strcmp(ppArgs[0], "nbfloor")) {
            if (!parse_int64(ppArgs[1], &ns)) {
                return -1;
            }
            ptp_gptp_set_neighbor_prop_delay_floor(ns);
        } else if (!strcmp(ppArgs[0], "lostresp")) {
            ptp_gptp_set_allowed_lost_responses(atoi(ppArgs[1]));
        } else if (!strcmp(ppArgs[0], "gmcapable")) {
            int en = on_off(ppArgs[1]);
            if (en < 0) {
                return -1;
            }
            ptp_gptp_set_gm_capable(en == 1);
        } else if (!strcmp(ppArgs[0], "minorversion")) {
            if (!ptp_gptp_set_minor_version(atoi(ppArgs[1]))) {
                return -1;
            }
        } else if (!strcmp(ppArgs[0], "pathretain")) {
            int en = on_off(ppArgs[1]);
            if (en < 0) {
                return -1;
            }
            ptp_gptp_set_path_retain(en == 1);
        } else if (!strcmp(ppArgs[0], "pdelay2011")) {
            int enabled = on_off(ppArgs[1]);
            if (enabled < 0) {
                return -1;
            }
            ptp_gptp_set_pdelay_2011(enabled == 1);
        } else if (!strcmp(ppArgs[0], "cease")) {
            ptp_gptp_set_cease(atoi(ppArgs[1]));
        } else {
            return -1;
        }

        MSG("> neighborPropDelayThresh %" __PRI64_PREFIX "d ns, floor %" __PRI64_PREFIX "d ns, allowedLostResponses %u, gmCapable %s, minorVersionPTP %u, pathRetain %s, cease %u s, pdelay2011 %s\n",
            ptp_gptp_get_neighbor_prop_delay_thresh(),
            ptp_gptp_get_neighbor_prop_delay_floor(),
            (unsigned)ptp_gptp_get_allowed_lost_responses(),
            ptp_gptp_get_gm_capable() ? "on" : "off",
            (unsigned)ptp_gptp_get_minor_version(),
            ptp_gptp_get_path_retain() ? "on" : "off",
            (unsigned)ptp_gptp_get_cease(),
            ptp_gptp_get_pdelay_2011() ? "on" : "off");
        return 0;
    }

    if ((argc == 1) && strcmp(ppArgs[0], "status")) {
        return -1;
    }

    PtpGptpStatus st;
    ptp_gptp_get_status(&st);

    const char *state = (st.portState < sizeof(GPTP_PORT_STATES) / sizeof(GPTP_PORT_STATES[0])) ? GPTP_PORT_STATES[st.portState] : "?";

    MSG("port %s, link %s, asCapable %u, measuring delay %u, domain %u, locked %u\n",
        state, st.linkUp ? "up" : "down", st.asCapable, st.isMeasuringDelay, st.domain, st.locked);
    print_identity("own clock      ", st.ownIdentity);
    print_identity("grandmaster    ", st.gmIdentity);
    MSG("gm quality     priority1 %u class %u accuracy 0x%02x variance 0x%04x priority2 %u, stepsRemoved %u, changes %u\n",
        st.gmPriority1, st.gmClockClass, st.gmClockAccuracy, st.gmVariance, st.gmPriority2, st.stepsRemoved, (unsigned)st.gmChanges);
    MSG("link delay     %" __PRI64_PREFIX "d ns, neighborRateRatio %.9f, rateRatio %.9f\n",
        st.meanLinkDelay_ns, st.neighborRateRatio, st.rateRatio);
    MSG("time error     %" __PRI64_PREFIX "d ns, tuning %.3f ppb, gmTimeBaseIndicator %u\n",
        st.timeError_ns, st.tuning_ppb, st.gmTimeBaseIndicator);
    MSG("intervals      sync %d, pdelay %d, announce %d\n",
        st.logSyncInterval, st.logPdelayInterval, st.logAnnounceInterval);
    MSG("counters       sync %u (timeouts %u), announce %u (timeouts %u), pdelay lost %u multiple %u below floor %u, signaling %u, txts lost %u\n",
        (unsigned)st.syncRx, (unsigned)st.syncTimeouts, (unsigned)st.announceRx, (unsigned)st.announceTimeouts,
        (unsigned)st.pdelayLost, (unsigned)st.pdelayMultiple, (unsigned)ptp_gptp_pdelay_below_floor_total(),
        (unsigned)st.signalingRx, (unsigned)st.txTimestampsLost);
    MSG("reverse sync   %s, domain %u, every %u us, sent %u\n",
        st.rsyncEnabled ? "on" : "off", st.rsyncDomain, (unsigned)st.rsyncInterval_us, (unsigned)st.rsyncSent);

    for (unsigned i = 0; i < st.pathTraceN && i < PTP_GPTP_STATUS_PATH_MAX; i++) {
        print_identity(i == 0 ? "path trace     " : "               ", st.pathTrace[i]);
    }

    return 0;
}

static CMD_FUNCTION(CB_rsync) {
    if (argc >= 1) {
        int en = on_off(ppArgs[0]);

        if (en >= 0) {
            ptp_rsync_enable(en == 1);
        } else if ((argc >= 2) && !strcmp(ppArgs[0], "domain")) {
            if (!ptp_rsync_set_domain(atoi(ppArgs[1]))) {
                MSG("> the reverse sync domain must differ from the measured one\n");
                return -1;
            }
        } else if ((argc >= 2) && !strcmp(ppArgs[0], "rate")) {
            ptp_rsync_set_rate_pct(atoi(ppArgs[1]));
        } else if ((argc >= 2) && !strcmp(ppArgs[0], "interval")) {
            ptp_rsync_set_interval_ms(atoi(ppArgs[1]));
        } else {
            return -1;
        }
    }

    uint32_t ms = ptp_rsync_get_interval_ms();

    if (ms > 0) {
        MSG("> reverse sync %s, domain %u, every %u ms\n",
            ptp_rsync_is_enabled() ? "on" : "off", ptp_rsync_get_domain(), (unsigned)ms);
    } else {
        MSG("> reverse sync %s, domain %u, at %u %% of the incoming Sync interval\n",
            ptp_rsync_is_enabled() ? "on" : "off", ptp_rsync_get_domain(), (unsigned)ptp_rsync_get_rate_pct());
    }

    return 0;
}

// command assignments
enum PTP_CMD_IDS {
    CMD_RESET,
    CMD_OFFSET,
    CMD_LATENCY,
    CMD_LOG,
    CMD_TIME,
    CMD_MASTER,
    CMD_PTPINFO,
    CMD_PTPDOMAIN,
    CMD_ADDEND_TUNING,
    CMD_TRANSPORTTYPE,
    CMD_DELAYMECH,
    CMD_TRANSPEC,
    CMD_PROFILE,
    CMD_TLV,
    CMD_PROFILE_FLAGS,
    CMD_LOGPERIOD,
    CMD_COARSE_THRESHOLD,
    CMD_PRIORITY,
    CMD_GPTP,
    CMD_RSYNC,
    CMD_N
};

// command descriptors
static int sCmds[CMD_N + 1];

#endif // CLI_REG_CMD

// register cli commands
void ptp_register_cli_commands() {
#ifdef CLI_REG_CMD
    sCmds[CMD_RESET] = CLI_REG_CMD("ptp reset \t\t\tReset PTP subsystem", 2, 0, CB_reset);
    sCmds[CMD_OFFSET] = CLI_REG_CMD("ptp servo offset [offset_ns] \t\t\tSet or query clock offset", 3, 0, CB_offset);
    sCmds[CMD_LATENCY] = CLI_REG_CMD("ptp latency [<ingress_ns> <egress_ns> [<link_mbps>]] \t\t\tSet or query the timestamps' latencies to the reference plane, at any or at one link speed", 2, 0, CB_latency);
    sCmds[CMD_LOG] = CLI_REG_CMD("ptp log {def|corr|ts|info|locked|bmca|logid} {on|off} \t\t\tTurn on or off logging", 2, 2, CB_log);
    sCmds[CMD_TIME] = CLI_REG_CMD("time [ns] \t\t\tPrint time", 1, 0, CB_time);
    sCmds[CMD_MASTER] = CLI_REG_CMD("ptp master [[un]prefer] [clockid] \t\t\tMaster clock settings", 2, 0, CB_master);
    sCmds[CMD_PTPINFO] = CLI_REG_CMD("ptp info \t\t\tPrint PTP info", 2, 0, CB_ptpinfo);
    sCmds[CMD_PTPDOMAIN] = CLI_REG_CMD("ptp domain [domain]\t\t\tPrint or set PTP domain", 2, 0, CB_ptpdomain);
#ifdef PTP_ADDEND_INTERFACE
    sCmds[CMD_ADDEND_TUNING] = CLI_REG_CMD("ptp addend [addend]\t\t\tPrint or set addend", 2, 0, CB_addend);
#elif defined(PTP_HLT_INTERFACE)
    sCmds[CMD_ADDEND_TUNING] = CLI_REG_CMD("ptp tuning [tuning]\t\t\tPrint or set tuning", 2, 0, CB_tuning);
#endif
    sCmds[CMD_TRANSPORTTYPE] = CLI_REG_CMD("ptp transport [{ipv4|802.3}]\t\t\tSet or get PTP transport layer", 2, 0, CB_transportType);
    sCmds[CMD_DELAYMECH] = CLI_REG_CMD("ptp delmech [{e2e|p2p}]\t\t\tSet or get PTP delay mechanism", 2, 0, CB_delayMechanism);
    sCmds[CMD_TRANSPEC] = CLI_REG_CMD("ptp transpec [{def|gPTP}]\t\t\tSet or get PTP transportSpecific field (majorSdoId)", 2, 0, CB_transpec);
    sCmds[CMD_PROFILE] = CLI_REG_CMD("ptp profile [preset [<name>]]\t\t\tPrint or set PTP profile, or list available presets", 2, 0, CB_profile);
    sCmds[CMD_TLV] = CLI_REG_CMD("ptp tlv [preset [name]|unload]\t\t\tPrint or set TLV-chain, or list available TLV presets", 2, 0, CB_tlv);
    sCmds[CMD_PROFILE_FLAGS] = CLI_REG_CMD("ptp pflags [<flags>]\t\t\tPrint or set profile flags", 2, 0, CB_profile_flags);
    sCmds[CMD_LOGPERIOD] = CLI_REG_CMD("ptp period <delreq|sync|ann> [<lp>|matched]\t\t\tPrint or set log. periods", 2, 0, CB_logPeriod);
    sCmds[CMD_COARSE_THRESHOLD] = CLI_REG_CMD("ptp coarse [threshold]\t\t\tPrint or set coarse correction threshold", 2, 0, CB_coarseThreshold);
    sCmds[CMD_PRIORITY] = CLI_REG_CMD("ptp priority [<p1> <p2>]\t\t\tPrint or set clock priority fields", 2, 0, CB_priority);
    sCmds[CMD_GPTP] = CLI_REG_CMD("ptp gptp [status|nbthresh <ns>|nbfloor <ns>|lostresp <n>|gmcapable {on|off}|minorversion {0|1}|pathretain {on|off}|cease <s>|pdelay2011 {on|off}]\tPrint the 802.1AS status, or set its parameters", 2, 0, CB_gptp);
    sCmds[CMD_RSYNC] = CLI_REG_CMD("ptp rsync [on|off|domain <n>|rate <pct>|interval <ms>]\t\t\tReverse sync: the recovered clock sent back to a tester", 2, 0, CB_rsync);
    sCmds[CMD_N] = -1;
#endif // CLI_REG_CMD
}

void ptp_remove_cli_commands() {
#ifdef CLI_REMOVE_CMD
    for (uint8_t i = 0; i < CMD_N; i++) {
        CLI_REMOVE_CMD(i);
    }
#endif // CLI_REMOVE_CMD
}
