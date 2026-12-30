/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Ported from UniXNU-sheng (adapted for liuqin single-cell 67W). */
/* Charging thermal controller adapted for liuqin (SM8475, single-cell 8600 mAh / 67W):
 *   1. [VIRTUAL-SENSOR]: weighted skin temperature with 10 C single-sample glitch rejection and
 *      fail-safe fallback to ADSP battery temperature when board NTCs are not mapped.
 *   2. [MONITOR-BAT]: 12-step hysteresis map -> ADSP BATT_CHG_CTRL_LIM (prop 10, level 0..15).
 *   3. [SIC-BAT] / [CHG-ONLY-SIC-BAT] / [TGAME-SIC-BAT]: incremental PID controller -> ADSP
 *      BATT_CONSTANT_CURRENT (prop 12, clamped to 300..13400 mA for single-cell 67W).
 *   4. Pack JEITA & USB-C NTC safety backstops + disconnect reset (level = 0, FCC = 13.4 A).
 *
 * Pure freestanding C11/C++17 header: integer-only arithmetic, zero heap allocations, all constant
 * tables placed in __DATA_CONST,__const for kernel builds. */
#ifndef SHENG_CHARGE_THERMAL_H
#define SHENG_CHARGE_THERMAL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(__APPLE__) && defined(KERNEL)
#define SHENG_CT_RO_CONST __attribute__((section("__DATA_CONST,__const")))
#else
#define SHENG_CT_RO_CONST
#endif

enum {
    SHENG_CT_TEMP_NONE           = (int32_t)(-2147483647 - 1),
    SHENG_CT_POLL_MS             = 2000u,
    SHENG_CT_FCC_DEFAULT_UA      = 13400000u, /* 13.4 A cap for liuqin single-cell 67W */
    SHENG_CT_FCC_MIN_UA          = 300000u,
    SHENG_CT_FCC_QUANT_UA        = 100000u,   /* 100 mA quantization step */
    SHENG_CT_FCC_DEADBAND_UA     = 200000u,   /* 200 mA deadband to prevent GLINK chatter */
    SHENG_CT_GLITCH_DELTA_MC     = 10001,     /* reject >= 10.001 C jump up to 2 consecutive ticks */
    SHENG_CT_GLITCH_MAX_SKIPS    = 2u,
    SHENG_CT_TGAME_GPU_ENTER_PM  = 450u,
    SHENG_CT_TGAME_GPU_EXIT_PM   = 250u,
    SHENG_CT_TGAME_DWELL_MS      = 30000u,
    SHENG_CT_MONITOR_LEVELS      = 12u,
    SHENG_CT_SIC_NORMAL_LEVELS   = 9u,
    SHENG_CT_SIC_CHGONLY_LEVELS  = 9u,
    SHENG_CT_SIC_TGAME_LEVELS    = 10u,
    SHENG_CT_MAX_THERMAL_LEVEL   = 15u
};

enum {
    SHENG_CT_PROFILE_NORMAL   = 0u, /* screen ON, normal use */
    SHENG_CT_PROFILE_CHG_ONLY = 1u, /* screen OFF, charging only */
    SHENG_CT_PROFILE_TGAME    = 2u  /* screen ON + sustained 3D workload */
};

typedef struct {
    int32_t trig_mc;
    int32_t clr_mc;
    uint16_t target; /* screen_on ? target / 100 : target % 100 */
} ShengCtMonitorStep;

typedef struct {
    int32_t trig_mc;
    int32_t clr_mc;
    int32_t target_mc;
    int32_t ks;
    int32_t ki;
    int32_t kc;
    uint32_t max_ma;
    uint32_t min_ma;
} ShengCtSicStep;

typedef struct {
    int32_t battery_mc;    /* SHENG_CT_TEMP_NONE if unavailable */
    int32_t quiet_mc;
    int32_t cpu_mc;
    int32_t wifi_mc;
    int32_t charger0_mc;
    int32_t usb_mc;        /* SHENG_CT_TEMP_NONE if unavailable */
    uint8_t board_valid;   /* 1 when quiet/cpu/wifi/charger0 are all valid */
    uint8_t usb_valid;     /* 1 when usb_mc is valid */
    uint8_t external;      /* 1 when external power is connected */
    uint8_t panel_off;     /* 1 when display panel is off */
    uint32_t gpu_busy_pm;  /* 0..1000 GPU busy per-mille */
    uint32_t dt_ms;        /* elapsed ms since previous step */
    uint32_t max_level;    /* ADSP BATT_CHG_CTRL_LIM_MAX (clamped to <= 15) */
} ShengCtInput;

typedef struct {
    uint8_t active;             /* 1 while actively controlling charging */
    uint8_t profile;            /* SHENG_CT_PROFILE_* */
    uint8_t has_virtual;
    uint8_t sensor_fallback;    /* 1 when virtual fell back to battery_mc */
    uint8_t glitch_streak;
    uint8_t sic_hist_valid;
    uint8_t jeita_tier;         /* 0..3 pack JEITA backstop tier */
    uint8_t usb_hot;            /* 1 when USB NTC backstop active */
    int32_t virtual_mc;
    int32_t hist_mc[3];         /* [0] = T_k, [1] = T_{k-1}, [2] = T_{k-2} */
    uint16_t monitor_flags;
    uint16_t sic_flags;
    uint32_t game_enter_ms;
    uint32_t game_exit_ms;
    uint32_t sic_fcc_ua;        /* internal continuous PID output in uA */
    uint32_t applied_fcc_ua;    /* last quantized FCC sent to ADSP */
    uint8_t applied_level;      /* last thermal level sent to ADSP */
    uint8_t need_reset_send;    /* 1 after disconnect until reset (0, 13.4A) is emitted */
} ShengChargeThermal;

typedef struct {
    int32_t virtual_mc;         /* SHENG_CT_TEMP_NONE if no temperature available */
    uint8_t profile;
    uint8_t sensor_fallback;
    uint8_t jeita_tier;
    uint8_t usb_hot;
    uint8_t thermal_level;      /* 0..15 for BATT_CHG_CTRL_LIM (prop 10) */
    uint32_t fcc_ua;            /* 300000..13400000 for BATT_CONSTANT_CURRENT (prop 12) */
    uint8_t write_due;          /* 1 if ADSP properties should be updated */
} ShengCtOutput;

/* [MONITOR-BAT] hysteresis table (full 67W below 50 C, stepping down cleanly at >= 50 C). */
static const ShengCtMonitorStep kShengCtMonitorBat[SHENG_CT_MONITOR_LEVELS] SHENG_CT_RO_CONST = {
    { 50000, 48000,  300u },
    { 50300, 48500,  700u },
    { 50600, 49000,  700u },
    { 51000, 49500,  800u },
    { 51300, 50000,  900u },
    { 51600, 50300, 1000u },
    { 52000, 50600, 1000u },
    { 52400, 51000, 1100u },
    { 52800, 51500, 1300u },
    { 53200, 52000, 1400u },
    { 53600, 52500, 1400u },
    { 54000, 53000, 1500u },
};

/* [SIC-BAT] table (9 tiers, full 13.4 A below 50 C, stepping down cleanly at >= 50 C). */
static const ShengCtSicStep kShengCtSicNormal[SHENG_CT_SIC_NORMAL_LEVELS] SHENG_CT_RO_CONST = {
    { 15000, 14000,     0,        0,      0, 0, 13400u, 13400u },
    { 45000, 42000, 46000,        0,      0, 0, 13400u, 13400u },
    { 48000, 46500, 49000,        0,      0, 0, 13400u, 13400u },
    { 50000, 48500, 50200, 10650000, 670000, 0, 10000u,  7000u },
    { 50500, 49500, 50800, 10650000, 670000, 0,  7000u,  5000u },
    { 51000, 50000, 51500, 10650000, 670000, 0,  5000u,  3000u },
    { 52000, 51000, 52000, 10650000, 670000, 0,  1000u,  1000u },
    { 53000, 52000, 53000, 10650000, 670000, 0,   500u,   500u },
    { 54000, 53000, 54000, 10650000, 670000, 0,   300u,   300u },
};

/* [CHG-ONLY-SIC-BAT] table (9 tiers, full 13.4 A below 50 C, stepping down cleanly at >= 50 C). */
static const ShengCtSicStep kShengCtSicChgOnly[SHENG_CT_SIC_CHGONLY_LEVELS] SHENG_CT_RO_CONST = {
    { 15000, 14000,     0,        0,      0, 0, 13400u, 13400u },
    { 45000, 42000, 46000,        0,      0, 0, 13400u, 13400u },
    { 48000, 46500, 49000,        0,      0, 0, 13400u, 13400u },
    { 50000, 48500, 50200, 10650000, 670000, 0, 10000u,  7000u },
    { 50500, 49500, 50800, 10650000, 670000, 0,  7000u,  4000u },
    { 51000, 50000, 51500, 10650000, 670000, 0,  4000u,  2500u },
    { 52000, 51000, 52000, 10650000, 670000, 0,  1000u,  1000u },
    { 53000, 52000, 53000, 10650000, 670000, 0,   500u,   500u },
    { 54000, 53000, 54000, 10650000, 670000, 0,   300u,   300u },
};

/* [TGAME-SIC-BAT] table (10 tiers, full 13.4 A below 50 C, stepping down cleanly at >= 50 C). */
static const ShengCtSicStep kShengCtSicTgame[SHENG_CT_SIC_TGAME_LEVELS] SHENG_CT_RO_CONST = {
    { 15000, 14000,     0,        0,      0, 0, 13400u, 13400u },
    { 35000, 32000,     0,        0,      0, 0, 13400u, 13400u },
    { 42000, 40000,     0,        0,      0, 0, 13400u, 13400u },
    { 46000, 44000, 47000,        0,      0, 0, 13400u, 13400u },
    { 48000, 46500, 49000,        0,      0, 0, 13400u, 13400u },
    { 50000, 48500, 50200, 10650000, 670000, 0,  8000u,  5000u },
    { 50800, 49800, 51000, 10650000, 670000, 0,  5000u,  2500u },
    { 51500, 50500, 51800, 10650000, 670000, 0,  2500u,  1500u },
    { 52500, 51500, 52500, 10650000, 670000, 0,  1000u,   500u },
    { 53500, 52500, 53500,  6650000, 670000, 0,   500u,   300u },
};

static inline void sheng_ct_init(ShengChargeThermal *st)
{
    if (!st) return;
    for (unsigned i = 0; i < sizeof(*st); ++i) ((uint8_t *)st)[i] = 0u;
    st->virtual_mc = SHENG_CT_TEMP_NONE;
    st->sic_fcc_ua = SHENG_CT_FCC_DEFAULT_UA;
    st->applied_fcc_ua = SHENG_CT_FCC_DEFAULT_UA;
}

/* [VIRTUAL-SENSOR] formula; falls back to battery_mc when board ADC thermistors are unavailable. */
static inline int32_t sheng_ct_virtual_raw_mc(const ShengCtInput *in, uint8_t *fallback_out)
{
    if (!in || in->battery_mc == SHENG_CT_TEMP_NONE) {
        if (fallback_out) *fallback_out = 1u;
        return SHENG_CT_TEMP_NONE;
    }
    if (!in->board_valid) {
        if (fallback_out) *fallback_out = 1u;
        return in->battery_mc;
    }
    if (fallback_out) *fallback_out = 0u;
    const int64_t weighted =
        373ll  * (int64_t)in->battery_mc  +
        1000ll * (int64_t)in->quiet_mc    +
        66ll   * (int64_t)in->charger0_mc -
        716ll  * (int64_t)in->wifi_mc     +
        248ll  * (int64_t)in->cpu_mc;
    return (int32_t)(weighted / 1000ll + 865ll);
}

static inline uint8_t sheng_ct_select_profile(ShengChargeThermal *st, const ShengCtInput *in)
{
    const uint32_t dt = in->dt_ms > 60000u ? 60000u : in->dt_ms;
    if (in->panel_off) {
        st->game_enter_ms = 0u;
        st->game_exit_ms = 0u;
        return SHENG_CT_PROFILE_CHG_ONLY;
    }
    if (st->profile == SHENG_CT_PROFILE_TGAME) {
        if (in->gpu_busy_pm < SHENG_CT_TGAME_GPU_EXIT_PM) {
            st->game_exit_ms += dt;
            if (st->game_exit_ms >= SHENG_CT_TGAME_DWELL_MS) {
                st->game_enter_ms = 0u;
                st->game_exit_ms = 0u;
                return SHENG_CT_PROFILE_NORMAL;
            }
        } else {
            st->game_exit_ms = 0u;
        }
        return SHENG_CT_PROFILE_TGAME;
    }
    if (in->gpu_busy_pm >= SHENG_CT_TGAME_GPU_ENTER_PM) {
        st->game_enter_ms += dt;
        st->game_exit_ms = 0u;
        if (st->game_enter_ms >= SHENG_CT_TGAME_DWELL_MS) {
            st->game_enter_ms = 0u;
            return SHENG_CT_PROFILE_TGAME;
        }
    } else {
        st->game_enter_ms = 0u;
    }
    return SHENG_CT_PROFILE_NORMAL;
}

static inline int sheng_ct_hyst_monitor(uint16_t *flags, int32_t temp_mc)
{
    uint16_t f = *flags;
    for (int i = (int)SHENG_CT_MONITOR_LEVELS - 1; i >= 0; --i) {
        if (temp_mc >= kShengCtMonitorBat[i].trig_mc)
            f |= (uint16_t)(1u << (unsigned)i);
        else if (temp_mc <= kShengCtMonitorBat[i].clr_mc)
            f &= (uint16_t)~(1u << (unsigned)i);
    }
    *flags = f;
    for (int i = (int)SHENG_CT_MONITOR_LEVELS - 1; i >= 0; --i) {
        if (f & (uint16_t)(1u << (unsigned)i)) return i;
    }
    return -1;
}

static inline int sheng_ct_hyst_sic(uint16_t *flags, const ShengCtSicStep *table, unsigned count, int32_t temp_mc)
{
    uint16_t f = *flags;
    for (int i = (int)count - 1; i >= 0; --i) {
        if (temp_mc >= table[i].trig_mc)
            f |= (uint16_t)(1u << (unsigned)i);
        else if (temp_mc <= table[i].clr_mc)
            f &= (uint16_t)~(1u << (unsigned)i);
    }
    *flags = f;
    for (int i = (int)count - 1; i >= 0; --i) {
        if (f & (uint16_t)(1u << (unsigned)i)) return i;
    }
    return -1;
}

/* Pack JEITA backstop on raw battery_mc (50/51/52 C with 1.5 C hysteresis). */
static inline uint8_t sheng_ct_update_jeita(uint8_t cur_tier, int32_t battery_mc)
{
    static const int32_t kTrig[3] SHENG_CT_RO_CONST = { 50000, 51000, 52000 };
    static const int32_t kClr[3]  SHENG_CT_RO_CONST = { 48500, 49500, 50500 };
    if (battery_mc == SHENG_CT_TEMP_NONE) return 0u;
    uint8_t tier = 0u;
    for (unsigned i = 0; i < 3u; ++i) {
        const int32_t thr = (cur_tier > i) ? kClr[i] : kTrig[i];
        if (battery_mc < thr) break;
        tier = (uint8_t)(i + 1u);
    }
    return tier;
}

static inline uint32_t sheng_ct_quantize_fcc(uint32_t ua, uint32_t min_ua, uint32_t max_ua)
{
    if (ua <= min_ua) return min_ua;
    if (ua >= max_ua) return max_ua;
    uint32_t q = ((ua + SHENG_CT_FCC_QUANT_UA / 2u) / SHENG_CT_FCC_QUANT_UA) * SHENG_CT_FCC_QUANT_UA;
    if (q < min_ua) q = min_ua;
    if (q > max_ua) q = max_ua;
    return q;
}

/* Advance charging thermal controller by one tick (2 s while externally powered). */
static inline void sheng_ct_step(ShengChargeThermal *st, const ShengCtInput *in, ShengCtOutput *out)
{
    if (!st || !in || !out) return;
    out->virtual_mc = SHENG_CT_TEMP_NONE;
    out->profile = st->profile;
    out->sensor_fallback = st->sensor_fallback;
    out->jeita_tier = 0u;
    out->usb_hot = 0u;
    out->thermal_level = 0u;
    out->fcc_ua = SHENG_CT_FCC_DEFAULT_UA;
    out->write_due = 0u;

    /* Disconnect: reset internal state and release ADSP back to level=0, FCC=13.4 A once. */
    if (!in->external) {
        const int had_control = st->active || st->need_reset_send ||
                                st->applied_level != 0u || st->applied_fcc_ua != SHENG_CT_FCC_DEFAULT_UA;
        sheng_ct_init(st);
        if (had_control) {
            out->thermal_level = 0u;
            out->fcc_ua = SHENG_CT_FCC_DEFAULT_UA;
            out->write_due = 1u;
        }
        return;
    }

    /* Update [VIRTUAL-SENSOR] with 10 C glitch filter. */
    uint8_t fallback = 0u;
    const int32_t raw_virtual = sheng_ct_virtual_raw_mc(in, &fallback);
    if (raw_virtual == SHENG_CT_TEMP_NONE) return;
    if (st->has_virtual) {
        int32_t diff = raw_virtual - st->virtual_mc;
        if (diff < 0) diff = -diff;
        if (diff >= SHENG_CT_GLITCH_DELTA_MC && st->glitch_streak < SHENG_CT_GLITCH_MAX_SKIPS) {
            st->glitch_streak++;
        } else {
            st->virtual_mc = raw_virtual;
            st->sensor_fallback = fallback;
            st->glitch_streak = 0u;
        }
    } else {
        st->virtual_mc = raw_virtual;
        st->sensor_fallback = fallback;
        st->has_virtual = 1u;
        st->glitch_streak = 0u;
    }

    /* Profile transition: reset SIC hysteresis/history cleanly while retaining current FCC. */
    const int first_active = !st->active;
    const uint8_t next_profile = sheng_ct_select_profile(st, in);
    if (!st->active || next_profile != st->profile) {
        st->profile = next_profile;
        st->sic_flags = 0u;
        st->sic_hist_valid = 0u;
        st->active = 1u;
    }

    /* 1. [MONITOR-BAT] -> BATT_CHG_CTRL_LIM (prop 10).
     * Tables are calibrated directly to the 50 C battery temperature ceiling: full 67W
     * (level 0, 13.4 A) below 50 C, stepping down cleanly at >= 50 C. */
    const int mon_idx = sheng_ct_hyst_monitor(&st->monitor_flags, st->virtual_mc);
    uint32_t max_lvl = (in->max_level >= 1u && in->max_level <= SHENG_CT_MAX_THERMAL_LEVEL)
                       ? in->max_level : SHENG_CT_MAX_THERMAL_LEVEL;
    uint32_t level = 0u;
    if (mon_idx >= 0 && st->profile == SHENG_CT_PROFILE_NORMAL) {
        level = (uint32_t)(kShengCtMonitorBat[mon_idx].target / 100u);
    }

    /* 2. [SIC-BAT] incremental PID -> BATT_CONSTANT_CURRENT (prop 12). */
    const ShengCtSicStep *sic_table = kShengCtSicNormal;
    unsigned sic_count = SHENG_CT_SIC_NORMAL_LEVELS;
    if (st->profile == SHENG_CT_PROFILE_CHG_ONLY) {
        sic_table = kShengCtSicChgOnly;
        sic_count = SHENG_CT_SIC_CHGONLY_LEVELS;
    } else if (st->profile == SHENG_CT_PROFILE_TGAME) {
        sic_table = kShengCtSicTgame;
        sic_count = SHENG_CT_SIC_TGAME_LEVELS;
    }

    if (!st->sic_hist_valid) {
        st->hist_mc[0] = st->hist_mc[1] = st->hist_mc[2] = st->virtual_mc;
        st->sic_hist_valid = 1u;
    } else {
        st->hist_mc[2] = st->hist_mc[1];
        st->hist_mc[1] = st->hist_mc[0];
        st->hist_mc[0] = st->virtual_mc;
    }

    const int sic_idx = sheng_ct_hyst_sic(&st->sic_flags, sic_table, sic_count, st->virtual_mc);
    uint32_t min_ua = SHENG_CT_FCC_DEFAULT_UA;
    uint32_t max_ua = SHENG_CT_FCC_DEFAULT_UA;
    if (sic_idx < 0) {
        st->sic_fcc_ua = SHENG_CT_FCC_DEFAULT_UA;
    } else {
        const ShengCtSicStep *step = &sic_table[sic_idx];
        min_ua = step->min_ma * 1000u;
        max_ua = step->max_ma * 1000u;
        if (step->ks == 0 && step->ki == 0 && step->kc == 0) {
            int64_t next = (int64_t)st->sic_fcc_ua;
            if (next < (int64_t)min_ua) next = (int64_t)min_ua;
            if (next > (int64_t)max_ua) next = (int64_t)max_ua;
            st->sic_fcc_ua = (uint32_t)next;
        } else {
            const int64_t ek   = (int64_t)step->target_mc - (int64_t)st->hist_mc[0];
            const int64_t ek_1 = (int64_t)step->target_mc - (int64_t)st->hist_mc[1];
            const int64_t ek_2 = (int64_t)step->target_mc - (int64_t)st->hist_mc[2];
            const int64_t delta = ((ek - ek_1) * (int64_t)step->ks +
                                   ek * (int64_t)step->ki +
                                   (ek - 2ll * ek_1 + ek_2) * (int64_t)step->kc) / 1000ll;
            int64_t next = (int64_t)st->sic_fcc_ua + delta;
            if (next < (int64_t)min_ua) next = (int64_t)min_ua;
            if (next > (int64_t)max_ua) next = (int64_t)max_ua;
            st->sic_fcc_ua = (uint32_t)next;
        }
    }

    /* 3. Pack JEITA safety backstop (raw battery_mc) + USB connector NTC safety backstop. */
    st->jeita_tier = sheng_ct_update_jeita(st->jeita_tier, in->battery_mc);
    if (in->usb_valid) {
        if (in->usb_mc >= 60000) st->usb_hot = 1u;
        else if (in->usb_mc <= 55000) st->usb_hot = 0u;
    } else {
        st->usb_hot = 0u;
    }

    uint32_t eff_fcc = st->sic_fcc_ua;
    if (st->jeita_tier >= 3u) {
        if (eff_fcc > 300000u) eff_fcc = 300000u;
        if (st->profile == SHENG_CT_PROFILE_NORMAL && level < 15u) level = 15u;
    } else if (st->jeita_tier == 2u) {
        if (eff_fcc > 500000u) eff_fcc = 500000u;
        if (st->profile == SHENG_CT_PROFILE_NORMAL && level < 15u) level = 15u;
    } else if (st->jeita_tier == 1u) {
        if (eff_fcc > 1000000u) eff_fcc = 1000000u;
        if (st->profile == SHENG_CT_PROFILE_NORMAL && level < 14u) level = 14u;
    }
    if (st->usb_hot && eff_fcc > 1000000u) eff_fcc = 1000000u;

    if (level > max_lvl) level = max_lvl;
    if (eff_fcc < SHENG_CT_FCC_MIN_UA) eff_fcc = SHENG_CT_FCC_MIN_UA;
    if (eff_fcc > SHENG_CT_FCC_DEFAULT_UA) eff_fcc = SHENG_CT_FCC_DEFAULT_UA;

    const uint32_t q_fcc = sheng_ct_quantize_fcc(eff_fcc, SHENG_CT_FCC_MIN_UA, SHENG_CT_FCC_DEFAULT_UA);
    const uint32_t fcc_diff = q_fcc >= st->applied_fcc_ua ? (q_fcc - st->applied_fcc_ua) : (st->applied_fcc_ua - q_fcc);
    const int at_bound = (q_fcc == min_ua || q_fcc == max_ua ||
                          q_fcc == SHENG_CT_FCC_DEFAULT_UA || q_fcc == SHENG_CT_FCC_MIN_UA ||
                          st->jeita_tier != 0u || st->usb_hot != 0u);
    const int fcc_changed = (fcc_diff >= SHENG_CT_FCC_DEADBAND_UA) || (at_bound && q_fcc != st->applied_fcc_ua);
    const int lvl_changed = (uint8_t)level != st->applied_level;

    if (fcc_changed) st->applied_fcc_ua = q_fcc;
    if (lvl_changed) st->applied_level = (uint8_t)level;
    st->need_reset_send = 1u;

    out->virtual_mc = st->virtual_mc;
    out->profile = st->profile;
    out->sensor_fallback = st->sensor_fallback;
    out->jeita_tier = st->jeita_tier;
    out->usb_hot = st->usb_hot;
    out->thermal_level = st->applied_level;
    out->fcc_ua = st->applied_fcc_ua;
    /* Always emit an initial write on attach so ADSP's boot default (e.g. 2000 mA prop 10) is lifted. */
    out->write_due = (first_active || fcc_changed || lvl_changed) ? 1u : 0u;
}

#ifdef __cplusplus
}
#endif
#endif
