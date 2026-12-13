/*
 * qcom_spk_eq.h - Dynamic 10-band fixed-point (Q5.27, integer-only) parametric EQ,
 *                 Huawei-inspired volume-tracked ISO-226 Equal-Loudness Compensation,
 *                 psychoacoustic Virtual Bass harmonic synthesis, landscape M/S
 *                 stereo soundstage widening, envelope-following dynamic limiter,
 *                 Jury IIR stability validator, and CS35L43 tweeter/woofer balance
 *                 for Xiaomi Pad 6S Pro (sheng).
 *
 * Base linearization extracted from stock PixelOS/HyperOS sheng configs:
 *   - odm/etc/dolby/dax-default.xml -> <tuning name="speaker_landscape">
 *   - odm/firmware/{TRL,TLH,TLL,BLH,BLL,BRL}-cs35l43-dsp1-spk-prot.bin + dtbo.img
 * Dynamic loudness volume breakpoints calibrated to ISO-226 & 5-tier tablet acoustic
 * loudness contours (-31 dB, -18 dB, -10 dB, -3.5 dB, 0 dB).
 *
 * Live user-mode control (ShengSurfaceMode.exe Material 3 Audio Control Center)
 * updates all 10 bands, loudness/vbass/soundstage flags & intensities, pre-gain,
 * soft-limiter, bypass, and CS35L43 hardware tweeter gain in real time via
 * \\.\WinShengAudioEq IOCTLs with optional registry persistence.
 *
 * Dependency-free C11/MSVC kernel-safe header: ZERO floating-point instructions
 * (safe in ARM64 kernel mode without saving NEON/FP state) and ZERO dynamic
 * allocation.
 */
#ifndef QCOMAUD_SPK_EQ_H
#define QCOMAUD_SPK_EQ_H

#ifndef _STDINT
#include <stdint.h>
#endif
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_MSC_VER)
#define QCOMAUD_EQ_INLINE static __inline
#else
#define QCOMAUD_EQ_INLINE static inline
#endif

#define QCOMAUD_SPK_EQ_MAGIC                    0x31514551U /* 'QEQ1' */
#define QCOMAUD_SPK_EQ_VERSION                  1U
#define QCOMAUD_SPK_EQ_MAX_STAGES               10U
#define QCOMAUD_SPK_EQ_QSHIFT                   27U
#define QCOMAUD_SPK_EQ_QONE                     134217728LL /* 1 << 27 (Q5.27) */

#define QCOMAUD_SPK_EQ_MODE_BYPASS              0U
#define QCOMAUD_SPK_EQ_MODE_ACTIVE              1U
#define QCOMAUD_SPK_EQ_MODE_PIXELOS             1U

/* Bit flags packed in QCOMAUD_SPK_EQ_BLOB.flags (312-byte ABI preserved) */
#define QCOMAUD_SPK_EQ_FLAG_PERSIST             0x00000001U
#define QCOMAUD_SPK_EQ_FLAG_SOFTCLIP            0x00000002U
#define QCOMAUD_SPK_EQ_FLAG_LOUDNESS            0x00000004U /* Dynamic ISO-226 Equal-Loudness */
#define QCOMAUD_SPK_EQ_FLAG_VBASS               0x00000100U /* Psychoacoustic Virtual Bass */
#define QCOMAUD_SPK_EQ_FLAG_WIDE                0x00010000U /* Landscape M/S Soundstage (>260 Hz) */

#define QCOMAUD_SPK_EQ_LOUDNESS_SHIFT           4U
#define QCOMAUD_SPK_EQ_LOUDNESS_MASK            0x000000F0U /* 0=default(7), 1..10 */
#define QCOMAUD_SPK_EQ_VBASS_SHIFT              12U
#define QCOMAUD_SPK_EQ_VBASS_MASK               0x0000F000U /* 0=default(5), 1..10 */
#define QCOMAUD_SPK_EQ_WIDE_SHIFT               20U
#define QCOMAUD_SPK_EQ_WIDE_MASK                0x00F00000U /* 0=default(4), 1..10 */

#define QCOMAUD_SPK_EQ_PACK_LOUDNESS(lvl)       ((((uint32_t)(lvl)) & 0xFU) << QCOMAUD_SPK_EQ_LOUDNESS_SHIFT)
#define QCOMAUD_SPK_EQ_PACK_VBASS(lvl)          ((((uint32_t)(lvl)) & 0xFU) << QCOMAUD_SPK_EQ_VBASS_SHIFT)
#define QCOMAUD_SPK_EQ_PACK_WIDE(lvl)           ((((uint32_t)(lvl)) & 0xFU) << QCOMAUD_SPK_EQ_WIDE_SHIFT)

/* Default flags: pure official DAX speaker_landscape EQ + safety soft-clipper only.
 * Optional DSP effects (Loudness / Virtual Bass / Soundstage) are OFF by default. */
#define QCOMAUD_SPK_EQ_DEFAULT_ENHANCE_FLAGS (QCOMAUD_SPK_EQ_FLAG_SOFTCLIP)

/* Filter metadata types (for UI readback; DSP runs exact Q5.27 biquad coeffs) */
#define QCOMAUD_EQ_FILTER_BYPASS                0U
#define QCOMAUD_EQ_FILTER_PEAKING               1U
#define QCOMAUD_EQ_FILTER_LOWSHELF              2U
#define QCOMAUD_EQ_FILTER_HIGHSHELF             3U
#define QCOMAUD_EQ_FILTER_HIGHPASS              4U
#define QCOMAUD_EQ_FILTER_LOWPASS               5U

/* Preset IDs */
#define QCOMAUD_EQ_PRESET_PIXELOS               0U
#define QCOMAUD_EQ_PRESET_VOCAL                 1U
#define QCOMAUD_EQ_PRESET_RHYTHM                2U
#define QCOMAUD_EQ_PRESET_CINEMA                3U
#define QCOMAUD_EQ_PRESET_SOFT                  4U
#define QCOMAUD_EQ_PRESET_BYPASS                5U
#define QCOMAUD_EQ_PRESET_HIFI_LOUDNESS         6U
#define QCOMAUD_EQ_PRESET_CUSTOM                255U

/* CS35L43 AMP_GAIN (0x6C04): AMP_GAIN_ZC (bit 10) | AMP_GAIN_PCM (bits 9:5, 0.5 + N*1.0 dB) */
#define QCOMAUD_CS35L43_WOOFER_GAIN_PCM         18U /* +18.5 dB (sheng stock Amp_18p5 on all 6 amps) */
#define QCOMAUD_CS35L43_TWEETER_TRIM_DEFAULT_DB  0U /* 0 dB trim: official Halo DSP Tweeter-2K5 / Woofer-2K5 crossover + uniform +18.5 dB */
#define QCOMAUD_CS35L43_TWEETER_TRIM_MAX_DB     18U

/* Default pre-gain = -2.16 dB (round(10^(-2.16/20) * 32768) = 25566) so peak <= 0.0 dBFS */
#define QCOMAUD_SPK_EQ_PREGAIN_Q15              25566U

/* IOCTL codes for \\.\WinShengAudioEq (FILE_DEVICE_UNKNOWN = 0x22, METHOD_BUFFERED = 0) */
#define IOCTL_WINSHENG_AUD_GET_EQ               0x00222004U
#define IOCTL_WINSHENG_AUD_SET_EQ               0x00222008U
#define IOCTL_WINSHENG_AUD_RESET_EQ             0x0022200CU
#define IOCTL_WINSHENG_AUD_GET_VOL              0x00222010U /* Output: int32_t vol_fixed_db (1/65536 dB) */

typedef struct _QCOMAUD_BIQUAD_Q27 {
    int32_t b0;
    int32_t b1;
    int32_t b2;
    int32_t ma1; /* -a1 */
    int32_t ma2; /* -a2 */
} QCOMAUD_BIQUAD_Q27; /* 20 bytes */

typedef struct _QCOMAUD_EQ_BAND_META {
    uint8_t  type;        /* QCOMAUD_EQ_FILTER_* */
    uint8_t  enabled;     /* 0 or 1 */
    uint16_t freq_hz;     /* 20..22000 Hz */
    int16_t  gain_db_x10; /* -180..+180 (-18.0..+18.0 dB) */
    uint16_t q_x100;      /* 20..1200 (0.20..12.00) */
} QCOMAUD_EQ_BAND_META; /* 8 bytes */

/* Fixed 312-byte ABI shared across QcomAudio.sys (IOCTL + REG_BINARY) and ShengSurfaceMode.exe */
typedef struct _QCOMAUD_SPK_EQ_BLOB {
    uint32_t             magic;
    uint32_t             version;
    uint32_t             flags;
    uint32_t             mode;
    uint32_t             tweeter_trim_db;
    uint32_t             pre_gain_q15;
    uint32_t             num_stages;
    uint32_t             preset_id;
    QCOMAUD_BIQUAD_Q27   stages[QCOMAUD_SPK_EQ_MAX_STAGES];
    QCOMAUD_EQ_BAND_META meta[QCOMAUD_SPK_EQ_MAX_STAGES];
} QCOMAUD_SPK_EQ_BLOB; /* 32 + 200 + 80 = 312 bytes */

typedef struct _QCOMAUD_SPK_EQ_STATE {
    /* Transposed Direct Form II state in Q16 (16 fractional bits below PCM LSB) */
    int64_t z1[2][QCOMAUD_SPK_EQ_MAX_STAGES];
    int64_t z2[2][QCOMAUD_SPK_EQ_MAX_STAGES];

    /* Dynamic Equal-Loudness parallel filter states (3 bands x stereo) */
    int64_t ld_low_z1[2], ld_low_z2[2];
    int64_t ld_mid_z1[2], ld_mid_z2[2];
    int64_t ld_air_z1[2], ld_air_z2[2];

    /* Psychoacoustic Virtual Bass (mono sub extractor + harmonic bandpass) */
    int64_t vb_sub_z1, vb_sub_z2;
    int64_t vb_harm_z1, vb_harm_z2;

    /* Landscape M/S Stereo Soundstage high-pass side filter (>260 Hz) */
    int64_t wide_z1, wide_z2;

    /* Click-free per-sample smoothed gains (Q12, 4096 = 1.0) & envelope limiter */
    int32_t smooth_low_q12;
    int32_t smooth_mid_q12;
    int32_t smooth_air_q12;
    int32_t smooth_vb_q12;
    int32_t smooth_wide_q12;
    int32_t smooth_init;
    int64_t env_q16;
} QCOMAUD_SPK_EQ_STATE;

/* Official Xiaomi sheng odm/etc/dolby/dax-default.xml (speaker_landscape, 48 kHz) 7-stage Q5.27 fit:
 *   47Hz -1.5, 141..234Hz ~0..+0.4, 469..844Hz -6.6..-3.4 notch, 1688..3000Hz +1.3..+2.0 presence,
 *   4688Hz -2.9 dip, 7125..13875Hz -7.3..-11.5..-8.3 treble roll-off (1.31 dB RMS across all 20 DAX bands). */
static const QCOMAUD_BIQUAD_Q27 g_QcomAudPixelOsStages[7] = {
    {  133699076, -267398152,  133699076,  267396132, -133182445 }, /* HP   42 Hz  0.0 dB Q=0.71 */
    {  134517870, -265150748,  130733088,  265150748, -131033231 }, /* PK  210 Hz +1.5 dB Q=1.05 */
    {  130837764, -254640066,  124348676,  254640066, -120968712 }, /* PK  500 Hz -6.2 dB Q=0.90 */
    {  138808099, -230535313,  102100665,  230535313, -106691036 }, /* PK 2250 Hz +2.5 dB Q=1.10 */
    {  130433312, -193827722,  106651152,  193827722, -102866736 }, /* PK 4688 Hz -2.4 dB Q=2.50 */
    {  119062578,  -78000018,   84761292,   78000018,  -69606142 }, /* PK 9000 Hz -5.5 dB Q=2.00 */
    {   77894100,  -30176782,   21924668,  114080307,  -49504565 }  /* HS 8200 Hz -7.2 dB Q=0.85 */
};

/* Fixed-frequency Q5.27 auxiliary biquads (48 kHz, Jury-verified unconditionally stable) */
static const QCOMAUD_BIQUAD_Q27 g_QcomAudLoudLowBpf  = {   1304826,          0,   -1304826,  265799241, -131608076 }; /* BPF 108 Hz Q=0.72 */
static const QCOMAUD_BIQUAD_Q27 g_QcomAudLoudMidBpf  = {   4473174,          0,   -4473174,  258741604, -125271380 }; /* BPF 580 Hz Q=1.10 */
static const QCOMAUD_BIQUAD_Q27 g_QcomAudLoudAirHpf1 = {  87466115,  -87466115,          0,   40714503,          0 }; /* HPF1 7500 Hz */
static const QCOMAUD_BIQUAD_Q27 g_QcomAudVbassSubBpf = {    699093,          0,    -699093,  267026692, -132819543 }; /* BPF 68 Hz Q=0.85 */
static const QCOMAUD_BIQUAD_Q27 g_QcomAudVbassHrmBpf = {   1400434,          0,   -1400434,  265586741, -131416860 }; /* BPF 145 Hz Q=0.90 */
static const QCOMAUD_BIQUAD_Q27 g_QcomAudWideSideHpf = { 131026217, -262052434,  131026217,  261976535, -127910605 }; /* HPF 260 Hz Q=0.71 */

static const QCOMAUD_EQ_BAND_META g_QcomAudPixelOsMeta[QCOMAUD_SPK_EQ_MAX_STAGES] = {
    { QCOMAUD_EQ_FILTER_HIGHPASS,  1U,    42U,    0,  71U },
    { QCOMAUD_EQ_FILTER_PEAKING,   1U,   210U,   15, 105U },
    { QCOMAUD_EQ_FILTER_PEAKING,   1U,   500U,  -62,  90U },
    { QCOMAUD_EQ_FILTER_PEAKING,   1U,  2250U,   25, 110U },
    { QCOMAUD_EQ_FILTER_PEAKING,   1U,  4688U,  -24, 250U },
    { QCOMAUD_EQ_FILTER_PEAKING,   1U,  9000U,  -55, 200U },
    { QCOMAUD_EQ_FILTER_HIGHSHELF, 1U,  8200U,  -72,  85U },
    { QCOMAUD_EQ_FILTER_PEAKING,   0U,   120U,    0, 100U },
    { QCOMAUD_EQ_FILTER_PEAKING,   0U,  1000U,    0, 100U },
    { QCOMAUD_EQ_FILTER_PEAKING,   0U, 14000U,    0, 100U }
};

QCOMAUD_EQ_INLINE uint32_t qcomaud_spk_eq_get_loudness_level(uint32_t flags)
{
    if ((flags & QCOMAUD_SPK_EQ_FLAG_LOUDNESS) == 0U) return 0U;
    uint32_t v = (flags & QCOMAUD_SPK_EQ_LOUDNESS_MASK) >> QCOMAUD_SPK_EQ_LOUDNESS_SHIFT;
    if (v == 0U) v = 7U;
    if (v > 10U) v = 10U;
    return v;
}

QCOMAUD_EQ_INLINE uint32_t qcomaud_spk_eq_get_vbass_level(uint32_t flags)
{
    if ((flags & QCOMAUD_SPK_EQ_FLAG_VBASS) == 0U) return 0U;
    uint32_t v = (flags & QCOMAUD_SPK_EQ_VBASS_MASK) >> QCOMAUD_SPK_EQ_VBASS_SHIFT;
    if (v == 0U) v = 5U;
    if (v > 10U) v = 10U;
    return v;
}

QCOMAUD_EQ_INLINE uint32_t qcomaud_spk_eq_get_wide_level(uint32_t flags)
{
    if ((flags & QCOMAUD_SPK_EQ_FLAG_WIDE) == 0U) return 0U;
    uint32_t v = (flags & QCOMAUD_SPK_EQ_WIDE_MASK) >> QCOMAUD_SPK_EQ_WIDE_SHIFT;
    if (v == 0U) v = 4U;
    if (v > 10U) v = 10U;
    return v;
}

QCOMAUD_EQ_INLINE void qcomaud_spk_eq_init_pixelos_default(QCOMAUD_SPK_EQ_BLOB *blob)
{
    if (!blob) return;
    uint8_t *p = (uint8_t *)blob;
    for (size_t i = 0U; i < sizeof(QCOMAUD_SPK_EQ_BLOB); i++) p[i] = 0U;

    blob->magic           = QCOMAUD_SPK_EQ_MAGIC;
    blob->version         = QCOMAUD_SPK_EQ_VERSION;
    blob->flags           = QCOMAUD_SPK_EQ_DEFAULT_ENHANCE_FLAGS;
    blob->mode            = QCOMAUD_SPK_EQ_MODE_ACTIVE;
    blob->tweeter_trim_db = QCOMAUD_CS35L43_TWEETER_TRIM_DEFAULT_DB;
    blob->pre_gain_q15    = QCOMAUD_SPK_EQ_PREGAIN_Q15;
    blob->num_stages      = 7U;
    blob->preset_id       = QCOMAUD_EQ_PRESET_PIXELOS;
    for (uint32_t i = 0U; i < 7U; i++) {
        blob->stages[i] = g_QcomAudPixelOsStages[i];
    }
    for (uint32_t i = 7U; i < QCOMAUD_SPK_EQ_MAX_STAGES; i++) {
        blob->stages[i].b0 = (int32_t)QCOMAUD_SPK_EQ_QONE;
    }
    for (uint32_t i = 0U; i < QCOMAUD_SPK_EQ_MAX_STAGES; i++) {
        blob->meta[i] = g_QcomAudPixelOsMeta[i];
    }
}

/*
 * Strict Jury IIR stability + bounds validator for untrusted user-mode EQ blobs.
 * Every active biquad must have all poles strictly inside the unit circle (|z| < 1):
 *   |a2| < 1,  1 + a1 + a2 > 0,  1 - a1 + a2 > 0
 * where ma1 = -a1 and ma2 = -a2 in Q5.27.
 */
QCOMAUD_EQ_INLINE int qcomaud_spk_eq_validate_blob(const QCOMAUD_SPK_EQ_BLOB *blob)
{
    if (!blob) return 0;
    if (blob->magic != QCOMAUD_SPK_EQ_MAGIC) return 0;
    if (blob->version != QCOMAUD_SPK_EQ_VERSION) return 0;
    if (blob->mode > QCOMAUD_SPK_EQ_MODE_ACTIVE) return 0;
    if (blob->tweeter_trim_db > QCOMAUD_CS35L43_TWEETER_TRIM_MAX_DB) return 0;
    if (blob->pre_gain_q15 > 65536U) return 0; /* max +6 dB */
    if (blob->num_stages > QCOMAUD_SPK_EQ_MAX_STAGES) return 0;

    const int64_t one = QCOMAUD_SPK_EQ_QONE;
    const int64_t max_b = one * 15LL; /* safely within Q5.27 [-16, +16) */
    for (uint32_t i = 0U; i < blob->num_stages; i++) {
        const QCOMAUD_BIQUAD_Q27 *c = &blob->stages[i];
        int64_t b0  = (int64_t)c->b0;
        int64_t b1  = (int64_t)c->b1;
        int64_t b2  = (int64_t)c->b2;
        int64_t ma1 = (int64_t)c->ma1;
        int64_t ma2 = (int64_t)c->ma2;
        if (b0 < -max_b || b0 > max_b || b1 < -max_b || b1 > max_b || b2 < -max_b || b2 > max_b) {
            return 0;
        }
        /* Jury stability criterion with small safety margin from unit circle */
        int64_t a1 = -ma1;
        int64_t a2 = -ma2;
        if (a2 <= -(one - 16LL) || a2 >= (one - 16LL)) return 0;
        if ((one + a1 + a2) <= 16LL) return 0;
        if ((one - a1 + a2) <= 16LL) return 0;
    }
    return 1;
}

/* Return 1 if (bus_idx, i2c_addr) is one of sheng's 2 dedicated tweeters (TLH or BLH). */
QCOMAUD_EQ_INLINE int qcomaud_cs35l43_is_tweeter(int bus_idx, uint8_t i2c_addr)
{
    if (bus_idx == 0 && i2c_addr == 0x41U) return 1; /* SeTop @0x41 = TLH (Top Left High) */
    if (bus_idx == 1 && i2c_addr == 0x40U) return 1; /* Se6   @0x40 = BLH (Bottom Left High) */
    return 0;
}

/* Compute CS35L43 AMP_GAIN (0x6C04) register value with per-speaker tweeter trim. */
QCOMAUD_EQ_INLINE uint32_t qcomaud_cs35l43_amp_gain_reg(
    int bus_idx,
    uint8_t i2c_addr,
    uint32_t eq_mode,
    uint32_t tweeter_trim_db)
{
    uint32_t pcm = QCOMAUD_CS35L43_WOOFER_GAIN_PCM;
    if (eq_mode != QCOMAUD_SPK_EQ_MODE_BYPASS && qcomaud_cs35l43_is_tweeter(bus_idx, i2c_addr)) {
        uint32_t trim = (tweeter_trim_db > QCOMAUD_CS35L43_TWEETER_TRIM_MAX_DB)
                      ? QCOMAUD_CS35L43_TWEETER_TRIM_MAX_DB
                      : tweeter_trim_db;
        pcm = QCOMAUD_CS35L43_WOOFER_GAIN_PCM - trim;
    }
    return (1U << 10) | (pcm << 5);
}

QCOMAUD_EQ_INLINE void qcomaud_spk_eq_reset(QCOMAUD_SPK_EQ_STATE *st)
{
    if (!st) return;
    uint8_t *p = (uint8_t *)st;
    for (size_t i = 0U; i < sizeof(QCOMAUD_SPK_EQ_STATE); i++) p[i] = 0U;
}

/* Signed arithmetic right shift with half-up rounding, UB-free for negative values. */
QCOMAUD_EQ_INLINE int64_t qcomaud_rshift_round(int64_t v, unsigned int shift)
{
    int64_t half = (int64_t)1 << (shift - 1U);
    if (v >= 0) {
        return (int64_t)(((uint64_t)v + (uint64_t)half) >> shift);
    } else {
        uint64_t mag = (uint64_t)(-(v + 1)) + 1ULL;
        uint64_t q = (mag + (uint64_t)half) >> shift;
        return -(int64_t)q;
    }
}

QCOMAUD_EQ_INLINE int64_t qcomaud_biquad_step(
    const QCOMAUD_BIQUAD_Q27 *c,
    int64_t x,
    int64_t *z1,
    int64_t *z2)
{
    int64_t y   = qcomaud_rshift_round((int64_t)c->b0 * x, QCOMAUD_SPK_EQ_QSHIFT) + *z1;
    int64_t nz1 = qcomaud_rshift_round((int64_t)c->b1 * x + (int64_t)c->ma1 * y, QCOMAUD_SPK_EQ_QSHIFT) + *z2;
    int64_t nz2 = qcomaud_rshift_round((int64_t)c->b2 * x + (int64_t)c->ma2 * y, QCOMAUD_SPK_EQ_QSHIFT);
    *z1 = nz1;
    *z2 = nz2;
    return y;
}

/*
 * Map live Windows Master Volume (vol_fixed_db in 1/65536 dB, typically -48..0 dB)
 * to continuous equal-loudness compensation factor in Q12 [205..4096] (0.05..1.00),
 * following Huawei's 5-tier volume breakpoints (-31, -18, -10, -3.5, 0 dB):
 *   <= -31.0 dB -> 4096 (1.00, full quiet-listening bass & air compensation)
 *      -18.0 dB -> 3482 (0.85, rich low-mid listening fullness)
 *      -10.0 dB -> 2376 (0.58, balanced hi-fi warmth)
 *       -3.5 dB ->  901 (0.22, tight controlled bass)
 *    >=  0.0 dB ->  205 (0.05, maximum-volume excursion protection)
 */
QCOMAUD_EQ_INLINE int32_t qcomaud_spk_eq_loudness_factor_q12(int32_t vol_fixed_db)
{
    /* Convert 1/65536 dB -> tenths of dB (db_x10 in [-600..0]) */
    int64_t db_x10 = ((int64_t)vol_fixed_db * 10LL) / 65536LL;
    if (db_x10 <= -310LL) return 4096;
    if (db_x10 >= 0LL)    return 205;
    if (db_x10 < -180LL) {
        /* [-310 .. -180] -> [4096 .. 3482] */
        return (int32_t)(4096LL - ((db_x10 + 310LL) * (4096LL - 3482LL)) / 130LL);
    }
    if (db_x10 < -100LL) {
        /* [-180 .. -100] -> [3482 .. 2376] */
        return (int32_t)(3482LL - ((db_x10 + 180LL) * (3482LL - 2376LL)) / 80LL);
    }
    if (db_x10 < -35LL) {
        /* [-100 .. -35] -> [2376 .. 901] */
        return (int32_t)(2376LL - ((db_x10 + 100LL) * (2376LL - 901LL)) / 65LL);
    }
    /* [-35 .. 0] -> [901 .. 205] */
    return (int32_t)(901LL - ((db_x10 + 35LL) * (901LL - 205LL)) / 35LL);
}

/* Transparent soft limiter above +/-28672 (-1.16 dBFS) smoothly asymptotically capping at +/-32767. */
QCOMAUD_EQ_INLINE int16_t qcomaud_spk_eq_softclip(int64_t x)
{
    const int64_t knee = 28672LL;
    const int64_t headroom = 4095LL;
    if (x > knee) {
        int64_t d = x - knee;
        int64_t out = knee + (d * headroom) / (d + headroom);
        if (out > 32767LL) out = 32767LL;
        return (int16_t)out;
    }
    if (x < -knee) {
        int64_t d = (-x) - knee;
        int64_t out = -(knee + (d * headroom) / (d + headroom));
        if (out < -32767LL) out = -32767LL;
        return (int16_t)out;
    }
    return (int16_t)x;
}

QCOMAUD_EQ_INLINE int16_t qcomaud_spk_eq_hardclip(int64_t x)
{
    if (x > 32767LL) return 32767;
    if (x < -32768LL) return -32768;
    return (int16_t)x;
}

/*
 * Process interleaved 16-bit stereo 48 kHz PCM frames through an active QCOMAUD_SPK_EQ_BLOB
 * with live hardware volume awareness (vol_fixed_db in 1/65536 dB) for dynamic Equal-Loudness,
 * psychoacoustic Virtual Bass harmonic synthesis, landscape M/S soundstage widening, and
 * smooth envelope-following dynamic limiting.
 * dst and src may be distinct buffers or identical (in-place safe).
 */
QCOMAUD_EQ_INLINE void qcomaud_spk_eq_process_blob_s16_stereo_vol(
    QCOMAUD_SPK_EQ_STATE *st,
    const QCOMAUD_SPK_EQ_BLOB *cfg,
    int16_t *dst,
    const int16_t *src,
    size_t num_frames,
    int32_t vol_fixed_db)
{
    if (!dst || !src || num_frames == 0U) return;
    if (!st || !cfg || cfg->mode == QCOMAUD_SPK_EQ_MODE_BYPASS) {
        if (dst != src) {
            size_t total_samples = num_frames * 2U;
            for (size_t i = 0U; i < total_samples; i++) {
                dst[i] = src[i];
            }
        }
        return;
    }

    uint32_t nstages = (cfg->num_stages > QCOMAUD_SPK_EQ_MAX_STAGES)
                     ? QCOMAUD_SPK_EQ_MAX_STAGES
                     : cfg->num_stages;
    int64_t pre_q15 = (int64_t)cfg->pre_gain_q15;
    int use_softclip = ((cfg->flags & QCOMAUD_SPK_EQ_FLAG_SOFTCLIP) != 0U) ? 1 : 0;

    uint32_t ld_lvl   = qcomaud_spk_eq_get_loudness_level(cfg->flags);
    uint32_t vb_lvl   = qcomaud_spk_eq_get_vbass_level(cfg->flags);
    uint32_t wide_lvl = qcomaud_spk_eq_get_wide_level(cfg->flags);
    int any_enhance   = (ld_lvl > 0U || vb_lvl > 0U || wide_lvl > 0U) ? 1 : 0;

    /* Compute target parallel gains in Q12 (4096 = 1.0) from live volume */
    int32_t comp_q12 = qcomaud_spk_eq_loudness_factor_q12(vol_fixed_db); /* 205..4096 */
    int32_t tgt_low_q12  = 0;
    int32_t tgt_mid_q12  = 0;
    int32_t tgt_air_q12  = 0;
    int32_t tgt_vb_q12   = 0;
    int32_t tgt_wide_q12 = 0;

    if (ld_lvl > 0U) {
        /* Low bass bloom: up to +0.95x (+5.8 dB) at quiet vol, tapering cleanly with volume */
        tgt_low_q12 = (int32_t)(((int64_t)3891LL * (int64_t)comp_q12 * (int64_t)ld_lvl) / 40960LL);
        /* Gentle 580 Hz high-SPL anti-boxiness trim: -0.03 at quiet -> -0.14 (-1.3 dB) at max SPL */
        int64_t high_spl_q12 = 4096LL - (int64_t)comp_q12;
        int64_t mid_cut_q12  = 123LL + (high_spl_q12 * 450LL) / 4096LL; /* 123..573 */
        tgt_mid_q12 = -(int32_t)((mid_cut_q12 * (int64_t)ld_lvl) / 10LL);
        /* Air sparkle (>7.5 kHz): up to +0.38x (+2.8 dB) at quiet vol, 0 at max vol */
        tgt_air_q12 = (int32_t)(((int64_t)1556LL * (int64_t)comp_q12 * (int64_t)ld_lvl) / 40960LL);
    }
    if (vb_lvl > 0U) {
        /* Virtual Bass wet mix (Q12): tight natural bass punch, gently eases -40% at max vol */
        int64_t vb_taper_q12 = 2458LL + ((int64_t)comp_q12 * 1638LL) / 4096LL; /* 0.60..1.00 */
        tgt_vb_q12 = (int32_t)((2867LL * vb_taper_q12 * (int64_t)vb_lvl) / 40960LL); /* up to ~0.70x */
    }
    if (wide_lvl > 0U) {
        /* Landscape M/S soundstage width (>260 Hz): 0..0.42 (Q12: 0..1720) */
        tgt_wide_q12 = (int32_t)((1720LL * (int64_t)wide_lvl) / 10LL);
    }

    if (!st->smooth_init) {
        st->smooth_low_q12  = tgt_low_q12;
        st->smooth_mid_q12  = tgt_mid_q12;
        st->smooth_air_q12  = tgt_air_q12;
        st->smooth_vb_q12   = tgt_vb_q12;
        st->smooth_wide_q12 = tgt_wide_q12;
        st->smooth_init     = 1;
    }

    int32_t g_low  = st->smooth_low_q12;
    int32_t g_mid  = st->smooth_mid_q12;
    int32_t g_air  = st->smooth_air_q12;
    int32_t g_vb   = st->smooth_vb_q12;
    int32_t g_wide = st->smooth_wide_q12;
    int64_t env    = st->env_q16;

    for (size_t f = 0U; f < num_frames; f++) {
        /* Smooth gain transitions (~13 ms time constant at 48 kHz: step = diff / 512) */
        if (g_low  != tgt_low_q12)  { int32_t d = tgt_low_q12  - g_low;  g_low  += (d > 0) ? ((d + 511) >> 9) : -(((-d) + 511) >> 9); }
        if (g_mid  != tgt_mid_q12)  { int32_t d = tgt_mid_q12  - g_mid;  g_mid  += (d > 0) ? ((d + 511) >> 9) : -(((-d) + 511) >> 9); }
        if (g_air  != tgt_air_q12)  { int32_t d = tgt_air_q12  - g_air;  g_air  += (d > 0) ? ((d + 511) >> 9) : -(((-d) + 511) >> 9); }
        if (g_vb   != tgt_vb_q12)   { int32_t d = tgt_vb_q12   - g_vb;   g_vb   += (d > 0) ? ((d + 511) >> 9) : -(((-d) + 511) >> 9); }
        if (g_wide != tgt_wide_q12) { int32_t d = tgt_wide_q12 - g_wide; g_wide += (d > 0) ? ((d + 511) >> 9) : -(((-d) + 511) >> 9); }

        /* Stage 1: Pre-gain + 10-band Parametric EQ (stereo independent) */
        int64_t lr[2];
        for (uint32_t ch = 0U; ch < 2U; ch++) {
            int64_t s_in = (int64_t)src[f * 2U + ch];
            int64_t x = (s_in * pre_q15) * 2LL; /* Q16 */
            for (uint32_t k = 0U; k < nstages; k++) {
                x = qcomaud_biquad_step(&cfg->stages[k], x, &st->z1[ch][k], &st->z2[ch][k]);
            }
            lr[ch] = x;
        }

        if (any_enhance) {
            /* Stage 2: Dynamic Volume-Tracked Equal-Loudness Compensation */
            if (ld_lvl > 0U || g_low != 0 || g_mid != 0 || g_air != 0) {
                for (uint32_t ch = 0U; ch < 2U; ch++) {
                    int64_t x = lr[ch];
                    int64_t y_low = qcomaud_biquad_step(&g_QcomAudLoudLowBpf,  x, &st->ld_low_z1[ch], &st->ld_low_z2[ch]);
                    int64_t y_mid = qcomaud_biquad_step(&g_QcomAudLoudMidBpf,  x, &st->ld_mid_z1[ch], &st->ld_mid_z2[ch]);
                    int64_t y_air = qcomaud_biquad_step(&g_QcomAudLoudAirHpf1, x, &st->ld_air_z1[ch], &st->ld_air_z2[ch]);
                    x += qcomaud_rshift_round(y_low * (int64_t)g_low, 12U);
                    x += qcomaud_rshift_round(y_mid * (int64_t)g_mid, 12U);
                    x += qcomaud_rshift_round(y_air * (int64_t)g_air, 12U);
                    lr[ch] = x;
                }
            }

            /* Stage 3: Psychoacoustic Virtual Bass Harmonic Synthesis (45-105 Hz -> 105-240 Hz) */
            if (vb_lvl > 0U || g_vb != 0) {
                int64_t mono = (lr[0] + lr[1]) / 2LL;
                int64_t sub_q16 = qcomaud_biquad_step(&g_QcomAudVbassSubBpf, mono, &st->vb_sub_z1, &st->vb_sub_z2);
                int64_t s = qcomaud_rshift_round(sub_q16, 16U); /* signed PCM scale */
                int64_t abs_s = (s < 0) ? -s : s;
                /* Clean warm 2nd-harmonic (even-order) shaper — zero harsh odd-harmonic fuzz */
                int64_t h2 = (abs_s * abs_s) / (abs_s + 8192LL);
                int64_t raw_h_q16 = h2 * 65536LL;
                /* Clean bandpass strips DC offset from h2 and harsh upper overtones > 280 Hz */
                int64_t harm_q16 = qcomaud_biquad_step(&g_QcomAudVbassHrmBpf, raw_h_q16, &st->vb_harm_z1, &st->vb_harm_z2);
                int64_t add_vb = qcomaud_rshift_round(harm_q16 * (int64_t)g_vb, 12U);
                lr[0] += add_vb;
                lr[1] += add_vb;
            }

            /* Stage 4: Frequency-Selective Landscape M/S Stereo Soundstage (>260 Hz only) */
            if (wide_lvl > 0U || g_wide != 0) {
                int64_t side = (lr[0] - lr[1]) / 2LL;
                int64_t side_hi = qcomaud_biquad_step(&g_QcomAudWideSideHpf, side, &st->wide_z1, &st->wide_z2);
                int64_t extra = qcomaud_rshift_round(side_hi * (int64_t)g_wide, 12U);
                lr[0] += extra;
                lr[1] -= extra;
            }

            /* Stage 5: Smooth Envelope-Following Dynamic Peak Limiter (knee = 25600 / -2.1 dBFS) */
            int64_t a0 = (lr[0] < 0) ? -lr[0] : lr[0];
            int64_t a1 = (lr[1] < 0) ? -lr[1] : lr[1];
            int64_t peak = (a0 > a1) ? a0 : a1;
            if (peak > env) {
                /* Fast attack (~1.3 ms at 48 kHz: / 64) */
                env += (peak - env) >> 6;
            } else {
                /* Smooth release (~107 ms at 48 kHz: / 4096) */
                env -= (env - peak) >> 12;
                if (env < 0) env = 0;
            }
            const int64_t lim_knee_q16 = 25600LL * 65536LL;
            if (env > lim_knee_q16) {
                /* Smooth gain reduction keeping peaks gently inside soft-clip headroom */
                int64_t target_q16 = lim_knee_q16 + ((env - lim_knee_q16) / 4LL);
                int64_t gr_q15 = (target_q16 * 32768LL) / env;
                if (gr_q15 < 8192LL) gr_q15 = 8192LL;
                lr[0] = qcomaud_rshift_round(lr[0] * gr_q15, 15U);
                lr[1] = qcomaud_rshift_round(lr[1] * gr_q15, 15U);
            }
        }

        for (uint32_t ch = 0U; ch < 2U; ch++) {
            int64_t s_out = qcomaud_rshift_round(lr[ch], 16U);
            dst[f * 2U + ch] = use_softclip ? qcomaud_spk_eq_softclip(s_out) : qcomaud_spk_eq_hardclip(s_out);
        }
    }

    st->smooth_low_q12  = g_low;
    st->smooth_mid_q12  = g_mid;
    st->smooth_air_q12  = g_air;
    st->smooth_vb_q12   = g_vb;
    st->smooth_wide_q12 = g_wide;
    st->env_q16         = env;
}

/* Backwards-compatible blob entry point (assumes 0 dB reference volume) */
QCOMAUD_EQ_INLINE void qcomaud_spk_eq_process_blob_s16_stereo(
    QCOMAUD_SPK_EQ_STATE *st,
    const QCOMAUD_SPK_EQ_BLOB *cfg,
    int16_t *dst,
    const int16_t *src,
    size_t num_frames)
{
    qcomaud_spk_eq_process_blob_s16_stereo_vol(st, cfg, dst, src, num_frames, 0);
}

/* Backwards-compatible wrapper using pure static PixelOS EQ curve */
QCOMAUD_EQ_INLINE void qcomaud_spk_eq_process_s16_stereo(
    QCOMAUD_SPK_EQ_STATE *st,
    int16_t *dst,
    const int16_t *src,
    size_t num_frames,
    uint32_t mode)
{
    QCOMAUD_SPK_EQ_BLOB def;
    qcomaud_spk_eq_init_pixelos_default(&def);
    def.flags = QCOMAUD_SPK_EQ_FLAG_SOFTCLIP;
    def.mode = mode;
    qcomaud_spk_eq_process_blob_s16_stereo_vol(st, &def, dst, src, num_frames, 0);
}

#ifdef __cplusplus
}
#endif

#endif /* QCOMAUD_SPK_EQ_H */
