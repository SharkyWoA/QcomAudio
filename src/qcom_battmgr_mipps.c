/*
 * qcom_battmgr_mipps.c - Non-blocking SM8550 PMIC GLink Reactor:
 *   - UCSI 1.2/2.0 PPM (owner 32779, strict UCSI 6.5.4 ACK_CC_CI, SET_UOR Host role)
 *   - Battmgr telemetry & dual fuel-gauge HMAC-SHA256 authentication (owner 32778)
 *   - Xiaomi MiPPS 120W UVDM charger authentication (PDO2 -> SET_UOR -> 200ms -> SVID -> VDM)
 *   - Host-side SDP/CDP input current limit policy & unsolicited Altmode PAN ACK
 */
#include "qcom_battmgr_mipps.h"
#include <stdio.h>
#include <string.h>

#if defined(_MSC_VER) || defined(_WIN32)
#define bm_snprintf _snprintf
#else
#define bm_snprintf snprintf
#endif

/* Reactor timing budgets (milliseconds) */
#define BM_REQ_TIMEOUT_MS           2000ULL
#define BM_UCSI_REQ_TIMEOUT_MS      1000ULL
#define BM_UCSI_POLL_INTERVAL_MS    20ULL
#define BM_UCSI_MAX_POLLS           250U
#define BM_PAN_REQ_TIMEOUT_MS       1000ULL
#define BM_NOTIF_DEBOUNCE_MS        50ULL
#define BM_REFRESH_ACTIVE_MS        5000ULL
#define BM_PEN_HALL_POLL_MS         500ULL
#define BM_PEN_SETTLE_INTERVAL_MS   1000ULL
#define BM_PEN_SETTLE_WINDOW_MS     3500ULL
#define BM_REFRESH_SCREENOFF_MS     30000ULL
#define BM_SLOW_REFRESH_MS          60000ULL
#define BM_DIAG_THROTTLE_MS         30000ULL
#define BM_FG_SETTLE_MS             1400ULL
#define BM_FG_POST_SETTLE_MS        500ULL
#define BM_FG_RETRY_MS              200ULL
#define BM_FG_LATE_RETRY_DELAY_MS   15000ULL
#define BM_AC_DEBOUNCE_STEP_MS      450ULL
#define BM_AC_DEBOUNCE_RECHECK_MS   500ULL
#define BM_SMART_CHG_MAX_TRIES      3U
#define BM_PDO2_SVID_RETRY_MS       500ULL
#define BM_HOST_ROLE_TIMEOUT_MS     3000ULL
#define BM_HOST_ROLE_SETTLE_MS      200ULL
#define BM_VDM_POLL_INTERVAL_MS     20ULL
#define BM_VDM_STATE_TIMEOUT_MS     2000ULL
#define BM_ADAPTER_ID_RETRY_MS      100ULL
#define BM_MIPPS_RETRY_MS           1000ULL
#define BM_SDP_LIMIT_UA             900000U
#define BM_CDP_LIMIT_UA             1500000U
#define BM_ICL_MAX_ATTEMPTS         3U

/* ============================================================================
 * Little-Endian / Big-Endian Wire Helpers
 * ========================================================================== */
static uint32_t bm_rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void bm_wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void bm_wr_le64(uint8_t *p, uint64_t v) {
    bm_wr_le32(p + 0, (uint32_t)(v & 0xFFFFFFFFULL));
    bm_wr_le32(p + 4, (uint32_t)((v >> 32) & 0xFFFFFFFFULL));
}

static uint16_t bm_rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t bm_rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

static void bm_wr_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)((v >> 24) & 0xFFU);
    p[1] = (uint8_t)((v >> 16) & 0xFFU);
    p[2] = (uint8_t)((v >> 8) & 0xFFU);
    p[3] = (uint8_t)(v & 0xFFU);
}

static void bm_log(BM_CLIENT *cli, const char *s) {
    if (cli && cli->ops.log_line) {
        cli->ops.log_line(cli->ops.ctx, s);
    }
}

static void bm_write_hdr_ex(uint8_t out[12], uint32_t owner, uint32_t type, uint32_t opcode) {
    bm_wr_le32(out + 0, owner);
    bm_wr_le32(out + 4, type);
    bm_wr_le32(out + 8, opcode);
}

static void bm_write_hdr(uint8_t out[12], uint32_t opcode) {
    bm_write_hdr_ex(out, PMIC_GLINK_OWNER_BATTMGR, PMIC_GLINK_REQ_RESP, opcode);
}

static uint32_t bm_min_wait(uint32_t cur_wait, uint64_t now_ms, uint64_t target_ms) {
    if (target_ms <= now_ms) return 0U;
    uint64_t diff = target_ms - now_ms;
    if (diff > (uint64_t)cur_wait) return cur_wait;
    return (uint32_t)diff;
}

/* ============================================================================
 * RFC 6234 SHA-256 & RFC 2104 HMAC-SHA256 (Zero External Dependencies)
 * ========================================================================== */
static const uint32_t kSha256K[64] = {
    0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U, 0xab1c5ed5U,
    0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U,
    0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
    0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U,
    0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U,
    0xa2bfe8a1U, 0xa81a664bU, 0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
    0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
    0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U
};

static uint32_t sha_rotr(uint32_t x, uint32_t n) {
    return (x >> n) | (x << (32U - n));
}

typedef struct _BM_SHA256_CTX {
    uint32_t state[8];
    uint64_t bitlen;
    uint8_t  buf[64];
    size_t   buflen;
} BM_SHA256_CTX;

static void sha256_transform(BM_SHA256_CTX *ctx, const uint8_t block[64]) {
    uint32_t w[64];
    for (uint32_t i = 0; i < 16U; i++) {
        w[i] = bm_rd_be32(block + i * 4U);
    }
    for (uint32_t i = 16U; i < 64U; i++) {
        uint32_t s0 = sha_rotr(w[i - 15U], 7U) ^ sha_rotr(w[i - 15U], 18U) ^ (w[i - 15U] >> 3U);
        uint32_t s1 = sha_rotr(w[i - 2U], 17U) ^ sha_rotr(w[i - 2U], 19U) ^ (w[i - 2U] >> 10U);
        w[i] = w[i - 16U] + s0 + w[i - 7U] + s1;
    }

    uint32_t a = ctx->state[0], b = ctx->state[1], c = ctx->state[2], d = ctx->state[3];
    uint32_t e = ctx->state[4], f = ctx->state[5], g = ctx->state[6], h = ctx->state[7];

    for (uint32_t i = 0; i < 64U; i++) {
        uint32_t S1 = sha_rotr(e, 6U) ^ sha_rotr(e, 11U) ^ sha_rotr(e, 25U);
        uint32_t ch = (e & f) ^ ((~e) & g);
        uint32_t t1 = h + S1 + ch + kSha256K[i] + w[i];
        uint32_t S0 = sha_rotr(a, 2U) ^ sha_rotr(a, 13U) ^ sha_rotr(a, 22U);
        uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + maj;

        h = g; g = f; f = e; e = d + t1;
        d = c; c = b; b = a; a = t1 + t2;
    }

    ctx->state[0] += a; ctx->state[1] += b; ctx->state[2] += c; ctx->state[3] += d;
    ctx->state[4] += e; ctx->state[5] += f; ctx->state[6] += g; ctx->state[7] += h;
}

static void sha256_init(BM_SHA256_CTX *ctx) {
    ctx->state[0] = 0x6a09e667U; ctx->state[1] = 0xbb67ae85U;
    ctx->state[2] = 0x3c6ef372U; ctx->state[3] = 0xa54ff53aU;
    ctx->state[4] = 0x510e527fU; ctx->state[5] = 0x9b05688cU;
    ctx->state[6] = 0x1f83d9abU; ctx->state[7] = 0x5be0cd19U;
    ctx->bitlen = 0ULL;
    ctx->buflen = 0U;
}

static void sha256_update(BM_SHA256_CTX *ctx, const uint8_t *data, size_t len) {
    for (size_t i = 0; i < len; i++) {
        ctx->buf[ctx->buflen++] = data[i];
        if (ctx->buflen == 64U) {
            sha256_transform(ctx, ctx->buf);
            ctx->bitlen += 512ULL;
            ctx->buflen = 0U;
        }
    }
}

static void sha256_final(BM_SHA256_CTX *ctx, uint8_t out[32]) {
    uint64_t total_bits = ctx->bitlen + (uint64_t)ctx->buflen * 8ULL;
    ctx->buf[ctx->buflen++] = 0x80U;
    if (ctx->buflen > 56U) {
        while (ctx->buflen < 64U) ctx->buf[ctx->buflen++] = 0U;
        sha256_transform(ctx, ctx->buf);
        ctx->buflen = 0U;
    }
    while (ctx->buflen < 56U) ctx->buf[ctx->buflen++] = 0U;
    for (int i = 7; i >= 0; i--) {
        ctx->buf[56U + (size_t)(7 - i)] = (uint8_t)((total_bits >> (i * 8)) & 0xFFULL);
    }
    sha256_transform(ctx, ctx->buf);
    for (uint32_t i = 0; i < 8U; i++) {
        bm_wr_be32(out + i * 4U, ctx->state[i]);
    }
}

void bm_sha256(const uint8_t *data, size_t len, uint8_t out[32]) {
    BM_SHA256_CTX ctx;
    sha256_init(&ctx);
    if (data && len > 0U) sha256_update(&ctx, data, len);
    sha256_final(&ctx, out);
}

void bm_hmac_sha256(const uint8_t *key, size_t key_len,
                    const uint8_t *msg, size_t msg_len,
                    uint8_t out[32]) {
    uint8_t kblock[64];
    uint8_t ipad[64], opad[64], inner[32];
    memset(kblock, 0, sizeof(kblock));
    if (key_len > 64U) {
        bm_sha256(key, key_len, kblock);
    } else if (key && key_len > 0U) {
        memcpy(kblock, key, key_len);
    }
    for (size_t i = 0; i < 64U; i++) {
        ipad[i] = (uint8_t)(kblock[i] ^ 0x36U);
        opad[i] = (uint8_t)(kblock[i] ^ 0x5CU);
    }

    BM_SHA256_CTX ctx;
    sha256_init(&ctx);
    sha256_update(&ctx, ipad, 64U);
    if (msg && msg_len > 0U) sha256_update(&ctx, msg, msg_len);
    sha256_final(&ctx, inner);

    sha256_init(&ctx);
    sha256_update(&ctx, opad, 64U);
    sha256_update(&ctx, inner, 32U);
    sha256_final(&ctx, out);
}

/* ============================================================================
 * Xiaomi MiPPS & Dual Fuel Gauge Authentication Constants
 * ========================================================================== */
static const uint8_t kMippsSeeds[10][16] = {
    { 0xd6,0xe9,0x77,0x05,0x06,0xc7,0xf5,0xf4,0xdf,0x7a,0x40,0x00,0x8c,0x74,0x67,0xb8 },
    { 0x09,0x60,0x4e,0xb9,0xad,0x37,0xe1,0x7b,0xd6,0xb2,0xa4,0xf2,0xa3,0x51,0x59,0x84 },
    { 0xf6,0x29,0x5c,0xe3,0xbd,0xe8,0x67,0x8c,0x9f,0xfe,0xab,0x61,0x60,0x98,0xab,0xa0 },
    { 0xae,0x0c,0x8e,0xe9,0xb0,0x5b,0xa2,0x33,0x79,0x9b,0xad,0xcb,0x9f,0xa2,0x2b,0x41 },
    { 0x56,0xb7,0x47,0x0c,0x9d,0x6f,0x22,0xca,0x00,0x3e,0x40,0x32,0x6f,0xa7,0x7e,0xb5 },
    { 0x60,0x19,0xb4,0x57,0xcd,0x77,0xfd,0x5f,0xed,0xff,0xdc,0x3d,0x0e,0xd0,0x61,0x06 },
    { 0x09,0xe4,0x7c,0x32,0x76,0x0f,0xb2,0xfa,0xcf,0xc5,0x84,0x3d,0xf0,0x71,0x64,0x65 },
    { 0xa6,0x01,0x93,0x4c,0x14,0x03,0xbf,0xd9,0x55,0xeb,0xd7,0x7f,0x50,0x9b,0xa1,0x7f },
    { 0x3e,0x02,0xb4,0x4e,0x19,0xdc,0x24,0xf4,0x38,0xe6,0x2f,0x02,0x6a,0xde,0x4a,0xa7 },
    { 0x34,0x3d,0x6b,0x41,0xb9,0x00,0xbe,0xb4,0xc8,0xbf,0x0e,0x8f,0xa7,0xdf,0x8c,0x13 },
};

static const uint8_t kMippsKeys[10][32] = {
    { 0x5c,0x4d,0x41,0x79,0xda,0x15,0x01,0xed,0x11,0x74,0x74,0x92,0xe2,0x60,0x83,0xd9,
      0x6b,0x8f,0xbc,0x73,0xc8,0x2e,0x7b,0xdf,0x5d,0x32,0x55,0xc2,0xa0,0x36,0xa1,0xdc },
    { 0x45,0x54,0xea,0x90,0x7f,0xc3,0x25,0x0d,0x20,0x78,0xbd,0x62,0x77,0xd6,0xcf,0x0c,
      0xb8,0x23,0xe6,0x22,0x58,0xd0,0x87,0x37,0x8a,0xf2,0x9c,0x46,0x6b,0x10,0x10,0x26 },
    { 0x83,0xd3,0x06,0x25,0xcb,0x0f,0x7c,0xe6,0xd4,0x96,0x49,0xff,0x4c,0xfc,0xf9,0xce,
      0xbe,0x62,0x46,0x9b,0x57,0xe3,0x1b,0xa6,0x2d,0x01,0xde,0x28,0x10,0xff,0x62,0x1a },
    { 0xa1,0x44,0x73,0x05,0x16,0x6b,0x4a,0x78,0x6d,0xf5,0xdd,0xd7,0x07,0xa8,0x36,0x0a,
      0x73,0x28,0xce,0xd7,0x03,0x84,0x87,0x60,0x7f,0xa2,0x11,0x28,0xa1,0x5d,0x18,0x64 },
    { 0xe4,0xfb,0x00,0xaf,0xd1,0x51,0x86,0xaf,0x1a,0x44,0x50,0x20,0x05,0xd3,0xd1,0xb0,
      0xb1,0xe9,0xd1,0xa6,0x36,0xa5,0x1c,0x26,0x34,0x94,0x22,0xe7,0xdb,0xad,0xc2,0x73 },
    { 0x46,0xb8,0xca,0xe9,0xa4,0x6a,0x32,0x54,0xee,0x55,0x12,0x82,0xcf,0x07,0xb7,0xbb,
      0x6b,0x2e,0xf1,0x2b,0xf6,0x15,0x46,0x3c,0x23,0x9b,0xb6,0x3b,0x98,0x4e,0x42,0xa9 },
    { 0xea,0xf4,0x5b,0x6f,0xf3,0xcc,0xce,0x76,0x9e,0x82,0xbd,0x0b,0x00,0x7b,0x69,0xc4,
      0x06,0xa6,0x6b,0x98,0xf4,0x27,0xa2,0xbb,0xe4,0x55,0xd1,0xff,0xcb,0x1e,0xcd,0xcc },
    { 0xe7,0x87,0xdb,0x56,0x8b,0x7d,0x70,0x4d,0x29,0xcc,0x50,0xa2,0xbb,0x1e,0x97,0x1f,
      0x6f,0x1f,0xd7,0xfe,0x96,0x04,0xde,0xb4,0xd4,0xa1,0xa7,0xa7,0x2c,0x63,0xff,0x42 },
    { 0xb5,0xf7,0x04,0xa7,0x5d,0x0d,0xb5,0x4a,0x0b,0x5e,0x73,0x17,0x79,0x94,0x9b,0x32,
      0x11,0x05,0xad,0xc9,0xd5,0xc0,0x85,0x8c,0x50,0xef,0xc9,0xbf,0x92,0x89,0x2c,0xf4 },
    { 0xdf,0x47,0xcc,0x32,0x49,0x83,0x3b,0xde,0xfe,0xb4,0xa0,0x4a,0x25,0x74,0x89,0xfc,
      0x75,0x00,0xd8,0x27,0xb2,0xb6,0x6b,0x26,0x89,0xbd,0xed,0x7f,0xfe,0x49,0x46,0x5e },
};

static const uint8_t kFgKeys[2][32] = {
    { 0x45,0xf0,0xf5,0xa0,0x23,0xb0,0x9a,0x74,0x37,0xd9,0xb8,0x5a,0x6e,0xa2,0x03,0x35,
      0x39,0x32,0x1d,0x54,0x37,0xb9,0x54,0x3f,0x3f,0x22,0x92,0xe0,0xc9,0x66,0xd6,0x75 },
    { 0x02,0xb3,0xa8,0x5e,0xa4,0xc1,0xa6,0xdb,0x6f,0xbd,0x1f,0xd5,0x76,0x7c,0x1a,0x42,
      0x31,0x4f,0x37,0xba,0x7c,0x94,0x60,0xc9,0xed,0x79,0xa1,0x2b,0xb2,0xb5,0xd9,0x9c },
};

/* ============================================================================
 * Public Helpers (VDM Packing, Dual-FG Capacity, UCSI Notification Mask)
 * ========================================================================== */
void bm_vdm_pack_be16_to_wire(const uint8_t be16[16], uint8_t wire16[16]) {
    for (uint32_t i = 0; i < 4U; i++) {
        uint32_t w = bm_rd_be32(be16 + i * 4U);
        bm_wr_le32(wire16 + i * 4U, w);
    }
}

void bm_vdm_unpack_wire_to_be16(const uint8_t wire16[16], uint8_t be16[16]) {
    for (uint32_t i = 0; i < 4U; i++) {
        uint32_t w = bm_rd_le32(wire16 + i * 4U);
        bm_wr_be32(be16 + i * 4U, w);
    }
}

uint32_t bm_compute_dual_fg_percent(uint32_t fg1_rm, uint32_t fg1_fcc,
                                    uint32_t fg2_rm, uint32_t fg2_fcc,
                                    uint32_t fallback_cap_x100, int has_fg) {
    uint32_t pct = 0U;
    if (has_fg) {
        uint64_t rm  = (uint64_t)fg1_rm + (uint64_t)fg2_rm;
        uint64_t fcc = (uint64_t)fg1_fcc + (uint64_t)fg2_fcc;
        if (fcc > 0ULL) {
            uint64_t rounded = (rm * 100ULL + (fcc / 2ULL)) / fcc;
            return (rounded > 100ULL) ? 100U : (uint32_t)rounded;
        }
    }
    pct = (fallback_cap_x100 + 50U) / 100U;
    return (pct > 100U) ? 100U : pct;
}

uint64_t bm_ucsi_supported_ntfy(uint16_t version, uint16_t features) {
    uint64_t ntfy = UCSI_NTFY_ALL_BASE;
    /* Xiaomi sheng ADSP UCSI v1.1 (0x0110) reports features=0x0000 in GET_CAPABILITY
     * while supporting full UCSI_NTFY_ALL_BASE (0xdbe70000, matching UniXNU QcomUcsi.h).
     * Only strip optional feature bits when the PPM explicitly advertises a non-zero
     * feature bitmask. */
    if (features != 0U) {
        if (!(features & UCSI_CAP_ALT_MODE_DETAILS)) {
            ntfy &= ~UCSI_NTFY_CAM_CHANGE;
        }
        if (!(features & UCSI_CAP_PDO_DETAILS)) {
            ntfy &= ~(UCSI_NTFY_PWR_LEVEL_CHANGE | UCSI_NTFY_CAP_CHANGE);
        }
        if (!(features & UCSI_CAP_EXT_SUPPLY_NTFY)) {
            ntfy &= ~UCSI_NTFY_EXT_PWR_SRC_CHANGE;
        }
        if (!(features & UCSI_CAP_PD_RESET)) {
            ntfy &= ~UCSI_NTFY_PD_RESET_COMPLETE;
        }
    }
    if (version <= 0x0120U) {
        return ntfy;
    }
    ntfy |= UCSI_NTFY_SINK_PATH_STS_CHANGE;
    if (features & UCSI_CAP_GET_ATTENTION_VDO) {
        ntfy |= UCSI_NTFY_ATTENTION;
    }
    if (features & UCSI_CAP_FW_UPDATE_REQ) {
        ntfy |= UCSI_NTFY_LPM_FW_UPDATE_REQ;
    }
    if (features & UCSI_CAP_SECURITY_REQ) {
        ntfy |= UCSI_NTFY_SECURITY_REQ_PARTNER;
    }
    if (features & UCSI_CAP_SET_RETIMER_MODE) {
        ntfy |= UCSI_NTFY_SET_RETIMER_MODE;
    }
    return ntfy;
}

uint32_t bm_compute_adapter_watts(const WINSHENG_BATTMGR_SNAPSHOT *snap, uint32_t raw_power_max_w) {
    if (!snap || snap->UsbOnline == 0U) return 0U;
    uint32_t eff_type = (snap->RealType != 0U) ? snap->RealType
                      : (snap->UsbAdapType != 0U) ? snap->UsbAdapType
                      : snap->UsbType;
    int is_pd = (eff_type == WINSHENG_USB_TYPE_PD ||
                 eff_type == WINSHENG_USB_TYPE_PD_DRP ||
                 eff_type == WINSHENG_USB_TYPE_PD_PPS);
    uint32_t ma = (snap->UsbCurrentMaxMa > 0U) ? snap->UsbCurrentMaxMa
                : (snap->UsbInputLimitMa > 0U) ? snap->UsbInputLimitMa
                : snap->UsbCurrentMa;
    uint32_t vi_watts = 0U;
    if (snap->UsbVoltageMv > 0U && ma > 0U) {
        vi_watts = (uint32_t)(((uint64_t)snap->UsbVoltageMv * (uint64_t)ma + 500000ULL) / 1000000ULL);
    }
    /* UniXNU-sheng#147: on non-PD ports (SDP/CDP/DCP), XM_BATT_POWER_MAX can report a stale
     * fixed board wattage (e.g. 33W on a 5V 0.9A Mac USB port). Prefer V*I unless PD/PPS. */
    if (is_pd && raw_power_max_w > 0U) return raw_power_max_w;
    if (vi_watts > 0U) return vi_watts;
    return raw_power_max_w;
}

/* ============================================================================
 * Client Initialization & Control Helpers
 * ========================================================================== */
void bm_client_init(BM_CLIENT *cli, const BM_IO_OPS *ops) {
    memset(cli, 0, sizeof(*cli));
    if (ops) cli->ops = *ops;
    cli->fixed_seed_index    = -1;
    cli->smart_chg_wanted    = -1;
    cli->smart_chg_in_flight = -1;
    cli->charge_bypass_wanted = -1;
    cli->charge_bypass_in_flight = -1;
    cli->kbd_last_sent       = -1;
    cli->work_snap.Magic     = WINSHENG_BATTMGR_MAGIC;
    cli->work_snap.Version   = WINSHENG_BATTMGR_VERSION;
}

void bm_reactor_set_fixed_seed(BM_CLIENT *cli, int fixed_seed_index) {
    if (!cli) return;
    cli->fixed_seed_index = fixed_seed_index;
}

void bm_reactor_set_ucsi_delay(BM_CLIENT *cli, uint32_t delay_ms) {
    if (!cli) return;
    if (delay_ms > 600000U) delay_ms = 600000U;
    cli->ucsi_start_delay_ms = (uint64_t)delay_ms;
}

void bm_reactor_set_fg_init_delay(BM_CLIENT *cli, uint32_t delay_ms) {
    if (!cli) return;
    if (delay_ms > 60000U) delay_ms = 60000U;
    cli->fg_init_delay_ms = (uint64_t)delay_ms;
}

static uint32_t bm_smart_chg_encode_write(const BM_CLIENT *cli, int8_t wanted) {
    if (wanted == 1) {
        uint32_t mask = (cli->smart_chg_mode == 2U) ? XM_SMART_CHG_GLOBAL_ENABLE
                                                    : XM_SMART_CHG_NAV_ENABLE;
        return ((uint32_t)cli->charge_limit_pct << 16) | mask;
    }
    if (cli->smart_chg_clear_stage >= 2U) {
        return 0U;
    }
    return (cli->smart_chg_mode == 2U) ? XM_SMART_CHG_GLOBAL_DISABLE
                                       : XM_SMART_CHG_NAV_DISABLE;
}

void bm_reactor_set_charge_limit(BM_CLIENT *cli, uint32_t limit_pct) {
    if (!cli) return;
    if (limit_pct != 0U) {
        if (limit_pct < XM_SMART_CHG_MIN_PCT) limit_pct = XM_SMART_CHG_MIN_PCT;
        if (limit_pct > XM_SMART_CHG_MAX_PCT) limit_pct = XM_SMART_CHG_MAX_PCT;
    }
    if (limit_pct == (uint32_t)cli->charge_limit_pct && !cli->smart_chg_faulted) {
        return;
    }
    cli->charge_limit_pct = (uint8_t)limit_pct;
    cli->smart_chg_faulted = 0U;
    cli->smart_chg_tries = 0U;
    if (limit_pct == 0U) {
        if (cli->smart_chg_active || cli->smart_chg_applied_pct != 0U ||
            cli->smart_chg_in_flight == 1 || (cli->smart_chg_valid && cli->smart_chg_raw != 0U)) {
            cli->smart_chg_wanted      = 0;
            cli->smart_chg_clear_stage = 1U;
            cli->smart_chg_verify_pending = 0U;
            cli->refresh_requested     = 1;
        } else {
            cli->smart_chg_wanted      = -1;
            cli->smart_chg_clear_stage = 0U;
            cli->smart_chg_mode        = 0U;
            cli->smart_chg_verify_pending = 0U;
        }
    } else {
        if (cli->smart_chg_mode == 0U) cli->smart_chg_mode = 1U; /* try NAV first */
        cli->smart_chg_clear_stage = 0U;
        cli->smart_chg_wanted      = 1;
        cli->smart_chg_verify_pending = 0U;
        cli->refresh_requested     = 1;
    }
}

void bm_reactor_set_charge_bypass(BM_CLIENT *cli, int enable) {
    if (!cli) return;
    enable = enable ? 1 : 0;
    if (enable && (cli->charge_limit_pct || cli->smart_chg_wanted >= 0 ||
                   cli->smart_chg_verify_pending || !cli->smart_chg_valid ||
                   cli->smart_chg_raw != 0U)) return;
    if (!enable && !cli->charge_bypass_needs_clear &&
        cli->charge_bypass_wanted != 1) return;
    if (cli->charge_bypass_wanted == enable) return;
    cli->charge_bypass_wanted = (int8_t)enable;
    cli->charge_bypass_tries = 0;
    cli->refresh_requested = 1;
}

void bm_reactor_request_refresh(BM_CLIENT *cli, int include_slow) {
    if (!cli) return;
    cli->refresh_requested = 1;
    if (include_slow) {
        cli->refresh_include_slow = 1;
        cli->refresh_include_diag = 1;
    }
}

void bm_reactor_set_keyboard_plugin(BM_CLIENT *cli, int attached) {
    if (!cli) return;
    int val = attached ? 1 : 0;
    if (cli->kbd_last_sent == val && !cli->kbd_pending) return;
    cli->kbd_attached = val;
    cli->kbd_pending  = 1;
    cli->kbd_retries  = 0U;
}

void bm_reactor_request_ovp_recover(BM_CLIENT *cli, uint64_t now_ms) {
    if (!cli || cli->ovp_recover_stage != 0U) return;
    cli->ovp_recover_stage  = 1U;
    cli->ovp_recover_due_ms = now_ms;
}

static void bm_cancel_adapter_auth(BM_CLIENT *cli, const char *reason) {
    if (!cli) return;
    if (cli->auth_state >= AUTH_ST_CHECK_PD_VERIFIED) {
        char msg[128];
        bm_snprintf(msg, sizeof(msg) - 1U,
                    "[MIPPS] cancelled state=%d (%s)\r\n",
                    (int)cli->auth_state, reason ? reason : "detach");
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
        cli->auth_state = AUTH_ST_IDLE;
    }
    cli->auth_attempt      = 0U;
    cli->auth_sub_tries    = 0U;
    cli->auth_defer_count  = 0U;
    cli->auth_done_for_gen = 0U;
    cli->auth_active_gen   = 0U;
    cli->auth_next_ms      = 0ULL;
    cli->auth_deadline_ms  = 0ULL;
    cli->icl_attempts      = 0U;
    cli->icl_pending_ua    = 0U;
    cli->icl_pending_port_type = 0U;
    cli->icl_last_port_type = 0U;
}

void bm_reactor_enable_altmode_pan(BM_CLIENT *cli, uint32_t delay_ms,
                                   void (*on_altmode)(void *ctx, uint32_t packed),
                                   void *altmode_ctx) {
    if (!cli) return;
    cli->pan_enable_requested = 1;
    cli->pan_enable_delay_ms  = (uint64_t)delay_ms;
    cli->on_altmode           = on_altmode;
    cli->altmode_ctx          = altmode_ctx;
}

void bm_reactor_start(BM_CLIENT *cli, uint64_t now_ms) {
    if (!cli) return;
    cli->started              = 1;
    cli->notif_enabled        = 0;
    cli->ucsi_step            = UCSI_STEP_FIRST_READ;
    cli->ucsi_sub             = UCSI_SUB_NONE;
    cli->ucsi_ready           = 0;
    cli->ucsi_inflight_op     = 0;
    cli->ucsi_connect_change_latched = 0;
    cli->ucsi_reinit_pending  = 0;
    cli->ucsi_reinit_at_ms    = 0ULL;
    cli->ucsi_init_retries    = 0U;
    cli->ucsi_reinit_reason   = NULL;
    cli->ucsi_start_at_ms     = now_ms + cli->ucsi_start_delay_ms;
    cli->fg_start_at_ms       = now_ms + cli->fg_init_delay_ms;
    cli->pan_enable_sent      = 0;
    cli->pan_enable_acked     = 0;
    cli->pan_enable_retries   = 0U;
    cli->pan_inflight_is_en   = 0;
    cli->pan_enable_at_ms     = now_ms + cli->pan_enable_delay_ms;
    cli->refresh_requested    = 1;
    cli->refresh_include_slow = 1;
    cli->refresh_include_diag = 1;
    cli->next_refresh_ms      = now_ms;
    cli->next_slow_ms         = now_ms;
    cli->next_diag_ms         = now_ms;
}

/* ============================================================================
 * Altmode PAN (owner 32780): delayed PAN_EN (when opted in) + PAN_ACK
 * ========================================================================== */
static void bm_pan_tick(BM_CLIENT *cli, uint64_t now_ms, uint32_t *wait_ms) {
    if (cli->pan_inflight) {
        if (now_ms >= cli->pan_inflight_deadline_ms) {
            int was_en = cli->pan_inflight_is_en;
            cli->pan_inflight = 0;
            cli->pan_inflight_is_en = 0;
            if (was_en && !cli->pan_enable_acked && cli->pan_enable_retries < 4U) {
                cli->pan_enable_retries++;
                cli->pan_enable_sent = 0;
                cli->pan_enable_at_ms = now_ms + 1000ULL;
                char msg[96];
                bm_snprintf(msg, sizeof(msg) - 1U,
                            "[USBC-PAN] ALTMODE_PAN_EN timeout -> retry #%u\r\n",
                            (unsigned)cli->pan_enable_retries);
                msg[sizeof(msg) - 1U] = 0;
                bm_log(cli, msg);
            }
        } else {
            return;
        }
    }
    if (!cli->ops.send_pkt) return;

    /* Priority 1: ACK any pending PAN indication (keeps ADSP PAN queue draining) */
    if (cli->pan_ack_pending) {
        uint32_t port = cli->pan_ack_port;
        cli->pan_ack_pending = 0;
        uint8_t req[24];
        memset(req, 0, sizeof(req));
        bm_write_hdr_ex(req, PMIC_GLINK_OWNER_USBC_PAN, PMIC_GLINK_REQ_RESP, USBC_CMD_WRITE_REQ);
        bm_wr_le32(req + 12, ALTMODE_PAN_ACK);
        bm_wr_le32(req + 16, port);
        bm_wr_le32(req + 20, 0U);
        if (cli->ops.send_pkt(cli->ops.ctx, req, sizeof(req)) == 0) {
            cli->pan_inflight = 1;
            cli->pan_inflight_is_en = 0;
            cli->pan_inflight_deadline_ms = now_ms + BM_PAN_REQ_TIMEOUT_MS;
            char msg[96];
            bm_snprintf(msg, sizeof(msg) - 1U, "[USBC-PAN] sent PAN_ACK port=%u\r\n", (unsigned)port);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
        }
        return;
    }

    /* Priority 2: Send ALTMODE_PAN_EN (Linux pmic_glink_altmode.c:551), retry on timeout */
    if (cli->pan_enable_requested && !cli->pan_enable_sent) {
        if (now_ms < cli->pan_enable_at_ms) {
            if (wait_ms) {
                *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->pan_enable_at_ms);
            }
            return;
        }
        uint8_t req[24];
        memset(req, 0, sizeof(req));
        bm_write_hdr_ex(req, PMIC_GLINK_OWNER_USBC_PAN, PMIC_GLINK_REQ_RESP, USBC_CMD_WRITE_REQ);
        bm_wr_le32(req + 12, ALTMODE_PAN_EN);
        bm_wr_le32(req + 16, 0U);
        bm_wr_le32(req + 20, 0U);
        if (cli->ops.send_pkt(cli->ops.ctx, req, sizeof(req)) == 0) {
            cli->pan_enable_sent = 1;
            cli->pan_inflight = 1;
            cli->pan_inflight_is_en = 1;
            cli->pan_inflight_deadline_ms = now_ms + BM_PAN_REQ_TIMEOUT_MS;
            bm_log(cli, "[USBC-PAN] sent ALTMODE_PAN_EN (arg=0)\r\n");
        } else {
            cli->pan_enable_at_ms = now_ms + 500ULL;
        }
    }
}

/* ============================================================================
 * Non-Blocking UCSI 1.2/2.0 PPM State Machine (owner 32779)
 * ========================================================================== */
static uint32_t bm_ucsi_effective_blen(const BM_CLIENT *cli) {
    if (!cli || cli->ucsi_buf_len < UCSI_BUF_V1_SIZE ||
        cli->ucsi_buf_len > (uint32_t)sizeof(cli->ucsi_buf)) {
        return UCSI_BUF_V1_SIZE;
    }
    return cli->ucsi_buf_len;
}

static int bm_ucsi_send_read(BM_CLIENT *cli, uint64_t now_ms) {
    if (!cli || !cli->ops.send_pkt) return -1;
    uint8_t req[12];
    bm_write_hdr_ex(req, PMIC_GLINK_OWNER_USBC, PMIC_GLINK_REQ_RESP, UC_UCSI_READ_BUF_REQ);
    if (cli->ops.send_pkt(cli->ops.ctx, req, sizeof(req)) != 0) return -3;
    cli->ucsi_inflight_op = (int)UC_UCSI_READ_BUF_REQ;
    cli->ucsi_inflight_deadline_ms = now_ms + BM_UCSI_REQ_TIMEOUT_MS;
    return 0;
}

/* Schedule a full UCSI PPM re-initialisation (ReadBuf -> PPM_RESET -> ...).
 * Pauses the UCSI state machine until the delay expires; min 250 ms, max 10 s. */
static void bm_ucsi_schedule_reinit(BM_CLIENT *cli, uint64_t now_ms,
                                    const char *reason, uint32_t delay_ms) {
    if (!cli) return;
    if (delay_ms < 250U) delay_ms = 250U;
    if (delay_ms > 10000U) delay_ms = 10000U;
    if (cli->ucsi_reinit_pending && cli->ucsi_reinit_at_ms <= now_ms + (uint64_t)delay_ms) {
        return; /* keep the earlier deadline */
    }
    cli->ucsi_reinit_pending = 1;
    cli->ucsi_reinit_at_ms   = now_ms + (uint64_t)delay_ms;
    cli->ucsi_reinit_reason  = reason;
    {
        char msg[160];
        bm_snprintf(msg, sizeof(msg) - 1U,
                    "[UCSI] reinit scheduled reason=%s delay=%ums\r\n",
                    reason ? reason : "unknown", (unsigned)delay_ms);
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
    }
}

static int bm_ucsi_send_write(BM_CLIENT *cli, uint64_t command, uint64_t now_ms) {
    if (!cli || !cli->ops.send_pkt || cli->ucsi_version == 0U) return -1;
    uint32_t blen = bm_ucsi_effective_blen(cli);
    uint32_t req_len = 12U + blen + 4U;
    uint8_t req[12U + UCSI_BUF_V2_SIZE + 4U];
    memset(req, 0, req_len);
    bm_write_hdr_ex(req, PMIC_GLINK_OWNER_USBC, PMIC_GLINK_REQ_RESP, UC_UCSI_WRITE_BUF_REQ);
    bm_wr_le64(req + 12U + UCSI_OFF_CONTROL, command);
    if (cli->ops.send_pkt(cli->ops.ctx, req, req_len) != 0) return -3;
    cli->ucsi_inflight_op = (int)UC_UCSI_WRITE_BUF_REQ;
    cli->ucsi_inflight_deadline_ms = now_ms + BM_UCSI_REQ_TIMEOUT_MS;
    return 0;
}

static void bm_ucsi_begin_cmd(BM_CLIENT *cli, BM_UCSI_STEP step, uint64_t cmd,
                              uint32_t expect_cci_mask, int needs_ack_cc, uint64_t now_ms) {
    cli->ucsi_step             = step;
    cli->ucsi_cur_cmd          = cmd;
    cli->ucsi_expect_cci_mask  = expect_cci_mask;
    cli->ucsi_cur_needs_ack_cc = needs_ack_cc;
    cli->ucsi_poll_count       = 0U;
    cli->ucsi_cmd_had_error    = 0;
    cli->ucsi_next_poll_ms     = now_ms;
    if (bm_ucsi_send_write(cli, cmd, now_ms) == 0) {
        cli->ucsi_sub = UCSI_SUB_WAIT_WRITE;
    } else {
        cli->ucsi_sub = UCSI_SUB_NONE;
        bm_ucsi_schedule_reinit(cli, now_ms, "command write send failed", 500U);
    }
}

static void bm_ucsi_apply_conn_status(BM_CLIENT *cli, uint32_t conn,
                                      const uint8_t msg_in[16], uint64_t now_ms) {
    if (conn != 1U) return;
    uint32_t cstat       = bm_rd_le32(msg_in);
    uint16_t change_bits = (uint16_t)(cstat & 0xFFFFU);
    uint8_t  opmode      = (uint8_t)((cstat >> 16) & 0x07U);
    uint8_t  connected   = (uint8_t)((cstat >> 19) & 0x01U);
    uint8_t  power_dir   = (uint8_t)((cstat >> 20) & 0x01U);
    uint8_t  pflags      = (uint8_t)((cstat >> 21) & 0xFFU);
    uint8_t  ptype       = (uint8_t)((cstat >> 29) & 0x07U);

    uint8_t prev_conn  = cli->ucsi_connected;
    uint8_t prev_ptype = cli->ucsi_partner_type;
    uint8_t prev_op    = cli->ucsi_power_op_mode;

    cli->ucsi_last_conn_stat = cstat;
    cli->ucsi_connected      = connected;
    cli->ucsi_power_op_mode  = opmode;
    cli->ucsi_power_dir      = power_dir;
    cli->ucsi_partner_flags  = pflags;
    cli->ucsi_partner_type   = ptype;

    int gen_bumped = 0;
    int connect_change = ((change_bits & UCSI_CONSTAT_CHANGE_CONNECT) != 0U) ? 1 : 0;
    if (connected != prev_conn || (connect_change && !cli->ucsi_connect_change_latched)) {
        cli->ucsi_conn_gen++;
        cli->attach_gen++;
        gen_bumped = 1;
        cli->ucsi_data_host_requested = 0;
        cli->ucsi_data_host_sent      = 0;
        cli->ucsi_data_host_error     = 0;
        cli->ucsi_host_role_ready_ms  = 0ULL;
        if (!connected) {
            bm_cancel_adapter_auth(cli, "ucsi-disconnect");
        } else if (cli->auth_state >= AUTH_ST_CHECK_PD_VERIFIED &&
                   cli->auth_active_gen != cli->attach_gen) {
            bm_cancel_adapter_auth(cli, "ucsi-replug");
        }
    }
    if (connect_change) {
        cli->ucsi_connect_change_latched = 1;
    }
    if (!connected) {
        cli->ucsi_data_host_requested = 0;
        cli->ucsi_data_host_sent      = 0;
        cli->ucsi_data_host_error     = 0;
        cli->ucsi_host_role_ready_ms  = 0ULL;
    } else if (ptype == UCSI_PARTNER_UFP &&
               (prev_ptype != UCSI_PARTNER_UFP || gen_bumped || cli->ucsi_host_role_ready_ms == 0ULL)) {
        cli->ucsi_host_role_ready_ms = now_ms;
    }

    if (gen_bumped || opmode != prev_op) {
        cli->refresh_requested = 1;
        if (cli->auth_state < AUTH_ST_CHECK_PD_VERIFIED) {
            cli->refresh_include_diag = 1;
        }
    }

    {
        char msg[160];
        bm_snprintf(msg, sizeof(msg) - 1U,
                    "[UCSI] conn%u status=0x%08x conn=%u op=%u pdir=%u ptype=%u gen=%u\r\n",
                    (unsigned)conn, (unsigned)cstat, (unsigned)connected,
                    (unsigned)opmode, (unsigned)power_dir, (unsigned)ptype,
                    (unsigned)cli->attach_gen);
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
    }
}

static void bm_ucsi_parse_cmd_payload(BM_CLIENT *cli, uint64_t now_ms) {
    if (cli->ucsi_cmd_had_error) return;
    const uint8_t *mi = cli->ucsi_buf + UCSI_OFF_MESSAGE_IN;

    if (cli->ucsi_step == UCSI_STEP_GET_CAP) {
        uint8_t ncon = mi[4] & 0x7FU;
        uint16_t feat = bm_rd_le16(mi + 5);
        if (ncon == 0U) ncon = 1U;
        if (ncon > 3U) ncon = 3U;
        cli->ucsi_num_connectors = ncon;
        cli->ucsi_features       = feat;
    } else if (cli->ucsi_step == UCSI_STEP_GET_CCAP) {
        if (cli->ucsi_init_conn_idx == 1U) {
            cli->ucsi_last_conn_cap = bm_rd_le32(mi);
        }
    } else if (cli->ucsi_step == UCSI_STEP_GET_INIT_CSTAT) {
        bm_ucsi_apply_conn_status(cli, cli->ucsi_init_conn_idx, mi, now_ms);
    } else if (cli->ucsi_step == UCSI_STEP_CONN_STATUS) {
        bm_ucsi_apply_conn_status(cli, cli->ucsi_active_conn, mi, now_ms);
    }
}

static void bm_ucsi_on_step_done(BM_CLIENT *cli, uint64_t now_ms) {
    BM_UCSI_STEP done_step = cli->ucsi_step;
    cli->ucsi_sub = UCSI_SUB_NONE;

    switch (done_step) {
    case UCSI_STEP_CLEAR_RESET:
        bm_ucsi_begin_cmd(cli, UCSI_STEP_PPM_RESET, UCSI_CMD_PPM_RESET,
                          UCSI_CCI_RESET_COMPLETE, 0, now_ms);
        return;

    case UCSI_STEP_PPM_RESET:
        if (cli->ucsi_cmd_had_error) {
            bm_ucsi_schedule_reinit(cli, now_ms, "PPM_RESET error", 500U);
            return;
        }
        bm_ucsi_begin_cmd(cli, UCSI_STEP_ENABLE_MIN,
                          UCSI_CMD_SET_NTFY_ENABLE | UCSI_NTFY_CMD_COMPLETE | UCSI_NTFY_ERROR,
                          UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
        return;

    case UCSI_STEP_ENABLE_MIN:
        if (cli->ucsi_cmd_had_error) {
            bm_ucsi_schedule_reinit(cli, now_ms, "ENABLE_MIN error", 500U);
            return;
        }
        bm_ucsi_begin_cmd(cli, UCSI_STEP_GET_CAP, UCSI_CMD_GET_CAPABILITY,
                          UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
        return;

    case UCSI_STEP_GET_CAP:
        if (cli->ucsi_cmd_had_error) {
            bm_ucsi_schedule_reinit(cli, now_ms, "GET_CAP error", 500U);
            return;
        }
        cli->ucsi_init_conn_idx = 1U;
        bm_ucsi_begin_cmd(cli, UCSI_STEP_GET_CCAP,
                          UCSI_CMD_GET_CONNECTOR_CAP | ((uint64_t)cli->ucsi_init_conn_idx << 16),
                          UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
        return;

    case UCSI_STEP_GET_CCAP:
        bm_ucsi_begin_cmd(cli, UCSI_STEP_GET_INIT_CSTAT,
                          UCSI_CMD_GET_CONNECTOR_STATUS | ((uint64_t)cli->ucsi_init_conn_idx << 16),
                          UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
        return;

    case UCSI_STEP_GET_INIT_CSTAT:
        if (cli->ucsi_init_conn_idx < cli->ucsi_num_connectors) {
            cli->ucsi_init_conn_idx++;
            bm_ucsi_begin_cmd(cli, UCSI_STEP_GET_CCAP,
                              UCSI_CMD_GET_CONNECTOR_CAP | ((uint64_t)cli->ucsi_init_conn_idx << 16),
                              UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
            return;
        }
        cli->ucsi_ntfy_mask = bm_ucsi_supported_ntfy(cli->ucsi_version, cli->ucsi_features);
        bm_ucsi_begin_cmd(cli, UCSI_STEP_ENABLE_ALL,
                          UCSI_CMD_SET_NTFY_ENABLE | cli->ucsi_ntfy_mask,
                          UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
        return;

    case UCSI_STEP_ENABLE_ALL:
        if (cli->ucsi_cmd_had_error) {
            bm_ucsi_schedule_reinit(cli, now_ms, "ENABLE_ALL error", 500U);
            return;
        }
        cli->ucsi_ready = 1;
        cli->ucsi_init_retries = 0U;
        cli->ucsi_reinit_pending = 0;
        cli->ucsi_ind_pending = 0;
        {
            char msg[224];
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[USBC] init ready ver=0x%04x blen=%u ncon=%u feat=0x%04x ntfy=0x%llx cci=0x%08x ccap1=0x%08x conn1=0x%08x\r\n",
                        (unsigned)cli->ucsi_version, (unsigned)bm_ucsi_effective_blen(cli),
                        (unsigned)cli->ucsi_num_connectors, (unsigned)cli->ucsi_features,
                        (unsigned long long)cli->ucsi_ntfy_mask,
                        (unsigned)cli->ucsi_last_cci, (unsigned)cli->ucsi_last_conn_cap,
                        (unsigned)cli->ucsi_last_conn_stat);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
        }
        cli->ucsi_step = UCSI_STEP_POST_ENABLE_READ;
        if (bm_ucsi_send_read(cli, now_ms) == 0) {
            cli->ucsi_sub = UCSI_SUB_WAIT_READ;
        } else {
            cli->ucsi_step = UCSI_STEP_READY;
        }
        return;

    case UCSI_STEP_CONN_STATUS:
        if (cli->ucsi_pending_conn_change != 0U) {
            /* UCSI 6.5.4: separate ACK_CC_CI with CONNECTOR_CHANGE bit (bit 16 ONLY) */
            cli->ucsi_pending_conn_change = 0U;
            bm_ucsi_begin_cmd(cli, UCSI_STEP_ACK_CI,
                              UCSI_CMD_ACK_CC_CI | UCSI_ACK_CONNECTOR_CHANGE,
                              UCSI_CCI_ACK_COMPLETE, 0, now_ms);
            return;
        }
        cli->ucsi_step = UCSI_STEP_READY;
        return;

    case UCSI_STEP_SET_UOR:
        if (cli->ucsi_cmd_had_error) {
            cli->ucsi_data_host_error = 1;
            char msg[112];
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[UCSI] SET_UOR(DFP) error cci=0x%08x\r\n",
                        (unsigned)cli->ucsi_last_cci);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
            cli->ucsi_step = UCSI_STEP_READY;
            bm_ucsi_schedule_reinit(cli, now_ms, "SET_UOR error", 300U);
        } else {
            bm_log(cli, "[UCSI] SET_UOR(DFP) OK -> polling connector status\r\n");
            cli->ucsi_active_conn = 1U;
            bm_ucsi_begin_cmd(cli, UCSI_STEP_CONN_STATUS,
                              UCSI_CMD_GET_CONNECTOR_STATUS | (1ULL << 16),
                              UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
        }
        return;

    case UCSI_STEP_ACK_CI:
        cli->ucsi_connect_change_latched = 0;
        cli->ucsi_step = UCSI_STEP_READY;
        return;

    case UCSI_STEP_ACK_STALE_CC:
    default:
        cli->ucsi_step = UCSI_STEP_READY;
        return;
    }
}

static void bm_ucsi_on_read_resp(BM_CLIENT *cli, const uint8_t *pkt, uint32_t len, uint64_t now_ms) {
    if (len < 12U + UCSI_BUF_V1_SIZE + 4U) {
        cli->ucsi_cmd_had_error = 1;
        bm_ucsi_on_step_done(cli, now_ms);
        return;
    }
    uint32_t raw_blen = len - 16U;
    uint32_t ret_code = bm_rd_le32(pkt + len - 4U);
    if (ret_code != 0U) {
        cli->ucsi_cmd_had_error = 1;
        bm_ucsi_on_step_done(cli, now_ms);
        return;
    }
    uint32_t clamped = raw_blen;
    if (clamped < UCSI_BUF_V1_SIZE) clamped = UCSI_BUF_V1_SIZE;
    if (clamped > (uint32_t)sizeof(cli->ucsi_buf)) clamped = (uint32_t)sizeof(cli->ucsi_buf);
    if (cli->ucsi_buf_len == 0U) {
        cli->ucsi_buf_len = clamped;
    }
    uint32_t blen = bm_ucsi_effective_blen(cli);
    if (blen > clamped) blen = clamped;
    memset(cli->ucsi_buf, 0, sizeof(cli->ucsi_buf));
    memcpy(cli->ucsi_buf, pkt + 12U, blen);

    uint32_t cci = bm_rd_le32(cli->ucsi_buf + UCSI_OFF_CCI);
    cli->ucsi_last_cci = cci;

    /* 1. Initial read */
    if (cli->ucsi_step == UCSI_STEP_FIRST_READ) {
        cli->ucsi_sub = UCSI_SUB_NONE;
        cli->ucsi_version = bm_rd_le16(cli->ucsi_buf + UCSI_OFF_VERSION);
        if (cli->ucsi_version == 0U) {
            bm_log(cli, "[USBC] init version=0 -> will retry\r\n");
            bm_ucsi_schedule_reinit(cli, now_ms, "initial read version=0", 1000U);
            return;
        }
        if ((cci & UCSI_CCI_RESET_COMPLETE) != 0U) {
            bm_ucsi_begin_cmd(cli, UCSI_STEP_CLEAR_RESET, UCSI_CMD_SET_NTFY_ENABLE,
                              UCSI_CCI_COMMAND_COMPLETE, 0, now_ms);
        } else {
            bm_ucsi_begin_cmd(cli, UCSI_STEP_PPM_RESET, UCSI_CMD_PPM_RESET,
                              UCSI_CCI_RESET_COMPLETE, 0, now_ms);
        }
        return;
    }

    /* 2. Post-enable or async-indication read */
    if (cli->ucsi_step == UCSI_STEP_POST_ENABLE_READ || cli->ucsi_step == UCSI_STEP_IND_READ) {
        cli->ucsi_sub = UCSI_SUB_NONE;
        if ((cci & UCSI_CCI_BUSY) != 0U) {
            cli->ucsi_step = UCSI_STEP_READY;
            return;
        }
        uint32_t conn = UCSI_CCI_CONNECTOR(cci);
        if (conn >= 1U && conn <= 3U) {
            cli->ucsi_pending_conn_change = (uint8_t)conn;
            cli->ucsi_active_conn         = (uint8_t)conn;
            bm_ucsi_begin_cmd(cli, UCSI_STEP_CONN_STATUS,
                              UCSI_CMD_GET_CONNECTOR_STATUS | ((uint64_t)conn << 16),
                              UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
            return;
        }
        if (cli->ucsi_step == UCSI_STEP_IND_READ &&
            (cci & (UCSI_CCI_COMMAND_COMPLETE | UCSI_CCI_ERROR)) != 0U) {
            bm_ucsi_begin_cmd(cli, UCSI_STEP_ACK_STALE_CC,
                              UCSI_CMD_ACK_CC_CI | UCSI_ACK_COMMAND_COMPLETE,
                              UCSI_CCI_ACK_COMPLETE, 0, now_ms);
            return;
        }
        cli->ucsi_step = UCSI_STEP_READY;
        return;
    }

    /* 3. Polling CCI for active command */
    if (cli->ucsi_sub == UCSI_SUB_POLL_CCI) {
        if ((cci & UCSI_CCI_BUSY) != 0U && cli->ucsi_step != UCSI_STEP_PPM_RESET) {
            /* Cancel busy command cleanly per UCSI 6.5.2 */
            cli->ucsi_cmd_had_error = 1;
            cli->ucsi_poll_count = 0U;
            if (bm_ucsi_send_write(cli, UCSI_CMD_CANCEL, now_ms) == 0) {
                cli->ucsi_sub = UCSI_SUB_WAIT_CANCEL_WRITE;
            } else {
                bm_ucsi_on_step_done(cli, now_ms);
            }
            return;
        }
        if ((cci & cli->ucsi_expect_cci_mask) != 0U) {
            if ((cci & UCSI_CCI_BUSY) == 0U && cli->ucsi_ready) {
                uint32_t pcon = UCSI_CCI_CONNECTOR(cci);
                if (pcon >= 1U && pcon <= 3U) {
                    cli->ucsi_pending_conn_change = (uint8_t)pcon;
                }
            }
            if ((cci & (UCSI_CCI_ERROR | UCSI_CCI_NOT_SUPPORTED)) != 0U) {
                cli->ucsi_cmd_had_error = 1;
            }
            /* Parse MESSAGE_IN BEFORE sending ACK_CC */
            bm_ucsi_parse_cmd_payload(cli, now_ms);

            if (cli->ucsi_cur_needs_ack_cc) {
                cli->ucsi_poll_count = 0U;
                if (bm_ucsi_send_write(cli, UCSI_CMD_ACK_CC_CI | UCSI_ACK_COMMAND_COMPLETE, now_ms) == 0) {
                    cli->ucsi_sub = UCSI_SUB_WAIT_ACK_WRITE;
                } else {
                    cli->ucsi_cmd_had_error = 1;
                    bm_ucsi_on_step_done(cli, now_ms);
                }
            } else {
                bm_ucsi_on_step_done(cli, now_ms);
            }
            return;
        }

        /* Special case during PPM_RESET: if other CCI bits active, re-send PPM_RESET */
        if (cli->ucsi_step == UCSI_STEP_PPM_RESET &&
            (cci & ~UCSI_CCI_RESET_COMPLETE) != 0U &&
            cli->ucsi_poll_count < 10U) {
            cli->ucsi_poll_count++;
            if (bm_ucsi_send_write(cli, UCSI_CMD_PPM_RESET, now_ms) == 0) {
                cli->ucsi_sub = UCSI_SUB_WAIT_WRITE;
                return;
            }
        }

        cli->ucsi_poll_count++;
        if (cli->ucsi_poll_count >= BM_UCSI_MAX_POLLS) {
            cli->ucsi_cmd_had_error = 1;
            bm_log(cli, "[UCSI] command poll timeout\r\n");
            bm_ucsi_on_step_done(cli, now_ms);
        } else {
            cli->ucsi_next_poll_ms = now_ms + BM_UCSI_POLL_INTERVAL_MS;
        }
        return;
    }

    /* 4. Polling CCI for ACK_COMPLETE */
    if (cli->ucsi_sub == UCSI_SUB_POLL_ACK) {
        if ((cci & UCSI_CCI_ACK_COMPLETE) != 0U) {
            if ((cci & UCSI_CCI_BUSY) == 0U && cli->ucsi_ready &&
                cli->ucsi_step != UCSI_STEP_ACK_CI) {
                uint32_t pcon = UCSI_CCI_CONNECTOR(cci);
                if (pcon >= 1U && pcon <= 3U && cli->ucsi_pending_conn_change == 0U) {
                    cli->ucsi_pending_conn_change = (uint8_t)pcon;
                }
            }
            bm_ucsi_on_step_done(cli, now_ms);
            return;
        }
        cli->ucsi_poll_count++;
        if (cli->ucsi_poll_count >= BM_UCSI_MAX_POLLS) {
            cli->ucsi_cmd_had_error = 1;
            bm_log(cli, "[UCSI] ACK poll timeout\r\n");
            bm_ucsi_on_step_done(cli, now_ms);
        } else {
            cli->ucsi_next_poll_ms = now_ms + BM_UCSI_POLL_INTERVAL_MS;
        }
        return;
    }

    /* 5. Polling CANCEL completion */
    if (cli->ucsi_sub == UCSI_SUB_POLL_CANCEL) {
        if ((cci & (UCSI_CCI_CANCEL_COMPLETE | UCSI_CCI_COMMAND_COMPLETE)) != 0U) {
            cli->ucsi_poll_count = 0U;
            if (bm_ucsi_send_write(cli, UCSI_CMD_ACK_CC_CI | UCSI_ACK_COMMAND_COMPLETE, now_ms) == 0) {
                cli->ucsi_sub = UCSI_SUB_WAIT_CANCEL_ACK_WRITE;
            } else {
                bm_ucsi_on_step_done(cli, now_ms);
            }
            return;
        }
        cli->ucsi_poll_count++;
        if (cli->ucsi_poll_count >= 50U) {
            bm_ucsi_on_step_done(cli, now_ms);
        } else {
            cli->ucsi_next_poll_ms = now_ms + BM_UCSI_POLL_INTERVAL_MS;
        }
        return;
    }

    /* 6. Polling CANCEL ACK_COMPLETE */
    if (cli->ucsi_sub == UCSI_SUB_POLL_CANCEL_ACK) {
        if ((cci & UCSI_CCI_ACK_COMPLETE) != 0U || cli->ucsi_poll_count >= 50U) {
            bm_ucsi_on_step_done(cli, now_ms);
            return;
        }
        cli->ucsi_poll_count++;
        cli->ucsi_next_poll_ms = now_ms + BM_UCSI_POLL_INTERVAL_MS;
    }
}

static void bm_ucsi_on_write_resp(BM_CLIENT *cli, uint32_t rc, uint64_t now_ms) {
    if (rc != 0U) {
        cli->ucsi_cmd_had_error = 1;
        bm_ucsi_on_step_done(cli, now_ms);
        return;
    }
    if (cli->ucsi_sub == UCSI_SUB_WAIT_WRITE) {
        cli->ucsi_sub = UCSI_SUB_POLL_CCI;
        /* For PPM_RESET give PPM 20ms before first read; for other commands read right away */
        cli->ucsi_next_poll_ms = (cli->ucsi_step == UCSI_STEP_PPM_RESET)
                                 ? (now_ms + BM_UCSI_POLL_INTERVAL_MS)
                                 : now_ms;
    } else if (cli->ucsi_sub == UCSI_SUB_WAIT_ACK_WRITE) {
        cli->ucsi_sub = UCSI_SUB_POLL_ACK;
        cli->ucsi_next_poll_ms = now_ms;
    } else if (cli->ucsi_sub == UCSI_SUB_WAIT_CANCEL_WRITE) {
        cli->ucsi_sub = UCSI_SUB_POLL_CANCEL;
        cli->ucsi_next_poll_ms = now_ms;
    } else if (cli->ucsi_sub == UCSI_SUB_WAIT_CANCEL_ACK_WRITE) {
        cli->ucsi_sub = UCSI_SUB_POLL_CANCEL_ACK;
        cli->ucsi_next_poll_ms = now_ms;
    }
}

static void bm_ucsi_tick(BM_CLIENT *cli, uint64_t now_ms, uint32_t *wait_ms) {
    /* Pending full re-init (issue #14): pause UCSI traffic until the deadline,
     * then restart from FIRST_READ with a 250 ms settle delay. */
    if (cli->ucsi_reinit_pending) {
        if (now_ms < cli->ucsi_reinit_at_ms) {
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_reinit_at_ms);
            return;
        }
        cli->ucsi_reinit_pending = 0;
        cli->ucsi_reinit_count++;
        cli->ucsi_ready = 0;
        cli->ucsi_step = UCSI_STEP_FIRST_READ;
        cli->ucsi_sub = UCSI_SUB_NONE;
        cli->ucsi_inflight_op = 0;
        cli->ucsi_start_at_ms = now_ms + 250ULL;
        cli->ucsi_data_host_sent = 0;
        cli->ucsi_data_host_error = 0;
        cli->ucsi_cmd_had_error = 0;
        cli->ucsi_poll_count = 0U;
        cli->ucsi_pending_conn_change = 0;
        cli->ucsi_ind_pending = 0;
        cli->ucsi_connect_change_latched = 0;
        cli->ucsi_version = 0U;
        cli->ucsi_buf_len = 0U;
        {
            char msg[160];
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[UCSI] reinit reason=%s (#%u)\r\n",
                        cli->ucsi_reinit_reason ? cli->ucsi_reinit_reason : "unknown",
                        (unsigned)cli->ucsi_reinit_count);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
        }
    }

    if (cli->ucsi_step == UCSI_STEP_IDLE || cli->ucsi_step == UCSI_STEP_FAILED) {
        return;
    }

    if (cli->ucsi_inflight_op != 0) {
        if (now_ms >= cli->ucsi_inflight_deadline_ms) {
            int was_ready = cli->ucsi_ready;
            bm_log(cli, "[UCSI] GLink transaction timeout\r\n");
            cli->ucsi_inflight_op = 0;
            cli->ucsi_cmd_had_error = 1;
            cli->ucsi_sub = UCSI_SUB_NONE;
            if (was_ready) {
                cli->ucsi_step = UCSI_STEP_READY;
            }
            bm_ucsi_schedule_reinit(cli, now_ms, "transaction timeout", was_ready ? 500U : 1000U);
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_reinit_at_ms);
            return;
        } else {
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_inflight_deadline_ms);
            return;
        }
    }

    if (cli->ucsi_step == UCSI_STEP_FIRST_READ && cli->ucsi_sub == UCSI_SUB_NONE) {
        if (now_ms < cli->ucsi_start_at_ms) {
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_start_at_ms);
            return;
        }
        if (bm_ucsi_send_read(cli, now_ms) == 0) {
            cli->ucsi_sub = UCSI_SUB_WAIT_READ;
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_inflight_deadline_ms);
        } else {
            uint32_t delay_ms;
            cli->ucsi_init_retries++;
            if (cli->ucsi_init_retries >= 6U) {
                delay_ms = 10000U;
            } else {
                delay_ms = 1000U << (cli->ucsi_init_retries - 1U);
                if (delay_ms > 10000U) delay_ms = 10000U;
            }
            cli->ucsi_start_at_ms = now_ms + (uint64_t)delay_ms;
            {
                char msg[128];
                bm_snprintf(msg, sizeof(msg) - 1U,
                            "[UCSI] first read send failed -> retry #%u in %ums\r\n",
                            (unsigned)cli->ucsi_init_retries, (unsigned)delay_ms);
                msg[sizeof(msg) - 1U] = 0;
                bm_log(cli, msg);
            }
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_start_at_ms);
        }
        return;
    }

    if (cli->ucsi_sub == UCSI_SUB_POLL_CCI ||
        cli->ucsi_sub == UCSI_SUB_POLL_ACK ||
        cli->ucsi_sub == UCSI_SUB_POLL_CANCEL ||
        cli->ucsi_sub == UCSI_SUB_POLL_CANCEL_ACK) {
        /* If an async [UCSI-IND] arrived, poll immediately without waiting 20ms */
        if (cli->ucsi_ind_pending) {
            cli->ucsi_ind_pending = 0;
            cli->ucsi_next_poll_ms = now_ms;
        }
        if (now_ms >= cli->ucsi_next_poll_ms) {
            if (bm_ucsi_send_read(cli, now_ms) == 0) {
                *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_inflight_deadline_ms);
            } else {
                cli->ucsi_cmd_had_error = 1;
                bm_ucsi_schedule_reinit(cli, now_ms, "poll read send failed", 500U);
                *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_reinit_at_ms);
            }
        } else {
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_next_poll_ms);
        }
        return;
    }

    if (cli->ucsi_step == UCSI_STEP_READY && cli->ucsi_sub == UCSI_SUB_NONE) {
        /* Priority 1: latched connector change */
        if (cli->ucsi_pending_conn_change != 0U) {
            uint8_t conn = cli->ucsi_pending_conn_change;
            cli->ucsi_active_conn = conn;
            bm_ucsi_begin_cmd(cli, UCSI_STEP_CONN_STATUS,
                              UCSI_CMD_GET_CONNECTOR_STATUS | ((uint64_t)conn << 16),
                              UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
            if (cli->ucsi_inflight_op != 0) {
                *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_inflight_deadline_ms);
            }
            return;
        }

        /* Priority 2: async [UCSI-IND] notification */
        if (cli->ucsi_ind_pending) {
            cli->ucsi_ind_pending = 0;
            cli->ucsi_step = UCSI_STEP_IND_READ;
            if (bm_ucsi_send_read(cli, now_ms) == 0) {
                cli->ucsi_sub = UCSI_SUB_WAIT_READ;
                *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_inflight_deadline_ms);
            } else {
                cli->ucsi_step = UCSI_STEP_READY;
            }
            return;
        }

        /* Priority 3: MiPPS requested USB Host / DFP data role swap */
        if (cli->ucsi_data_host_requested && !cli->ucsi_data_host_sent && !cli->ucsi_data_host_error) {
            if (cli->ucsi_connected &&
                cli->ucsi_power_op_mode == UCSI_PWR_OPMODE_PD &&
                cli->ucsi_partner_type == UCSI_PARTNER_DFP) {
                cli->ucsi_data_host_sent = 1;
                bm_log(cli, "[UCSI] sending SET_UOR(DFP/Host) for MiPPS SVID discovery\r\n");
                bm_ucsi_begin_cmd(cli, UCSI_STEP_SET_UOR,
                                  UCSI_CMD_SET_UOR_DFP(1U),
                                  UCSI_CCI_COMMAND_COMPLETE, 1, now_ms);
                if (cli->ucsi_inflight_op != 0) {
                    *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->ucsi_inflight_deadline_ms);
                }
            } else if (cli->ucsi_connected && cli->ucsi_partner_type == UCSI_PARTNER_UFP) {
                cli->ucsi_data_host_sent = 1;
                if (cli->ucsi_host_role_ready_ms == 0ULL) {
                    cli->ucsi_host_role_ready_ms = now_ms;
                }
            } else {
                cli->ucsi_data_host_requested = 0;
            }
        }
    }
}

/* ============================================================================
 * Single-In-Flight BATTMGR (owner 32778) Wire Senders
 * ========================================================================== */
static int bm_send_enable_notif(BM_CLIENT *cli, uint64_t now_ms) {
    if (!cli || !cli->ops.send_pkt) return -1;
    uint8_t req[28];
    memset(req, 0, sizeof(req));
    /* Mainline Linux & UniXNU ShengBattmgr.c wire format:
     * owner=32778, type=PMIC_GLINK_REQ_RESP(1), opcode=0x04,
     * battery_id=0, power_state=0, low_capacity=1%, high_capacity=100%. */
    bm_write_hdr_ex(req, PMIC_GLINK_OWNER_BATTMGR, PMIC_GLINK_REQ_RESP, BATTMGR_REQUEST_NOTIFICATION);
    bm_wr_le32(req + 12, 0U);
    bm_wr_le32(req + 16, 0U);
    bm_wr_le32(req + 20, 1U);
    bm_wr_le32(req + 24, 100U);
    if (cli->ops.send_pkt(cli->ops.ctx, req, sizeof(req)) != 0) return -3;
    cli->bm_inflight             = 1;
    cli->bm_inflight_task        = BM_TASK_ENABLE_NOTIF;
    cli->bm_inflight_opcode      = BATTMGR_REQUEST_NOTIFICATION;
    cli->bm_inflight_prop        = 0U;
    cli->bm_inflight_match_prop  = 0;
    cli->bm_inflight_expect_blob = 0;
    cli->bm_inflight_deadline_ms = now_ms + BM_REQ_TIMEOUT_MS;
    return 0;
}

static int bm_send_prop_req(BM_CLIENT *cli, BM_REQ_OWNER_TASK task,
                            uint32_t opcode, uint32_t prop, uint32_t value, uint64_t now_ms) {
    if (!cli || !cli->ops.send_pkt) return -1;
    /* UniXNU-sheng#174 iron safety guard: XM_BATT_INPUT_SUSPEND (0x2a) is STRICTLY
     * READ-ONLY on SM8550 PMIC hardware (writing 1 cuts USB VBUS and drops UsbOnline to 0). */
    if (opcode == BATTMGR_XM_PROPERTY_SET && prop == XM_BATT_INPUT_SUSPEND) {
        bm_log(cli, "[BATTMGR] BLOCKED write to read-only XM_BATT_INPUT_SUSPEND (0x2a)\r\n");
        return -2;
    }
    uint8_t req[24];
    bm_write_hdr(req, opcode);
    bm_wr_le32(req + 12, 0U);
    bm_wr_le32(req + 16, prop);
    bm_wr_le32(req + 20, value);
    if (cli->ops.send_pkt(cli->ops.ctx, req, sizeof(req)) != 0) return -3;
    cli->bm_inflight             = 1;
    cli->bm_inflight_task        = task;
    cli->bm_inflight_opcode      = opcode;
    cli->bm_inflight_prop        = prop;
    cli->bm_inflight_match_prop  = 1;
    cli->bm_inflight_expect_blob = 0;
    cli->bm_inflight_deadline_ms = now_ms + BM_REQ_TIMEOUT_MS;
    return 0;
}

static int bm_send_xm_vdm_req(BM_CLIENT *cli, BM_REQ_OWNER_TASK task,
                              uint32_t opcode, uint32_t prop,
                              const uint8_t in_be16[16], uint64_t now_ms) {
    if (!cli || !cli->ops.send_pkt) return -1;
    uint8_t req[32];
    memset(req, 0, sizeof(req));
    bm_write_hdr(req, opcode);
    bm_wr_le32(req + 12, prop);
    if (in_be16) {
        bm_vdm_pack_be16_to_wire(in_be16, req + 16);
    }
    if (cli->ops.send_pkt(cli->ops.ctx, req, sizeof(req)) != 0) return -3;
    cli->bm_inflight             = 1;
    cli->bm_inflight_task        = task;
    cli->bm_inflight_opcode      = opcode;
    cli->bm_inflight_prop        = prop;
    cli->bm_inflight_match_prop  = 1;
    cli->bm_inflight_expect_blob = (opcode == BATTMGR_XM_PROPERTY_GET) ? 1 : 0;
    cli->bm_inflight_deadline_ms = now_ms + BM_REQ_TIMEOUT_MS;
    return 0;
}

static int bm_send_xm_digest_req(BM_CLIENT *cli, BM_REQ_OWNER_TASK task,
                                 uint32_t opcode, uint8_t slave,
                                 const uint8_t in_digest[32], uint64_t now_ms) {
    if (!cli || !cli->ops.send_pkt) return -1;
    uint8_t req[52];
    memset(req, 0, sizeof(req));
    bm_write_hdr(req, opcode);
    bm_wr_le32(req + 12, XM_BATT_VERIFY_DIGEST);
    if (in_digest) {
        memcpy(req + 16, in_digest, 32U);
    }
    req[48] = slave ? 1U : 0U;
    if (cli->ops.send_pkt(cli->ops.ctx, req, sizeof(req)) != 0) return -3;
    cli->bm_inflight             = 1;
    cli->bm_inflight_task        = task;
    cli->bm_inflight_opcode      = opcode;
    cli->bm_inflight_prop        = XM_BATT_VERIFY_DIGEST;
    cli->bm_inflight_match_prop  = 1;
    cli->bm_inflight_expect_blob = (opcode == BATTMGR_XM_PROPERTY_GET) ? 1 : 0;
    cli->bm_inflight_deadline_ms = now_ms + BM_REQ_TIMEOUT_MS;
    return 0;
}

/* ============================================================================
 * Non-Blocking Telemetry Refresh Table (Stale-Retaining Per Property)
 * ========================================================================== */
#define BM_TIER_FAST 0U
#define BM_TIER_SLOW 1U
#define BM_TIER_DIAG 2U

typedef struct _BM_REFRESH_ITEM {
    uint32_t opcode;
    uint32_t prop;
    uint8_t  tier;
} BM_REFRESH_ITEM;

static const BM_REFRESH_ITEM kRefreshItems[] = {
    /* Core battery telemetry */
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_STATUS,            BM_TIER_FAST },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_PRESENT,           BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_FG1_RM,                 BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_FG1_FCC,                BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_FG2_RM,                 BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_FG2_FCC,                BM_TIER_FAST },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_CAPACITY,          BM_TIER_FAST },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_VOLT_NOW,          BM_TIER_FAST },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_CURR_NOW,          BM_TIER_FAST },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_TEMP,              BM_TIER_FAST },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_TTE_AVG,           BM_TIER_FAST },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_TTF_AVG,           BM_TIER_FAST },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_CHG_COUNTER,       BM_TIER_FAST },
    /* Slow metadata */
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_CHG_FULL_DESIGN,   BM_TIER_SLOW },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_CHG_FULL,          BM_TIER_SLOW },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_CYCLE_COUNT,       BM_TIER_SLOW },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_HEALTH,            BM_TIER_SLOW },
    { BATTMGR_BAT_PROPERTY_GET, XM_WIRE_BATT_SOH,               BM_TIER_SLOW },
    /* USB supply */
    { BATTMGR_USB_PROPERTY_GET, BM_USB_ONLINE,                  BM_TIER_FAST },
    { BATTMGR_USB_PROPERTY_GET, BM_USB_TYPE,                    BM_TIER_FAST },
    { BATTMGR_USB_PROPERTY_GET, BM_USB_ADAP_TYPE,               BM_TIER_FAST },
    { BATTMGR_USB_PROPERTY_GET, BM_USB_VOLT_NOW,                BM_TIER_FAST },
    { BATTMGR_USB_PROPERTY_GET, BM_USB_CURR_NOW,                BM_TIER_FAST },
    { BATTMGR_USB_PROPERTY_GET, BM_USB_CURR_MAX,                BM_TIER_FAST },
    { BATTMGR_USB_PROPERTY_GET, BM_USB_INPUT_CURR_LIMIT,        BM_TIER_FAST },
    { BATTMGR_USB_PROPERTY_GET, BM_USB_MOISTURE_DET_EN,         BM_TIER_SLOW },
    { BATTMGR_USB_PROPERTY_GET, BM_USB_MOISTURE_DET_STS,        BM_TIER_SLOW },
    /* Xiaomi fast-charge core + smart_chg (0x70) readback */
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_REAL_TYPE,              BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_POWER_MAX,              BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_QUICK_CHARGE_TYPE,      BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_AUTHENTIC,              BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_SLAVE_AUTHENTIC,        BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_PD_VERIFED,             BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_FASTCHGMODE,            BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET,  XM_PROP_SMART_CHG,              BM_TIER_FAST },
    /* sheng battmgr: raw transmitter output, SOC, Hall, SS and placement. */
    { BATTMGR_XM_PROPERTY_GET, 0x55U, BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET, 0x56U, BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET, 0x57U, BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET, 0x58U, BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET, 0x59U, BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET, 0x5aU, BM_TIER_FAST },
    { BATTMGR_XM_PROPERTY_GET, 0x5bU, BM_TIER_FAST },
    /* Heavy diagnostics (throttled to 30s once authenticated) */
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_ADAPTER_ID,             BM_TIER_DIAG },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_ADAPTER_SVID,           BM_TIER_DIAG },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_PDO2,                   BM_TIER_DIAG },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_APDO_MAX,               BM_TIER_DIAG },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_BQ2597X_BUS_VOLTAGE,    BM_TIER_DIAG },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_BQ2597X_BUS_CURRENT,    BM_TIER_DIAG },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_BQ2597X_SLAVE_BUS_CURR, BM_TIER_DIAG },
    { BATTMGR_XM_PROPERTY_GET,  XM_BATT_INPUT_SUSPEND,          BM_TIER_DIAG }
};

#define BM_REFRESH_ITEM_COUNT ((uint32_t)(sizeof(kRefreshItems) / sizeof(kRefreshItems[0])))

static void bm_refresh_apply_prop(BM_CLIENT *cli, uint32_t opcode, uint32_t prop, uint32_t v) {
    WINSHENG_BATTMGR_SNAPSHOT *cur = &cli->work_snap;
    if (opcode == BATTMGR_XM_PROPERTY_GET && prop >= 0x55U && prop <= 0x5bU) {
        cli->pen_raw[prop - 0x55U] = v;
        cli->pen_valid |= 1U << (prop - 0x55U);
        return;
    }
    if (opcode == BATTMGR_BAT_PROPERTY_GET) {
        switch (prop) {
        case XM_WIRE_BATT_STATUS:
            cur->BattStatus = v;
            cur->ValidMask |= WINSHENG_BM_VALID_STATUS;
            cli->refresh_got_any = 1;
            break;
        case XM_WIRE_BATT_PRESENT:
            cur->Present = (v != 0U) ? 1U : 0U;
            cli->refresh_got_any = 1;
            break;
        case XM_WIRE_BATT_CAPACITY:
            cli->refresh_cap_x100 = v;
            cli->refresh_cap_ok   = 1;
            cli->refresh_got_any  = 1;
            break;
        case XM_WIRE_BATT_VOLT_NOW:
            cur->VoltageMv = v / 1000U;
            cur->ValidMask |= WINSHENG_BM_VALID_VOLT;
            cli->refresh_got_any = 1;
            break;
        case XM_WIRE_BATT_CURR_NOW: {
            int32_t raw_ua = (int32_t)v;
            if (raw_ua != (int32_t)0x80000000U) {
                cur->CurrentMa = -(raw_ua / 1000);
                cur->ValidMask |= WINSHENG_BM_VALID_CURR;
                cli->refresh_got_any = 1;
            }
            break;
        }
        case XM_WIRE_BATT_TEMP: {
            int32_t t100 = (int32_t)v;
            if (t100 >= -4000 && t100 <= 9000) {
                cur->TempC_x100 = t100;
                cur->ValidMask |= WINSHENG_BM_VALID_TEMP;
                cli->refresh_got_any = 1;
            }
            break;
        }
        case XM_WIRE_BATT_TTE_AVG:
            cur->TimeToEmptySec = (v > 0U && v < 100U * 3600U) ? v : 0U;
            cur->ValidMask |= WINSHENG_BM_VALID_TIME;
            break;
        case XM_WIRE_BATT_TTF_AVG:
            cur->TimeToFullSec = (v > 0U && v < 100U * 3600U) ? v : 0U;
            break;
        case XM_WIRE_BATT_CHG_COUNTER:
            cur->ChargeCounterMah = v / 1000U;
            break;
        case XM_WIRE_BATT_CHG_FULL_DESIGN:
            if (v > 0U) {
                cur->DesignMah = v / 1000U;
                cur->ValidMask |= WINSHENG_BM_VALID_DESIGN_FULL;
            }
            break;
        case XM_WIRE_BATT_CHG_FULL:
            if (v > 0U) {
                cur->FullMah = v / 1000U;
                cur->ValidMask |= WINSHENG_BM_VALID_DESIGN_FULL;
            }
            break;
        case XM_WIRE_BATT_CYCLE_COUNT:
            cur->CycleCount = v;
            cur->ValidMask |= WINSHENG_BM_VALID_CYCLES;
            break;
        case XM_WIRE_BATT_HEALTH:
            cur->Health = v;
            cur->ValidMask |= WINSHENG_BM_VALID_HEALTH;
            break;
        case XM_WIRE_BATT_SOH:
            if (v >= 1U && v <= 100U) {
                cur->SohPercent = v;
                cur->ValidMask |= WINSHENG_BM_VALID_HEALTH;
            }
            break;
        default:
            break;
        }
        return;
    }

    if (opcode == BATTMGR_USB_PROPERTY_GET) {
        switch (prop) {
        case BM_USB_ONLINE:
            cur->UsbOnline = (v != 0U) ? 1U : 0U;
            cur->ValidMask |= WINSHENG_BM_VALID_USB;
            cli->refresh_got_any = 1;
            break;
        case BM_USB_TYPE:             cur->UsbType         = v; break;
        case BM_USB_ADAP_TYPE:        cur->UsbAdapType     = v; break;
        case BM_USB_VOLT_NOW:         cur->UsbVoltageMv    = v / 1000U; break;
        case BM_USB_CURR_NOW:         cur->UsbCurrentMa    = v / 1000U; break;
        case BM_USB_CURR_MAX:         cur->UsbCurrentMaxMa = v / 1000U; break;
        case BM_USB_INPUT_CURR_LIMIT: cur->UsbInputLimitMa = v / 1000U; break;
        case BM_USB_MOISTURE_DET_EN:  cli->usb_moisture_en  = v; break;
        case BM_USB_MOISTURE_DET_STS: cli->usb_moisture_sts = v; break;
        default: break;
        }
        return;
    }

    if (opcode == BATTMGR_XM_PROPERTY_GET) {
        switch (prop) {
        case XM_BATT_FG1_RM:  cli->refresh_fg1_rm  = v; cli->refresh_fg_mask |= 0x01U; break;
        case XM_BATT_FG1_FCC: cli->refresh_fg1_fcc = v; cli->refresh_fg_mask |= 0x02U; break;
        case XM_BATT_FG2_RM:  cli->refresh_fg2_rm  = v; cli->refresh_fg_mask |= 0x04U; break;
        case XM_BATT_FG2_FCC: cli->refresh_fg2_fcc = v; cli->refresh_fg_mask |= 0x08U; break;
        case XM_BATT_REAL_TYPE:
            cur->RealType = v;
            cur->ValidMask |= WINSHENG_BM_VALID_XM_FASTCHG;
            break;
        case XM_BATT_POWER_MAX:
            cli->raw_power_max_w = v;
            cur->PowerMaxW       = v;
            break;
        case XM_BATT_QUICK_CHARGE_TYPE:      cur->QuickChargeType = v; break;
        case XM_BATT_AUTHENTIC:              cur->Authentic       = v; break;
        case XM_BATT_SLAVE_AUTHENTIC:        cur->SlaveAuthentic  = v; break;
        case XM_BATT_PD_VERIFED:             cur->PdVerified      = v; break;
        case XM_BATT_FASTCHGMODE:            cur->FastchgMode     = v; break;
        case XM_PROP_SMART_CHG:
            cli->smart_chg_raw           = v;
            cli->smart_chg_valid         = 1;
            cli->smart_chg_seen_in_cycle = 1U;
            cur->SmartChgRaw             = v;
            cur->ValidMask              |= WINSHENG_BM_VALID_SMART_CHG;
            break;
        case XM_BATT_ADAPTER_ID:             cur->AdapterId       = v; break;
        case XM_BATT_ADAPTER_SVID:           cur->AdapterSvid     = v; break;
        case XM_BATT_PDO2:                   cur->Pdo2            = v; break;
        case XM_BATT_APDO_MAX:               cur->ApdoMax         = v; break;
        case XM_BATT_BQ2597X_BUS_VOLTAGE:    cli->bq_vbus_mv      = v; break;
        case XM_BATT_BQ2597X_BUS_CURRENT:    cli->bq_ibus_ma      = v; break;
        case XM_BATT_BQ2597X_SLAVE_BUS_CURR: cli->bq_sibus_ma     = v; break;
        case XM_BATT_INPUT_SUSPEND:          cli->input_suspend   = v; break;
        default: break;
        }
    }
}

static void bm_evaluate_sdp_cdp_icl(BM_CLIENT *cli, uint64_t now_ms) {
    const WINSHENG_BATTMGR_SNAPSHOT *s = &cli->work_snap;
    if (!s->UsbOnline) {
        cli->icl_pending_ua = 0U;
        cli->icl_attempts   = 0U;
        cli->icl_last_port_type = 0U;
        return;
    }
    /* Wait for UCSI init so we know whether this port is already PD before touching ICL */
    if (!cli->ucsi_ready && cli->ucsi_step != UCSI_STEP_IDLE && cli->ucsi_step != UCSI_STEP_FAILED) {
        return;
    }
    /* NEVER override PD / PPS / DCP / Type-C wall chargers */
    if (cli->ucsi_ready && cli->ucsi_connected && cli->ucsi_power_op_mode == UCSI_PWR_OPMODE_PD) {
        cli->icl_pending_ua = 0U;
        return;
    }
    if (s->UsbAdapType == WINSHENG_USB_TYPE_PD ||
        s->UsbAdapType == WINSHENG_USB_TYPE_PD_DRP ||
        s->UsbAdapType == WINSHENG_USB_TYPE_PD_PPS) {
        cli->icl_pending_ua = 0U;
        return;
    }

    uint32_t port_type = (s->RealType != 0U) ? s->RealType : s->UsbAdapType;
    uint32_t target_ua = 0U;
    if (port_type == WINSHENG_USB_TYPE_SDP) {
        target_ua = BM_SDP_LIMIT_UA;
    } else if (port_type == WINSHENG_USB_TYPE_CDP) {
        target_ua = BM_CDP_LIMIT_UA;
    } else {
        cli->icl_pending_ua = 0U;
        return;
    }

    if (port_type != cli->icl_last_port_type || cli->attach_gen != cli->icl_last_attach_gen) {
        cli->icl_last_port_type  = port_type;
        cli->icl_last_attach_gen = cli->attach_gen;
        cli->icl_attempts        = 0U;
        cli->icl_retry_after_ms  = now_ms;
    }
    if (s->UsbInputLimitMa * 1000U >= target_ua) {
        cli->icl_pending_ua = 0U;
        return;
    }
    if (cli->icl_attempts < BM_ICL_MAX_ATTEMPTS && now_ms >= cli->icl_retry_after_ms) {
        cli->icl_pending_ua        = target_ua;
        cli->icl_pending_port_type = port_type;
    }
}

static uint32_t bm_ac_debounce_step(BM_CLIENT *cli, uint32_t raw_online, uint64_t now_ms) {
    /* UniXNU-sheng#174 AC dropout debounce:
     * - 0 -> 1 applies immediately.
     * - 1 -> 0 with explicit UCSI disconnect applies immediately.
     * - 1 -> 0 without explicit UCSI disconnect holds UsbOnline=1 across transient
     *   PD/MiPPS renegotiation glitches until 2 spaced confirmations (>=450 ms apart). */
    if (!cli->ac_debounced_known) {
        cli->ac_debounced_known  = 1;
        cli->ac_debounced_online = raw_online ? 1 : 0;
        cli->ac_zero_streak      = 0U;
        cli->ac_recheck_due_ms   = 0ULL;
        return (uint32_t)cli->ac_debounced_online;
    }
    if (raw_online != 0U) {
        cli->ac_debounced_online = 1;
        cli->ac_zero_streak      = 0U;
        cli->ac_recheck_due_ms   = 0ULL;
        return 1U;
    }
    if (!cli->ac_debounced_online) {
        cli->ac_zero_streak    = 0U;
        cli->ac_recheck_due_ms = 0ULL;
        return 0U;
    }
    if (cli->ucsi_ready && cli->ucsi_connected == 0U) {
        cli->ac_debounced_online = 0;
        cli->ac_zero_streak      = 0U;
        cli->ac_recheck_due_ms   = 0ULL;
        return 0U;
    }
    if (cli->ac_zero_streak == 0U) {
        cli->ac_zero_streak    = 1U;
        cli->ac_zero_first_ms  = now_ms;
        cli->ac_zero_last_ms   = now_ms;
        cli->ac_recheck_due_ms = now_ms + BM_AC_DEBOUNCE_RECHECK_MS;
        return 1U;
    }
    if (now_ms >= cli->ac_zero_last_ms + BM_AC_DEBOUNCE_STEP_MS) {
        cli->ac_zero_streak++;
        cli->ac_zero_last_ms = now_ms;
        if (cli->ac_zero_streak >= 2U) {
            cli->ac_debounced_online = 0;
            cli->ac_zero_streak      = 0U;
            cli->ac_recheck_due_ms   = 0ULL;
            return 0U;
        }
        cli->ac_recheck_due_ms = now_ms + BM_AC_DEBOUNCE_RECHECK_MS;
    } else if (cli->ac_recheck_due_ms == 0ULL) {
        cli->ac_recheck_due_ms = cli->ac_zero_last_ms + BM_AC_DEBOUNCE_RECHECK_MS;
    }
    return 1U;
}

static void bm_smart_chg_on_cycle_done(BM_CLIENT *cli) {
    /* Opt-in SM8550 XM_PROP_SMART_CHG (0x70) verification (zero writes when charge_limit_pct == 0) */
    if (cli->smart_chg_verify_pending == 2U) {
        /* Write happened mid-cycle after XM_PROP_SMART_CHG was already read; wait for next fresh cycle */
        cli->smart_chg_verify_pending = 1U;
        cli->refresh_requested        = 1;
        return;
    }
    if (cli->smart_chg_verify_pending == 1U && cli->smart_chg_valid) {
        cli->smart_chg_verify_pending = 0U;
        uint32_t rb = cli->smart_chg_raw;
        if (cli->charge_limit_pct != 0U && !cli->smart_chg_faulted) {
            if (rb != 0U) {
                cli->smart_chg_active      = 1U;
                cli->smart_chg_applied_pct = cli->charge_limit_pct;
                cli->smart_chg_wanted      = -1;
                cli->smart_chg_tries       = 0U;
            } else if (cli->smart_chg_mode == 1U) {
                /* NAV mode ignored -> auto-fallback once to GLOBAL (0x11) */
                cli->smart_chg_mode   = 2U;
                cli->smart_chg_tries  = 0U;
                cli->smart_chg_wanted = 1;
                bm_log(cli, "[SMART_CHG] NAV readback=0 -> falling back to GLOBAL (0x11)\r\n");
            } else if (cli->smart_chg_tries < BM_SMART_CHG_MAX_TRIES) {
                cli->smart_chg_wanted = 1;
            } else {
                cli->smart_chg_faulted     = 1U;
                cli->smart_chg_active      = 0U;
                cli->smart_chg_wanted      = 0;
                cli->smart_chg_clear_stage = 1U;
                cli->smart_chg_tries       = 0U;
                bm_log(cli, "[SMART_CHG] enable readback stayed 0 -> faulting & disabling cleanly\r\n");
            }
        } else {
            /* Verifying disable */
            if (rb == 0U) {
                cli->smart_chg_active      = 0U;
                cli->smart_chg_applied_pct = 0U;
                cli->smart_chg_mode        = 0U;
                cli->smart_chg_clear_stage = 0U;
                cli->smart_chg_wanted      = -1;
                cli->smart_chg_tries       = 0U;
            } else if (cli->smart_chg_clear_stage == 1U) {
                /* Two-stage clean disable: mode-disable left rb!=0 -> follow up with 0x00 */
                cli->smart_chg_clear_stage = 2U;
                cli->smart_chg_tries       = 0U;
                cli->smart_chg_wanted      = 0;
            } else if (cli->smart_chg_tries < BM_SMART_CHG_MAX_TRIES) {
                cli->smart_chg_wanted = 0;
            } else {
                cli->smart_chg_faulted     = 1U;
                cli->smart_chg_active      = 0U;
                cli->smart_chg_wanted      = -1;
                cli->smart_chg_clear_stage = 0U;
                bm_log(cli, "[SMART_CHG] disable readback stuck non-zero -> giving up\r\n");
            }
        }
        return;
    }

    /* Steady-state check: if user enabled opt-in limit and ADSP reset 0x70 to 0 while online,
     * re-apply once (never clears 0x70 across unplug/replug -> zero oscillation). */
    if (cli->charge_limit_pct != 0U && !cli->smart_chg_faulted &&
        cli->smart_chg_wanted < 0 && cli->smart_chg_in_flight < 0 &&
        cli->work_snap.UsbOnline != 0U && cli->smart_chg_valid && cli->smart_chg_raw == 0U) {
        if (cli->smart_chg_mode == 0U) cli->smart_chg_mode = 1U;
        cli->smart_chg_active = 0U;
        cli->smart_chg_tries  = 0U;
        cli->smart_chg_wanted = 1;
    }
}

static void bm_refresh_finish(BM_CLIENT *cli, WINSHENG_BATTMGR_SNAPSHOT *out_snap,
                              uint64_t now_ms, int display_off, int *out_snap_updated) {
    WINSHENG_BATTMGR_SNAPSHOT *cur = &cli->work_snap;
    cli->refresh_active = 0;

    if (cli->ops.pen_sample) cli->ops.pen_sample(cli->pen_valid, cli->pen_raw);
    if ((cli->pen_valid & 0x18U) == 0x18U) {
        uint32_t h3 = cli->pen_raw[3];
        uint32_t h4 = cli->pen_raw[4];
        if (cli->pen_last_hall_valid &&
            (h3 != cli->pen_last_hall3 || h4 != cli->pen_last_hall4)) {
            cli->pen_settle_until_ms = now_ms + BM_PEN_SETTLE_WINDOW_MS;
            cli->pen_settle_next_ms  = now_ms + BM_PEN_SETTLE_INTERVAL_MS;
        }
        cli->pen_last_hall3      = h3;
        cli->pen_last_hall4      = h4;
        cli->pen_last_hall_valid = 1U;
    }
    cli->pen_hall_probe_step = 0U;
    cli->next_pen_hall_ms    = now_ms + BM_PEN_HALL_POLL_MS;

    if (cli->refresh_got_any) {
        if ((cli->refresh_fg_mask == 0x0FU) &&
            ((uint64_t)cli->refresh_fg1_fcc + (uint64_t)cli->refresh_fg2_fcc) > 0ULL) {
            cur->Fg1RmMah  = cli->refresh_fg1_rm;
            cur->Fg1FccMah = cli->refresh_fg1_fcc;
            cur->Fg2RmMah  = cli->refresh_fg2_rm;
            cur->Fg2FccMah = cli->refresh_fg2_fcc;
            cur->Percent   = bm_compute_dual_fg_percent(cli->refresh_fg1_rm, cli->refresh_fg1_fcc,
                                                        cli->refresh_fg2_rm, cli->refresh_fg2_fcc,
                                                        cli->refresh_cap_x100, 1);
            cur->ValidMask |= (WINSHENG_BM_VALID_SOC | WINSHENG_BM_VALID_FG12);
        } else if (cli->refresh_cap_ok) {
            cur->Percent = bm_compute_dual_fg_percent(0U, 0U, 0U, 0U, cli->refresh_cap_x100, 0);
            cur->ValidMask |= WINSHENG_BM_VALID_SOC;
        }
        if (!(cur->ValidMask & WINSHENG_BM_VALID_STATUS) && cur->Present == 0U) {
            cur->Present = 1U;
        }

        /* Apply UniXNU-sheng#174 AC dropout debounce when USB online was read */
        if (cur->ValidMask & WINSHENG_BM_VALID_USB) {
            cur->UsbOnline = bm_ac_debounce_step(cli, cur->UsbOnline, now_ms);
        }

        /* Apply UniXNU-sheng#147 non-PD wattage sanity (avoid stale 33W on 5V USB ports) */
        cur->PowerMaxW = bm_compute_adapter_watts(cur, cli->raw_power_max_w);

        /* Verify / maintain opt-in SM8550 smart_chg (0x70) bypass */
        bm_smart_chg_on_cycle_done(cli);
        if (cli->smart_chg_active && cur->UsbOnline != 0U &&
            cli->charge_limit_pct != 0U && cur->Percent >= cli->charge_limit_pct &&
            (!(cur->ValidMask & WINSHENG_BM_VALID_CURR) || cur->CurrentMa <= 150)) {
            cur->ChargeInhibited = 1U;
        } else {
            cur->ChargeInhibited = 0U;
        }

        /* Track USB online transitions when UCSI isn't driving attach_gen */
        if (cur->UsbOnline != cli->last_usb_online) {
            uint32_t prev = cli->last_usb_online;
            cli->last_usb_online = cur->UsbOnline;
            if (cur->UsbOnline == 0U && prev == 1U) {
                cli->attach_gen++;
                bm_cancel_adapter_auth(cli, "usb-offline");
            } else if (cur->UsbOnline == 1U && prev == 0U) {
                /* Physical replug always starts a new attach generation, even when
                 * UCSI is stuck reporting connected=1 or still initialising (#14). */
                cli->attach_gen++;
                bm_cancel_adapter_auth(cli, "usb-replug");
                /* If FG1 failed at boot, allow one clean retry upon charger attach */
                if (cli->fg_failed[0] && !cli->fg1_late_retry_done && cli->fg1_late_retry_at_ms > now_ms) {
                    cli->fg1_late_retry_at_ms = now_ms;
                }
            }
        }

        bm_evaluate_sdp_cdp_icl(cli, now_ms);

        cli->seq++;
        cur->Seq = cli->seq;
        cur->Magic = WINSHENG_BATTMGR_MAGIC;
        cur->Version = WINSHENG_BATTMGR_VERSION;
        cli->initial_snap_published = 1;
        if (out_snap) *out_snap = *cur;
        if (out_snap_updated) *out_snap_updated = 1;
    }

    uint64_t period = display_off ? BM_REFRESH_SCREENOFF_MS : BM_REFRESH_ACTIVE_MS;
    cli->next_refresh_ms = now_ms + period;
    if (cli->refresh_include_slow) {
        cli->next_slow_ms = now_ms + BM_SLOW_REFRESH_MS;
    }
    if (cli->refresh_include_diag) {
        cli->next_diag_ms = now_ms + ((cur->PdVerified != 0U || cur->UsbOnline == 0U)
                                      ? BM_DIAG_THROTTLE_MS
                                      : period);
    }
    cli->refresh_include_slow = 0;
    cli->refresh_include_diag = 0;
}

static void bm_refresh_advance_index(BM_CLIENT *cli) {
    while (cli->refresh_idx < BM_REFRESH_ITEM_COUNT) {
        uint8_t tier = kRefreshItems[cli->refresh_idx].tier;
        if (tier == BM_TIER_SLOW && !cli->refresh_include_slow) {
            cli->refresh_idx++;
            continue;
        }
        if (tier == BM_TIER_DIAG &&
            (!cli->refresh_include_diag || cli->auth_state >= AUTH_ST_CHECK_PD_VERIFIED)) {
            cli->refresh_idx++;
            continue;
        }
        break;
    }
}

/* ============================================================================
 * Non-Blocking Dual-FG + MiPPS 120W Auth State Machine (owner 32778)
 * ========================================================================== */
static void bm_auth_rand_bytes(BM_CLIENT *cli, uint8_t *out, size_t len, uint8_t salt) {
    if (cli->ops.rand_bytes) {
        cli->ops.rand_bytes(cli->ops.ctx, out, len);
    } else {
        for (size_t i = 0; i < len; i++) {
            out[i] = (uint8_t)(salt ^ (uint8_t)(i * 17U + cli->auth_attempt * 13U + cli->fg_attempt));
        }
    }
}

/* Back off and retry MiPPS auth later (5s -> 10s -> 20s -> 40s -> 60s cap).
 * Never marks auth_done_for_gen for a transient failure (#14). */
static void bm_auth_defer_retry(BM_CLIENT *cli, uint64_t now_ms, const char *reason) {
    uint64_t backoff;
    cli->auth_defer_count++;
    if (cli->auth_defer_count <= 1U)      backoff = 5000ULL;
    else if (cli->auth_defer_count == 2U) backoff = 10000ULL;
    else if (cli->auth_defer_count == 3U) backoff = 20000ULL;
    else if (cli->auth_defer_count == 4U) backoff = 40000ULL;
    else                                  backoff = 60000ULL;
    cli->auth_state       = AUTH_ST_IDLE;
    cli->auth_attempt     = 0U;
    cli->auth_sub_tries   = 0U;
    cli->auth_next_ms     = now_ms + backoff;
    cli->auth_deadline_ms = 0ULL;
    {
        char msg[160];
        bm_snprintf(msg, sizeof(msg) - 1U,
                    "[MIPPS] %s -> defer retry #%u in %ums\r\n",
                    reason ? reason : "retry",
                    (unsigned)cli->auth_defer_count, (unsigned)backoff);
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
    }
}

static void bm_auth_schedule_mipps_retry_or_giveup(BM_CLIENT *cli, uint64_t now_ms, const char *reason) {
    cli->auth_attempt++;
    if (cli->auth_attempt < 3U) {
        char msg[128];
        bm_snprintf(msg, sizeof(msg) - 1U,
                    "[MIPPS] %s -> retry %u/3 in 1000ms\r\n",
                    reason ? reason : "step failed", (unsigned)cli->auth_attempt);
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
        cli->auth_sub_tries = 0U;
        cli->auth_state     = AUTH_ST_CHECK_PDO2;
        cli->auth_next_ms   = now_ms + BM_MIPPS_RETRY_MS;
    } else {
        char msg[128];
        bm_snprintf(msg, sizeof(msg) - 1U,
                    "[MIPPS] %s -> backoff for attach gen=%u\r\n",
                    reason ? reason : "step failed", (unsigned)cli->auth_active_gen);
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
        bm_auth_defer_retry(cli, now_ms, reason);
    }
}

static void bm_auth_advance_fg_next(BM_CLIENT *cli, uint64_t now_ms) {
    if (cli->fg_slave == 0U && !cli->fg_verified[1] && !cli->fg_failed[1]) {
        cli->fg_slave     = 1U;
        cli->fg_attempt   = 0U;
        cli->auth_state   = AUTH_ST_FG_CHECK;
        /* Match UniXNU ShengChargeAuth.c gauge_done: 500 ms settle before starting FG2 */
        cli->auth_next_ms = now_ms + BM_FG_POST_SETTLE_MS;
    } else {
        if (cli->fg_failed[0] && !cli->fg_verified[0] && !cli->fg1_late_retry_done) {
            cli->fg1_late_retry_at_ms = now_ms + BM_FG_LATE_RETRY_DELAY_MS;
        }
        if (cli->fg_newly_verified) {
            cli->auth_state   = AUTH_ST_FG_POST_SETTLE;
            cli->auth_next_ms = now_ms + BM_FG_POST_SETTLE_MS;
        } else {
            cli->fg_auth_done = 1;
            cli->auth_state   = AUTH_ST_IDLE;
            char msg[96];
            bm_snprintf(msg, sizeof(msg) - 1U, "[MIPPS] dual-FG ready: fg1=%u fg2=%u\r\n",
                        (unsigned)cli->fg_verified[0], (unsigned)cli->fg_verified[1]);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
        }
    }
}

static void bm_auth_on_resp(BM_CLIENT *cli, int ok, uint32_t val,
                            const uint8_t *blob, uint32_t blob_len, uint64_t now_ms) {
    /* If cable detached or replugged mid-adapter-auth, discard cleanly */
    if (cli->auth_state >= AUTH_ST_CHECK_PD_VERIFIED &&
        cli->auth_active_gen != cli->attach_gen) {
        bm_cancel_adapter_auth(cli, "gen-changed");
        return;
    }

    switch (cli->auth_state) {
    /* ---- Stage 1: Dual Fuel Gauge HMAC-SHA256 ---- */
    case AUTH_ST_FG_CHECK:
        if (ok && val == 1U) {
            cli->fg_verified[cli->fg_slave] = 1U;
            bm_auth_advance_fg_next(cli, now_ms);
        } else {
            cli->fg_attempt = 1U;
            cli->auth_state = AUTH_ST_FG_SEND_CHALLENGE;
            cli->auth_next_ms = now_ms;
        }
        return;

    case AUTH_ST_FG_SEND_CHALLENGE:
        if (ok) {
            cli->auth_state   = AUTH_ST_FG_WAIT_SETTLE;
            cli->auth_next_ms = now_ms + BM_FG_SETTLE_MS;
        } else if (cli->fg_attempt < 10U) {
            cli->fg_attempt++;
            cli->auth_next_ms = now_ms + BM_FG_RETRY_MS;
        } else {
            cli->fg_failed[cli->fg_slave] = 1U;
            bm_auth_advance_fg_next(cli, now_ms);
        }
        return;

    case AUTH_ST_FG_READ_DIGEST: {
        int match = 0;
        uint8_t exp0[32], exp1[32];
        memset(exp0, 0, sizeof(exp0));
        memset(exp1, 0, sizeof(exp1));
        if (ok && blob && blob_len >= 32U) {
            bm_hmac_sha256(kFgKeys[0], 32U, cli->fg_challenge, 32U, exp0);
            bm_hmac_sha256(kFgKeys[1], 32U, cli->fg_challenge, 32U, exp1);
            match = (memcmp(blob, exp0, 32U) == 0) || (memcmp(blob, exp1, 32U) == 0);
        }
        if (match) {
            cli->fg_verified[cli->fg_slave] = 1U;
            cli->fg_failed[cli->fg_slave]   = 0U;
            cli->auth_state   = AUTH_ST_FG_MARK;
            cli->auth_next_ms = now_ms;
        } else {
            /* NEVER write XM_BATT_AUTHENTIC=0 on mismatch (matches UniXNU ShengChargeAuth.c);
             * log diagnostic detail on attempt 1 and final attempt, then retry directly. */
            if (cli->fg_attempt == 1U || cli->fg_attempt >= 10U) {
                uint32_t got0 = (blob && blob_len >= 4U) ? bm_rd_be32(blob) : 0U;
                uint32_t e0   = bm_rd_be32(exp0);
                uint32_t e1   = bm_rd_be32(exp1);
                char msg[160];
                bm_snprintf(msg, sizeof(msg) - 1U,
                            "[MIPPS] FG%u digest mismatch try=%u/10 ok=%d len=%u got=%08x exp0=%08x exp1=%08x\r\n",
                            (unsigned)(cli->fg_slave + 1U), (unsigned)cli->fg_attempt,
                            ok, (unsigned)blob_len, (unsigned)got0, (unsigned)e0, (unsigned)e1);
                msg[sizeof(msg) - 1U] = 0;
                bm_log(cli, msg);
            }
            if (cli->fg_attempt < 10U) {
                cli->fg_attempt++;
                cli->auth_state   = AUTH_ST_FG_SEND_CHALLENGE;
                cli->auth_next_ms = now_ms + BM_FG_RETRY_MS;
            } else {
                char msg[96];
                bm_snprintf(msg, sizeof(msg) - 1U, "[MIPPS] FG%u digest FAILED after 10 attempts\r\n",
                            (unsigned)(cli->fg_slave + 1U));
                msg[sizeof(msg) - 1U] = 0;
                bm_log(cli, msg);
                cli->fg_failed[cli->fg_slave] = 1U;
                bm_auth_advance_fg_next(cli, now_ms);
            }
        }
        return;
    }

    case AUTH_ST_FG_MARK:
        if (ok && cli->fg_verified[cli->fg_slave]) {
            cli->fg_newly_verified = 1;
            char msg[96];
            bm_snprintf(msg, sizeof(msg) - 1U, "[MIPPS] FG%u digest verified OK (attempt %u)\r\n",
                        (unsigned)(cli->fg_slave + 1U), (unsigned)cli->fg_attempt);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
            bm_auth_advance_fg_next(cli, now_ms);
        } else if (cli->fg_attempt < 10U) {
            cli->fg_attempt++;
            cli->auth_state   = AUTH_ST_FG_SEND_CHALLENGE;
            cli->auth_next_ms = now_ms + BM_FG_RETRY_MS;
        } else {
            cli->fg_failed[cli->fg_slave] = 1U;
            bm_auth_advance_fg_next(cli, now_ms);
        }
        return;

    /* ---- Stage 2: Xiaomi MiPPS 120W Adapter Auth ---- */
    case AUTH_ST_CHECK_PD_VERIFIED:
        if (ok && val == 1U) {
            cli->work_snap.PdVerified = 1U;
            cli->auth_state = AUTH_ST_CHECK_FASTCHG;
        } else {
            cli->auth_sub_tries = 0U;
            cli->auth_state = AUTH_ST_CHECK_PDO2;
        }
        cli->auth_next_ms = now_ms;
        return;

    case AUTH_ST_CHECK_FASTCHG:
        if (ok && val == 1U) {
            cli->work_snap.FastchgMode = 1U;
            cli->auth_done_for_gen = cli->auth_active_gen;
            cli->auth_defer_count  = 0U;
            cli->auth_state = AUTH_ST_IDLE;
            cli->next_diag_ms = now_ms + BM_DIAG_THROTTLE_MS;
            bm_log(cli, "[MIPPS] already verified & fastchg active\r\n");
        } else {
            cli->auth_sub_tries = 0U;
            cli->auth_state = AUTH_ST_CHECK_PDO2;
            cli->auth_next_ms = now_ms;
        }
        return;

    case AUTH_ST_CHECK_PDO2:
        if (ok && val != 0U) {
            cli->last_mipps_pdo2 = val;
            cli->work_snap.Pdo2  = val;
            cli->auth_sub_tries  = 0U;
            cli->auth_deadline_ms = now_ms + BM_HOST_ROLE_TIMEOUT_MS;
            cli->auth_state      = AUTH_ST_REQ_HOST_ROLE;
            cli->auth_next_ms    = now_ms;
            char msg[96];
            bm_snprintf(msg, sizeof(msg) - 1U, "[MIPPS] PDO2=0x%08x -> checking USB data role\r\n",
                        (unsigned)val);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
        } else {
            cli->auth_sub_tries++;
            if (cli->auth_sub_tries < 5U) {
                cli->auth_next_ms = now_ms + BM_PDO2_SVID_RETRY_MS;
            } else {
                bm_log(cli, "[MIPPS] PDO2=0 after 5 tries -> defer retry\r\n");
                bm_auth_defer_retry(cli, now_ms, "PDO2=0 after 5 tries");
            }
        }
        return;

    case AUTH_ST_CHECK_SVID:
        if (ok && val == XM_MIPPS_SVID) {
            cli->last_mipps_svid       = val;
            cli->work_snap.AdapterSvid = val;
            if (cli->fixed_seed_index >= 0 && cli->fixed_seed_index < 10) {
                cli->mipps_seed_idx = (uint32_t)cli->fixed_seed_index;
            } else {
                uint8_t rb = 0U;
                bm_auth_rand_bytes(cli, &rb, 1U, 0x3CU);
                cli->mipps_seed_idx = (uint32_t)(rb % 10U);
            }
            cli->auth_state   = AUTH_ST_VDM_SEND_1;
            cli->auth_next_ms = now_ms;
            char msg[96];
            bm_snprintf(msg, sizeof(msg) - 1U, "[MIPPS] SVID=0x%04x OK -> starting VDM (seed=%u)\r\n",
                        (unsigned)val, (unsigned)cli->mipps_seed_idx);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
        } else if (ok && val != 0U) {
            cli->last_mipps_svid       = val;
            cli->work_snap.AdapterSvid = val;
            char msg[112];
            bm_snprintf(msg, sizeof(msg) - 1U, "[MIPPS] non-Xiaomi SVID=0x%04x -> skipping VDM\r\n",
                        (unsigned)val);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
            cli->auth_done_for_gen = cli->auth_active_gen;
            cli->auth_defer_count  = 0U;
            cli->auth_state        = AUTH_ST_IDLE;
        } else {
            cli->auth_sub_tries++;
            if (cli->auth_sub_tries < 5U) {
                cli->auth_next_ms = now_ms + BM_PDO2_SVID_RETRY_MS;
            } else {
                bm_log(cli, "[MIPPS] SVID=0 after 5 tries -> defer retry\r\n");
                bm_auth_defer_retry(cli, now_ms, "SVID=0 after 5 tries");
            }
        }
        return;

    case AUTH_ST_VDM_SEND_1:
        if (!ok) { bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM1 write err"); return; }
        cli->auth_deadline_ms = now_ms + BM_VDM_STATE_TIMEOUT_MS;
        cli->auth_state       = AUTH_ST_VDM_WAIT_1;
        cli->auth_next_ms     = now_ms;
        return;
    case AUTH_ST_VDM_WAIT_1:
        if (ok && val == 1U) {
            cli->auth_state   = AUTH_ST_VDM_SEND_2;
            cli->auth_next_ms = now_ms + 5ULL;
        } else if (now_ms >= cli->auth_deadline_ms) {
            bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM1 state timeout");
        } else {
            cli->auth_next_ms = now_ms + BM_VDM_POLL_INTERVAL_MS;
        }
        return;

    case AUTH_ST_VDM_SEND_2:
        if (!ok) { bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM2 write err"); return; }
        cli->auth_deadline_ms = now_ms + BM_VDM_STATE_TIMEOUT_MS;
        cli->auth_state       = AUTH_ST_VDM_WAIT_2;
        cli->auth_next_ms     = now_ms;
        return;
    case AUTH_ST_VDM_WAIT_2:
        if (ok && val == 2U) {
            cli->auth_state   = AUTH_ST_VDM_SEND_3;
            cli->auth_next_ms = now_ms + 5ULL;
        } else if (now_ms >= cli->auth_deadline_ms) {
            bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM2 state timeout");
        } else {
            cli->auth_next_ms = now_ms + BM_VDM_POLL_INTERVAL_MS;
        }
        return;

    case AUTH_ST_VDM_SEND_3:
        if (!ok) { bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM3 write err"); return; }
        cli->auth_deadline_ms = now_ms + BM_VDM_STATE_TIMEOUT_MS;
        cli->auth_state       = AUTH_ST_VDM_WAIT_3;
        cli->auth_next_ms     = now_ms;
        return;
    case AUTH_ST_VDM_WAIT_3:
        if (ok && val == 3U) {
            cli->auth_state   = AUTH_ST_VDM_SEND_4;
            cli->auth_next_ms = now_ms + 5ULL;
        } else if (now_ms >= cli->auth_deadline_ms) {
            bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM3 state timeout");
        } else {
            cli->auth_next_ms = now_ms + BM_VDM_POLL_INTERVAL_MS;
        }
        return;

    case AUTH_ST_VDM_SEND_4:
        if (!ok) { bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM4 seed err"); return; }
        cli->auth_deadline_ms = now_ms + BM_VDM_STATE_TIMEOUT_MS;
        cli->auth_state       = AUTH_ST_VDM_WAIT_4;
        cli->auth_next_ms     = now_ms;
        return;
    case AUTH_ST_VDM_WAIT_4:
        if (ok && val == 4U) {
            cli->auth_state   = AUTH_ST_VDM_SEND_5;
            cli->auth_next_ms = now_ms + 500ULL;
        } else if (now_ms >= cli->auth_deadline_ms) {
            bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM4 state timeout");
        } else {
            cli->auth_next_ms = now_ms + BM_VDM_POLL_INTERVAL_MS;
        }
        return;

    case AUTH_ST_VDM_SEND_5:
        if (!ok) { bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM5 auth err"); return; }
        cli->auth_deadline_ms = now_ms + BM_VDM_STATE_TIMEOUT_MS;
        cli->auth_state       = AUTH_ST_VDM_WAIT_5;
        cli->auth_next_ms     = now_ms;
        return;
    case AUTH_ST_VDM_WAIT_5:
        if (ok && val == 5U) {
            cli->auth_state   = AUTH_ST_VDM_READ_AUTH;
            cli->auth_next_ms = now_ms + 500ULL;
        } else if (now_ms >= cli->auth_deadline_ms) {
            bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM5 state timeout");
        } else {
            cli->auth_next_ms = now_ms + BM_VDM_POLL_INTERVAL_MS;
        }
        return;

    case AUTH_ST_VDM_READ_AUTH:
        if (!ok || !blob || blob_len < 16U) {
            bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "VDM5 digest read err");
            return;
        }
        bm_vdm_unpack_wire_to_be16(blob, cli->mipps_charger_auth);
        cli->auth_sub_tries   = 0U;
        cli->mipps_adapter_id = 0U;
        cli->auth_state       = AUTH_ST_READ_ADAPTER_ID;
        cli->auth_next_ms     = now_ms;
        return;

    case AUTH_ST_READ_ADAPTER_ID:
        if (ok && val != 0U) {
            cli->mipps_adapter_id    = val;
            cli->work_snap.AdapterId = val;
            uint8_t hmac_in[20];
            memcpy(hmac_in, cli->mipps_challenge, 16U);
            bm_wr_be32(hmac_in + 16, val);
            bm_hmac_sha256(kMippsKeys[cli->mipps_seed_idx], 32U,
                           hmac_in, sizeof(hmac_in), cli->mipps_digest);
            cli->mipps_pd_auth = (memcmp(cli->mipps_charger_auth, cli->mipps_digest, 16U) == 0) ? 1 : 0;
            cli->mipps_rev_ok  = 0;
            cli->auth_state    = AUTH_ST_VDM_SEND_VERIFIED;
            cli->auth_next_ms  = now_ms;
        } else {
            cli->auth_sub_tries++;
            if (cli->auth_sub_tries < 15U) {
                cli->auth_next_ms = now_ms + BM_ADAPTER_ID_RETRY_MS;
            } else {
                bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "adapter_id=0");
            }
        }
        return;

    case AUTH_ST_VDM_SEND_VERIFIED:
        if (cli->mipps_pd_auth) {
            cli->auth_state   = AUTH_ST_VDM_SEND_REVERSE;
            cli->auth_next_ms = now_ms + 100ULL;
        } else {
            cli->auth_state   = AUTH_ST_VDM_SEND_REMOVE_COMP;
            cli->auth_next_ms = now_ms + 100ULL;
        }
        return;

    case AUTH_ST_VDM_SEND_REVERSE:
        if (ok) {
            cli->auth_deadline_ms = now_ms + BM_VDM_STATE_TIMEOUT_MS;
            cli->auth_state       = AUTH_ST_VDM_WAIT_REVERSE;
            cli->auth_next_ms     = now_ms;
        } else {
            /* Reverse auth is explicitly non-fatal */
            bm_log(cli, "[MIPPS] reverse auth write err (non-fatal)\r\n");
            cli->auth_state   = AUTH_ST_VDM_SEND_REMOVE_COMP;
            cli->auth_next_ms = now_ms + 100ULL;
        }
        return;

    case AUTH_ST_VDM_WAIT_REVERSE:
        if (ok && val == 8U) {
            cli->mipps_rev_ok = 1;
            cli->auth_state   = AUTH_ST_VDM_SEND_REMOVE_COMP;
            cli->auth_next_ms = now_ms;
        } else if (now_ms >= cli->auth_deadline_ms) {
            bm_log(cli, "[MIPPS] reverse auth wait timeout (non-fatal)\r\n");
            cli->auth_state   = AUTH_ST_VDM_SEND_REMOVE_COMP;
            cli->auth_next_ms = now_ms;
        } else {
            cli->auth_next_ms = now_ms + BM_VDM_POLL_INTERVAL_MS;
        }
        return;

    case AUTH_ST_VDM_SEND_REMOVE_COMP:
        cli->auth_state   = AUTH_ST_SET_PD_VERIFIED;
        cli->auth_next_ms = now_ms + 100ULL;
        return;

    case AUTH_ST_SET_PD_VERIFIED: {
        char msg[160];
        bm_snprintf(msg, sizeof(msg) - 1U,
                    "[MIPPS] done seed=%u aid=%08x pd_auth=%d rev=%d pdo2=%08x svid=%04x\r\n",
                    (unsigned)cli->mipps_seed_idx, (unsigned)cli->mipps_adapter_id,
                    cli->mipps_pd_auth, cli->mipps_rev_ok,
                    (unsigned)cli->last_mipps_pdo2, (unsigned)cli->last_mipps_svid);
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
        if (cli->mipps_pd_auth) {
            cli->work_snap.PdVerified = 1U;
            cli->auth_done_for_gen    = cli->auth_active_gen;
            cli->auth_defer_count     = 0U;
            cli->auth_state           = AUTH_ST_IDLE;
            cli->next_diag_ms         = now_ms + BM_DIAG_THROTTLE_MS;
            cli->refresh_requested    = 1;
        } else {
            bm_auth_schedule_mipps_retry_or_giveup(cli, now_ms, "HMAC mismatch");
        }
        return;
    }

    default:
        cli->auth_state = AUTH_ST_IDLE;
        return;
    }
}

static int bm_auth_should_start_mipps(const BM_CLIENT *cli, uint64_t now_ms) {
    if (!cli->fg_auth_done) return 0;
    /* Physical charging online is a hard gate (#14): never start MiPPS while
     * the USB charger is unplugged, even if UCSI still reports connected=1. */
    if (cli->work_snap.UsbOnline == 0U) return 0;
    /* Wait for UCSI init to finish (unless UCSI failed/disabled) so SET_UOR(DFP) is always available */
    if (!cli->ucsi_ready && cli->ucsi_step != UCSI_STEP_IDLE && cli->ucsi_step != UCSI_STEP_FAILED) {
        return 0;
    }
    if (cli->attach_gen == 0U || cli->auth_done_for_gen == cli->attach_gen) return 0;
    if (now_ms < cli->auth_next_ms) return 0;

    /* UCSI connected state is advisory for role selection only; the physical
     * UsbOnline snapshot decides whether a partner is really attached. */
    int connected = (cli->work_snap.UsbOnline != 0U);
    if (!connected) return 0;

    int pd_sink = (cli->ucsi_ready && cli->ucsi_connected &&
                   cli->ucsi_power_op_mode == UCSI_PWR_OPMODE_PD &&
                   cli->ucsi_power_dir == 0U);
    int xm_pd   = (cli->work_snap.UsbOnline &&
                   cli->work_snap.RealType >= WINSHENG_USB_TYPE_PD &&
                   cli->work_snap.RealType <= WINSHENG_USB_TYPE_PD_PPS);
    return (pd_sink || xm_pd) ? 1 : 0;
}

/* Advances non-blocking auth timers and optionally emits ONE BATTMGR request.
 * Returns 1 if it emitted a BATTMGR request (so scheduler yields), else 0. */
static int bm_auth_tick(BM_CLIENT *cli, uint64_t now_ms, uint32_t *wait_ms) {
    if (cli->auth_state == AUTH_ST_IDLE) {
        if (!cli->fg_auth_done) {
            if (now_ms < cli->fg_start_at_ms) {
                *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->fg_start_at_ms);
                return 0;
            }
            cli->fg_slave          = 0U;
            cli->fg_attempt        = 0U;
            cli->fg_newly_verified = 0;
            cli->auth_state        = AUTH_ST_FG_CHECK;
            cli->auth_next_ms      = now_ms;
        } else if (cli->fg_failed[0] && !cli->fg_verified[0] &&
                   !cli->fg1_late_retry_done && cli->fg1_late_retry_at_ms != 0ULL &&
                   now_ms >= cli->fg1_late_retry_at_ms) {
            cli->fg1_late_retry_done = 1;
            cli->fg_failed[0]        = 0U;
            cli->fg_slave            = 0U;
            cli->fg_attempt          = 0U;
            cli->fg_newly_verified   = 0;
            cli->fg_auth_done        = 0;
            cli->auth_state          = AUTH_ST_FG_CHECK;
            cli->auth_next_ms        = now_ms;
            bm_log(cli, "[MIPPS] scheduling one late FG1 digest retry\r\n");
        } else if (bm_auth_should_start_mipps(cli, now_ms)) {
            cli->auth_active_gen = cli->attach_gen;
            cli->auth_attempt    = 0U;
            cli->auth_sub_tries  = 0U;
            cli->auth_state      = AUTH_ST_CHECK_PD_VERIFIED;
            cli->auth_next_ms    = now_ms;
        } else {
            if (cli->fg_failed[0] && !cli->fg_verified[0] &&
                !cli->fg1_late_retry_done && cli->fg1_late_retry_at_ms > now_ms) {
                *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->fg1_late_retry_at_ms);
            }
            if (cli->attach_gen != 0U && cli->auth_done_for_gen != cli->attach_gen &&
                cli->auth_next_ms > now_ms) {
                *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->auth_next_ms);
            }
            return 0;
        }
    }

    /* Check detach / replug during adapter auth */
    if (cli->auth_state >= AUTH_ST_CHECK_PD_VERIFIED &&
        cli->auth_active_gen != cli->attach_gen) {
        bm_cancel_adapter_auth(cli, "gen-changed");
        return 0;
    }

    /* Non-blocking pure-timer states (zero BATTMGR wire traffic) */
    if (cli->auth_state == AUTH_ST_FG_WAIT_SETTLE) {
        if (now_ms >= cli->auth_next_ms) {
            cli->auth_state = AUTH_ST_FG_READ_DIGEST;
        } else {
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->auth_next_ms);
            return 0;
        }
    }

    if (cli->auth_state == AUTH_ST_FG_POST_SETTLE) {
        if (now_ms >= cli->auth_next_ms) {
            cli->fg_auth_done = 1;
            cli->auth_state   = AUTH_ST_IDLE;
            char msg[96];
            bm_snprintf(msg, sizeof(msg) - 1U, "[MIPPS] dual-FG auth complete: fg1=%u fg2=%u\r\n",
                        (unsigned)cli->fg_verified[0], (unsigned)cli->fg_verified[1]);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
            cli->refresh_requested = 1;
        } else {
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->auth_next_ms);
        }
        return 0;
    }

    if (cli->auth_state == AUTH_ST_REQ_HOST_ROLE) {
        if (cli->ucsi_ready && cli->ucsi_connected &&
            cli->ucsi_power_op_mode == UCSI_PWR_OPMODE_PD &&
            cli->ucsi_partner_type == UCSI_PARTNER_DFP) {
            cli->ucsi_data_host_requested = 1;
            if (cli->ucsi_data_host_error || now_ms >= cli->auth_deadline_ms) {
                bm_log(cli, "[MIPPS] Host role wait ended (err/timeout) -> probing SVID\r\n");
                cli->auth_sub_tries = 0U;
                cli->auth_state     = AUTH_ST_CHECK_SVID;
                cli->auth_next_ms   = now_ms;
            } else {
                *wait_ms = bm_min_wait(*wait_ms, now_ms, now_ms + 50ULL);
                return 0;
            }
        } else if (cli->ucsi_ready && cli->ucsi_connected &&
                   cli->ucsi_partner_type == UCSI_PARTNER_UFP) {
            uint64_t ready_at = cli->ucsi_host_role_ready_ms + BM_HOST_ROLE_SETTLE_MS;
            cli->auth_state   = AUTH_ST_WAIT_HOST_SETTLE;
            cli->auth_next_ms = (ready_at > now_ms) ? ready_at : now_ms;
        } else {
            cli->auth_sub_tries = 0U;
            cli->auth_state     = AUTH_ST_CHECK_SVID;
            cli->auth_next_ms   = now_ms;
        }
    }

    if (cli->auth_state == AUTH_ST_WAIT_HOST_SETTLE) {
        if (now_ms >= cli->auth_next_ms) {
            cli->auth_sub_tries = 0U;
            cli->auth_state     = AUTH_ST_CHECK_SVID;
            cli->auth_next_ms   = now_ms;
        } else {
            *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->auth_next_ms);
            return 0;
        }
    }

    if (now_ms < cli->auth_next_ms) {
        *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->auth_next_ms);
        return 0;
    }

    /* Emit the single BATTMGR request for the active auth state */
    int rc = -1;
    switch (cli->auth_state) {
    case AUTH_ST_FG_CHECK:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET,
                              cli->fg_slave ? XM_BATT_SLAVE_AUTHENTIC : XM_BATT_AUTHENTIC,
                              0U, now_ms);
        break;
    case AUTH_ST_FG_SEND_CHALLENGE:
        bm_auth_rand_bytes(cli, cli->fg_challenge, 32U, (uint8_t)(0xA5U ^ cli->fg_slave));
        rc = bm_send_xm_digest_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET,
                                   cli->fg_slave, cli->fg_challenge, now_ms);
        break;
    case AUTH_ST_FG_READ_DIGEST:
        rc = bm_send_xm_digest_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET,
                                   cli->fg_slave, NULL, now_ms);
        break;
    case AUTH_ST_FG_MARK:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET,
                              cli->fg_slave ? XM_BATT_SLAVE_AUTHENTIC : XM_BATT_AUTHENTIC,
                              cli->fg_verified[cli->fg_slave] ? 1U : 0U, now_ms);
        break;
    case AUTH_ST_CHECK_PD_VERIFIED:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET, XM_BATT_PD_VERIFED, 0U, now_ms);
        break;
    case AUTH_ST_CHECK_FASTCHG:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET, XM_BATT_FASTCHGMODE, 0U, now_ms);
        break;
    case AUTH_ST_CHECK_PDO2:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET, XM_BATT_PDO2, 0U, now_ms);
        break;
    case AUTH_ST_CHECK_SVID:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET, XM_BATT_ADAPTER_SVID, 0U, now_ms);
        break;
    case AUTH_ST_VDM_SEND_1:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET, XM_BATT_VDM_CMD_CHARGER_VERSION, 0U, now_ms);
        break;
    case AUTH_ST_VDM_SEND_2:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET, XM_BATT_VDM_CMD_CHARGER_VOLTAGE, 0U, now_ms);
        break;
    case AUTH_ST_VDM_SEND_3:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET, XM_BATT_VDM_CMD_CHARGER_TEMP, 0U, now_ms);
        break;
    case AUTH_ST_VDM_SEND_4:
        rc = bm_send_xm_vdm_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET,
                                XM_BATT_VDM_CMD_SESSION_SEED, kMippsSeeds[cli->mipps_seed_idx], now_ms);
        break;
    case AUTH_ST_VDM_SEND_5:
        bm_auth_rand_bytes(cli, cli->mipps_challenge, 16U, 0x5AU);
        rc = bm_send_xm_vdm_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET,
                                XM_BATT_VDM_CMD_AUTHENTICATION, cli->mipps_challenge, now_ms);
        break;
    case AUTH_ST_VDM_WAIT_1:
    case AUTH_ST_VDM_WAIT_2:
    case AUTH_ST_VDM_WAIT_3:
    case AUTH_ST_VDM_WAIT_4:
    case AUTH_ST_VDM_WAIT_5:
    case AUTH_ST_VDM_WAIT_REVERSE:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET, XM_BATT_UVDM_STATE, 0U, now_ms);
        break;
    case AUTH_ST_VDM_READ_AUTH:
        rc = bm_send_xm_vdm_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET,
                                XM_BATT_VDM_CMD_AUTHENTICATION, NULL, now_ms);
        break;
    case AUTH_ST_READ_ADAPTER_ID:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_GET, XM_BATT_ADAPTER_ID, 0U, now_ms);
        break;
    case AUTH_ST_VDM_SEND_VERIFIED:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET,
                              XM_BATT_VDM_CMD_VERIFIED, cli->mipps_pd_auth ? 1U : 0U, now_ms);
        break;
    case AUTH_ST_VDM_SEND_REVERSE:
        rc = bm_send_xm_vdm_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET,
                                XM_BATT_VDM_CMD_REVERSE_AUTHEN, cli->mipps_digest + 16, now_ms);
        break;
    case AUTH_ST_VDM_SEND_REMOVE_COMP:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET,
                              XM_BATT_VDM_CMD_REMOVE_COMP, cli->mipps_pd_auth ? 1U : 0U, now_ms);
        break;
    case AUTH_ST_SET_PD_VERIFIED:
        rc = bm_send_prop_req(cli, BM_TASK_AUTH, BATTMGR_XM_PROPERTY_SET,
                              XM_BATT_PD_VERIFED, cli->mipps_pd_auth ? 1U : 0U, now_ms);
        break;
    default:
        return 0;
    }

    if (rc == 0) {
        *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->bm_inflight_deadline_ms);
        return 1;
    }
    /* Transport send failed: retry next tick */
    cli->auth_next_ms = now_ms + 200ULL;
    *wait_ms = bm_min_wait(*wait_ms, now_ms, cli->auth_next_ms);
    return 0;
}

/* ============================================================================
 * Packet Demux (Inbound PMIC GLink Packets -> Non-Blocking Sub-Engines)
 * ========================================================================== */
static void bm_complete_battmgr_req(BM_CLIENT *cli, int ok, uint32_t val,
                                    const uint8_t *blob, uint32_t blob_len, uint64_t now_ms) {
    BM_REQ_OWNER_TASK task = cli->bm_inflight_task;
    uint32_t opcode        = cli->bm_inflight_opcode;
    uint32_t prop          = cli->bm_inflight_prop;
    cli->bm_inflight       = 0;
    cli->bm_inflight_task  = BM_TASK_NONE;

    if (!ok) {
        cli->bm_err_count++;
    }

    switch (task) {
    case BM_TASK_ENABLE_NOTIF:
        cli->notif_enabled = 1;
        break;

    case BM_TASK_KEYBOARD_PLUGIN: {
        char msg[128];
        if (ok) {
            cli->kbd_pending   = 0;
            cli->kbd_last_sent = cli->kbd_attached;
            cli->kbd_retries   = 0U;
            cli->kbd_ack_count++;
            cli->refresh_requested = 1;
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[BATTMGR] XM_BATT_KEYBOARD_PLUGIN(%d) OK (SC8581 WPCGATE=%d OVPGATE=1 manual=%d)\r\n",
                        cli->kbd_attached, cli->kbd_attached ? 0 : 1, cli->kbd_attached ? 1 : 0);
        } else {
            cli->kbd_retries++;
            if (cli->kbd_retries >= 4U) {
                cli->kbd_pending = 0;
            }
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[BATTMGR] XM_BATT_KEYBOARD_PLUGIN(%d) ERR (try %u/4)\r\n",
                        cli->kbd_attached, (unsigned)cli->kbd_retries);
        }
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
        break;
    }

    case BM_TASK_OVP_RECOVER: {
        char msg[112];
        if (cli->ovp_recover_stage == 1U) {
            cli->ovp_recover_stage  = 2U;
            cli->ovp_recover_due_ms = now_ms + 120ULL;
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[BATTMGR] SC8581 OVP recover step 1 (DAM_OVPGATE=1 close) ok=%d\r\n", ok);
        } else {
            cli->ovp_recover_stage  = 0U;
            cli->ovp_recover_due_ms = 0ULL;
            cli->refresh_requested  = 1;
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[BATTMGR] SC8581 OVP recover step 2 (DAM_OVPGATE=0 open) ok=%d\r\n", ok);
        }
        msg[sizeof(msg) - 1U] = 0;
        bm_log(cli, msg);
        break;
    }

    case BM_TASK_SMART_CHG: {
        int8_t was = cli->smart_chg_in_flight;
        uint32_t sent_val = cli->smart_chg_in_flight_val;
        cli->smart_chg_in_flight     = -1;
        cli->smart_chg_in_flight_val = 0U;
        if (ok) {
            uint32_t cur_wanted_val = (cli->smart_chg_wanted >= 0)
                                    ? bm_smart_chg_encode_write(cli, cli->smart_chg_wanted)
                                    : sent_val;
            if (cli->smart_chg_wanted == was && cur_wanted_val == sent_val) {
                /* No newer threshold superseded this write while in flight */
                cli->smart_chg_wanted = -1;
                cli->smart_chg_verify_pending = (cli->refresh_active && cli->smart_chg_seen_in_cycle) ? 2U : 1U;
                cli->refresh_requested = 1;
            }
            /* Otherwise leave smart_chg_wanted queued so the newer value is sent immediately! */
        } else {
            if (cli->smart_chg_tries >= BM_SMART_CHG_MAX_TRIES) {
                cli->smart_chg_faulted = 1U;
                if (was == 1 && (cli->smart_chg_active || cli->smart_chg_applied_pct != 0U || cli->smart_chg_raw != 0U)) {
                    cli->smart_chg_wanted      = 0;
                    cli->smart_chg_clear_stage = 1U;
                    cli->smart_chg_tries       = 0U;
                } else {
                    cli->smart_chg_active      = 0U;
                    cli->smart_chg_wanted      = -1;
                    cli->smart_chg_clear_stage = 0U;
                }
                bm_log(cli, "[SMART_CHG] write failed after 3 tries -> faulted\r\n");
            }
        }
        break;
    }

    case BM_TASK_CHARGE_BYPASS: {
        int8_t sent = cli->charge_bypass_in_flight;
        cli->charge_bypass_in_flight = -1;
        if (ok) {
            if (sent == 0) cli->charge_bypass_needs_clear = 0;
            if (cli->charge_bypass_wanted == sent) cli->charge_bypass_wanted = -1;
            cli->refresh_requested = 1;
            bm_log(cli, "[BYPASS] ADSP acknowledged charging_suspend_battery\r\n");
        } else if (cli->charge_bypass_tries >= BM_SMART_CHG_MAX_TRIES) {
            cli->charge_bypass_wanted = (sent == 1) ? 0 : -1;
            cli->charge_bypass_tries = 0;
            bm_log(cli, "[BYPASS] charging_suspend_battery unconfirmed\r\n");
        }
        break;
    }

    case BM_TASK_SDP_CDP_ICL:
        cli->icl_attempts++;
        cli->icl_pending_ua = 0U;
        if (ok) {
            char msg[112];
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[BATTMGR] host port type=%u ICL applied (%u mA, try %u/%u)\r\n",
                        (unsigned)cli->icl_pending_port_type,
                        (unsigned)((cli->icl_pending_port_type == WINSHENG_USB_TYPE_CDP ? BM_CDP_LIMIT_UA : BM_SDP_LIMIT_UA) / 1000U),
                        (unsigned)cli->icl_attempts, (unsigned)BM_ICL_MAX_ATTEMPTS);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
        } else {
            cli->icl_retry_after_ms = now_ms + 1000ULL;
        }
        break;

    case BM_TASK_AUTH:
        bm_auth_on_resp(cli, ok, val, blob, blob_len, now_ms);
        break;

    case BM_TASK_REFRESH:
        if (ok) {
            bm_refresh_apply_prop(cli, opcode, prop, val);
        }
        cli->refresh_idx++;
        break;

    case BM_TASK_PEN_HALL:
        if (!ok) {
            cli->pen_hall_probe_step = 0U;
            cli->next_pen_hall_ms    = now_ms + BM_PEN_HALL_POLL_MS;
        } else if (cli->pen_hall_probe_step == 0U) {
            cli->pen_hall_probe_h3   = val;
            cli->pen_hall_probe_step = 1U;
        } else {
            uint32_t h3 = cli->pen_hall_probe_h3;
            uint32_t h4 = val;
            cli->pen_hall_probe_step = 0U;
            cli->next_pen_hall_ms    = now_ms + BM_PEN_HALL_POLL_MS;
            if (!cli->pen_last_hall_valid ||
                h3 != cli->pen_last_hall3 || h4 != cli->pen_last_hall4) {
                cli->refresh_requested = 1;
            }
        }
        break;

    default:
        break;
    }
}

void bm_reactor_on_packet(BM_CLIENT *cli, const uint8_t *pkt, uint32_t len, uint64_t now_ms) {
    if (!cli || !pkt || len < 12U) return;

    uint32_t owner  = bm_rd_le32(pkt + 0);
    uint32_t type   = bm_rd_le32(pkt + 4);
    uint32_t opcode = bm_rd_le32(pkt + 8);

    /* ---- Owner 32779: UCSI ---- */
    if (owner == PMIC_GLINK_OWNER_USBC) {
        if (opcode == UC_UCSI_USBC_NOTIFY_IND) {
            uint32_t notif = (len >= 16U) ? bm_rd_le32(pkt + 12) : 0U;
            uint32_t rcv   = (len >= 20U) ? bm_rd_le32(pkt + 16) : 0U;
            cli->ucsi_ind_pending = 1;
            cli->ucsi_ind_count++;
            char msg[112];
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[UCSI-IND] notif=0x%08x recv=%u len=%u\r\n",
                        (unsigned)notif, (unsigned)rcv, (unsigned)len);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
            return;
        }
        if (opcode == UC_UCSI_READ_BUF_REQ && cli->ucsi_inflight_op == (int)UC_UCSI_READ_BUF_REQ) {
            cli->ucsi_inflight_op = 0;
            bm_ucsi_on_read_resp(cli, pkt, len, now_ms);
            return;
        }
        if (opcode == UC_UCSI_WRITE_BUF_REQ && cli->ucsi_inflight_op == (int)UC_UCSI_WRITE_BUF_REQ) {
            cli->ucsi_inflight_op = 0;
            uint32_t rc = (len >= 16U) ? bm_rd_le32(pkt + 12) : 0U;
            bm_ucsi_on_write_resp(cli, rc, now_ms);
            return;
        }
        return;
    }

    /* ---- Owner 32780: Altmode PAN (1:1 Linux pmic_glink_altmode.c decode) ---- */
    if (owner == PMIC_GLINK_OWNER_USBC_PAN) {
        uint32_t op_low = opcode & 0xFFU;
        uint32_t svid   = opcode >> 16;
        if (op_low == USBC_CMD_WRITE_REQ && cli->pan_inflight) {
            if (cli->pan_inflight_is_en) {
                cli->pan_enable_acked = 1;
                cli->pan_inflight_is_en = 0;
                bm_log(cli, "[USBC-PAN] ALTMODE_PAN_EN acked\r\n");
            }
            cli->pan_inflight = 0;
            return;
        }
        if (op_low == USBC_NOTIFY_IND || op_low == USBC_SC8180X_NOTIFY_IND) {
            cli->pan_enable_acked = 1;
            uint32_t port     = 0U;
            uint32_t wire_ori = 0xFFU;
            uint32_t mux      = 0U;
            uint32_t pin      = 0U;
            uint32_t hpd      = 0U;
            uint32_t irq      = 0U;
            if (op_low == USBC_SC8180X_NOTIFY_IND && len >= 16U) {
                uint32_t n = bm_rd_le32(pkt + 12);
                port     = n & 0xFFU;
                wire_ori = (n >> 8) & 0xFFU;
                mux      = (n >> 16) & 0xFFU;
                pin      = (n >> 24) & 0x3FU;
                hpd      = (n >> 30) & 1U;
                irq      = (n >> 31) & 1U;
                if (mux == 2U) svid = USB_TYPEC_DP_SID;
            } else {
                if (len >= 13U) port     = (uint32_t)pkt[12];
                if (len >= 14U) wire_ori = (uint32_t)pkt[13];
                if (len >= 15U) mux      = (uint32_t)pkt[14];
                if (svid == 0U && len >= 20U) {
                    svid = (uint32_t)pkt[18] | ((uint32_t)pkt[19] << 8);
                }
                if (svid == USB_TYPEC_DP_SID && len >= 21U) {
                    uint8_t dp0 = pkt[20];
                    pin = (uint32_t)(dp0 & 0x3FU);
                    hpd = (uint32_t)((dp0 >> 6) & 1U);
                    irq = (uint32_t)((dp0 >> 7) & 1U);
                }
            }
            /* Linux pmic_glink_altmode_orientation(): wire 0 -> NORMAL(1), wire 1 -> REVERSE(2), else NONE(0) */
            uint32_t ori = (wire_ori == 0U) ? 1U : ((wire_ori == 1U) ? 2U : 0U);
            uint32_t packed = WINSHENG_DP_ALTMODE_PACK(port, ori, mux, pin, hpd, irq);
            cli->pan_last_packed = packed;
            cli->pan_has_state   = 1;
            cli->pan_ack_port    = port;
            cli->pan_ack_pending = 1;
            char msg[144];
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[USBC-PAN] ind op=0x%02x svid=0x%04x port=%u ori=%u(w=%u) mux=%u pin=%u hpd=%u irq=%u pack=0x%08x\r\n",
                        (unsigned)op_low, (unsigned)svid, (unsigned)port,
                        (unsigned)ori, (unsigned)wire_ori, (unsigned)mux,
                        (unsigned)pin, (unsigned)hpd, (unsigned)irq, (unsigned)packed);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
            if (cli->on_altmode) {
                cli->on_altmode(cli->altmode_ctx, packed);
            }
        }
        return;
    }

    /* ---- Owner 32778: BATTMGR ---- */
    if (owner == PMIC_GLINK_OWNER_BATTMGR) {
        if (opcode == BATTMGR_NOTIFICATION) {
            cli->notif_count++;
            cli->notif_pending = 1;
            cli->notif_debounce_ms = now_ms + BM_NOTIF_DEBOUNCE_MS;
            return;
        }
        if (!cli->bm_inflight || opcode != cli->bm_inflight_opcode) {
            return;
        }
        int type_ok = (type == PMIC_GLINK_REQ_RESP) ||
                      (cli->bm_inflight_opcode == BATTMGR_REQUEST_NOTIFICATION && type == PMIC_GLINK_NOTIFY);
        if (!type_ok) return;

        uint32_t plen = len - 12U;
        if (!cli->bm_inflight_match_prop) {
            uint32_t val = (plen >= 4U) ? bm_rd_le32(pkt + 12) : 0U;
            bm_complete_battmgr_req(cli, 1, val, NULL, 0U, now_ms);
            return;
        }
        if (plen < 4U) return;
        uint32_t prop = bm_rd_le32(pkt + 12);
        if (prop != cli->bm_inflight_prop) return;

        if (!cli->bm_inflight_expect_blob && plen == 12U) {
            uint32_t val = bm_rd_le32(pkt + 16);
            uint32_t res = bm_rd_le32(pkt + 20);
            bm_complete_battmgr_req(cli, (res == 0U) ? 1 : 0, val, NULL, 0U, now_ms);
            return;
        }
        if ((opcode == BATTMGR_XM_PROPERTY_GET || opcode == BATTMGR_XM_PROPERTY_SET) && plen > 4U) {
            uint32_t dlen = plen - 4U;
            if (dlen > 32U) dlen = 32U;
            uint32_t val = (dlen >= 4U) ? bm_rd_le32(pkt + 16) : 0U;
            bm_complete_battmgr_req(cli, 1, val, pkt + 16, dlen, now_ms);
            return;
        }
        bm_complete_battmgr_req(cli, 0, 0U, NULL, 0U, now_ms);
    }
}

/* ============================================================================
 * Unified Non-Blocking Reactor Tick
 * ========================================================================== */
uint32_t bm_reactor_tick(BM_CLIENT *cli, WINSHENG_BATTMGR_SNAPSHOT *snap,
                         uint64_t now_ms, int display_off, int *out_snap_updated) {
    if (out_snap_updated) *out_snap_updated = 0;
    if (!cli || !cli->started) return 100U;

    uint32_t wait_ms = display_off ? (uint32_t)BM_REFRESH_SCREENOFF_MS
                                   : (uint32_t)BM_REFRESH_ACTIVE_MS;

    /* 1. Service Altmode PAN (owner 32780: PAN_ACK + delayed opt-in PAN_EN) */
    bm_pan_tick(cli, now_ms, &wait_ms);
    if (cli->pan_inflight) {
        wait_ms = bm_min_wait(wait_ms, now_ms, cli->pan_inflight_deadline_ms);
    }

    /* 2. Service UCSI PPM state machine (owner 32779) — NEVER blocked by Battmgr/MiPPS! */
    bm_ucsi_tick(cli, now_ms, &wait_ms);

    /* 3. Check in-flight BATTMGR (owner 32778) timeout */
    if (cli->bm_inflight) {
        if (now_ms >= cli->bm_inflight_deadline_ms) {
            cli->bm_timeout_count++;
            char msg[112];
            bm_snprintf(msg, sizeof(msg) - 1U,
                        "[BATTMGR] req timeout task=%d op=0x%02x prop=0x%02x (timeouts=%u)\r\n",
                        (int)cli->bm_inflight_task, (unsigned)cli->bm_inflight_opcode,
                        (unsigned)cli->bm_inflight_prop, (unsigned)cli->bm_timeout_count);
            msg[sizeof(msg) - 1U] = 0;
            bm_log(cli, msg);
            bm_complete_battmgr_req(cli, 0, 0U, NULL, 0U, now_ms);
        } else {
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
            return wait_ms;
        }
    }

    /* 4. Check if a refresh just finished after its last property response */
    if (cli->refresh_active) {
        bm_refresh_advance_index(cli);
        if (cli->refresh_idx >= BM_REFRESH_ITEM_COUNT) {
            bm_refresh_finish(cli, snap, now_ms, display_off, out_snap_updated);
        }
    }

    /* 5. Convert debounced BATTMGR_NOTIFICATION & AC dropout recheck into refresh requests */
    if (cli->notif_pending) {
        if (now_ms >= cli->notif_debounce_ms) {
            cli->notif_pending = 0;
            cli->refresh_requested = 1;
        } else {
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->notif_debounce_ms);
        }
    }
    if (cli->ac_recheck_due_ms != 0ULL) {
        if (now_ms >= cli->ac_recheck_due_ms) {
            cli->ac_recheck_due_ms = 0ULL;
            cli->refresh_requested = 1;
        } else {
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->ac_recheck_due_ms);
        }
    }

    /* 6. Single-in-flight BATTMGR priority arbitration */
    /* Priority 1: enable BATTMGR notifications once */
    if (!cli->notif_enabled) {
        if (bm_send_enable_notif(cli, now_ms) == 0) {
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
            return wait_ms;
        }
        return (wait_ms < 200U) ? wait_ms : 200U;
    }

    /* Priority 2: coalesced keyboard cover plugin state (SC8581 WPCGATE=0 / manual mode) */
    if (cli->kbd_pending) {
        if (bm_send_prop_req(cli, BM_TASK_KEYBOARD_PLUGIN, BATTMGR_XM_PROPERTY_SET,
                             XM_BATT_KEYBOARD_PLUGIN, cli->kbd_attached ? 1U : 0U, now_ms) == 0) {
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
            return wait_ms;
        }
        return (wait_ms < 200U) ? wait_ms : 200U;
    }

    /* Priority 2a: one-shot SC8581 OVPGATE unlatch pulse if latched during ADSP boot window */
    if (cli->ovp_recover_stage != 0U) {
        if (now_ms >= cli->ovp_recover_due_ms) {
            uint32_t damVal = (cli->ovp_recover_stage == 1U) ? 1U : 0U;
            if (bm_send_prop_req(cli, BM_TASK_OVP_RECOVER, BATTMGR_XM_PROPERTY_SET,
                                 XM_PROP_DAM_OVPGATE, damVal, now_ms) == 0) {
                wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
                return wait_ms;
            }
            return (wait_ms < 200U) ? wait_ms : 200U;
        }
        wait_ms = bm_min_wait(wait_ms, now_ms, cli->ovp_recover_due_ms);
    }

    /* A bypass write may take effect even if its response is lost. */
    if (cli->charge_bypass_wanted >= 0 && cli->charge_bypass_in_flight < 0 &&
        cli->charge_bypass_tries < BM_SMART_CHG_MAX_TRIES) {
        uint32_t wval = cli->charge_bypass_wanted ? 1U : 0U;
        if (bm_send_prop_req(cli, BM_TASK_CHARGE_BYPASS, BATTMGR_XM_PROPERTY_SET,
                             XM_PROP_CHARGING_SUSPEND_BATTERY, wval, now_ms) == 0) {
            cli->charge_bypass_in_flight = cli->charge_bypass_wanted;
            if (wval == 1U) cli->charge_bypass_needs_clear = 1;
            cli->charge_bypass_tries++;
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
            return wait_ms;
        }
    }

    /* Priority 2c: opt-in SM8550 XM_PROP_SMART_CHG (0x70) bypass write */
    if (!cli->charge_bypass_needs_clear && cli->smart_chg_wanted >= 0 && cli->smart_chg_in_flight < 0 &&
        cli->smart_chg_tries < BM_SMART_CHG_MAX_TRIES) {
        uint32_t wval = bm_smart_chg_encode_write(cli, cli->smart_chg_wanted);
        if (bm_send_prop_req(cli, BM_TASK_SMART_CHG, BATTMGR_XM_PROPERTY_SET,
                             XM_PROP_SMART_CHG, wval, now_ms) == 0) {
            cli->smart_chg_in_flight     = cli->smart_chg_wanted;
            cli->smart_chg_in_flight_val = wval;
            cli->smart_chg_tries++;
            cli->smart_chg_writes++;
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
            return wait_ms;
        }
    }

    /* Priority 3: Initial snapshot before starting FG auth so Windows leaves UNKNOWN right away */
    if (cli->initial_snap_published) {
        int auth_emitted = bm_auth_tick(cli, now_ms, &wait_ms);
        /* Re-tick UCSI immediately if auth just requested SET_UOR(DFP) */
        if (cli->ucsi_data_host_requested && !cli->ucsi_data_host_sent && !cli->ucsi_inflight_op) {
            bm_ucsi_tick(cli, now_ms, &wait_ms);
        }
        if (auth_emitted) {
            return wait_ms;
        }
    }

    /* Priority 4: Host-side SDP/CDP input current limit policy */
    if (cli->icl_pending_ua != 0U && now_ms >= cli->icl_retry_after_ms) {
        uint32_t ua = cli->icl_pending_ua;
        if (bm_send_prop_req(cli, BM_TASK_SDP_CDP_ICL, BATTMGR_USB_PROPERTY_SET,
                             BM_USB_INPUT_CURR_LIMIT, ua, now_ms) == 0) {
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
            return wait_ms;
        }
    }

    /* Priority 5: Non-blocking telemetry refresh */
    if (!display_off && cli->initial_snap_published) {
        if (cli->pen_settle_until_ms != 0ULL) {
            if (now_ms >= cli->pen_settle_until_ms) {
                cli->pen_settle_until_ms = 0ULL;
            } else if (now_ms >= cli->pen_settle_next_ms) {
                cli->refresh_requested  = 1;
                cli->pen_settle_next_ms = now_ms + BM_PEN_SETTLE_INTERVAL_MS;
            } else {
                wait_ms = bm_min_wait(wait_ms, now_ms, cli->pen_settle_next_ms);
            }
        }
    } else {
        cli->pen_hall_probe_step = 0U;
        cli->pen_settle_until_ms = 0ULL;
    }

    if (!cli->refresh_active) {
        if (cli->refresh_requested || now_ms >= cli->next_refresh_ms) {
            cli->refresh_requested = 0;
            cli->refresh_active    = 1;
            cli->refresh_idx       = 0U;
            cli->pen_hall_probe_step = 0U;
            cli->pen_valid = 0;
            memset(cli->pen_raw, 0, sizeof(cli->pen_raw));
            cli->refresh_got_any   = 0;
            cli->refresh_fg_mask   = 0U;
            cli->refresh_cap_ok    = 0;
            cli->smart_chg_seen_in_cycle = 0U;
            if (now_ms >= cli->next_slow_ms || !(cli->work_snap.ValidMask & WINSHENG_BM_VALID_DESIGN_FULL)) {
                cli->refresh_include_slow = 1;
            }
            if (now_ms >= cli->next_diag_ms) {
                cli->refresh_include_diag = 1;
            }
            bm_refresh_advance_index(cli);
        } else {
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->next_refresh_ms);
        }
    }

    if (cli->refresh_active && cli->refresh_idx < BM_REFRESH_ITEM_COUNT) {
        const BM_REFRESH_ITEM *it = &kRefreshItems[cli->refresh_idx];
        if (bm_send_prop_req(cli, BM_TASK_REFRESH, it->opcode, it->prop, 0U, now_ms) == 0) {
            wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
            return wait_ms;
        }
        return (wait_ms < 200U) ? wait_ms : 200U;
    }

    /* Priority 6: Lightweight 500ms screen-on pen Hall probe (0x58 hall3 + 0x59 hall4) */
    if (!display_off && !cli->refresh_active && cli->initial_snap_published) {
        if (cli->pen_hall_probe_step != 0U || now_ms >= cli->next_pen_hall_ms) {
            uint32_t hallProp = (cli->pen_hall_probe_step == 0U) ? 0x58U : 0x59U;
            if (bm_send_prop_req(cli, BM_TASK_PEN_HALL, BATTMGR_XM_PROPERTY_GET, hallProp, 0U, now_ms) == 0) {
                wait_ms = bm_min_wait(wait_ms, now_ms, cli->bm_inflight_deadline_ms);
                return wait_ms;
            }
            return (wait_ms < 200U) ? wait_ms : 200U;
        }
        wait_ms = bm_min_wait(wait_ms, now_ms, cli->next_pen_hall_ms);
    }

    return wait_ms;
}

uint32_t bm_compute_idle_poll_cap_ms(int has_inflight, int sm_busy, int display_off, int ipcc_irq_active) {
    if (has_inflight) {
        return 5U;
    }
    if (sm_busy) {
        return 20U;
    }
    if (ipcc_irq_active) {
        /* Hardware SM8550 IPCC LPASS GLink IRQ verified firing -> event-driven wakeup */
        return display_off ? 30000U : 5000U;
    }
    /* Adaptive fallback when ACPI AUD0 has no IPCC interrupt resource yet */
    return display_off ? 2000U : 500U;
}

int64_t bm_compute_pump_wait_100ns(uint32_t chunk_bytes, uint32_t bytes_per_ms,
                                   uint32_t in_flight, uint32_t max_in_flight,
                                   int ipcc_irq_active) {
    if (bytes_per_ms == 0U) bytes_per_ms = 192U;
    if (chunk_bytes == 0U)  chunk_bytes  = 384U;

    int64_t chunk_100ns = ((int64_t)chunk_bytes * 10000LL) / (int64_t)bytes_per_ms;
    if (chunk_100ns < 10000LL) chunk_100ns = 10000LL;

    /* Underrun shield: when ADSP staging queue is down to <=1 chunk, check promptly */
    if (in_flight <= 1U) {
        return 10000LL; /* 1.0 ms */
    }

    if (ipcc_irq_active) {
        /* Event-driven: IPCC LPASS GLink ISR/DPC wakes PumpTickEvent immediately on every
         * GPR_CMD_DATA_WRITE_DONE; timer is strictly a 4..10 ms safety watchdog. */
        int64_t wd = (chunk_100ns >= 40000LL) ? chunk_100ns : 40000LL;
        if (wd > 100000LL) wd = 100000LL;
        return wd;
    }

    /* Timer-paced fallback (no hardware IPCC IRQ yet):
     *  - 2ms chunks x 4 in-flight (8ms ADSP staging queue): 3.0ms at full queue (5ms cushion),
     *    2.0ms at 3 in-flight (4ms cushion), 1.5ms at 2 in-flight -> ~6x fewer wakeups than 0.5ms.
     *  - 5ms/10ms chunks x 2 in-flight: 70% of chunk period clamped [2.0ms, 5.0ms]. */
    if (chunk_100ns <= 25000LL && max_in_flight >= 4U) {
        if (in_flight >= 4U) return 30000LL; /* 3.0 ms */
        if (in_flight == 3U) return 20000LL; /* 2.0 ms */
        return 15000LL;                      /* 1.5 ms */
    }

    if (in_flight >= max_in_flight && max_in_flight >= 2U) {
        int64_t w = (chunk_100ns * 7LL) / 10LL;
        if (w < 20000LL) w = 20000LL;
        if (w > 50000LL) w = 50000LL;
        return w;
    }
    return 15000LL; /* 1.5 ms */
}
