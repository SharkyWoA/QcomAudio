/*
 * qsh_als_proto.h - Pure C11 zero-allocation QRTR v1 + QMI SNS_CLIENT_SVC (400) + QSH Protobuf
 * codec for Qualcomm SM8550 ADSP Ambient Light Sensor (and 3D Accelerometer).
 *
 * Strictly matches:
 *   - Linux net/qrtr/qrtr.c (struct qrtr_hdr_v1, struct qrtr_ctrl_pkt)
 *   - QMI SNS_CLIENT_SVC_ID_V01 (400), REQ=0x0020, REPORT_IND=0x0021, JUMBO_IND=0x0022
 *   - Qualcomm SEE/QSH sns_client.proto, sns_suid.proto, sns_std.proto, sns_std_sensor.proto
 *
 * Tested offline on host with Clang ASan + UBSan (tests/test_qsh_als_host.c).
 */
#ifndef QSH_ALS_PROTO_H
#define QSH_ALS_PROTO_H

#include <stdint.h>
#include <stddef.h>
#include "qsh_pb.h"

/* QRTR v1 wire constants */
#define QRTR_VERSION_1              1U
#define QRTR_TYPE_DATA              1U
#define QRTR_TYPE_HELLO             2U
#define QRTR_TYPE_BYE               3U
#define QRTR_TYPE_NEW_SERVER        4U
#define QRTR_TYPE_DEL_SERVER        5U
#define QRTR_TYPE_DEL_CLIENT        6U
#define QRTR_TYPE_RESUME_TX         7U
#define QRTR_TYPE_EXIT              8U
#define QRTR_TYPE_PING              9U
#define QRTR_TYPE_NEW_LOOKUP        10U
#define QRTR_TYPE_DEL_LOOKUP        11U

#define QRTR_NODE_BCAST             0xFFFFFFFFU
#define QRTR_PORT_CTRL              0xFFFFFFFEU
#define QRTR_NODE_APSS              1U
#define QRTR_CLIENT_PORT            0x4001U

/* QMI SNS_CLIENT_SVC_V01 constants */
#define QMI_TYPE_REQ                0U
#define QMI_TYPE_RESP               2U
#define QMI_TYPE_IND                4U

#define QMI_SNS_CLIENT_SVC_ID       400U /* 0x0190 */
#define QMI_SNS_CLIENT_REQ_MSG      0x0020U
#define QMI_SNS_CLIENT_REPORT_IND   0x0021U
#define QMI_SNS_CLIENT_JUMBO_IND    0x0022U

/* QSH / SEE message IDs */
#define QSH_SUID_LOOKUP_LOW         0xABABABABABABABABULL
#define QSH_SUID_LOOKUP_HIGH        0xABABABABABABABABULL
#define QSH_MSGID_CLIENT_DISABLE_REQ 10U
#define QSH_MSGID_SUID_REQ          512U
#define QSH_MSGID_SUID_EVENT        768U
#define QSH_MSGID_STD_SENSOR_CFG    513U
#define QSH_MSGID_STD_ON_CHANGE_CFG 514U
#define QSH_MSGID_STD_SENSOR_EVENT  1025U

typedef struct _QSH_SUID {
    uint64_t low;
    uint64_t high;
} QSH_SUID;

typedef struct _QRTR_HDR_V1 {
    uint32_t version;
    uint32_t type;
    uint32_t src_node_id;
    uint32_t src_port_id;
    uint32_t confirm_rx;
    uint32_t size;
    uint32_t dst_node_id;
    uint32_t dst_port_id;
} QRTR_HDR_V1;
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(QRTR_HDR_V1) == 32, "QRTR_HDR_V1 size");
#else
typedef char qsh_qrtr_hdr_v1_size_check[(sizeof(QRTR_HDR_V1) == 32) ? 1 : -1];
#endif

typedef struct _QRTR_CTRL_PKT {
    uint32_t cmd;
    uint32_t service;
    uint32_t instance;
    uint32_t node;
    uint32_t port;
} QRTR_CTRL_PKT;
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(QRTR_CTRL_PKT) == 20, "QRTR_CTRL_PKT size");
#else
typedef char qsh_qrtr_ctrl_pkt_size_check[(sizeof(QRTR_CTRL_PKT) == 20) ? 1 : -1];
#endif

static inline uint16_t qsh_rd16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}
static inline uint32_t qsh_rd32(const uint8_t *p) {
    return (uint32_t)qsh_rd16(p) | ((uint32_t)qsh_rd16(p + 2) << 16);
}
static inline void qsh_wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU); p[1] = (uint8_t)(v >> 8);
}
static inline void qsh_wr32(uint8_t *p, uint32_t v) {
    qsh_wr16(p, (uint16_t)(v & 0xFFFFU)); qsh_wr16(p + 2, (uint16_t)(v >> 16));
}

/* Encode QRTR v1 packet into out (returns padded wire length, or 0 on error) */
static inline size_t qsh_qrtr_encode(uint8_t *out, size_t cap,
                                     uint32_t type, uint32_t src_node, uint32_t src_port,
                                     uint32_t dst_node, uint32_t dst_port,
                                     const uint8_t *payload, uint32_t payload_len) {
    size_t padded = (payload_len + 3U) & ~(size_t)3U;
    if (!out || cap < 32U + padded) return 0U;
    qsh_wr32(out +  0, QRTR_VERSION_1);
    qsh_wr32(out +  4, type);
    qsh_wr32(out +  8, src_node);
    qsh_wr32(out + 12, src_port);
    qsh_wr32(out + 16, 0U);
    qsh_wr32(out + 20, payload_len);
    qsh_wr32(out + 24, dst_node);
    qsh_wr32(out + 28, dst_port);
    for (size_t i = 0; i < payload_len; i++) out[32U + i] = payload[i];
    for (size_t i = payload_len; i < padded; i++) out[32U + i] = 0U;
    return 32U + padded;
}

static inline size_t qsh_qrtr_encode_hello(uint8_t *out, size_t cap) {
    uint8_t ctrl[20];
    for (size_t i = 0; i < sizeof(ctrl); i++) ctrl[i] = 0U;
    qsh_wr32(ctrl + 0, QRTR_TYPE_HELLO);
    return qsh_qrtr_encode(out, cap, QRTR_TYPE_HELLO, QRTR_NODE_APSS, QRTR_PORT_CTRL,
                           QRTR_NODE_BCAST, QRTR_PORT_CTRL, ctrl, sizeof(ctrl));
}

/* Encode sns_client_request_msg (exact fixed32 msg_id + susp_config + sns_std_request) */
static inline size_t qsh_pb_encode_client_req(uint8_t *out, size_t cap,
                                              QSH_SUID suid, uint32_t msg_id,
                                              const uint8_t *inner_payload, size_t inner_len) {
    qshpb_writer w;
    qshpb_writer_init(&w, out, cap);
    size_t m1 = 0, m3 = 0, m4 = 0;

    /* field 1: sns_std_suid suid */
    qshpb_submsg_begin(&w, 1U, &m1);
    qshpb_put_fixed64(&w, 1U, suid.low);
    qshpb_put_fixed64(&w, 2U, suid.high);
    qshpb_submsg_end(&w, m1);

    /* field 2: fixed32 msg_id (NOTE: wire type I32 per sns_client.proto!) */
    qshpb_put_fixed32(&w, 2U, msg_id);

    /* field 3: suspend_config (client_proc_type=0 APSS, delivery_type=1 NO_WAKEUP)
     * Use NO_WAKEUP so ADSP QSH sensors never fire waking IPCC interrupts while APSS sleeps. */
    qshpb_submsg_begin(&w, 3U, &m3);
    qshpb_put_uint64(&w, 1U, 0U);
    qshpb_put_uint64(&w, 2U, 1U);
    qshpb_submsg_end(&w, m3);

    /* field 4: sns_std_request request { bytes payload = 2; } */
    qshpb_submsg_begin(&w, 4U, &m4);
    if (inner_payload && inner_len > 0U) {
        qshpb_put_bytes(&w, 2U, inner_payload, inner_len);
    }
    qshpb_submsg_end(&w, m4);

    return (w.err == QSHPB_OK) ? w.pos : 0U;
}

static inline size_t qsh_pb_encode_suid_lookup(uint8_t *out, size_t cap, const char *data_type) {
    uint8_t inner[64];
    qshpb_writer iw;
    qshpb_writer_init(&iw, inner, sizeof(inner));
    size_t slen = 0;
    while (data_type && data_type[slen]) slen++;
    qshpb_put_bytes(&iw, 1U, (const uint8_t *)data_type, slen);
    qshpb_put_bool(&iw, 2U, 0); /* register_updates = false */
    qshpb_put_bool(&iw, 3U, 1); /* default_only = true */
    if (iw.err != QSHPB_OK) return 0U;
    QSH_SUID s = { QSH_SUID_LOOKUP_LOW, QSH_SUID_LOOKUP_HIGH };
    return qsh_pb_encode_client_req(out, cap, s, QSH_MSGID_SUID_REQ, inner, iw.pos);
}

static inline size_t qsh_pb_encode_on_change_enable(uint8_t *out, size_t cap, QSH_SUID sensor_suid) {
    /* SNS_STD_SENSOR_MSGID_SNS_STD_ON_CHANGE_CONFIG (514) takes empty payload */
    return qsh_pb_encode_client_req(out, cap, sensor_suid, QSH_MSGID_STD_ON_CHANGE_CFG, NULL, 0U);
}

/* Encode SNS_STD_SENSOR_MSGID_SNS_STD_SENSOR_CONFIG (513): required float sample_rate = 1 */
static inline size_t qsh_pb_encode_std_sensor_cfg(uint8_t *out, size_t cap,
                                                  QSH_SUID sensor_suid, float sample_rate_hz) {
    uint8_t inner[16];
    qshpb_writer iw;
    qshpb_writer_init(&iw, inner, sizeof(inner));
    qshpb_put_fixed32(&iw, 1U, qshpb_f32_to_bits(sample_rate_hz));
    if (iw.err != QSHPB_OK) return 0U;
    return qsh_pb_encode_client_req(out, cap, sensor_suid, QSH_MSGID_STD_SENSOR_CFG, inner, iw.pos);
}

/* Encode SNS_CLIENT_MSGID_SNS_CLIENT_DISABLE_REQ (10) to pause sensor streaming during screen-off/S0ix */
static inline size_t qsh_pb_encode_client_disable(uint8_t *out, size_t cap, QSH_SUID sensor_suid) {
    return qsh_pb_encode_client_req(out, cap, sensor_suid, QSH_MSGID_CLIENT_DISABLE_REQ, NULL, 0U);
}

static inline int qsh_suid_eq(QSH_SUID a, QSH_SUID b) {
    return (a.low == b.low) && (a.high == b.high);
}

static inline int16_t qsh_clamp_accel_mg(float v) {
    if (v > 16000.0f) return 16000;
    if (v < -16000.0f) return -16000;
    return (v >= 0.0f) ? (int16_t)(v + 0.5f) : (int16_t)(v - 0.5f);
}

/* Convert Xiaomi Pad 6S Pro (sheng) QSH proper acceleration (m/s^2, calibrated Android
 * portrait frame: +X_qsh = landscape UP, +Y_qsh = landscape LEFT, +Z_qsh = out of screen)
 * to Windows Landscape HID 3D Accelerometer gravity vector (milli-G: +X = right, +Y = up,
 * +Z = out of screen; upright landscape = (0, -1000, 0), flat face-up = (0, 0, -1000)). */
static inline void qsh_accel_ms2_to_win_mg(float ax_ms2, float ay_ms2, float az_ms2, int16_t out_mg[3]) {
    const float scale = 1000.0f / 9.80665f;
    out_mg[0] = qsh_clamp_accel_mg( ay_ms2 * scale);
    out_mg[1] = qsh_clamp_accel_mg(-ax_ms2 * scale);
    out_mg[2] = qsh_clamp_accel_mg(-az_ms2 * scale);
}

static inline uint64_t qsh_accel_pack(const int16_t mg[3]) {
    return ((uint64_t)(uint16_t)mg[0]) |
           (((uint64_t)(uint16_t)mg[1]) << 16) |
           (((uint64_t)(uint16_t)mg[2]) << 32);
}

static inline void qsh_accel_unpack(uint64_t packed, int16_t out_mg[3]) {
    out_mg[0] = (int16_t)(uint16_t)(packed & 0xFFFFU);
    out_mg[1] = (int16_t)(uint16_t)((packed >> 16) & 0xFFFFU);
    out_mg[2] = (int16_t)(uint16_t)((packed >> 32) & 0xFFFFU);
}

/* Wrap serialized sns_client_request_msg in QMI SNS_CLIENT_REQ_V01 (0x0020) TLV 0x01 */
static inline size_t qsh_qmi_encode_sns_req(uint8_t *out, size_t cap, uint16_t txn_id,
                                            const uint8_t *pb, uint16_t pb_len) {
    uint16_t tlv_val_len = (uint16_t)(2U + pb_len);
    uint16_t msg_len = (uint16_t)(3U + tlv_val_len);
    if (!out || cap < (size_t)(7U + msg_len)) return 0U;
    out[0] = QMI_TYPE_REQ;
    qsh_wr16(out + 1, txn_id);
    qsh_wr16(out + 3, QMI_SNS_CLIENT_REQ_MSG);
    qsh_wr16(out + 5, msg_len);
    /* TLV 0x01: u16 array_len + bytes */
    out[7] = 0x01U;
    qsh_wr16(out + 8, tlv_val_len);
    qsh_wr16(out + 10, pb_len);
    for (uint16_t i = 0; i < pb_len; i++) out[12U + i] = pb[i];
    return (size_t)(7U + msg_len);
}

/* Extract protobuf payload from QMI SNS_CLIENT_REPORT_IND (0x0021) or JUMBO_IND (0x0022) */
static inline int qsh_qmi_extract_ind_pb(const uint8_t *qmi, size_t qmi_len,
                                         uint64_t *client_id_out,
                                         const uint8_t **pb_out, size_t *pb_len_out) {
    if (!qmi || qmi_len < 7U || !pb_out || !pb_len_out) return -1;
    uint8_t type = qmi[0];
    uint16_t msg_id = qsh_rd16(qmi + 3);
    uint16_t msg_len = qsh_rd16(qmi + 5);
    if (type != QMI_TYPE_IND) return -2;
    if (msg_id != QMI_SNS_CLIENT_REPORT_IND && msg_id != QMI_SNS_CLIENT_JUMBO_IND) return -3;
    if (7U + (size_t)msg_len > qmi_len) return -4;

    size_t pos = 7U, end = 7U + (size_t)msg_len;
    int found_pb = 0;
    while (pos + 3U <= end) {
        uint8_t tag = qmi[pos];
        uint16_t len = qsh_rd16(qmi + pos + 1);
        pos += 3U;
        if (pos + len > end) return -5;
        if (tag == 0x01U && len == 8U && client_id_out) {
            uint64_t lo = qsh_rd32(qmi + pos);
            uint64_t hi = qsh_rd32(qmi + pos + 4);
            *client_id_out = lo | (hi << 32);
        } else if (tag == 0x02U && len >= 2U) {
            uint16_t arr_len = qsh_rd16(qmi + pos);
            if ((size_t)arr_len + 2U <= (size_t)len) {
                *pb_out = qmi + pos + 2U;
                *pb_len_out = arr_len;
                found_pb = 1;
            }
        }
        pos += len;
    }
    return found_pb ? 0 : -6;
}

typedef struct _QSH_EVENT_PARSED {
    QSH_SUID src_suid;
    int      has_suid_resp;
    char     suid_data_type[32];
    QSH_SUID found_suid;
    int      has_sensor_data;
    uint32_t data_count;
    float    data[4];
    uint32_t accuracy;
} QSH_EVENT_PARSED;

static inline int qsh_pb_parse_suid_msg(qshpb_reader *r, QSH_SUID *out) {
    uint32_t f = 0, w = 0;
    int rc;
    out->low = 0; out->high = 0;
    while ((rc = qshpb_next_field(r, &f, &w)) == QSHPB_OK) {
        if (f == 1U && w == QSHPB_WT_I64) {
            if (qshpb_get_fixed64(r, w, &out->low) != QSHPB_OK) return -1;
        } else if (f == 2U && w == QSHPB_WT_I64) {
            if (qshpb_get_fixed64(r, w, &out->high) != QSHPB_OK) return -1;
        } else {
            if (qshpb_skip(r, w) != QSHPB_OK) return -1;
        }
    }
    return (rc == QSHPB_END) ? 0 : -1;
}

/* Parse sns_client_event_msg protobuf into QSH_EVENT_PARSED */
static inline int qsh_pb_parse_client_event(const uint8_t *pb, size_t pb_len, QSH_EVENT_PARSED *out) {
    if (!pb || !out) return -1;
    for (size_t i = 0; i < sizeof(*out); i++) ((uint8_t *)out)[i] = 0;
    qshpb_reader r;
    qshpb_reader_init(&r, pb, pb_len);
    uint32_t f = 0, w = 0;
    int rc;
    while ((rc = qshpb_next_field(&r, &f, &w)) == QSHPB_OK) {
        if (f == 1U && w == QSHPB_WT_LEN) {
            qshpb_reader sub;
            if (qshpb_get_submsg(&r, w, &sub) != QSHPB_OK) return -1;
            if (qsh_pb_parse_suid_msg(&sub, &out->src_suid) != 0) return -1;
        } else if (f == 2U && w == QSHPB_WT_LEN) {
            /* sns_client_event */
            qshpb_reader ev;
            if (qshpb_get_submsg(&r, w, &ev) != QSHPB_OK) return -1;
            uint32_t ef = 0, ew = 0, msg_id = 0;
            const uint8_t *pay = NULL;
            size_t plen = 0;
            while ((rc = qshpb_next_field(&ev, &ef, &ew)) == QSHPB_OK) {
                if (ef == 1U && ew == QSHPB_WT_I32) {
                    if (qshpb_get_fixed32(&ev, ew, &msg_id) != QSHPB_OK) return -1;
                } else if (ef == 3U && ew == QSHPB_WT_LEN) {
                    if (qshpb_get_bytes(&ev, ew, &pay, &plen) != QSHPB_OK) return -1;
                } else {
                    if (qshpb_skip(&ev, ew) != QSHPB_OK) return -1;
                }
            }
            if (rc != QSHPB_END) return -1;
            if (msg_id == QSH_MSGID_SUID_EVENT && pay && plen > 0U) {
                qshpb_reader sr;
                qshpb_reader_init(&sr, pay, plen);
                uint32_t sf = 0, sw = 0;
                while ((rc = qshpb_next_field(&sr, &sf, &sw)) == QSHPB_OK) {
                    if (sf == 1U && sw == QSHPB_WT_LEN) {
                        const uint8_t *dt = NULL; size_t dlen = 0;
                        if (qshpb_get_bytes(&sr, sw, &dt, &dlen) != QSHPB_OK) return -1;
                        size_t cpy = (dlen < sizeof(out->suid_data_type) - 1U) ? dlen : (sizeof(out->suid_data_type) - 1U);
                        for (size_t k = 0; k < cpy; k++) out->suid_data_type[k] = (char)dt[k];
                        out->suid_data_type[cpy] = 0;
                    } else if (sf == 2U && sw == QSHPB_WT_LEN && !out->has_suid_resp) {
                        qshpb_reader ssub;
                        if (qshpb_get_submsg(&sr, sw, &ssub) != QSHPB_OK) return -1;
                        if (qsh_pb_parse_suid_msg(&ssub, &out->found_suid) != 0) return -1;
                        out->has_suid_resp = 1;
                    } else {
                        if (qshpb_skip(&sr, sw) != QSHPB_OK) return -1;
                    }
                }
            } else if (msg_id == QSH_MSGID_STD_SENSOR_EVENT && pay && plen > 0U) {
                qshpb_reader dr;
                qshpb_reader_init(&dr, pay, plen);
                uint32_t df = 0, dw = 0;
                while ((rc = qshpb_next_field(&dr, &df, &dw)) == QSHPB_OK) {
                    if (df == 1U && dw == QSHPB_WT_LEN) {
                        /* Packed repeated float */
                        const uint8_t *fp = NULL; size_t flen = 0;
                        if (qshpb_get_bytes(&dr, dw, &fp, &flen) != QSHPB_OK) return -1;
                        size_t cnt = flen / 4U;
                        for (size_t k = 0; k < cnt && out->data_count < 4U; k++) {
                            out->data[out->data_count++] = qshpb_f32_from_bits(qsh_rd32(fp + k * 4U));
                        }
                        out->has_sensor_data = 1;
                    } else if (df == 1U && dw == QSHPB_WT_I32) {
                        /* Unpacked repeated float */
                        uint32_t bits = 0;
                        if (qshpb_get_fixed32(&dr, dw, &bits) != QSHPB_OK) return -1;
                        if (out->data_count < 4U) out->data[out->data_count++] = qshpb_f32_from_bits(bits);
                        out->has_sensor_data = 1;
                    } else if (df == 2U && dw == QSHPB_WT_VARINT) {
                        uint64_t st = 0;
                        if (qshpb_get_uint64(&dr, dw, &st) != QSHPB_OK) return -1;
                        out->accuracy = (uint32_t)st;
                    } else {
                        if (qshpb_skip(&dr, dw) != QSHPB_OK) return -1;
                    }
                }
            }
        } else {
            if (qshpb_skip(&r, w) != QSHPB_OK) return -1;
        }
    }
    return (rc == QSHPB_END) ? 0 : -1;
}

#endif /* QSH_ALS_PROTO_H */
