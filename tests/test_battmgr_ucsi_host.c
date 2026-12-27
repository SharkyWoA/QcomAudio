/*
 * test_battmgr_ucsi_host.c - Host ASan/UBSan unit tests for QcomAudio
 * non-blocking PMIC GLink reactor:
 *   - Strict UCSI 6.5.4 ACK_CC_CI, buf_len 48/528, SET_UOR Host/DFP
 *   - Concurrent UCSI notification handling during Dual-FG & MiPPS waits
 *   - Exact MiPPS ordering: Dual-FG -> PDO2 -> SET_UOR -> 200ms -> SVID -> VDM 1..5 -> Reverse -> PdVerified
 *   - PDO2==0 guard (no SET_UOR), non-Xiaomi SVID guard (no VDM), Reverse non-fatal timeout
 *   - Disconnect / replug cancellation & re-authentication
 *   - Host SDP/CDP ICL policy (never overrides PD/PPS even when UsbType==1 & RealType==6)
 *   - Stale snapshot retention on single-property timeout/error & keyboard plugin coalescing
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "qcom_battmgr_mipps.h"

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t rd_le64(const uint8_t *p) {
    return (uint64_t)rd_le32(p) | ((uint64_t)rd_le32(p + 4) << 32);
}
static void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}
static void wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}
static void wr_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)((v >> 24) & 0xFFU);
    p[1] = (uint8_t)((v >> 16) & 0xFFU);
    p[2] = (uint8_t)((v >> 8) & 0xFFU);
    p[3] = (uint8_t)(v & 0xFFU);
}

static const uint8_t kTestFgKey0[32] = {
    0x45,0xf0,0xf5,0xa0,0x23,0xb0,0x9a,0x74,0x37,0xd9,0xb8,0x5a,0x6e,0xa2,0x03,0x35,
    0x39,0x32,0x1d,0x54,0x37,0xb9,0x54,0x3f,0x3f,0x22,0x92,0xe0,0xc9,0x66,0xd6,0x75
};
static const uint8_t kTestMippsKey2[32] = {
    0x83,0xd3,0x06,0x25,0xcb,0x0f,0x7c,0xe6,0xd4,0x96,0x49,0xff,0x4c,0xfc,0xf9,0xce,
    0xbe,0x62,0x46,0x9b,0x57,0xe3,0x1b,0xa6,0x2d,0x01,0xde,0x28,0x10,0xff,0x62,0x1a
};

#define MOCK_RX_CAP 32

typedef struct MockEnv {
    uint64_t now_ms;
    /* UCSI PPM state */
    uint16_t version;
    uint32_t buf_len;
    uint32_t cci;
    uint8_t  msg_in[32];
    uint32_t conn_status;
    int      awaiting_ack;
    int      pending_conn_change;
    int      raise_conn_change_on_ntfy2;
    int      ntfy_enable_seen;
    int      ack_cc_count;
    int      ack_ci_count;
    int      pan_en_count;
    int      pan_ack_count;
    int      reset_count;
    int      set_uor_count;
    uint64_t set_uor_time_ms;
    int      cmd_count;
    uint64_t cmds[128];
    int      strict_ack_violation;
    int      buf_len_violation;

    /* RX packet ring */
    uint8_t  rx_q[MOCK_RX_CAP][640];
    uint32_t rx_len[MOCK_RX_CAP];
    int      rx_head;
    int      rx_tail;

    /* BATTMGR / MiPPS simulated firmware state */
    uint32_t usb_online;
    uint32_t usb_type;
    uint32_t usb_adap_type;
    uint32_t usb_ulim_ua;
    uint32_t real_type;
    uint32_t fg_auth[2];
    uint8_t  fg_challenge[2][32];
    uint32_t pdo2;
    uint32_t pdo2_read_count;
    uint32_t svid;
    uint32_t svid_read_count;
    uint64_t first_svid_read_ms;
    int      svid_requires_host_role;
    uint32_t adapter_id;
    uint32_t uvdm_state;
    uint32_t vdm_write_count;
    uint32_t pd_verified;
    uint32_t fastchg_mode;
    uint32_t power_max;
    uint32_t input_suspend;
    uint32_t kbd_plugin_val;
    int      kbd_plugin_writes;
    int      icl_write_count;
    uint32_t last_icl_written_ua;
    int      icl_reflect_write;
    int      fail_reverse_auth;
    int      drop_volt_prop;
    int      error_curr_prop;
    uint8_t  vdm_challenge_be[16];
    uint8_t  vdm_reverse_be[16];
    int      reverse_auth_matched;
    /* Event injection hooks */
    int      inject_ind_on_vdm4;
    int      inject_disconnect_on_vdm4;
    /* v2.2.8 / UniXNU-sheng#174 + FG1 + UCSI delay/latch test hooks */
    int      notif_req_count;
    int      notif_req_bad;
    int      input_suspend_write_count;
    int      fg_auth_zero_writes;
    int      fg1_corrupt_left;
    uint64_t fg1_first_digest_ms;
    uint64_t ucsi_first_read_ms;
    int      keep_conn_change_until_ack;
    int      batt_curr_override_en;
    int32_t  batt_curr_override_ua;
    uint32_t usb_volt_override_uv;
    uint32_t usb_curr_override_ua;
    uint32_t batt_health;
    uint32_t batt_soh;
    uint32_t fg1_rm_override;
    uint32_t fg2_rm_override;
    uint32_t smart_chg_val;
    int      smart_chg_nav_unsupported;
    int      smart_chg_writes;
    uint32_t smart_chg_write_log[16];
    /* Issue #14 fault injection */
    int      set_uor_busy_once;
    int      cancel_count;
    int      read_fail_left;
    int      read_drop_left;
} MockEnv;

static void mock_push_rx(MockEnv *m, const uint8_t *pkt, uint32_t len) {
    assert(len <= 640U);
    int next = (m->rx_tail + 1) % MOCK_RX_CAP;
    assert(next != m->rx_head);
    memcpy(m->rx_q[m->rx_tail], pkt, len);
    m->rx_len[m->rx_tail] = len;
    m->rx_tail = next;
}

static void mock_push_ucsi_ind(MockEnv *m) {
    uint8_t ind[20];
    memset(ind, 0, sizeof(ind));
    wr_le32(ind + 0, PMIC_GLINK_OWNER_USBC);
    wr_le32(ind + 4, PMIC_GLINK_NOTIFY);
    wr_le32(ind + 8, UC_UCSI_USBC_NOTIFY_IND);
    wr_le32(ind + 12, 1U);
    wr_le32(ind + 16, 0U);
    mock_push_rx(m, ind, sizeof(ind));
}

static void mock_push_pan_ind(MockEnv *m, uint32_t port) {
    uint8_t ind[16];
    memset(ind, 0, sizeof(ind));
    wr_le32(ind + 0, PMIC_GLINK_OWNER_USBC_PAN);
    wr_le32(ind + 4, PMIC_GLINK_NOTIFY);
    wr_le32(ind + 8, USBC_NOTIFY_IND);
    ind[12] = (uint8_t)port;
    mock_push_rx(m, ind, sizeof(ind));
}

static uint32_t make_conn_status(uint8_t opmode, uint8_t conn, uint8_t pdir,
                                 uint8_t pflags, uint8_t ptype, uint16_t chg) {
    return (uint32_t)chg |
           ((uint32_t)(opmode & 7U) << 16) |
           ((uint32_t)(conn & 1U) << 19) |
           ((uint32_t)(pdir & 1U) << 20) |
           ((uint32_t)pflags << 21) |
           ((uint32_t)(ptype & 7U) << 29);
}

static int mock_send(void *ctx, const uint8_t *buf, uint32_t len) {
    MockEnv *m = (MockEnv *)ctx;
    assert(len >= 12U);
    uint32_t owner  = rd_le32(buf + 0);
    uint32_t opcode = rd_le32(buf + 8);

    if (owner == PMIC_GLINK_OWNER_BATTMGR) {
        if (opcode == BATTMGR_REQUEST_NOTIFICATION) {
            m->notif_req_count++;
            uint32_t msg_type = rd_le32(buf + 4);
            if (len != 28U || msg_type != PMIC_GLINK_REQ_RESP ||
                rd_le32(buf + 12) != 0U || rd_le32(buf + 16) != 0U ||
                rd_le32(buf + 20) != 1U || rd_le32(buf + 24) != 100U) {
                m->notif_req_bad = 1;
            }
            uint8_t rsp[16];
            memset(rsp, 0, sizeof(rsp));
            wr_le32(rsp + 0, PMIC_GLINK_OWNER_BATTMGR);
            wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
            wr_le32(rsp + 8, BATTMGR_REQUEST_NOTIFICATION);
            mock_push_rx(m, rsp, sizeof(rsp));
            return 0;
        }
        /* XM digest (52B) */
        if ((opcode == BATTMGR_XM_PROPERTY_SET || opcode == BATTMGR_XM_PROPERTY_GET) &&
            len == 52U && rd_le32(buf + 12) == XM_BATT_VERIFY_DIGEST) {
            uint8_t slave = buf[48] ? 1U : 0U;
            if (opcode == BATTMGR_XM_PROPERTY_SET) {
                if (slave == 0U && m->fg1_first_digest_ms == 0ULL) {
                    m->fg1_first_digest_ms = m->now_ms;
                }
                memcpy(m->fg_challenge[slave], buf + 16, 32U);
                uint8_t rsp[24];
                memset(rsp, 0, sizeof(rsp));
                wr_le32(rsp + 0, PMIC_GLINK_OWNER_BATTMGR);
                wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
                wr_le32(rsp + 8, opcode);
                wr_le32(rsp + 12, XM_BATT_VERIFY_DIGEST);
                mock_push_rx(m, rsp, sizeof(rsp));
            } else {
                uint8_t rsp[16 + 32];
                memset(rsp, 0, sizeof(rsp));
                wr_le32(rsp + 0, PMIC_GLINK_OWNER_BATTMGR);
                wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
                wr_le32(rsp + 8, opcode);
                wr_le32(rsp + 12, XM_BATT_VERIFY_DIGEST);
                bm_hmac_sha256(kTestFgKey0, 32U, m->fg_challenge[slave], 32U, rsp + 16);
                if (slave == 0U && m->fg1_corrupt_left > 0) {
                    m->fg1_corrupt_left--;
                    rsp[16] ^= 0xFFU;
                }
                mock_push_rx(m, rsp, sizeof(rsp));
            }
            return 0;
        }
        /* XM VDM 32B block */
        if ((opcode == BATTMGR_XM_PROPERTY_SET || opcode == BATTMGR_XM_PROPERTY_GET) && len == 32U) {
            uint32_t prop = rd_le32(buf + 12);
            if (opcode == BATTMGR_XM_PROPERTY_SET) {
                m->vdm_write_count++;
                if (prop == XM_BATT_VDM_CMD_SESSION_SEED) {
                    m->uvdm_state = 4U;
                    if (m->inject_ind_on_vdm4) {
                        m->inject_ind_on_vdm4 = 0;
                        m->pending_conn_change = 1;
                        mock_push_ucsi_ind(m);
                    }
                    if (m->inject_disconnect_on_vdm4) {
                        m->inject_disconnect_on_vdm4 = 0;
                        m->usb_online = 0U;
                        m->conn_status = make_conn_status(0, 0, 0, 0, 0, UCSI_CONSTAT_CHANGE_CONNECT);
                        m->pending_conn_change = 1;
                        mock_push_ucsi_ind(m);
                    }
                } else if (prop == XM_BATT_VDM_CMD_AUTHENTICATION) {
                    bm_vdm_unpack_wire_to_be16(buf + 16, m->vdm_challenge_be);
                    m->uvdm_state = 5U;
                } else if (prop == XM_BATT_VDM_CMD_REVERSE_AUTHEN) {
                    bm_vdm_unpack_wire_to_be16(buf + 16, m->vdm_reverse_be);
                    uint8_t in[20], dig[32];
                    memcpy(in, m->vdm_challenge_be, 16U);
                    wr_be32(in + 16, m->adapter_id);
                    bm_hmac_sha256(kTestMippsKey2, 32U, in, 20U, dig);
                    if (memcmp(m->vdm_reverse_be, dig + 16, 16U) == 0) {
                        m->reverse_auth_matched = 1;
                    }
                    if (!m->fail_reverse_auth) {
                        m->uvdm_state = 8U;
                    }
                }
                uint8_t rsp[24];
                memset(rsp, 0, sizeof(rsp));
                wr_le32(rsp + 0, PMIC_GLINK_OWNER_BATTMGR);
                wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
                wr_le32(rsp + 8, opcode);
                wr_le32(rsp + 12, prop);
                mock_push_rx(m, rsp, sizeof(rsp));
            } else {
                uint8_t rsp[32];
                memset(rsp, 0, sizeof(rsp));
                wr_le32(rsp + 0, PMIC_GLINK_OWNER_BATTMGR);
                wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
                wr_le32(rsp + 8, opcode);
                wr_le32(rsp + 12, prop);
                if (prop == XM_BATT_VDM_CMD_AUTHENTICATION) {
                    uint8_t in[20], dig[32];
                    memcpy(in, m->vdm_challenge_be, 16U);
                    wr_be32(in + 16, m->adapter_id);
                    bm_hmac_sha256(kTestMippsKey2, 32U, in, 20U, dig);
                    bm_vdm_pack_be16_to_wire(dig, rsp + 16);
                }
                mock_push_rx(m, rsp, sizeof(rsp));
            }
            return 0;
        }
        /* Scalar property GET/SET (24B) */
        assert(len == 24U);
        uint32_t prop = rd_le32(buf + 16);
        uint32_t inval = rd_le32(buf + 20);
        uint32_t val = 0U;
        uint32_t res = 0U;

        if (opcode == BATTMGR_BAT_PROPERTY_GET) {
            if (prop == XM_WIRE_BATT_VOLT_NOW && m->drop_volt_prop) {
                return 0; /* simulate timeout by dropping response */
            }
            if (prop == XM_WIRE_BATT_CURR_NOW && m->error_curr_prop) {
                res = 5U; /* simulate firmware error */
            }
            if (prop == XM_WIRE_BATT_STATUS) val = WINSHENG_PSY_STATUS_CHARGING;
            else if (prop == XM_WIRE_BATT_HEALTH) val = m->batt_health ? m->batt_health : 1U;
            else if (prop == XM_WIRE_BATT_PRESENT) val = 1U;
            else if (prop == XM_WIRE_BATT_SOH) val = m->batt_soh ? m->batt_soh : 96U;
            else if (prop == XM_WIRE_BATT_CAPACITY) val = 6500U;
            else if (prop == XM_WIRE_BATT_VOLT_NOW) val = 4120000U;
            else if (prop == XM_WIRE_BATT_CURR_NOW) {
                val = m->batt_curr_override_en ? (uint32_t)m->batt_curr_override_ua : (uint32_t)(-1500000);
            }
            else if (prop == XM_WIRE_BATT_TEMP) val = 2850U;
            else if (prop == XM_WIRE_BATT_CHG_FULL_DESIGN) val = 9800000U;
            else if (prop == XM_WIRE_BATT_CHG_FULL) val = 9301000U;
        } else if (opcode == BATTMGR_USB_PROPERTY_GET) {
            if (prop == BM_USB_ONLINE) val = m->usb_online;
            else if (prop == BM_USB_TYPE) val = m->usb_type;
            else if (prop == BM_USB_ADAP_TYPE) val = m->usb_adap_type;
            else if (prop == BM_USB_VOLT_NOW) {
                val = m->usb_volt_override_uv ? m->usb_volt_override_uv : (m->usb_online ? 5000000U : 0U);
            }
            else if (prop == BM_USB_CURR_NOW) val = m->usb_curr_override_ua;
            else if (prop == BM_USB_INPUT_CURR_LIMIT) val = m->usb_ulim_ua;
        } else if (opcode == BATTMGR_USB_PROPERTY_SET) {
            if (prop == BM_USB_INPUT_CURR_LIMIT) {
                m->icl_write_count++;
                m->last_icl_written_ua = inval;
                if (m->icl_reflect_write) m->usb_ulim_ua = inval;
            }
        } else if (opcode == BATTMGR_XM_PROPERTY_GET) {
            if (prop == XM_BATT_FG1_RM) val = m->fg1_rm_override ? m->fg1_rm_override : 3000000U;
            else if (prop == XM_BATT_FG1_FCC) val = 4627000U;
            else if (prop == XM_BATT_FG2_RM) val = m->fg2_rm_override ? m->fg2_rm_override : 3050000U;
            else if (prop == XM_BATT_FG2_FCC) val = 4674000U;
            else if (prop == XM_BATT_REAL_TYPE) val = m->real_type;
            else if (prop == XM_BATT_AUTHENTIC) val = m->fg_auth[0];
            else if (prop == XM_BATT_SLAVE_AUTHENTIC) val = m->fg_auth[1];
            else if (prop == XM_BATT_PDO2) { m->pdo2_read_count++; val = m->pdo2; }
            else if (prop == XM_BATT_ADAPTER_SVID) {
                m->svid_read_count++;
                if (m->set_uor_count > 0 && m->first_svid_read_ms == 0ULL) {
                    m->first_svid_read_ms = m->now_ms;
                }
                val = (m->svid_requires_host_role && m->set_uor_count == 0) ? 0U : m->svid;
            }
            else if (prop == XM_BATT_ADAPTER_ID) val = m->adapter_id;
            else if (prop == XM_BATT_UVDM_STATE) val = m->uvdm_state;
            else if (prop == XM_BATT_PD_VERIFED) val = m->pd_verified;
            else if (prop == XM_BATT_FASTCHGMODE) val = m->fastchg_mode;
            else if (prop == XM_BATT_POWER_MAX) val = m->power_max;
            else if (prop == XM_BATT_INPUT_SUSPEND) val = m->input_suspend;
            else if (prop == XM_PROP_SMART_CHG) val = m->smart_chg_val;
        } else if (opcode == BATTMGR_XM_PROPERTY_SET) {
            if (prop == XM_BATT_INPUT_SUSPEND) {
                m->input_suspend_write_count++;
                assert(0 && "XM_BATT_INPUT_SUSPEND (0x2a) MUST NEVER BE WRITTEN!");
            }
            if (prop == XM_BATT_AUTHENTIC) {
                if (inval == 0U) m->fg_auth_zero_writes++;
                m->fg_auth[0] = inval;
            }
            else if (prop == XM_BATT_SLAVE_AUTHENTIC) {
                if (inval == 0U) m->fg_auth_zero_writes++;
                m->fg_auth[1] = inval;
            }
            else if (prop == XM_PROP_SMART_CHG) {
                if (m->smart_chg_writes < 16) m->smart_chg_write_log[m->smart_chg_writes] = inval;
                m->smart_chg_writes++;
                /* Simulate SM8550 ADSP: if NAV unsupported, 0x03 stays 0 while GLOBAL 0x11 sticks */
                uint32_t lo = inval & 0xFFFFU;
                if (m->smart_chg_nav_unsupported && (lo == 0x03U || lo == 0x02U)) {
                    /* firmware ignores NAV write */
                } else {
                    m->smart_chg_val = inval;
                }
            }
            else if (prop == XM_BATT_VDM_CMD_CHARGER_VERSION) { m->vdm_write_count++; m->uvdm_state = 1U; }
            else if (prop == XM_BATT_VDM_CMD_CHARGER_VOLTAGE) { m->vdm_write_count++; m->uvdm_state = 2U; }
            else if (prop == XM_BATT_VDM_CMD_CHARGER_TEMP)    { m->vdm_write_count++; m->uvdm_state = 3U; }
            else if (prop == XM_BATT_VDM_CMD_VERIFIED)        { m->vdm_write_count++; m->uvdm_state = 6U; }
            else if (prop == XM_BATT_VDM_CMD_REMOVE_COMP)     { m->vdm_write_count++; m->uvdm_state = 7U; }
            else if (prop == XM_BATT_PD_VERIFED) {
                m->pd_verified = inval;
                if (inval) { m->fastchg_mode = 1U; m->power_max = 120U; }
            } else if (prop == XM_BATT_KEYBOARD_PLUGIN) {
                m->kbd_plugin_writes++;
                m->kbd_plugin_val = inval;
            }
        }
        uint8_t rsp[24];
        memset(rsp, 0, sizeof(rsp));
        wr_le32(rsp + 0, PMIC_GLINK_OWNER_BATTMGR);
        wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
        wr_le32(rsp + 8, opcode);
        wr_le32(rsp + 12, prop);
        wr_le32(rsp + 16, val);
        wr_le32(rsp + 20, res);
        mock_push_rx(m, rsp, sizeof(rsp));
        return 0;
    }

    if (owner == PMIC_GLINK_OWNER_USBC_PAN && opcode == USBC_CMD_WRITE_REQ) {
        uint32_t cmd = rd_le32(buf + 12);
        if (cmd == ALTMODE_PAN_EN) m->pan_en_count++;
        if (cmd == ALTMODE_PAN_ACK) m->pan_ack_count++;
        uint8_t rsp[16];
        memset(rsp, 0, sizeof(rsp));
        wr_le32(rsp + 0, PMIC_GLINK_OWNER_USBC_PAN);
        wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
        wr_le32(rsp + 8, USBC_CMD_WRITE_REQ);
        wr_le32(rsp + 12, 0U);
        mock_push_rx(m, rsp, sizeof(rsp));
        return 0;
    }

    if (owner == PMIC_GLINK_OWNER_USBC && opcode == UC_UCSI_READ_BUF_REQ) {
        if (m->read_fail_left > 0) {
            m->read_fail_left--;
            return -1;
        }
        if (m->read_drop_left > 0) {
            m->read_drop_left--;
            return 0; /* accepted by transport but response never arrives */
        }
        if (m->ucsi_first_read_ms == 0ULL) {
            m->ucsi_first_read_ms = m->now_ms;
        }
        uint32_t blen = m->buf_len ? m->buf_len : UCSI_BUF_V1_SIZE;
        uint32_t cci_out = m->cci;
        if ((cci_out & UCSI_CCI_BUSY) == 0U && m->pending_conn_change) {
            cci_out |= (1U << 1);
        }
        uint8_t rsp[12U + UCSI_BUF_V2_SIZE + 4U];
        memset(rsp, 0, sizeof(rsp));
        wr_le32(rsp + 0, PMIC_GLINK_OWNER_USBC);
        wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
        wr_le32(rsp + 8, UC_UCSI_READ_BUF_REQ);
        wr_le16(rsp + 12U + UCSI_OFF_VERSION, m->version);
        wr_le32(rsp + 12U + UCSI_OFF_CCI, cci_out);
        memcpy(rsp + 12U + UCSI_OFF_MESSAGE_IN, m->msg_in, sizeof(m->msg_in));
        wr_le32(rsp + 12U + blen, 0U);
        mock_push_rx(m, rsp, 12U + blen + 4U);
        return 0;
    }

    if (owner == PMIC_GLINK_OWNER_USBC && opcode == UC_UCSI_WRITE_BUF_REQ) {
        uint32_t exp_blen = m->buf_len ? m->buf_len : UCSI_BUF_V1_SIZE;
        if (len != 12U + exp_blen + 4U) {
            m->buf_len_violation = 1;
        }
        uint64_t ctrl = rd_le64(buf + 12U + UCSI_OFF_CONTROL);
        uint8_t cmd_id = (uint8_t)(ctrl & 0xFFU);
        if (m->cmd_count < 128) m->cmds[m->cmd_count++] = ctrl;

        if (m->awaiting_ack && cmd_id != UCSI_CMD_ACK_CC_CI &&
            cmd_id != UCSI_CMD_PPM_RESET && cmd_id != UCSI_CMD_CANCEL) {
            m->strict_ack_violation = 1;
            m->cci = UCSI_CCI_ERROR | UCSI_CCI_COMMAND_COMPLETE;
        } else if (cmd_id == UCSI_CMD_SET_NTFY_ENABLE && ctrl == UCSI_CMD_SET_NTFY_ENABLE &&
                   (m->cci & UCSI_CCI_RESET_COMPLETE)) {
            m->cci = UCSI_CCI_COMMAND_COMPLETE;
        } else if (cmd_id == UCSI_CMD_PPM_RESET) {
            m->reset_count++;
            m->awaiting_ack = 0;
            m->pending_conn_change = 0;
            m->cci = UCSI_CCI_RESET_COMPLETE;
        } else if (cmd_id == UCSI_CMD_CANCEL) {
            m->cancel_count++;
            m->awaiting_ack = 1;
            m->cci = UCSI_CCI_CANCEL_COMPLETE;
        } else if (cmd_id == UCSI_CMD_ACK_CC_CI) {
            int ack_ci = (ctrl & UCSI_ACK_CONNECTOR_CHANGE) ? 1 : 0;
            int ack_cc = (ctrl & UCSI_ACK_COMMAND_COMPLETE) ? 1 : 0;
            if ((ack_cc && ack_ci) || (!ack_cc && !ack_ci) ||
                (ack_ci && !m->pending_conn_change) ||
                (ack_cc && !m->awaiting_ack)) {
                m->strict_ack_violation = 1;
                m->cci = UCSI_CCI_ERROR | UCSI_CCI_COMMAND_COMPLETE;
            } else if (ack_cc) {
                m->ack_cc_count++;
                m->awaiting_ack = 0;
                m->cci = UCSI_CCI_ACK_COMPLETE;
            } else {
                m->ack_ci_count++;
                m->pending_conn_change = 0;
                if (m->keep_conn_change_until_ack) {
                    m->conn_status &= 0xFFFF0000U;
                }
                m->cci = UCSI_CCI_ACK_COMPLETE;
            }
        } else if (cmd_id == UCSI_CMD_SET_NTFY_ENABLE) {
            m->ntfy_enable_seen++;
            if (m->raise_conn_change_on_ntfy2 && m->ntfy_enable_seen == 2) {
                m->pending_conn_change = 1;
            }
            m->awaiting_ack = 1;
            m->cci = UCSI_CCI_COMMAND_COMPLETE;
        } else if (cmd_id == UCSI_CMD_GET_CAPABILITY) {
            m->awaiting_ack = 1;
            memset(m->msg_in, 0, sizeof(m->msg_in));
            wr_le32(m->msg_in + 0, 0x00004146U);
            m->msg_in[4] = 1U;
            wr_le16(m->msg_in + 5, (uint16_t)(UCSI_CAP_PDO_DETAILS | UCSI_CAP_ALT_MODE_DETAILS));
            m->cci = UCSI_CCI_COMMAND_COMPLETE | (16U << 8);
        } else if (cmd_id == UCSI_CMD_GET_CONNECTOR_CAP) {
            m->awaiting_ack = 1;
            memset(m->msg_in, 0, sizeof(m->msg_in));
            wr_le32(m->msg_in + 0, 0x000000FFU);
            m->cci = UCSI_CCI_COMMAND_COMPLETE | (4U << 8);
        } else if (cmd_id == UCSI_CMD_GET_CONNECTOR_STATUS) {
            m->awaiting_ack = 1;
            memset(m->msg_in, 0, sizeof(m->msg_in));
            wr_le32(m->msg_in + 0, m->conn_status);
            if (!m->keep_conn_change_until_ack) {
                m->conn_status &= 0xFFFF0000U; /* clear status-change bits on read */
            }
            m->cci = UCSI_CCI_COMMAND_COMPLETE | (9U << 8);
        } else if (cmd_id == UCSI_CMD_SET_UOR) {
            assert(ctrl == UCSI_CMD_SET_UOR_DFP(1U));
            m->set_uor_count++;
            m->set_uor_time_ms = m->now_ms;
            /* Partner switches from DFP (1) to UFP (2) */
            m->conn_status = (m->conn_status & ~(7U << 29)) | ((uint32_t)UCSI_PARTNER_UFP << 29);
            m->awaiting_ack = 1;
            if (m->set_uor_busy_once > 0) {
                m->set_uor_busy_once--;
                m->cci = UCSI_CCI_BUSY;
            } else {
                m->cci = UCSI_CCI_COMMAND_COMPLETE;
            }
        } else {
            m->cci = UCSI_CCI_ERROR | UCSI_CCI_COMMAND_COMPLETE;
        }

        uint8_t rsp[16];
        memset(rsp, 0, sizeof(rsp));
        wr_le32(rsp + 0, PMIC_GLINK_OWNER_USBC);
        wr_le32(rsp + 4, PMIC_GLINK_REQ_RESP);
        wr_le32(rsp + 8, UC_UCSI_WRITE_BUF_REQ);
        wr_le32(rsp + 12, 0U);
        mock_push_rx(m, rsp, sizeof(rsp));
        return 0;
    }

    return -1;
}

static uint64_t mock_now(void *ctx) {
    return ((MockEnv *)ctx)->now_ms;
}

static void init_ops(BM_IO_OPS *ops, MockEnv *m) {
    memset(ops, 0, sizeof(*ops));
    ops->ctx      = m;
    ops->send_pkt = mock_send;
    ops->now_ms   = mock_now;
}

/* Pump the non-blocking reactor forward by advancing virtual clock step by step */
static void pump_reactor(BM_CLIENT *cli, MockEnv *m, WINSHENG_BATTMGR_SNAPSHOT *snap,
                         uint64_t duration_ms, int *snap_updates) {
    uint64_t end_ms = m->now_ms + duration_ms;
    for (int guard = 0; guard < 20000; guard++) {
        while (m->rx_head != m->rx_tail) {
            uint8_t pkt[640];
            uint32_t n = m->rx_len[m->rx_head];
            memcpy(pkt, m->rx_q[m->rx_head], n);
            m->rx_head = (m->rx_head + 1) % MOCK_RX_CAP;
            bm_reactor_on_packet(cli, pkt, n, m->now_ms);
        }
        int upd = 0;
        uint32_t w = bm_reactor_tick(cli, snap, m->now_ms, 0, &upd);
        if (upd && snap_updates) (*snap_updates)++;
        if (m->rx_head != m->rx_tail) continue;
        if (m->now_ms >= end_ms) break;
        uint64_t step = (w > 0U) ? (uint64_t)w : 1ULL;
        if (m->now_ms + step > end_ms) step = end_ms - m->now_ms;
        m->now_ms += step;
    }
}

/* ============================================================================
 * Test 1: Strict UCSI 6.5.4 init (528B & 48B), NO proactive PAN_EN, unsolicited PAN ACK
 * ========================================================================== */
static void test_ucsi_strict_654_and_no_pan_en(void) {
    MockEnv m;
    memset(&m, 0, sizeof(m));
    m.version = 0x0200U;
    m.buf_len = UCSI_BUF_V2_SIZE;
    m.cci     = UCSI_CCI_RESET_COMPLETE;
    m.conn_status = 0x0000C123U;
    m.fg_auth[0] = 1U;
    m.fg_auth[1] = 1U;

    BM_IO_OPS ops;
    init_ops(&ops, &m);
    BM_CLIENT cli;
    bm_client_init(&cli, &ops);
    bm_reactor_start(&cli, m.now_ms);

    WINSHENG_BATTMGR_SNAPSHOT snap;
    memset(&snap, 0, sizeof(snap));
    pump_reactor(&cli, &m, &snap, 200ULL, NULL);

    assert(m.strict_ack_violation == 0);
    assert(m.buf_len_violation == 0);
    assert(m.pan_en_count == 0); /* NEVER proactively write ALTMODE_PAN_EN */
    assert(m.reset_count == 1);
    assert(cli.ucsi_ready == 1);
    assert(cli.ucsi_version == 0x0200U);
    assert(cli.ucsi_buf_len == UCSI_BUF_V2_SIZE);
    assert(cli.ucsi_num_connectors == 1U);
    assert(cli.ucsi_last_conn_cap == 0x000000FFU);
    assert(cli.ucsi_last_conn_stat == 0x0000C123U);
    assert(m.cmd_count == 12);
    assert(m.cmds[0] == UCSI_CMD_SET_NTFY_ENABLE);
    assert(m.cmds[1] == UCSI_CMD_PPM_RESET);
    assert(m.cmds[2] == (UCSI_CMD_SET_NTFY_ENABLE | UCSI_NTFY_CMD_COMPLETE | UCSI_NTFY_ERROR));
    assert(m.cmds[3] == (UCSI_CMD_ACK_CC_CI | UCSI_ACK_COMMAND_COMPLETE));
    assert(m.cmds[8] == (UCSI_CMD_GET_CONNECTOR_STATUS | (1ULL << 16)));
    assert(m.cmds[9] == (UCSI_CMD_ACK_CC_CI | UCSI_ACK_COMMAND_COMPLETE));
    assert(m.cmds[10] == (UCSI_CMD_SET_NTFY_ENABLE | bm_ucsi_supported_ntfy(0x0200U, cli.ucsi_features)));
    assert(m.cmds[11] == (UCSI_CMD_ACK_CC_CI | UCSI_ACK_COMMAND_COMPLETE));
    assert(m.ack_cc_count == 5);
    assert(m.ack_ci_count == 0);

    /* Async connector change via [UCSI-IND]: must issue GET_CONNECTOR_STATUS + ACK_CC, then separate ACK_CI */
    m.pending_conn_change = 1;
    m.cci = 0U;
    mock_push_ucsi_ind(&m);
    pump_reactor(&cli, &m, &snap, 50ULL, NULL);
    assert(m.strict_ack_violation == 0);
    assert(m.pending_conn_change == 0);
    assert(m.cmd_count == 15);
    assert(m.cmds[12] == (UCSI_CMD_GET_CONNECTOR_STATUS | (1ULL << 16)));
    assert(m.cmds[13] == (UCSI_CMD_ACK_CC_CI | UCSI_ACK_COMMAND_COMPLETE));
    assert(m.cmds[14] == (UCSI_CMD_ACK_CC_CI | UCSI_ACK_CONNECTOR_CHANGE));
    assert(m.ack_cc_count == 6);
    assert(m.ack_ci_count == 1);

    /* Unsolicited Altmode PAN indication still gets cleanly ACKed */
    mock_push_pan_ind(&m, 0U);
    pump_reactor(&cli, &m, &snap, 50ULL, NULL);
    assert(m.pan_ack_count == 1);

    /* UCSI_CCI_BUSY masks connector bits: ZERO commands emitted */
    m.cci = UCSI_CCI_BUSY | (1U << 1);
    mock_push_ucsi_ind(&m);
    pump_reactor(&cli, &m, &snap, 50ULL, NULL);
    assert(m.cmd_count == 15);
    assert(m.strict_ack_violation == 0);

    /* Also test 48B buffer (v1.1 & mismatched v2.0) + init pending connector drain */
    const uint16_t vers[2] = { 0x0110U, 0x0200U };
    for (int i = 0; i < 2; i++) {
        memset(&m, 0, sizeof(m));
        m.version = vers[i];
        m.buf_len = UCSI_BUF_V1_SIZE;
        m.raise_conn_change_on_ntfy2 = 1;
        m.fg_auth[0] = 1U;
        m.fg_auth[1] = 1U;
        init_ops(&ops, &m);
        bm_client_init(&cli, &ops);
        bm_reactor_start(&cli, m.now_ms);
        pump_reactor(&cli, &m, &snap, 200ULL, NULL);
        assert(m.strict_ack_violation == 0);
        assert(m.buf_len_violation == 0);
        assert(cli.ucsi_ready == 1);
        assert(cli.ucsi_buf_len == UCSI_BUF_V1_SIZE);
        assert(m.pending_conn_change == 0);
        assert(m.ack_cc_count == 6);
        assert(m.ack_ci_count == 1);
    }
}

/* ============================================================================
 * Test 2: Full 120W MiPPS End-to-End Ordering + Concurrent UCSI IND + Non-Fatal Reverse
 * ========================================================================== */
static void test_mipps_120w_full_ordering_and_concurrent_ucsi(void) {
    for (int fail_rev = 0; fail_rev < 2; fail_rev++) {
        MockEnv m;
        memset(&m, 0, sizeof(m));
        m.version = 0x0200U;
        m.buf_len = UCSI_BUF_V2_SIZE;
        m.usb_online = 1U;
        m.usb_type = WINSHENG_USB_TYPE_SDP;       /* Real Xiaomi firmware reports UsbType=1 while RealType=6! */
        m.usb_adap_type = WINSHENG_USB_TYPE_PD;
        m.usb_ulim_ua = 1200000U;
        m.real_type = 0U;                          /* Boot #2 scenario: starts Type-C 3.0A, NOT PD yet */
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_TYPEC_3_0A, 1, 0, 0, 0, 0);
        m.fg_auth[0] = 0U;
        m.fg_auth[1] = 0U;
        m.pdo2 = 0x00019096U;
        m.svid = XM_MIPPS_SVID;
        m.svid_requires_host_role = 1;             /* SVID only visible AFTER UCSI SET_UOR(DFP)! */
        m.adapter_id = 0x01020304U;
        m.fail_reverse_auth = fail_rev;
        m.inject_ind_on_vdm4 = 1;                  /* Inject UCSI connector change right during VDM4! */

        BM_IO_OPS ops;
        init_ops(&ops, &m);
        BM_CLIENT cli;
        bm_client_init(&cli, &ops);
        bm_reactor_set_fixed_seed(&cli, 2);        /* Uses kTestMippsKey2 */
        bm_reactor_start(&cli, m.now_ms);

        WINSHENG_BATTMGR_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));

        /* Run 4000ms: Dual-FG auth (FG1 1.4s + FG2 1.4s + 0.5s settle) must finish,
         * while MiPPS MUST NOT start yet because opmode==5 (Type-C 3.0A, not PD)! */
        pump_reactor(&cli, &m, &snap, 4000ULL, NULL);
        assert(cli.fg_auth_done == 1);
        assert(m.fg_auth[0] == 1U && m.fg_auth[1] == 1U);
        assert(m.set_uor_count == 0);
        assert(m.vdm_write_count == 0);
        assert(m.icl_write_count == 0);            /* NEVER touch ICL on PD/Type-C! */

        /* Now charger finishes PD negotiation: opmode=3 (PD), partner=1 (DFP) */
        m.real_type = WINSHENG_USB_TYPE_PD;
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, 0);
        m.pending_conn_change = 1;
        mock_push_ucsi_ind(&m);

        /* Run 6000ms: must execute PDO2 -> SET_UOR(DFP) -> 200ms -> SVID(0x2717) -> VDM 1..5 ->
         * Reverse(8) -> RemoveComp -> PdVerified=1, AND concurrently ACK the injected UCSI IND! */
        pump_reactor(&cli, &m, &snap, 6000ULL, NULL);
        assert(m.strict_ack_violation == 0);
        assert(m.pdo2_read_count >= 1U);
        assert(m.set_uor_count == 1);
        assert(m.svid_read_count >= 1U);
        /* Verify SVID read waited at least 200ms after SET_UOR Host swap! */
        assert(m.first_svid_read_ms >= m.set_uor_time_ms + 200ULL);
        assert(m.pending_conn_change == 0);        /* Concurrent UCSI IND during VDM4 was ACKed! */
        assert(m.ack_ci_count >= 2);
        assert(m.pd_verified == 1U);
        assert(m.fastchg_mode == 1U);
        assert(snap.PdVerified == 1U);
        assert(snap.PowerMaxW == 120U);
        assert(m.reverse_auth_matched == 1);
        assert(cli.mipps_rev_ok == (fail_rev ? 0 : 1));
        assert(m.icl_write_count == 0);
    }
}

/* ============================================================================
 * Test 3: PDO2==0 exits without SET_UOR; Non-Xiaomi SVID exits without VDM
 * ========================================================================== */
static void test_pdo2_zero_and_non_xiaomi_svid_guards(void) {
    /* Case A: PDO2 == 0 -> 5 tries, ZERO SET_UOR, ZERO VDM */
    {
        MockEnv m;
        memset(&m, 0, sizeof(m));
        m.version = 0x0200U;
        m.buf_len = UCSI_BUF_V2_SIZE;
        m.usb_online = 1U;
        m.real_type = WINSHENG_USB_TYPE_PD;
        m.usb_adap_type = WINSHENG_USB_TYPE_PD;
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, 0);
        m.fg_auth[0] = 1U;
        m.fg_auth[1] = 1U;
        m.pdo2 = 0U;
        m.svid = XM_MIPPS_SVID;

        BM_IO_OPS ops;
        init_ops(&ops, &m);
        BM_CLIENT cli;
        bm_client_init(&cli, &ops);
        bm_reactor_start(&cli, m.now_ms);
        WINSHENG_BATTMGR_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));

        pump_reactor(&cli, &m, &snap, 5000ULL, NULL);
        assert(m.pdo2_read_count >= 5U);
        assert(m.set_uor_count == 0);
        assert(m.vdm_write_count == 0);
        assert(cli.auth_state == AUTH_ST_IDLE);
    }

    /* Case B: PDO2 != 0, SVID == 0x1234 -> SET_UOR allowed, ZERO VDM writes */
    {
        MockEnv m;
        memset(&m, 0, sizeof(m));
        m.version = 0x0200U;
        m.buf_len = UCSI_BUF_V2_SIZE;
        m.usb_online = 1U;
        m.real_type = WINSHENG_USB_TYPE_PD;
        m.usb_adap_type = WINSHENG_USB_TYPE_PD;
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, 0);
        m.fg_auth[0] = 1U;
        m.fg_auth[1] = 1U;
        m.pdo2 = 0x00019096U;
        m.svid = 0x1234U;

        BM_IO_OPS ops;
        init_ops(&ops, &m);
        BM_CLIENT cli;
        bm_client_init(&cli, &ops);
        bm_reactor_start(&cli, m.now_ms);
        WINSHENG_BATTMGR_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));

        pump_reactor(&cli, &m, &snap, 3000ULL, NULL);
        assert(m.set_uor_count == 1);
        assert(m.svid_read_count >= 1U);
        assert(m.vdm_write_count == 0);
        assert(m.pd_verified == 0U);
        assert(cli.auth_state == AUTH_ST_IDLE);
    }
}

/* ============================================================================
 * Test 4: Mid-MiPPS Disconnect Cancellation & Clean Replug Authentication
 * ========================================================================== */
static void test_disconnect_cancellation_and_replug(void) {
    MockEnv m;
    memset(&m, 0, sizeof(m));
    m.version = 0x0200U;
    m.buf_len = UCSI_BUF_V2_SIZE;
    m.usb_online = 1U;
    m.real_type = WINSHENG_USB_TYPE_PD_PPS;
    m.usb_adap_type = WINSHENG_USB_TYPE_PD_PPS;
    m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, 0);
    m.fg_auth[0] = 1U;
    m.fg_auth[1] = 1U;
    m.pdo2 = 0x00019096U;
    m.svid = XM_MIPPS_SVID;
    m.adapter_id = 0xCAFEBABEU;
    m.inject_disconnect_on_vdm4 = 1;

    BM_IO_OPS ops;
    init_ops(&ops, &m);
    BM_CLIENT cli;
    bm_client_init(&cli, &ops);
    bm_reactor_set_fixed_seed(&cli, 2);
    bm_reactor_start(&cli, m.now_ms);
    WINSHENG_BATTMGR_SNAPSHOT snap;
    memset(&snap, 0, sizeof(snap));

    pump_reactor(&cli, &m, &snap, 2000ULL, NULL);
    assert(cli.ucsi_connected == 0U);
    assert(cli.auth_state == AUTH_ST_IDLE);
    assert(m.pd_verified == 0U);

    /* Replug charger -> fresh attach_gen -> completes full 120W MiPPS cleanly! */
    m.usb_online = 1U;
    m.uvdm_state = 0U;
    m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, UCSI_CONSTAT_CHANGE_CONNECT);
    m.pending_conn_change = 1;
    mock_push_ucsi_ind(&m);

    pump_reactor(&cli, &m, &snap, 5000ULL, NULL);
    assert(m.strict_ack_violation == 0);
    assert(m.pd_verified == 1U);
    assert(snap.PdVerified == 1U);
    assert(snap.PowerMaxW == 120U);
}

/* ============================================================================
 * Test 5: Host SDP/CDP ICL Policy, Stale Retention on Timeout/Error, Keyboard Coalescing
 * ========================================================================== */
static void test_sdp_cdp_icl_stale_retention_and_kbd(void) {
    /* SDP -> 900mA, max 3 attempts if firmware doesn't reflect */
    {
        MockEnv m;
        memset(&m, 0, sizeof(m));
        m.version = 0x0200U;
        m.buf_len = UCSI_BUF_V2_SIZE;
        m.usb_online = 1U;
        m.usb_type = WINSHENG_USB_TYPE_SDP;
        m.usb_adap_type = WINSHENG_USB_TYPE_SDP;
        m.real_type = WINSHENG_USB_TYPE_SDP;
        m.usb_ulim_ua = 500000U;
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_DEFAULT, 1, 0, 1, UCSI_PARTNER_DFP, 0);
        m.fg_auth[0] = 1U;
        m.fg_auth[1] = 1U;
        m.icl_reflect_write = 0; /* force retries to verify 3-try cap */

        BM_IO_OPS ops;
        init_ops(&ops, &m);
        BM_CLIENT cli;
        bm_client_init(&cli, &ops);
        bm_reactor_start(&cli, m.now_ms);
        WINSHENG_BATTMGR_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));

        pump_reactor(&cli, &m, &snap, 25000ULL, NULL);
        assert(m.icl_write_count == 3);
        assert(m.last_icl_written_ua == 900000U);
        assert(m.set_uor_count == 0);
    }

    /* CDP -> 1500mA once when reflected */
    {
        MockEnv m;
        memset(&m, 0, sizeof(m));
        m.version = 0x0200U;
        m.buf_len = UCSI_BUF_V2_SIZE;
        m.usb_online = 1U;
        m.usb_type = WINSHENG_USB_TYPE_CDP;
        m.usb_adap_type = WINSHENG_USB_TYPE_CDP;
        m.real_type = WINSHENG_USB_TYPE_CDP;
        m.usb_ulim_ua = 500000U;
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_BC, 1, 0, 1, UCSI_PARTNER_DFP, 0);
        m.fg_auth[0] = 1U;
        m.fg_auth[1] = 1U;
        m.icl_reflect_write = 1;
        m.input_suspend = 1U;

        BM_IO_OPS ops;
        init_ops(&ops, &m);
        BM_CLIENT cli;
        bm_client_init(&cli, &ops);
        bm_reactor_start(&cli, m.now_ms);
        WINSHENG_BATTMGR_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));

        /* Queue rapid keyboard toggles -> coalesced to final state (1) */
        bm_reactor_set_keyboard_plugin(&cli, 0);
        bm_reactor_set_keyboard_plugin(&cli, 1);

        pump_reactor(&cli, &m, &snap, 12000ULL, NULL);
        assert(m.icl_write_count == 1);
        assert(m.last_icl_written_ua == 1500000U);
        assert(m.kbd_plugin_writes == 1);
        assert(m.kbd_plugin_val == 1U);
        assert(cli.input_suspend == 1U);
        assert(snap.VoltageMv == 4120U);
        assert(snap.CurrentMa == 1500);

        /* Now inject timeout on VOLT_NOW and error on CURR_NOW -> must retain 4120mV / 1500mA! */
        m.drop_volt_prop = 1;
        m.error_curr_prop = 1;
        bm_reactor_request_refresh(&cli, 0);
        int updates = 0;
        pump_reactor(&cli, &m, &snap, 3500ULL, &updates);
        assert(updates >= 1);
        assert(cli.bm_timeout_count >= 1U);
        assert(cli.bm_err_count >= 2U);
        assert(snap.VoltageMv == 4120U);
        assert(snap.CurrentMa == 1500);
    }
}

/* ============================================================================
 * Test 6: Dual-FG Capacity Rounding, VDM Packing & RFC 2104 HMAC-SHA256
 * ========================================================================== */
static void test_dual_fg_and_vdm_crypto(void) {
    assert(bm_compute_dual_fg_percent(66000, 4627000, 72000, 4674000, 0, 1) == 1U);
    assert(bm_compute_dual_fg_percent(4627000, 4627000, 4674000, 4674000, 0, 1) == 100U);

    uint8_t be[16] = { 0,1,2,3, 4,5,6,7, 8,9,10,11, 12,13,14,15 };
    uint8_t wire[16], rt[16];
    bm_vdm_pack_be16_to_wire(be, wire);
    assert(wire[0] == 3 && wire[3] == 0);
    bm_vdm_unpack_wire_to_be16(wire, rt);
    assert(memcmp(be, rt, 16) == 0);

    uint8_t dig[32];
    bm_hmac_sha256((const uint8_t *)"key", 3, (const uint8_t *)"The quick brown fox jumps over the lazy dog", 43, dig);
    const uint8_t exp[32] = {
        0xf7,0xbc,0x83,0xf4,0x30,0x53,0x84,0x24,0xb1,0x32,0x98,0xe6,0xaa,0x6f,0xb1,0x43,
        0xef,0x4d,0x59,0xa1,0x49,0x46,0x17,0x59,0x97,0x47,0x9d,0xbc,0x2d,0x1a,0x3c,0xd8
    };
    assert(memcmp(dig, exp, 32) == 0);
}

/* ============================================================================
 * Test 7: UniXNU-sheng#174 AC Debounce, Non-PD Wattage, Health/SOH, NOTIF format
 * ========================================================================== */
static void test_pr174_ac_debounce_nonpd_watts_health_soh(void) {
    /* 1. Direct unit check of non-PD wattage sanity (UniXNU-sheng#147) */
    {
        WINSHENG_BATTMGR_SNAPSHOT ws;
        memset(&ws, 0, sizeof(ws));
        ws.UsbOnline = 1U;
        ws.RealType = WINSHENG_USB_TYPE_SDP; ws.UsbVoltageMv = 5000U; ws.UsbCurrentMa = 900U; ws.UsbInputLimitMa = 900U;
        assert(bm_compute_adapter_watts(&ws, 33U) == 5U);
        ws.RealType = WINSHENG_USB_TYPE_DCP; ws.UsbVoltageMv = 5000U; ws.UsbCurrentMa = 0U; ws.UsbInputLimitMa = 2000U;
        assert(bm_compute_adapter_watts(&ws, 33U) == 10U);
        ws.RealType = WINSHENG_USB_TYPE_PD_PPS; ws.UsbVoltageMv = 9000U; ws.UsbCurrentMa = 1000U; ws.UsbInputLimitMa = 3000U;
        assert(bm_compute_adapter_watts(&ws, 120U) == 120U);
        ws.RealType = WINSHENG_USB_TYPE_PD; ws.UsbVoltageMv = 9000U; ws.UsbCurrentMa = 2000U; ws.UsbInputLimitMa = 3000U;
        assert(bm_compute_adapter_watts(&ws, 0U) == 27U);
        ws.UsbInputLimitMa = 0U;
        assert(bm_compute_adapter_watts(&ws, 0U) == 18U);
    }

    /* 2. Live reactor test: NOTIF wire format, Health/SOH, Non-PD wattage, AC debounce */
    MockEnv m;
    memset(&m, 0, sizeof(m));
    m.version = 0x0200U;
    m.buf_len = UCSI_BUF_V2_SIZE;
    m.usb_online = 1U;
    m.usb_type = WINSHENG_USB_TYPE_SDP;
    m.usb_adap_type = WINSHENG_USB_TYPE_SDP;
    m.real_type = WINSHENG_USB_TYPE_SDP;
    m.usb_volt_override_uv = 5000000U;
    m.usb_curr_override_ua = 900000U;
    m.usb_ulim_ua = 900000U;
    m.power_max = 33U; /* stale firmware 33W on 5V Mac USB */
    m.batt_health = 1U; /* Good */
    m.batt_soh = 94U;
    m.fg_auth[0] = 1U;
    m.fg_auth[1] = 1U;
    m.conn_status = make_conn_status(UCSI_PWR_OPMODE_DEFAULT, 1, 0, 1, UCSI_PARTNER_DFP, 0);

    BM_IO_OPS ops;
    init_ops(&ops, &m);
    BM_CLIENT cli;
    bm_client_init(&cli, &ops);
    bm_reactor_start(&cli, m.now_ms);
    WINSHENG_BATTMGR_SNAPSHOT snap;
    memset(&snap, 0, sizeof(snap));

    pump_reactor(&cli, &m, &snap, 2000ULL, NULL);
    assert(m.notif_req_count >= 1);
    assert(m.notif_req_bad == 0);
    assert(m.input_suspend_write_count == 0);
    assert(snap.Version == WINSHENG_BATTMGR_VERSION);
    assert(snap.UsbOnline == 1U);
    assert(snap.PowerMaxW == 5U); /* 5V * 0.9A = 4.5W -> 5W, overriding stale 33W */
    assert((snap.ValidMask & WINSHENG_BM_VALID_HEALTH) != 0U);
    assert(snap.Health == 1U);
    assert(snap.SohPercent == 94U);

    /* Transient 1->0 glitch without UCSI disconnect: first read MUST hold UsbOnline==1 */
    m.usb_online = 0U;
    bm_reactor_request_refresh(&cli, 0);
    pump_reactor(&cli, &m, &snap, 200ULL, NULL);
    assert(snap.UsbOnline == 1U);
    assert(cli.ac_zero_streak == 1U);

    /* Recovers before 2nd confirmation -> clears debounce, stays online */
    m.usb_online = 1U;
    pump_reactor(&cli, &m, &snap, 600ULL, NULL);
    assert(snap.UsbOnline == 1U);
    assert(cli.ac_zero_streak == 0U);

    /* Real dropout without UCSI disconnect -> confirmed after 2 spaced (>=450ms) reads */
    m.usb_online = 0U;
    bm_reactor_request_refresh(&cli, 0);
    pump_reactor(&cli, &m, &snap, 200ULL, NULL);
    assert(snap.UsbOnline == 1U);
    pump_reactor(&cli, &m, &snap, 650ULL, NULL);
    assert(snap.UsbOnline == 0U);

    /* Immediate 0->1 recovery on next refresh */
    m.usb_online = 1U;
    bm_reactor_request_refresh(&cli, 0);
    pump_reactor(&cli, &m, &snap, 200ULL, NULL);
    assert(snap.UsbOnline == 1U);

    /* Explicit UCSI disconnect bypasses debounce immediately */
    m.usb_online = 0U;
    m.conn_status = make_conn_status(0, 0, 0, 0, 0, UCSI_CONSTAT_CHANGE_CONNECT);
    m.pending_conn_change = 1;
    mock_push_ucsi_ind(&m);
    pump_reactor(&cli, &m, &snap, 200ULL, NULL);
    assert(cli.ucsi_connected == 0U);
    assert(snap.UsbOnline == 0U);
}

/* ============================================================================
 * Test 8: UniXNU-sheng#174 SM8550 smart_chg (0x70) Opt-In Bypass State Machine
 * ========================================================================== */
static void test_pr174_smart_chg_bypass_state_machine(void) {
    /* Case A: Default (charge_limit_pct == 0) -> ZERO writes to 0x70 */
    {
        MockEnv m;
        memset(&m, 0, sizeof(m));
        m.version = 0x0200U;
        m.buf_len = UCSI_BUF_V2_SIZE;
        m.usb_online = 1U;
        m.fg_auth[0] = 1U;
        m.fg_auth[1] = 1U;
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, 0);

        BM_IO_OPS ops;
        init_ops(&ops, &m);
        BM_CLIENT cli;
        bm_client_init(&cli, &ops);
        bm_reactor_start(&cli, m.now_ms);
        WINSHENG_BATTMGR_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));
        pump_reactor(&cli, &m, &snap, 3000ULL, NULL);
        assert(m.smart_chg_writes == 0);
        assert(snap.ChargeInhibited == 0U);
    }

    /* Case B: NAV unsupported -> auto-fallback to GLOBAL (0x11), ChargeInhibited honest,
     *         zero writes across unplug/replug, re-apply on ADSP reset, supersede 80->85, two-stage disable */
    {
        MockEnv m;
        memset(&m, 0, sizeof(m));
        m.version = 0x0200U;
        m.buf_len = UCSI_BUF_V2_SIZE;
        m.usb_online = 1U;
        m.fg_auth[0] = 1U;
        m.fg_auth[1] = 1U;
        m.smart_chg_nav_unsupported = 1;
        m.batt_curr_override_en = 1;
        m.batt_curr_override_ua = -50000; /* +50mA <= 150mA => ChargeInhibited = 1 */
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, 0);

        BM_IO_OPS ops;
        init_ops(&ops, &m);
        BM_CLIENT cli;
        bm_client_init(&cli, &ops);
        bm_reactor_set_charge_limit(&cli, 80U);
        bm_reactor_start(&cli, m.now_ms);
        WINSHENG_BATTMGR_SNAPSHOT snap;
        memset(&snap, 0, sizeof(snap));

        pump_reactor(&cli, &m, &snap, 4000ULL, NULL);
        /* Tried NAV (80<<16)|0x03 first, read back 0, fell back to GLOBAL (80<<16)|0x11 */
        assert(m.smart_chg_writes == 2);
        assert(m.smart_chg_write_log[0] == ((80U << 16) | 0x03U));
        assert(m.smart_chg_write_log[1] == ((80U << 16) | 0x11U));
        assert(m.smart_chg_val == ((80U << 16) | 0x11U));
        assert(snap.SmartChgRaw == ((80U << 16) | 0x11U));
        /* Below threshold (65% < 80%): ChargeInhibited must stay 0 even at +50mA */
        assert(snap.Percent < 80U);
        assert(snap.ChargeInhibited == 0U);

        /* At/above threshold (82% >= 80%) and <= 150mA -> ChargeInhibited == 1 */
        m.fg1_rm_override = 3800000U;
        m.fg2_rm_override = 3850000U;
        bm_reactor_request_refresh(&cli, 0);
        pump_reactor(&cli, &m, &snap, 500ULL, NULL);
        assert(snap.Percent >= 80U);
        assert(snap.ChargeInhibited == 1U);

        /* When actively charging (+1500mA > 150mA), ChargeInhibited must be 0 even >= 80% */
        m.batt_curr_override_ua = -1500000;
        bm_reactor_request_refresh(&cli, 0);
        pump_reactor(&cli, &m, &snap, 500ULL, NULL);
        assert(snap.ChargeInhibited == 0U);
        assert(m.smart_chg_writes == 2);

        /* Unplug & replug: ZERO extra smart_chg writes! */
        m.usb_online = 0U;
        m.conn_status = make_conn_status(0, 0, 0, 0, 0, UCSI_CONSTAT_CHANGE_CONNECT);
        m.pending_conn_change = 1;
        mock_push_ucsi_ind(&m);
        pump_reactor(&cli, &m, &snap, 1000ULL, NULL);
        assert(snap.UsbOnline == 0U);
        assert(m.smart_chg_writes == 2);

        m.usb_online = 1U;
        m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, UCSI_CONSTAT_CHANGE_CONNECT);
        m.pending_conn_change = 1;
        mock_push_ucsi_ind(&m);
        pump_reactor(&cli, &m, &snap, 1000ULL, NULL);
        assert(snap.UsbOnline == 1U);
        assert(m.smart_chg_writes == 2);

        /* ADSP resets smart_chg to 0 while online -> re-applies once (using cached GLOBAL mode) */
        m.smart_chg_val = 0U;
        bm_reactor_request_refresh(&cli, 0);
        pump_reactor(&cli, &m, &snap, 2000ULL, NULL);
        assert(m.smart_chg_writes == 3);
        assert(m.smart_chg_write_log[2] == ((80U << 16) | 0x11U));
        assert(m.smart_chg_val == ((80U << 16) | 0x11U));

        /* Update threshold 80 -> 85 */
        bm_reactor_set_charge_limit(&cli, 85U);
        pump_reactor(&cli, &m, &snap, 2000ULL, NULL);
        assert(m.smart_chg_writes == 4);
        assert(m.smart_chg_write_log[3] == ((85U << 16) | 0x11U));

        /* Two-stage disable: 0x10 (GLOBAL disable) then 0x00 (clear) */
        bm_reactor_set_charge_limit(&cli, 0U);
        pump_reactor(&cli, &m, &snap, 2500ULL, NULL);
        assert(m.smart_chg_writes == 6);
        assert(m.smart_chg_write_log[4] == 0x10U);
        assert(m.smart_chg_write_log[5] == 0x00U);
        assert(m.smart_chg_val == 0U);
        assert(snap.ChargeInhibited == 0U);
    }
}

/* ============================================================================
 * Test 9: FG1 Delay / Never-Write-0 / Late Retry + UCSI Delay + Latch Dedup
 * ========================================================================== */
static void test_fg1_delay_no_zero_write_late_retry_and_ucsi_delay_latch(void) {
    /* 1. UCSI 1.10 with features==0 preserves full base notification mask (UniXNU QcomUcsi.h) */
    assert(bm_ucsi_supported_ntfy(0x0110U, 0x0000U) == 0xdbe70000ULL);
    assert(bm_ucsi_supported_ntfy(0x0200U, 0x0000U) == (0xdbe70000ULL | UCSI_NTFY_SINK_PATH_STS_CHANGE));

    /* 2. Delayed UCSI start (1500ms), delayed FG1 start (2500ms), FG1 mismatch never writes 0,
     *    late retry recovers FG1 cleanly, and connect_change_latched deduplicates attach_gen. */
    MockEnv m;
    memset(&m, 0, sizeof(m));
    m.now_ms = 100ULL;
    m.version = 0x0200U;
    m.buf_len = UCSI_BUF_V2_SIZE;
    m.usb_online = 0U;
    m.fg_auth[0] = 0U;
    m.fg_auth[1] = 0U;
    m.fg1_corrupt_left = 10; /* Fail all 10 boot-time FG1 attempts; 11th (late retry) succeeds */
    m.keep_conn_change_until_ack = 1;
    m.conn_status = make_conn_status(0, 0, 0, 0, 0, 0);

    BM_IO_OPS ops;
    init_ops(&ops, &m);
    BM_CLIENT cli;
    bm_client_init(&cli, &ops);
    bm_reactor_set_fixed_seed(&cli, 7);
    bm_reactor_set_ucsi_delay(&cli, 1500U);
    bm_reactor_set_fg_init_delay(&cli, 2500U);
    bm_reactor_start(&cli, m.now_ms);
    WINSHENG_BATTMGR_SNAPSHOT snap;
    memset(&snap, 0, sizeof(snap));

    /* At +1200ms: battmgr refresh has already run, UCSI has NOT started yet, FG1 has NOT started yet */
    pump_reactor(&cli, &m, &snap, 1200ULL, NULL);
    assert(m.ucsi_first_read_ms == 0ULL);
    assert(m.fg1_first_digest_ms == 0ULL);
    assert(snap.Percent == 65U);

    /* Advance past 1500ms and 2500ms (10 failed FG1 tries x 1600ms + 500ms settle + 1400ms FG2 = ~20.4s):
     * UCSI starts >= 1600ms, FG1 starts >= 2600ms, NEVER writes 0, and FG2 still succeeds! */
    pump_reactor(&cli, &m, &snap, 21000ULL, NULL);
    assert(m.ucsi_first_read_ms >= 1600ULL);
    assert(m.fg1_first_digest_ms >= 2600ULL);
    assert(m.fg_auth_zero_writes == 0);
    assert(m.fg_auth[0] == 0U);
    assert(m.fg_auth[1] == 1U);
    assert(cli.fg_failed[0] == 1U);

    /* Attach charger with persistent CONNECT_CHANGE until ACK_CI:
     *  - attach_gen bumps at least by 1 (UCSI connect and UsbOnline 0->1 edge may
     *    both bump under the #14 unconditional-replug rule; duplicates tolerated)
     *  - late FG1 retry fires and recovers FG1 (fg1_corrupt_left == 0 now)! */
    uint32_t gen_before = cli.attach_gen;
    m.usb_online = 1U;
    m.conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, UCSI_CONSTAT_CHANGE_CONNECT);
    m.pending_conn_change = 1;
    mock_push_ucsi_ind(&m);

    pump_reactor(&cli, &m, &snap, 5000ULL, NULL);
    assert(m.strict_ack_violation == 0);
    assert(cli.attach_gen >= gen_before + 1U);
    assert(m.fg_auth_zero_writes == 0);
    assert(m.fg_auth[0] == 1U);
    assert(m.fg_auth[1] == 1U);
    assert(snap.Authentic == 1U);
    assert(snap.SlaveAuthentic == 1U);
}

static void test_power_poll_caps_and_adaptive_pump_timer(void) {
    /* 1. Idle GLink poll cap: in-flight RPCs always stay fast (5ms); busy state machines stay 20ms */
    assert(bm_compute_idle_poll_cap_ms(1, 0, 0, 0) == 5U);
    assert(bm_compute_idle_poll_cap_ms(1, 0, 1, 1) == 5U);
    assert(bm_compute_idle_poll_cap_ms(0, 1, 0, 0) == 20U);
    assert(bm_compute_idle_poll_cap_ms(0, 1, 1, 1) == 20U);

    /* 2. With verified hardware IPCC LPASS IRQ: 5s screen-on, 30s screen-off */
    assert(bm_compute_idle_poll_cap_ms(0, 0, 0, 1) == 5000U);
    assert(bm_compute_idle_poll_cap_ms(0, 0, 1, 1) == 30000U);

    /* 3. Without ACPI IPCC IRQ (older UEFI fallback): 500ms screen-on, 2000ms screen-off */
    assert(bm_compute_idle_poll_cap_ms(0, 0, 0, 0) == 500U);
    assert(bm_compute_idle_poll_cap_ms(0, 0, 1, 0) == 2000U);

    /* 4. Audio DMA pump timer (no IPCC IRQ):
     *    2ms chunks (384B @ 192B/ms) x 4 in-flight -> 3ms full, 2ms @ 3, 1.5ms @ 2, 1ms underrun shield */
    assert(bm_compute_pump_wait_100ns(384U, 192U, 4U, 4U, 0) == 30000LL);
    assert(bm_compute_pump_wait_100ns(384U, 192U, 3U, 4U, 0) == 20000LL);
    assert(bm_compute_pump_wait_100ns(384U, 192U, 2U, 4U, 0) == 15000LL);
    assert(bm_compute_pump_wait_100ns(384U, 192U, 1U, 4U, 0) == 10000LL);
    assert(bm_compute_pump_wait_100ns(384U, 192U, 0U, 4U, 0) == 10000LL);

    /*    5ms chunks (960B) x 2 in-flight -> 3.5ms full, 1ms shield */
    assert(bm_compute_pump_wait_100ns(960U, 192U, 2U, 2U, 0) == 35000LL);
    assert(bm_compute_pump_wait_100ns(960U, 192U, 1U, 2U, 0) == 10000LL);

    /*    10ms chunks (1920B) x 2 in-flight -> 5.0ms full (clamped), 1ms shield */
    assert(bm_compute_pump_wait_100ns(1920U, 192U, 2U, 2U, 0) == 50000LL);
    assert(bm_compute_pump_wait_100ns(1920U, 192U, 1U, 2U, 0) == 10000LL);

    /* 5. Audio DMA pump timer WITH verified IPCC IRQ: 4..10ms safety watchdog (event-driven wake) */
    assert(bm_compute_pump_wait_100ns(384U, 192U, 4U, 4U, 1) == 40000LL);
    assert(bm_compute_pump_wait_100ns(960U, 192U, 2U, 2U, 1) == 50000LL);
    assert(bm_compute_pump_wait_100ns(1920U, 192U, 2U, 2U, 1) == 100000LL);
    assert(bm_compute_pump_wait_100ns(384U, 192U, 1U, 4U, 1) == 10000LL);

    /* 6. Zero-division safety */
    assert(bm_compute_pump_wait_100ns(0U, 0U, 4U, 4U, 0) == 30000LL);

    /* 7. UCSI notify counter increments on UC_UCSI_USBC_NOTIFY_IND */
    MockEnv m;
    memset(&m, 0, sizeof(m));
    BM_IO_OPS ops;
    init_ops(&ops, &m);
    BM_CLIENT cli;
    bm_client_init(&cli, &ops);
    assert(cli.ucsi_ind_count == 0U);
    uint8_t ind[20];
    memset(ind, 0, sizeof(ind));
    wr_le32(ind + 0, PMIC_GLINK_OWNER_USBC);
    wr_le32(ind + 4, PMIC_GLINK_NOTIFY);
    wr_le32(ind + 8, UC_UCSI_USBC_NOTIFY_IND);
    bm_reactor_on_packet(&cli, ind, sizeof(ind), 1000ULL);
    assert(cli.ucsi_ind_count == 1U);
    assert(cli.ucsi_ind_pending == 1);
}

/* ============================================================================
 * Test 11: Issue #14 — physical-online gate, unconditional replug attach_gen,
 *          PDO2=0 deferral, UCSI SET_UOR BUSY recovery & READ retry
 * ========================================================================== */
static void init_issue14_env(MockEnv *m, BM_CLIENT *cli, BM_IO_OPS *ops, WINSHENG_BATTMGR_SNAPSHOT *snap) {
    memset(m, 0, sizeof(*m));
    memset(snap, 0, sizeof(*snap));
    m->version = 0x0200U;
    m->buf_len = UCSI_BUF_V2_SIZE;
    m->usb_online = 1U;
    m->usb_type = WINSHENG_USB_TYPE_SDP;
    m->usb_adap_type = WINSHENG_USB_TYPE_PD;
    m->real_type = WINSHENG_USB_TYPE_PD;
    m->fg_auth[0] = 1U;
    m->fg_auth[1] = 1U;
    m->pdo2 = 0x00019096U;
    m->svid = XM_MIPPS_SVID;
    m->adapter_id = 0x01020304U;
    m->conn_status = make_conn_status(UCSI_PWR_OPMODE_PD, 1, 0, 1, UCSI_PARTNER_DFP, 0);
    init_ops(ops, m);
    bm_client_init(cli, ops);
    bm_reactor_set_fixed_seed(cli, 2);
}

static void test_issue14_auth_gate_and_ucsi_recovery(void) {
    BM_IO_OPS ops;
    BM_CLIENT cli;
    WINSHENG_BATTMGR_SNAPSHOT snap;

    /* A. usb_online=0 while UCSI still reports connected=1:
     *    must never start MiPPS auth / send PDO2, auth_done_for_gen stays 0. */
    {
        MockEnv m;
        init_issue14_env(&m, &cli, &ops, &snap);
        m.usb_online = 0U;
        bm_reactor_start(&cli, m.now_ms);
        pump_reactor(&cli, &m, &snap, 8000ULL, NULL);
        assert(cli.ucsi_connected == 1U);
        /* Note: telemetry refresh may read PDO2 as a DIAG property; auth itself
         * must never start (auth_active_gen stays 0) and must not talk VDM. */
        assert(cli.auth_active_gen == 0U);
        assert(m.set_uor_count == 0);
        assert(m.vdm_write_count == 0);
        assert(cli.auth_done_for_gen == 0U);
        assert(cli.auth_state == AUTH_ST_IDLE);
        assert(cli.auth_defer_count == 0U);
    }

    /* B. Unplug (UsbOnline 1->0 only, UCSI stuck connected=1) then replug
     *    (0->1): attach_gen must advance and MiPPS must re-run to success. */
    {
        MockEnv m;
        init_issue14_env(&m, &cli, &ops, &snap);
        bm_reactor_start(&cli, m.now_ms);
        pump_reactor(&cli, &m, &snap, 6000ULL, NULL);
        assert(m.pd_verified == 1U);
        assert(cli.auth_done_for_gen == cli.attach_gen);
        assert(cli.work_snap.UsbOnline == 1U);
        assert(cli.ucsi_connected == 1U);
        uint32_t gen_before = cli.attach_gen;
        uint32_t pdo_before = m.pdo2_read_count;

        m.usb_online = 0U;
        bm_reactor_request_refresh(&cli, 0);
        pump_reactor(&cli, &m, &snap, 3000ULL, NULL);
        assert(cli.ucsi_connected == 1U);          /* UCSI never noticed */
        assert(cli.work_snap.UsbOnline == 0U);     /* debounce confirmed */
        assert(cli.attach_gen > gen_before);
        assert(cli.auth_done_for_gen == 0U);
        assert(cli.auth_state == AUTH_ST_IDLE);
        assert(m.pdo2_read_count == pdo_before);   /* no auth while offline */

        /* Replug: require a fresh full auth pass */
        m.pd_verified = 0U;
        m.fastchg_mode = 0U;
        m.uvdm_state = 0U;
        m.power_max = 0U;
        gen_before = cli.attach_gen;
        m.usb_online = 1U;
        bm_reactor_request_refresh(&cli, 0);
        pump_reactor(&cli, &m, &snap, 9000ULL, NULL);
        assert(m.pdo2_read_count > pdo_before);
        assert(cli.attach_gen > gen_before);
        assert(cli.work_snap.UsbOnline == 1U);
        assert(m.pd_verified == 1U);
        assert(cli.auth_done_for_gen == cli.attach_gen);
        assert(snap.PdVerified == 1U);
    }

    /* C. PDO2=0 x5 must not mark the attach generation done; after backoff a
     *    working PDO2 completes authentication on the same generation. */
    {
        MockEnv m;
        init_issue14_env(&m, &cli, &ops, &snap);
        m.pdo2 = 0U;
        bm_reactor_start(&cli, m.now_ms);
        pump_reactor(&cli, &m, &snap, 4000ULL, NULL);
        assert(m.pdo2_read_count >= 5U);
        assert(cli.auth_defer_count == 1U);
        assert(cli.auth_state == AUTH_ST_IDLE);
        assert(cli.auth_done_for_gen == 0U);
        assert(m.pd_verified == 0U);
        uint64_t defer_until = cli.auth_next_ms;
        assert(defer_until > m.now_ms);

        m.pdo2 = 0x00019096U;
        pump_reactor(&cli, &m, &snap, 8000ULL, NULL);
        assert(m.pd_verified == 1U);
        assert(cli.auth_done_for_gen == cli.attach_gen);
        assert(cli.auth_defer_count == 0U);
        assert(snap.PdVerified == 1U);
    }

    /* D. SET_UOR returns CCI BUSY -> CANCEL + UCSI reinit, then SVID/VDM still
     *    complete on the same plug event. */
    {
        MockEnv m;
        init_issue14_env(&m, &cli, &ops, &snap);
        m.set_uor_busy_once = 1;
        bm_reactor_start(&cli, m.now_ms);
        pump_reactor(&cli, &m, &snap, 8000ULL, NULL);
        assert(m.set_uor_count == 1);
        assert(m.cancel_count == 1);
        assert(cli.ucsi_reinit_count >= 1U);
        assert(cli.ucsi_ready == 1);
        assert(m.reset_count >= 2);
        assert(m.pd_verified == 1U);
        assert(cli.auth_done_for_gen == cli.attach_gen);
        assert(snap.PdVerified == 1U);
        assert(snap.PowerMaxW == 120U);
    }

    /* E. Initial READ send failures -> 1s backoff retry, never permanent FAILED. */
    {
        MockEnv m;
        init_issue14_env(&m, &cli, &ops, &snap);
        m.read_fail_left = 2;
        bm_reactor_start(&cli, m.now_ms);
        pump_reactor(&cli, &m, &snap, 8000ULL, NULL);
        assert(cli.ucsi_ready == 1);
        assert(cli.ucsi_init_retries == 0U);
        assert(cli.ucsi_reinit_count == 0U);
        assert(m.ucsi_first_read_ms >= 3000ULL); /* 1s then 2s backoff */
        assert(m.reset_count == 1);
    }

    /* F. Initial READ response dropped (inflight timeout) -> UCSI reinit, then init succeeds. */
    {
        MockEnv m;
        init_issue14_env(&m, &cli, &ops, &snap);
        m.read_drop_left = 1;
        bm_reactor_start(&cli, m.now_ms);
        pump_reactor(&cli, &m, &snap, 8000ULL, NULL);
        assert(cli.ucsi_reinit_count >= 1U);
        assert(cli.ucsi_ready == 1);
        assert(m.reset_count == 1); /* first read was dropped; reinit does the real init */
    }
}

int main(void) {
    test_ucsi_strict_654_and_no_pan_en();
    test_mipps_120w_full_ordering_and_concurrent_ucsi();
    test_pdo2_zero_and_non_xiaomi_svid_guards();
    test_disconnect_cancellation_and_replug();
    test_sdp_cdp_icl_stale_retention_and_kbd();
    test_dual_fg_and_vdm_crypto();
    test_pr174_ac_debounce_nonpd_watts_health_soh();
    test_pr174_smart_chg_bypass_state_machine();
    test_fg1_delay_no_zero_write_late_retry_and_ucsi_delay_latch();
    test_power_poll_caps_and_adaptive_pump_timer();
    test_issue14_auth_gate_and_ucsi_recovery();
    printf("PASS: test_battmgr_ucsi_host (All 11 suites: UCSI 6.5.4 + SET_UOR + MiPPS 120W + PR#174 + FG1/UCSI Delay + Power Poll/Pump Policy + Issue14 Gate/Recovery)\n");
    return 0;
}
