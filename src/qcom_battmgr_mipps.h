/*
 * qcom_battmgr_mipps.h - Non-blocking SM8550 PMIC GLink Reactor:
 *   - UCSI 1.2/2.0 PPM (owner 32779, strict UCSI 6.5.4 ACK_CC_CI, SET_UOR Host role)
 *   - Battmgr telemetry & dual fuel-gauge HMAC-SHA256 authentication (owner 32778)
 *   - Xiaomi MiPPS 120W UVDM charger authentication (PDO2 -> SET_UOR -> 200ms -> SVID -> VDM)
 *   - Host-side SDP/CDP input current limit policy & unsolicited Altmode PAN ACK
 *
 * Portable pure-C module (compiles identically in Windows ARM64 kernel driver
 * and macOS/Linux host unit tests).
 */
#ifndef QCOM_BATTMGR_MIPPS_H
#define QCOM_BATTMGR_MIPPS_H

#include <stddef.h>
#include "winsheng_battmgr_ipc.h"

#ifdef __cplusplus
extern "C" {
#endif

/* PMIC GLink owners, message types & opcodes */
#define PMIC_GLINK_OWNER_BATTMGR        32778U
#define PMIC_GLINK_OWNER_USBC           32779U
#define PMIC_GLINK_OWNER_USBC_PAN       32780U
#define PMIC_GLINK_REQ_RESP             1U
#define PMIC_GLINK_NOTIFY               2U

#define BATTMGR_REQUEST_NOTIFICATION    0x04U
#define BATTMGR_NOTIFICATION            0x07U
#define BATTMGR_BAT_PROPERTY_GET        0x30U
#define BATTMGR_BAT_PROPERTY_SET        0x31U
#define BATTMGR_USB_PROPERTY_GET        0x32U
#define BATTMGR_USB_PROPERTY_SET        0x33U
#define BATTMGR_XM_PROPERTY_GET         0x50U
#define BATTMGR_XM_PROPERTY_SET         0x51U

/* UCSI over PMIC GLink (owner = PMIC_GLINK_OWNER_USBC 32779) */
#define UC_UCSI_READ_BUF_REQ            0x11U
#define UC_UCSI_WRITE_BUF_REQ           0x12U
#define UC_UCSI_USBC_NOTIFY_IND         0x13U

#define UCSI_BUF_V1_SIZE                48U
#define UCSI_BUF_V2_SIZE                528U
#define UCSI_OFF_VERSION                0U
#define UCSI_OFF_CCI                    4U
#define UCSI_OFF_CONTROL                8U
#define UCSI_OFF_MESSAGE_IN             16U

/* UCSI commands, CCI flags, ACK bits & Notification Enable mask */
#define UCSI_CMD_PPM_RESET              0x01ULL
#define UCSI_CMD_CANCEL                 0x02ULL
#define UCSI_CMD_ACK_CC_CI              0x04ULL
#define UCSI_CMD_SET_NTFY_ENABLE        0x05ULL
#define UCSI_CMD_GET_CAPABILITY         0x06ULL
#define UCSI_CMD_GET_CONNECTOR_CAP      0x07ULL
#define UCSI_CMD_SET_UOR                0x09ULL
#define UCSI_CMD_GET_CONNECTOR_STATUS   0x12ULL
#define UCSI_CMD_GET_ERROR_STATUS       0x13ULL

/* UCSI SET_UOR (Section 6.5.9): Connector[22:16], Role[25:23] (DFP=bit23, UFP=bit24, Accept=bit25) */
#define UCSI_UOR_DFP                    (1ULL << 23)
#define UCSI_UOR_UFP                    (1ULL << 24)
#define UCSI_UOR_ACCEPT_ROLE_SWAP       (1ULL << 25)
#define UCSI_CMD_SET_UOR_DFP(conn)      (UCSI_CMD_SET_UOR | ((uint64_t)(conn) << 16) | UCSI_UOR_DFP | UCSI_UOR_ACCEPT_ROLE_SWAP)

#define UCSI_CCI_CONNECTOR(c)           (((c) >> 1) & 0x7FU)
#define UCSI_CCI_LENGTH(c)              (((c) >> 8) & 0xFFU)
#define UCSI_CCI_NOT_SUPPORTED          (1U << 25)
#define UCSI_CCI_CANCEL_COMPLETE        (1U << 26)
#define UCSI_CCI_RESET_COMPLETE         (1U << 27)
#define UCSI_CCI_BUSY                   (1U << 28)
#define UCSI_CCI_ACK_COMPLETE           (1U << 29)
#define UCSI_CCI_ERROR                  (1U << 30)
#define UCSI_CCI_COMMAND_COMPLETE       (1U << 31)

#define UCSI_ACK_CONNECTOR_CHANGE       (1ULL << 16)
#define UCSI_ACK_COMMAND_COMPLETE       (1ULL << 17)

/* UCSI GET_CONNECTOR_STATUS fields (UCSI Table 6-39) */
#define UCSI_CONSTAT_CHANGE_CONNECT     (1U << 14)
#define UCSI_PWR_OPMODE_NONE            0U
#define UCSI_PWR_OPMODE_DEFAULT         1U
#define UCSI_PWR_OPMODE_BC              2U
#define UCSI_PWR_OPMODE_PD              3U
#define UCSI_PWR_OPMODE_TYPEC_1_5A      4U
#define UCSI_PWR_OPMODE_TYPEC_3_0A      5U

#define UCSI_PARTNER_NONE               0U
#define UCSI_PARTNER_DFP                1U
#define UCSI_PARTNER_UFP                2U

#define UCSI_NTFY_CMD_COMPLETE          (1ULL << 16)
#define UCSI_NTFY_EXT_PWR_SRC_CHANGE    (1ULL << 17)
#define UCSI_NTFY_PWR_OPMODE_CHANGE     (1ULL << 18)
#define UCSI_NTFY_ATTENTION             (1ULL << 19)
#define UCSI_NTFY_LPM_FW_UPDATE_REQ     (1ULL << 20)
#define UCSI_NTFY_CAP_CHANGE            (1ULL << 21)
#define UCSI_NTFY_PWR_LEVEL_CHANGE      (1ULL << 22)
#define UCSI_NTFY_PD_RESET_COMPLETE     (1ULL << 23)
#define UCSI_NTFY_CAM_CHANGE            (1ULL << 24)
#define UCSI_NTFY_BAT_STATUS_CHANGE     (1ULL << 25)
#define UCSI_NTFY_SECURITY_REQ_PARTNER  (1ULL << 26)
#define UCSI_NTFY_PARTNER_CHANGE        (1ULL << 27)
#define UCSI_NTFY_PWR_DIR_CHANGE        (1ULL << 28)
#define UCSI_NTFY_SET_RETIMER_MODE      (1ULL << 29)
#define UCSI_NTFY_CONNECTOR_CHANGE      (1ULL << 30)
#define UCSI_NTFY_ERROR                 (1ULL << 31)
#define UCSI_NTFY_SINK_PATH_STS_CHANGE  (1ULL << 32)
#define UCSI_NTFY_ALL_BASE              0xdbe70000ULL

#define UCSI_CAP_ALT_MODE_DETAILS       (1U << 2)
#define UCSI_CAP_PDO_DETAILS            (1U << 4)
#define UCSI_CAP_EXT_SUPPLY_NTFY        (1U << 6)
#define UCSI_CAP_PD_RESET               (1U << 7)
#define UCSI_CAP_GET_ATTENTION_VDO      (1U << 9)
#define UCSI_CAP_FW_UPDATE_REQ          (1U << 10)
#define UCSI_CAP_SECURITY_REQ           (1U << 12)
#define UCSI_CAP_SET_RETIMER_MODE       (1U << 13)

/* PMIC_LOGS_ADSP_APPS charger_pd ULOG opcodes */
#define PMIC_ULOG_GET_REQ               0x18U
#define PMIC_ULOG_SET_PROP_REQ          0x19U
#define PMIC_ULOG_GET_INIT_REQ          0x23U
#define PMIC_ULOG_MAX_SIZE              8192U

/* Altmode PAN over PMIC GLink (owner = PMIC_GLINK_OWNER_USBC_PAN 32780) */
#define USBC_SC8180X_NOTIFY_IND         0x13U
#define USBC_CMD_WRITE_REQ              0x15U
#define USBC_NOTIFY_IND                 0x16U
#define ALTMODE_PAN_EN                  0x10U
#define ALTMODE_PAN_ACK                 0x11U
#define USB_TYPEC_DP_SID                0xFF01U

/* Shared DisplayPort Alt-Mode IPC (\\Callback\\WinShengDpAltMode <-> Adreno740-KMD) */
#define WINSHENG_DP_ALTMODE_MAGIC       0x5AU
#define WINSHENG_DP_ALTMODE_PACK(port, ori, mux, pin, hpd, irq) \
    (((uint32_t)WINSHENG_DP_ALTMODE_MAGIC << 24) | \
     (((uint32_t)((irq) ? 1U : 0U)) << 17) | \
     (((uint32_t)((hpd) ? 1U : 0U)) << 16) | \
     (((uint32_t)(pin) & 0x3FU) << 10) | \
     (((uint32_t)(mux) & 0x0FU) << 6) | \
     (((uint32_t)(ori) & 0x03U) << 4) | \
     ((uint32_t)(port) & 0x0FU))

/* Xiaomi SM8550 (sheng) battery property wire IDs (+1 after BATT_CHG_CTRL_LIM_MAX=11) */
#define XM_WIRE_BATT_STATUS             0U
#define XM_WIRE_BATT_HEALTH             1U
#define XM_WIRE_BATT_PRESENT            2U
#define XM_WIRE_BATT_CHG_TYPE           3U
#define XM_WIRE_BATT_CAPACITY           4U
#define XM_WIRE_BATT_SOH                5U
#define XM_WIRE_BATT_VOLT_OCV           6U
#define XM_WIRE_BATT_VOLT_NOW           7U
#define XM_WIRE_BATT_VOLT_MAX           8U
#define XM_WIRE_BATT_CURR_NOW           9U
#define XM_WIRE_BATT_CHG_CTRL_LIM       10U
#define XM_WIRE_BATT_CHG_CTRL_LIM_MAX   11U
#define XM_WIRE_BATT_CONSTANT_CURRENT   12U
#define XM_WIRE_BATT_TEMP               13U
#define XM_WIRE_BATT_TECHNOLOGY         14U
#define XM_WIRE_BATT_CHG_COUNTER        15U
#define XM_WIRE_BATT_CYCLE_COUNT        16U
#define XM_WIRE_BATT_CHG_FULL_DESIGN    17U
#define XM_WIRE_BATT_CHG_FULL           18U
#define XM_WIRE_BATT_MODEL_NAME         19U
#define XM_WIRE_BATT_TTF_AVG            20U
#define XM_WIRE_BATT_TTE_AVG            21U

/* USB properties (BATTMGR_USB_PROPERTY_GET/SET 0x32/0x33) */
#define BM_USB_ONLINE                   0U
#define BM_USB_VOLT_NOW                 1U
#define BM_USB_VOLT_MAX                 2U
#define BM_USB_CURR_NOW                 3U
#define BM_USB_CURR_MAX                 4U
#define BM_USB_INPUT_CURR_LIMIT         5U
#define BM_USB_TYPE                     6U
#define BM_USB_ADAP_TYPE                7U
#define BM_USB_MOISTURE_DET_EN          8U
#define BM_USB_MOISTURE_DET_STS         9U

/* Xiaomi vendor properties (BATTMGR_XM_PROPERTY_GET/SET 0x50/0x51) */
#define XM_BATT_VERIFY_DIGEST           0x01U
#define XM_BATT_AUTHENTIC               0x03U
#define XM_BATT_REAL_TYPE               0x07U
#define XM_BATT_VERIFY_PROCESS          0x0cU
#define XM_BATT_VDM_CMD_CHARGER_VERSION 0x0dU
#define XM_BATT_VDM_CMD_CHARGER_VOLTAGE 0x0eU
#define XM_BATT_VDM_CMD_CHARGER_TEMP    0x0fU
#define XM_BATT_VDM_CMD_SESSION_SEED    0x10U
#define XM_BATT_VDM_CMD_AUTHENTICATION  0x11U
#define XM_BATT_VDM_CMD_VERIFIED        0x12U
#define XM_BATT_VDM_CMD_REMOVE_COMP     0x13U
#define XM_BATT_VDM_CMD_REVERSE_AUTHEN  0x14U
#define XM_BATT_ADAPTER_ID              0x16U
#define XM_BATT_ADAPTER_SVID            0x17U
#define XM_BATT_PD_VERIFED              0x18U
#define XM_BATT_PDO2                    0x19U
#define XM_BATT_UVDM_STATE              0x1aU
#define XM_BATT_BQ2597X_BUS_CURRENT     0x1dU
#define XM_BATT_BQ2597X_SLAVE_BUS_CURR  0x1eU
#define XM_BATT_BQ2597X_BUS_VOLTAGE     0x20U
#define XM_BATT_INPUT_SUSPEND           0x2aU /* STRICTLY READ-ONLY on SM8550: writing 1 cuts VBUS! */
#define XM_BATT_FASTCHGMODE             0x2bU
#define XM_BATT_QUICK_CHARGE_TYPE       0x31U
#define XM_BATT_APDO_MAX                0x32U
#define XM_BATT_POWER_MAX               0x33U
#define XM_PROP_SMART_CHG               0x70U /* Xiaomi ADSP hardware-bypass charge limit (opt-in) */
#define XM_PROP_CHARGING_SUSPEND_BATTERY 0xdbU /* Linux charge_behaviour bypass */
#define XM_BATT_FG1_RM                  0x8aU
#define XM_BATT_FG1_FCC                 0x8bU
#define XM_BATT_FG_FAST_CHARGE          0x8fU
#define XM_BATT_SLAVE_AUTHENTIC         0xa5U
#define XM_BATT_FG2_RM                  0xa6U
#define XM_BATT_FG2_FCC                 0xa7U
#define XM_PROP_DAM_OVPGATE             0xdaU /* 1=close OVPGATE, 0=open OVPGATE (SC85XX_enable_ovpgate) */
#define XM_PROP_SC8561_OVP_MOS          0xddU
#define XM_PROP_SC8561_WPC_MOS          0xdeU /* 0=close WPCGATE, 1=open WPCGATE */
#define XM_BATT_KEYBOARD_PLUGIN         0xe4U /* 1=manual mode + WPCGATE=0 + OVPGATE=1; 0=auto mode */

/* Xiaomi SM8550 XM_PROP_SMART_CHG (0x70) mode masks (UniXNU-sheng#174 parity) */
#define XM_SMART_CHG_NAV_ENABLE         0x03U
#define XM_SMART_CHG_NAV_DISABLE        0x02U
#define XM_SMART_CHG_GLOBAL_ENABLE      0x11U
#define XM_SMART_CHG_GLOBAL_DISABLE     0x10U
#define XM_SMART_CHG_MIN_PCT            60U
#define XM_SMART_CHG_MAX_PCT            95U

#define XM_MIPPS_SVID                   0x2717U

/* Pure C SHA-256 & HMAC-SHA256 */
void bm_sha256(const uint8_t *data, size_t len, uint8_t out[32]);
void bm_hmac_sha256(const uint8_t *key, size_t key_len,
                    const uint8_t *msg, size_t msg_len,
                    uint8_t out[32]);

/* VDM 16-byte BE <-> little-endian 32-bit word wire packing */
void bm_vdm_pack_be16_to_wire(const uint8_t be16[16], uint8_t wire16[16]);
void bm_vdm_unpack_wire_to_be16(const uint8_t wire16[16], uint8_t be16[16]);

/* Dual fuel-gauge capacity rounding */
uint32_t bm_compute_dual_fg_percent(uint32_t fg1_rm, uint32_t fg1_fcc,
                                    uint32_t fg2_rm, uint32_t fg2_fcc,
                                    uint32_t fallback_cap_x100, int has_fg);

uint64_t bm_ucsi_supported_ntfy(uint16_t version, uint16_t features);

/* Transport callbacks supplied by QcomAudio (or unit test harness) */
typedef struct _BM_IO_OPS {
    void     *ctx;
    int     (*send_pkt)(void *ctx, const uint8_t *buf, uint32_t len);
    int     (*recv_pkt)(void *ctx, uint8_t *buf, uint32_t cap, uint32_t timeout_ms);
    void    (*sleep_ms)(void *ctx, uint32_t ms);
    uint64_t (*now_ms)(void *ctx);
    void    (*rand_bytes)(void *ctx, uint8_t *out, size_t len);
    int     (*is_stopping)(void *ctx);
    void    (*log_line)(void *ctx, const char *line);
    void    (*pen_sample)(uint32_t valid, const uint32_t raw[7]);
} BM_IO_OPS;

/* Non-blocking UCSI state machine */
typedef enum _BM_UCSI_STEP {
    UCSI_STEP_IDLE = 0,
    UCSI_STEP_FIRST_READ,
    UCSI_STEP_CLEAR_RESET,
    UCSI_STEP_PPM_RESET,
    UCSI_STEP_ENABLE_MIN,
    UCSI_STEP_GET_CAP,
    UCSI_STEP_GET_CCAP,
    UCSI_STEP_GET_INIT_CSTAT,
    UCSI_STEP_ENABLE_ALL,
    UCSI_STEP_POST_ENABLE_READ,
    UCSI_STEP_READY,
    UCSI_STEP_IND_READ,
    UCSI_STEP_CONN_STATUS,
    UCSI_STEP_ACK_CI,
    UCSI_STEP_SET_UOR,
    UCSI_STEP_ACK_STALE_CC,
    UCSI_STEP_FAILED
} BM_UCSI_STEP;

typedef enum _BM_UCSI_SUB {
    UCSI_SUB_NONE = 0,
    UCSI_SUB_WAIT_WRITE,
    UCSI_SUB_POLL_CCI,
    UCSI_SUB_WAIT_ACK_WRITE,
    UCSI_SUB_POLL_ACK,
    UCSI_SUB_WAIT_CANCEL_WRITE,
    UCSI_SUB_POLL_CANCEL,
    UCSI_SUB_WAIT_CANCEL_ACK_WRITE,
    UCSI_SUB_POLL_CANCEL_ACK,
    UCSI_SUB_WAIT_READ
} BM_UCSI_SUB;

/* Non-blocking Dual-FG + MiPPS 120W auth state machine */
typedef enum _BM_AUTH_STATE {
    AUTH_ST_IDLE = 0,
    /* Stage 1: Dual fuel gauge HMAC-SHA256 (FG1 slave=0, FG2 slave=1) */
    AUTH_ST_FG_CHECK,
    AUTH_ST_FG_SEND_CHALLENGE,
    AUTH_ST_FG_WAIT_SETTLE,
    AUTH_ST_FG_READ_DIGEST,
    AUTH_ST_FG_MARK,
    AUTH_ST_FG_POST_SETTLE,
    /* Stage 2: Xiaomi MiPPS 120W adapter authentication */
    AUTH_ST_CHECK_PD_VERIFIED,
    AUTH_ST_CHECK_FASTCHG,
    AUTH_ST_CHECK_PDO2,
    AUTH_ST_REQ_HOST_ROLE,
    AUTH_ST_WAIT_HOST_SETTLE,
    AUTH_ST_CHECK_SVID,
    AUTH_ST_VDM_SEND_1,
    AUTH_ST_VDM_WAIT_1,
    AUTH_ST_VDM_SEND_2,
    AUTH_ST_VDM_WAIT_2,
    AUTH_ST_VDM_SEND_3,
    AUTH_ST_VDM_WAIT_3,
    AUTH_ST_VDM_SEND_4,
    AUTH_ST_VDM_WAIT_4,
    AUTH_ST_VDM_SEND_5,
    AUTH_ST_VDM_WAIT_5,
    AUTH_ST_VDM_READ_AUTH,
    AUTH_ST_READ_ADAPTER_ID,
    AUTH_ST_VDM_SEND_VERIFIED,
    AUTH_ST_VDM_SEND_REVERSE,
    AUTH_ST_VDM_WAIT_REVERSE,
    AUTH_ST_VDM_SEND_REMOVE_COMP,
    AUTH_ST_SET_PD_VERIFIED,
    AUTH_ST_DONE
} BM_AUTH_STATE;

/* In-flight BATTMGR (owner 32778) single-request slot */
typedef enum _BM_REQ_OWNER_TASK {
    BM_TASK_NONE = 0,
    BM_TASK_ENABLE_NOTIF,
    BM_TASK_KEYBOARD_PLUGIN,
    BM_TASK_OVP_RECOVER,
    BM_TASK_SMART_CHG,
    BM_TASK_CHARGE_BYPASS,
    BM_TASK_AUTH,
    BM_TASK_SDP_CDP_ICL,
    BM_TASK_REFRESH,
    BM_TASK_PEN_HALL
} BM_REQ_OWNER_TASK;

typedef struct _BM_CLIENT {
    BM_IO_OPS ops;
    uint32_t  seq;
    uint32_t  notif_count;
    int       notif_pending;
    int       notif_enabled;
    int       started;

    /* Single in-flight BATTMGR (owner 32778) request tracker */
    int               bm_inflight;
    BM_REQ_OWNER_TASK bm_inflight_task;
    uint32_t          bm_inflight_opcode;
    uint32_t          bm_inflight_prop;
    int               bm_inflight_match_prop;
    int               bm_inflight_expect_blob;
    uint64_t          bm_inflight_deadline_ms;
    uint32_t          bm_err_count;
    uint32_t          bm_timeout_count;

    /* Coalesced keyboard cover attach request (XM_BATT_KEYBOARD_PLUGIN 0xe4) */
    int       kbd_pending;
    int       kbd_attached;
    int       kbd_last_sent;
    uint8_t   kbd_retries;
    uint32_t  kbd_ack_count;

    /* One-shot SC8581 OVPGATE unlatch pulse (XM_PROP_DAM_OVPGATE 0xda: 1 -> 120ms -> 0) */
    uint8_t   ovp_recover_stage;
    uint64_t  ovp_recover_due_ms;

    /* Non-blocking telemetry refresh scheduler */
    int       refresh_active;
    int       refresh_requested;
    int       refresh_include_slow;
    int       refresh_include_diag;
    uint32_t  refresh_idx;
    uint32_t  pen_raw[7]; /* consecutive XM properties 0x55..0x5b */
    uint32_t  pen_valid;
    uint32_t  pen_last_hall3;
    uint32_t  pen_last_hall4;
    uint8_t   pen_last_hall_valid;
    uint8_t   pen_hall_probe_step; /* 0 = read 0x58 (hall3), 1 = read 0x59 (hall4) */
    uint32_t  pen_hall_probe_h3;
    uint64_t  next_pen_hall_ms;
    uint64_t  pen_settle_until_ms;
    uint64_t  pen_settle_next_ms;
    int       refresh_got_any;
    uint32_t  refresh_fg1_rm;
    uint32_t  refresh_fg1_fcc;
    uint32_t  refresh_fg2_rm;
    uint32_t  refresh_fg2_fcc;
    uint8_t   refresh_fg_mask;
    uint32_t  refresh_cap_x100;
    int       refresh_cap_ok;
    uint64_t  next_refresh_ms;
    uint64_t  next_slow_ms;
    uint64_t  next_diag_ms;
    uint64_t  notif_debounce_ms;
    int       initial_snap_published;

    /* Host-side SDP/CDP input current limit policy (max 3 tries per port type) */
    uint32_t  icl_last_port_type;
    uint32_t  icl_last_attach_gen;
    uint32_t  icl_attempts;
    uint32_t  icl_pending_ua;
    uint32_t  icl_pending_port_type;
    uint64_t  icl_retry_after_ms;

    /* Non-blocking UCSI (owner 32779) state machine */
    BM_UCSI_STEP ucsi_step;
    BM_UCSI_SUB  ucsi_sub;
    uint16_t  ucsi_version;
    uint16_t  ucsi_features;
    uint8_t   ucsi_num_connectors;
    uint8_t   ucsi_init_conn_idx;
    uint32_t  ucsi_buf_len;
    uint8_t   ucsi_buf[UCSI_BUF_V2_SIZE];
    uint64_t  ucsi_ntfy_mask;
    uint32_t  ucsi_last_cci;
    uint32_t  ucsi_last_conn_stat;
    uint32_t  ucsi_last_conn_cap;
    int       ucsi_ready;
    int       ucsi_ind_pending;
    int       ucsi_inflight_op;     /* 0, UC_UCSI_READ_BUF_REQ, UC_UCSI_WRITE_BUF_REQ */
    uint64_t  ucsi_inflight_deadline_ms;
    uint64_t  ucsi_cur_cmd;
    uint32_t  ucsi_expect_cci_mask;
    int       ucsi_cur_needs_ack_cc;
    uint32_t  ucsi_poll_count;
    uint64_t  ucsi_next_poll_ms;
    uint8_t   ucsi_pending_conn_change;
    uint8_t   ucsi_active_conn;
    uint8_t   ucsi_connected;
    uint8_t   ucsi_power_op_mode;
    uint8_t   ucsi_power_dir;
    uint8_t   ucsi_partner_flags;
    uint8_t   ucsi_partner_type;
    uint32_t  ucsi_conn_gen;
    int       ucsi_data_host_requested;
    int       ucsi_data_host_sent;
    int       ucsi_data_host_error;
    uint64_t  ucsi_host_role_ready_ms;
    int       ucsi_cmd_had_error;
    int       ucsi_connect_change_latched;
    uint64_t  ucsi_start_delay_ms;
    uint64_t  ucsi_start_at_ms;
    /* UCSI loss-of-service recovery (issue #14): schedule a full PPM reinit */
    int       ucsi_reinit_pending;
    uint64_t  ucsi_reinit_at_ms;
    uint32_t  ucsi_reinit_count;
    uint32_t  ucsi_init_retries;
    const char *ucsi_reinit_reason;

    /* Altmode PAN (owner 32780): opt-in PAN_EN (with ACK retry) + 1:1 Linux pmic_glink_altmode decode + PAN_ACK */
    int       pan_enable_requested;
    int       pan_enable_sent;
    int       pan_enable_acked;
    uint32_t  pan_enable_retries;
    uint64_t  pan_enable_delay_ms;
    uint64_t  pan_enable_at_ms;
    int       pan_ack_pending;
    int       pan_inflight;
    int       pan_inflight_is_en;
    uint32_t  pan_ack_port;
    uint64_t  pan_inflight_deadline_ms;
    uint32_t  pan_last_packed;
    int       pan_has_state;
    void    (*on_altmode)(void *ctx, uint32_t packed);
    void     *altmode_ctx;

    /* Non-blocking Dual-FG + MiPPS 120W auth state machine */
    BM_AUTH_STATE auth_state;
    int       fg_auth_done;
    uint64_t  fg_init_delay_ms;
    uint64_t  fg_start_at_ms;
    int       fg1_late_retry_done;
    uint64_t  fg1_late_retry_at_ms;
    uint8_t   fg_slave;
    uint8_t   fg_verified[2];
    uint8_t   fg_failed[2];
    uint8_t   fg_attempt;
    int       fg_newly_verified;
    uint8_t   fg_challenge[32];

    /* AC dropout debounce (UniXNU-sheng#174: 2 x 500ms confirmation on 1->0 without UCSI disconnect) */
    int       ac_debounced_known;
    int       ac_debounced_online;
    uint8_t   ac_zero_streak;
    uint64_t  ac_zero_first_ms;
    uint64_t  ac_zero_last_ms;
    uint64_t  ac_recheck_due_ms;

    /* Opt-in SM8550 XM_PROP_SMART_CHG (0x70) bypass state machine (default 0 = disabled, zero writes) */
    uint8_t   charge_limit_pct;
    int8_t    smart_chg_wanted;          /* -1=none, 0=disable, 1=enable */
    int8_t    smart_chg_in_flight;       /* -1=none, 0=disable, 1=enable */
    uint32_t  smart_chg_in_flight_val;
    uint8_t   smart_chg_mode;            /* 0=none, 1=NAV(0x03/0x02), 2=GLOBAL(0x11/0x10) */
    uint8_t   smart_chg_applied_pct;
    uint8_t   smart_chg_clear_stage;     /* 0=none, 1=mode-disable, 2=zero-clear */
    uint8_t   smart_chg_tries;
    uint8_t   smart_chg_verify_pending;  /* 0=none, 1=verify on cycle finish, 2=wait next fresh cycle */
    uint8_t   smart_chg_active;          /* 1=confirmed active bypass */
    uint8_t   smart_chg_faulted;
    uint8_t   smart_chg_seen_in_cycle;
    int8_t    charge_bypass_wanted;     /* -1=idle, 0=normal, 1=bypass */
    int8_t    charge_bypass_in_flight;
    uint8_t   charge_bypass_tries;
    uint8_t   charge_bypass_needs_clear;
    uint32_t  smart_chg_raw;
    int       smart_chg_valid;
    uint32_t  smart_chg_writes;
    uint32_t  raw_power_max_w;           /* raw XM_BATT_POWER_MAX before non-PD sanity clamp */

    uint32_t  attach_gen;          /* unified attach generation (UCSI + USB online edge) */
    uint32_t  ucsi_ind_count;      /* monotonic count of UC_UCSI_USBC_NOTIFY_IND packets */
    uint32_t  last_usb_online;
    uint32_t  auth_done_for_gen;
    uint32_t  auth_active_gen;
    uint32_t  auth_attempt;
    uint32_t  auth_sub_tries;
    uint32_t  auth_defer_count;
    uint64_t  auth_next_ms;
    uint64_t  auth_deadline_ms;
    int       fixed_seed_index;    /* -1 = random, 0..9 = deterministic test seed */
    uint32_t  mipps_seed_idx;
    uint8_t   mipps_challenge[16];
    uint8_t   mipps_charger_auth[16];
    uint8_t   mipps_digest[32];
    uint32_t  mipps_adapter_id;
    int       mipps_pd_auth;
    int       mipps_rev_ok;
    uint32_t  last_mipps_pdo2;
    uint32_t  last_mipps_svid;

    /* Diagnostic charge-pump (BQ2597x / SC8551), USB moisture/LPD & input-suspend telemetry */
    uint32_t  bq_vbus_mv;
    uint32_t  bq_ibus_ma;
    uint32_t  bq_sibus_ma;
    uint32_t  usb_moisture_en;
    uint32_t  usb_moisture_sts;
    uint32_t  input_suspend;

    /* Working snapshot accumulated across non-blocking property reads */
    WINSHENG_BATTMGR_SNAPSHOT work_snap;
} BM_CLIENT;

void bm_client_init(BM_CLIENT *cli, const BM_IO_OPS *ops);

/* Non-blocking event-driven reactor API */
void bm_reactor_start(BM_CLIENT *cli, uint64_t now_ms);
void bm_reactor_on_packet(BM_CLIENT *cli, const uint8_t *pkt, uint32_t len, uint64_t now_ms);
uint32_t bm_reactor_tick(BM_CLIENT *cli, WINSHENG_BATTMGR_SNAPSHOT *snap,
                         uint64_t now_ms, int display_off, int *out_snap_updated);
void bm_reactor_request_refresh(BM_CLIENT *cli, int include_slow);
void bm_reactor_set_keyboard_plugin(BM_CLIENT *cli, int attached);
void bm_reactor_request_ovp_recover(BM_CLIENT *cli, uint64_t now_ms);
void bm_reactor_set_fixed_seed(BM_CLIENT *cli, int fixed_seed_index);
void bm_reactor_set_ucsi_delay(BM_CLIENT *cli, uint32_t delay_ms);
void bm_reactor_set_fg_init_delay(BM_CLIENT *cli, uint32_t delay_ms);
void bm_reactor_set_charge_limit(BM_CLIENT *cli, uint32_t limit_pct);
/* Set Linux-compatible charge_behaviour. 0=auto, 1=inhibit-charge (bypass). */
void bm_reactor_set_charge_bypass(BM_CLIENT *cli, int enable);
void bm_reactor_enable_altmode_pan(BM_CLIENT *cli, uint32_t delay_ms,
                                   void (*on_altmode)(void *ctx, uint32_t packed),
                                   void *altmode_ctx);
uint32_t bm_compute_adapter_watts(const WINSHENG_BATTMGR_SNAPSHOT *snap, uint32_t raw_power_max_w);

/* Power-optimization scheduling policies (pure-C, host unit-tested):
 *  - bm_compute_idle_poll_cap_ms: caps SMEM GLink fallback sleep based on active RPCs,
 *    state-machine activity, display state, and verified hardware IPCC LPASS IRQ presence.
 *  - bm_compute_pump_wait_100ns: adaptive audio DMA pump timer interval (100ns ticks),
 *    replacing legacy 0.5 ms (2000 Hz) fixed polling while preserving zero underruns. */
uint32_t bm_compute_idle_poll_cap_ms(int has_inflight, int sm_busy, int display_off, int ipcc_irq_active);
int64_t  bm_compute_pump_wait_100ns(uint32_t chunk_bytes, uint32_t bytes_per_ms,
                                    uint32_t in_flight, uint32_t max_in_flight,
                                    int ipcc_irq_active);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_BATTMGR_MIPPS_H */
