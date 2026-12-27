/*
 * qcom_aud_hw.c - Xiaomi Pad 6S Pro (SM8550 / sheng) Native Audio Hardware Engine
 *
 * Implements:
 *   - Idempotent ADSP PIL (adsp_dtb PAS 36 + RPMh xo/lcx/lmx/ldob1 + AOSS QMP + adsp PAS 1)
 *   - GLink SMEM Native ("adsp_apps") + GPRv2 + PRM clocks + AudioReach WR_SH_MEM_EP -> I2S_SINK
 *   - Gunyah-safe apps-smmu@15000000 Identity Pass-Through CB (SID 0x1001 mask 0x80 & 0x1061)
 *   - 6x Cirrus Logic CS35L43 (@0x40..0x42 on QUP1 SE5 Top/Left & QUP2 SE0 Bot/Right)
 *     matching mainline Linux sheng.dts + HiFi.conf (AMP_GAIN=18/+18.5 dB, 0.0 dB digital max, 4ms soft ramp, Class-H default VBST, BST_IPK=4000 mA)
 *   - Real-time kernel pump thread with decoupled 8KB ADSP DMA staging ring, D-cache PoC clean, and period KEVENTs
 */
#include <ntddk.h>
#include "qcom_aud_hw.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "qcom_lpass_proto.h"
#include "cirrus_fw.h"
#include "qcom_spk_eq.h"
#include "qcom_battmgr_mipps.h"
#include "qcom_qrtr_servloc.h"
#include "qcom_tftp_qrtr.h"
#include "qsh_als_proto.h"
#include "qcom_fastrpc_proto.h"
#include "qcom_fastrpc_listener.h"
#include "qcom_mic_hw.h"
#include "qcom_aud_refcount.h"

#define MAX_CAP_DONE_Q           32U
#define SG_CAP_STREAM_ID         0x00004011U
#define SG_CAP_DEV_ID            0x00004012U
#define CONT_CAP_STREAM_ID       0x00005011U
#define CONT_CAP_DEV_ID          0x00005012U
#define MIID_CAP_DMA_SRC         0x00006020U
#define MIID_CAP_RD_SHMEM        0x00006022U
#define MIID_CAP_PCM_CNV         0x00006023U
#define QCOMAUD_CAP_STAGE_BYTES  8192U /* 4x 1920B (10ms) slots inside 8KB contiguous <4GB buffer */

extern VOID  QcomSmcCall(ULONGLONG Regs[8]);
extern ULONG QcomMmioRd32(const volatile VOID *Addr);
extern VOID  QcomMmioWr32(volatile VOID *Addr, ULONG Val);
extern VOID  QcomMmioWr64(volatile VOID *Addr, ULONGLONG Val);
extern VOID  QcomCleanCacheRange(const VOID *Addr, SIZE_T Len);

/* ============================================================================
 * Physical Memory Map & Hardware Constants (SM8550-AC / sheng)
 * ========================================================================== */
#define PA_ADSP_DTB_BASE        0x9E980000ULL
#define SZ_ADSP_DTB_REGION      0x00080000U
#define PA_ADSP_FW_BASE         0x9EA00000ULL
#define SZ_ADSP_FW_REGION       0x04680000U /* sheng adspslpi-region@9ea00000 */

#define PA_SMEM_BASE            0x81D00000ULL
#define SZ_SMEM                 0x00200000U
#define SZ_SMEM_PTABLE_TAIL     0x00001000U
#define SMEM_HOST_APPS          0U
#define SMEM_HOST_ADSP          2U
#define SMEM_PRIVATE_CANARY     0xA5A5U
#define SMEM_SMP2P_ADSP_OUT     429U
#define SMEM_SMP2P_ADSP_IN      443U
#define SMEM_GLINK_DESC         478U
#define SMEM_GLINK_FIFO_0       479U
#define SMEM_GLINK_FIFO_1       480U
#define SMP2P_MAGIC             0x504D5324U
#define SMP2P_ITEM_BYTES        340U

#define PA_TCSR_MUTEX3          0x01F43000ULL
#define SZ_TCSR_MUTEX           0x00001000U

#define PA_IPCC_BASE            0x00408000ULL
#define SZ_IPCC                 0x00001000U
#define IPCC_SEND_ID_OFF        0x00CU
#define IPCC_RECV_ID_OFF        0x010U
#define IPCC_RECV_ENABLE_OFF    0x014U
#define IPCC_RECV_DISABLE_OFF   0x018U
#define IPCC_RECV_CLEAR_OFF     0x01CU
#define IPCC_RECV_NONE          0xFFFFFFFFU
#define IPCC_CLIENT_LPASS       3U
#define IPCC_SIGNAL_GLINK       0U
#define IPCC_SIGNAL_SMP2P       2U
#define IPCC_MAKE_ID(cli, sig)  ((((uint32_t)(cli)) << 16) | ((uint32_t)(sig) & 0xFFFFU))

#define PA_QMP_BASE             0x0C300000ULL
#define SZ_QMP                  0x00001000U
#define PA_RSC_DRV2_BASE        0x17A20000ULL
#define SZ_RSC_DRV2             0x00002000U
#define PA_CMD_DB_BASE          0x81C60000ULL
#define SZ_CMD_DB               0x00020000U

#define PA_GCC_BASE             0x00100000ULL
#define SZ_GCC                  0x00060000U
#define PA_TLMM_BASE            0x0F100000ULL
#define SZ_TLMM                 0x00100000U
#define PA_APPS_SMMU            0x15000000ULL
#define SZ_APPS_SMMU            0x00100000U
#define AUDIO_SMMU_SID_BITS     (1ULL << 32)

/* SM8550 SPMI PMIC Arbiter v7:
 *  - Read-only Observer for PM8550B diagnostics (PA_SPMI_OBSRVR 0x0C440000).
 *  - Narrow single-page APPS EE=0 channel write ONLY for PMK8550 SDAM32 (s0 p7f reg 0x5e)
 *    before ADSP PAS reset so charger_pd takes warm-boot chgpd_boot_reason=2 instead of
 *    running HW_Init's destructive LegacyCable SetPortRole(3) Type-C disable (0V deadlock). */
#define PA_SPMI_CORE            0x0C400000ULL
#define SZ_SPMI_CORE            0x00003000U
#define PA_SPMI_CNFG            0x0C42D000ULL
#define SZ_SPMI_CNFG            0x00004000U
#define PA_SPMI_OBSRVR          0x0C440000ULL
#define PA_SPMI_CHNLS           0x0C500000ULL
#define SPMI_ARB_V7_MIN         0x70000000U
#define SPMI_ARB_V8_MIN         0x80000000U
#define SPMI_FEATURES_OFF       0x0004U
#define SPMI_APID_MAP_OFF       0x2000U
#define SPMI_OBS_STRIDE         0x0020U
#define SPMI_CHNL_STRIDE        0x1000U
#define SPMI_OBS_CMD_OFF        0x0000U
#define SPMI_OBS_STATUS_OFF     0x0008U
#define SPMI_CHNL_WDATA0_OFF    0x0010U
#define SPMI_OBS_RDATA0_OFF     0x0018U
#define SPMI_OP_EXT_WRITEL      0U
#define SPMI_OP_EXT_READL       1U

/* sheng 6x CS35L43: QUP2 SE0 (0x00880000, bot @0x40..0x42) & QUP1 SE5 (0x00A94000, top @0x40..0x42) */
#define PA_I2C_HUB_SE6_BASE     0x00880000ULL
#define PA_I2C_AMP_TOP_BASE     0x00A94000ULL
#define SZ_SE                   0x00004000U
#define GCC_VOTE_1              0x52008U
#define GCC_VOTE_2              0x52010U
#define WRAP1_AMP_VOTE_BITS     ((1U << 18) | (1U << 19) | (1U << 20) | (1U << 21) | (1U << 27))
#define WRAP2_AMP_VOTE_BITS     ((1U << 0)  | (1U << 1)  | (1U << 2)  | (1U << 3)  | (1U << 4))
#define WRAP0_S_AHB_CBCR        0x233CCU
#define WRAP0_S_AHB_BIT         (1U << 0)
#define WRAP0_CORE_CBCR         0x233D4U
#define WRAP0_CORE_BIT          (1U << 2)
#define SE6_VOTE_BIT            (1U << 4)
#define SE6_CBCR_OFF            0x1E004U
#define SE6_RCG_CMD_OFF         0x1E010U
#define SE5_CBCR_OFF            0x1861CU
#define SE5_RCG_CMD_OFF         0x18628U

#define PAS_ID_ADSP             1ULL
#define PAS_ID_ADSP_DTB         36ULL

/* GENI I2C offsets & packing (4x8 MSB with vector 3 STOP bit = 0x000FFEFE) */
#define GENI_FORCE_DEFAULT_REG  0x020U
#define GENI_OUTPUT_CTRL        0x024U
#define GENI_CGC_CTRL           0x028U
#define SE_GENI_STATUS          0x040U
#define GENI_SER_M_CLK_CFG      0x048U
#define SE_GENI_CLK_SEL         0x07CU
#define SE_GENI_BYTE_GRAN       0x254U
#define SE_GENI_DMA_MODE_EN     0x258U
#define SE_GENI_TX_PACKING_CFG0 0x260U
#define SE_GENI_TX_PACKING_CFG1 0x264U
#define SE_I2C_TX_TRANS_LEN     0x26CU
#define SE_I2C_RX_TRANS_LEN     0x270U
#define SE_I2C_SCL_COUNTERS     0x278U
#define SE_GENI_RX_PACKING_CFG0 0x284U
#define SE_GENI_RX_PACKING_CFG1 0x288U
#define SE_GENI_M_CMD0          0x600U
#define SE_GENI_M_CMD_CTRL_REG  0x604U
#define SE_GENI_M_IRQ_STATUS    0x610U
#define SE_GENI_M_IRQ_CLEAR     0x618U
#define SE_GENI_S_IRQ_CLEAR     0x648U
#define SE_GENI_TX_FIFOn        0x700U
#define SE_GENI_RX_FIFOn        0x780U
#define SE_GENI_RX_FIFO_STATUS  0x804U
#define SE_GENI_TX_WATERMARK    0x80CU
#define SE_GENI_RX_WATERMARK    0x810U
#define SE_DMA_TX_IRQ_CLR       0xC44U
#define SE_DMA_RX_IRQ_CLR       0xD44U
#define SE_GSI_EVENT_EN         0xE18U
#define SE_IRQ_EN               0xE1CU
#define SE_DMA_GENERAL_CFG      0xE30U
#define M_GENI_CMD_ACTIVE       (1U << 0)
#define M_GENI_CMD_ABORT        (1U << 1)
#define M_CMD_DONE_EN           (1U << 0)
#define M_I2C_ERR_MASK          ((1U << 1) | (1U << 2) | (1U << 3) | (1U << 5) | \
                                 (1U << 9) | (1U << 10) | (1U << 12) | (1U << 13))
#define I2C_OP_WRITE            1U
#define I2C_OP_READ             2U
#define I2C_STOP_STRETCH        (1U << 2)
#define I2C_SLV_ADDR_SHFT       9U
#define PACKING_4X8_MSB_CFG0    0x0007F8FEU
#define PACKING_4X8_MSB_CFG1    0x000FFEFEU
#define I2C_100K_SER_M_CLK_CFG  ((7U << 4) | 1U)
#define I2C_100K_SCL_COUNTERS   ((10U << 20) | (11U << 10) | 26U)
#define I2C_400K_SER_M_CLK_CFG  ((2U << 4) | 1U)
#define I2C_400K_SCL_COUNTERS   ((5U << 20) | (11U << 10) | 22U)
#define I2C_1M_SER_M_CLK_CFG    ((1U << 4) | 1U)
#define I2C_1M_SCL_COUNTERS     ((2U << 20) | (8U << 10) | 18U)

/* GLink / GPR / AudioReach / PRM Wire IDs */
#define GLINK_CMD_VERSION           0U
#define GLINK_CMD_VERSION_ACK       1U
#define GLINK_CMD_OPEN              2U
#define GLINK_CMD_CLOSE             3U
#define GLINK_CMD_OPEN_ACK          4U
#define GLINK_CMD_INTENT            5U
#define GLINK_CMD_RX_DONE           6U
#define GLINK_CMD_RX_INTENT_REQ     7U
#define GLINK_CMD_RX_INTENT_REQ_ACK 8U
#define GLINK_CMD_TX_DATA           9U
#define GLINK_CMD_CLOSE_ACK         11U
#define GLINK_CMD_TX_DATA_CONT      12U
#define GLINK_CMD_READ_NOTIF        13U
#define GLINK_CMD_RX_DONE_W_REUSE   14U
#define GLINK_CMD_SIGNALS           15U
#define GLINK_FEATURE_INTENT_REUSE  1U
#define NATIVE_DTR_SIG              (1U << 31)
#define NATIVE_CTS_SIG              (1U << 30)

#define GPR_DOMAIN_ADSP             2U
#define GPR_DOMAIN_APPS             3U
#define APM_MODULE_INSTANCE_ID      0x00000001U
#define PRM_MODULE_INSTANCE_ID      0x00000002U
#define CLIENT_GPR_PORT             0x00002000U
#define CLIENT_DP_GPR_PORT          0x00002001U

#define GPR_IBASIC_RSP_RESULT              0x02001005U
#define APM_CMD_GET_SPF_STATE              0x01001021U
#define APM_CMD_RSP_GET_SPF_STATE          0x02001007U
#define APM_CMD_GRAPH_OPEN                 0x01001000U
#define APM_CMD_GRAPH_PREPARE              0x01001001U
#define APM_CMD_GRAPH_START                0x01001002U
#define APM_CMD_GRAPH_STOP                 0x01001003U
#define APM_CMD_GRAPH_CLOSE                0x01001004U
#define APM_CMD_SET_CFG                    0x01001006U
#define APM_CMD_SHARED_MEM_MAP_REGIONS     0x0100100CU
#define APM_CMD_RSP_SHARED_MEM_MAP_REGIONS 0x02001001U
#define APM_CMD_SHARED_MEM_UNMAP_REGIONS   0x0100100DU

#define PRM_CMD_REQUEST_HW_RSC      0x0100100FU
#define PRM_CMD_RELEASE_HW_RSC      0x01001010U
#define PRM_CMD_RSP_REQUEST_HW_RSC  0x02001002U
#define PRM_CMD_RSP_RELEASE_HW_RSC  0x02001003U
#define PARAM_ID_RSC_LPASS_CORE     0x0800102BU
#define PARAM_ID_RSC_AUDIO_HW_CLK   0x0800102CU
#define PARAM_ID_RSC_HW_CORE        0x08001032U
#define CLOCK_ID_PRI_MI2S_IBIT      0x00000102U /* sheng SEC_MI2S_IBIT */

#define APM_PARAM_ID_CONTAINER_CONFIG 0x08001000U
#define APM_PARAM_ID_SUB_GRAPH_CONFIG 0x08001001U
#define APM_PARAM_ID_MODULE_LIST      0x08001002U
#define APM_PARAM_ID_MODULE_PROP      0x08001003U
#define APM_PARAM_ID_MODULE_CONN      0x08001004U
#define APM_PARAM_ID_SUB_GRAPH_LIST   0x08001005U
#define APM_SG_PROP_PERF_MODE         0x0800100EU
#define APM_SG_PROP_DIRECTION         0x0800100FU
#define APM_SG_PROP_SCENARIO_ID       0x08001010U
#define APM_CONT_PROP_CAP_LIST        0x08001011U
#define APM_CONT_PROP_GRAPH_POS       0x08001012U
#define APM_CONT_PROP_STACK_SIZE      0x08001013U
#define APM_CONT_PROP_PROC_DOMAIN     0x08001014U
#define APM_CONTAINER_TYPE_ID_SC      0x0B001000U
#define APM_CONTAINER_TYPE_ID_GC      0x0B001001U
#define APM_MOD_PROP_PORT_INFO        0x08001015U

#define MODULE_ID_WR_SHARED_MEM_EP    0x07001000U
#define MODULE_ID_PCM_CNV             0x07001003U
#define MODULE_ID_PCM_DEC             0x07001005U
#define MODULE_ID_I2S_SINK            0x0700100AU
#define MODULE_ID_DISPLAY_PORT_SINK   QCOMAUD_AR_MODULE_ID_DISPLAY_PORT_SINK
#define PARAM_ID_PCM_OUTPUT_FORMAT_CFG 0x08001008U
#define PARAM_ID_MEDIA_FORMAT          0x0800100CU
#define PARAM_ID_HW_EP_MF_CFG          0x08001017U
#define PARAM_ID_HW_EP_FS_FACTOR       0x08001018U
#define PARAM_ID_I2S_INTF_CFG          0x08001019U
#define PARAM_ID_DISPLAY_PORT_INTF_CFG QCOMAUD_AR_PARAM_ID_DISPLAY_PORT_INTF_CFG
#define MEDIA_FMT_ID_PCM               0x09001000U
#define DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2   0x0400100AU
#define DATA_CMD_RSP_WR_SH_MEM_EP_DATA_DONE_V2 0x05001004U

#define SG_STREAM_ID   0x00004001U
#define SG_DEV_ID      0x00004002U
#define CONT_STREAM_ID 0x00005001U
#define CONT_DEV_ID    0x00005002U
#define MIID_WR_SHMEM  0x00006001U
#define MIID_PCM_DEC   0x00006002U
#define MIID_PCM_CNV   0x00006003U
#define MIID_I2S_SINK  0x00006010U

/* DisplayPort Audio (SM8550 DP0) AudioReach graph IDs (independent from Speaker & Mic) */
#define SG_DP_STREAM_ID   0x00004021U
#define SG_DP_DEV_ID      0x00004022U
#define CONT_DP_STREAM_ID 0x00005021U
#define CONT_DP_DEV_ID    0x00005022U
#define MIID_DP_WR_SHMEM  0x00006031U
#define MIID_DP_PCM_DEC   0x00006032U
#define MIID_DP_PCM_CNV   0x00006033U
#define MIID_DP_SINK      0x00006034U
#define QCOMAUD_DP_STAGE_SLOTS       4U
#define QCOMAUD_DP_STAGE_SLOT_STRIDE 2048U /* 4x 2KB non-overlapping slots in 8KB DpStageVa */

/* CS35L43 Register Offsets (32-bit BE addr / 32-bit BE val) */
#define CS35L43_DEVID               0x00000000U
#define CS35L43_REVID               0x00000004U
#define CS35L43_TEST_KEY_CTRL       0x00000040U
#define CS35L43_GLOBAL_ENABLES      0x00002014U
#define CS35L43_BLOCK_ENABLES       0x00002018U
#define CS35L43_BLOCK_ENABLES2      0x0000201CU
#define CS35L43_ERROR_RELEASE       0x00002034U
#define CS35L43_TST_OSC             0x00002084U
#define CS35L43_GPIO_PAD_CTRL       0x0000242CU
#define CS35L43_REFCLK_INPUT        0x00002C04U
#define CS35L43_GLOBAL_SAMPLE_RATE  0x00002C0CU
#define CS35L43_FS_MON_0            0x00002D10U
#define CS35L43_VBST_CTL_1          0x00003800U
#define CS35L43_VBST_CTL_2          0x00003804U
#define CS35L43_BST_IPK_CTL         0x00003808U
#define CS35L43_BST_RSVD_1          0x00003850U
#define CS35L43_ASP_ENABLES1        0x00004800U
#define CS35L43_ASP_CONTROL2        0x00004808U
#define CS35L43_ASP_CONTROL3        0x0000480CU
#define CS35L43_ASP_FRAME_CTRL5     0x00004820U
#define CS35L43_ASP_DATA_CTRL5      0x00004840U
#define CS35L43_DACPCM1_INPUT       0x00004C00U
#define CS35L43_DSP1RX1_INPUT       0x00004C40U
#define CS35L43_DSP1RX2_INPUT       0x00004C44U
#define CS35L43_DSP1RX3_INPUT       0x00004C48U
#define CS35L43_DSP1RX4_INPUT       0x00004C4CU
#define CS35L43_DSP1RX5_INPUT       0x00004C50U
#define CS35L43_DSP1RX6_INPUT       0x00004C54U
#define CS35L43_PWRMGT_CTL          0x00002900U
#define CS35L43_MEM_RDY             0x00000002U
#define CS35L43_PLL_FORCE_EN_MASK   0x00010000U
#define CS35L43_INPUT_SRC_ASPRX1    0x08U
#define CS35L43_INPUT_SRC_VMON      0x18U
#define CS35L43_INPUT_SRC_IMON      0x19U
#define CS35L43_INPUT_SRC_VPMON     0x28U
#define CS35L43_INPUT_SRC_VBSTMON   0x29U
#define CS35L43_INPUT_DSP_TX5       0x36U
#define CS35L43_BLK_MON_ADCS_MASK   0x00003700U /* IMON|VMON|TEMPMON|VBSTMON|VPMON */
#define CS35L43_DSP_VIRTUAL1_MBOX_1 0x00013020U
#define CS35L43_MBOX_CMD_PREVENT_HIB 0x02000003U
#define CS35L43_MBOX_CMD_AUDIO_PLAY  0x0B000001U
#define CS35L43_MBOX_CMD_AUDIO_PAUSE 0x0B000002U
#define CS35L43_MBOX_CMD_AUDIO_REINIT 0x0B000003U
#define CS35L43_DSP1_CORE_SOFT_RST  0x02B80010U
#define CS35L43_DSP1_CCM_CORE_CTRL  0x02BC1000U
#define CS35L43_DSP1_MPU_BASE       0x02BC3000U
#define CS35L43_DSP1_MPU_LOCK_CFG   0x02BC3140U
#define CS35L43_HALO_CORE_EN        0x00000001U
#define CS35L43_HALO_CORE_WAKE_EN   0x00000080U /* Reset default bit 7 preserved by Linux cs_dsp_halo_start_core */
#define CS35L43_HALO_CORE_RESET     0x00000200U
#define CS35L43_HALO_STATE_BOOT_DONE 2U
#define CS35L43_ALG_ID_AUDIO_SYSTEM 0x0005F212U
#define CS35L43_AMP_CTRL            0x00006000U
#define CS35L43_VPBR_CONFIG         0x00006404U
#define CS35L43_AMP_GAIN            0x00006C04U
#define CS35L43_TST_DAC_MSM_CFG     0x00007404U
#define CS35L43_ALIVE_DCIN_WD       0x00007424U
#define CS35L43_IRQ1_STATUS         0x00010004U
#define CS35L43_IRQ1_EINT_1         0x00010010U
#define CS35L43_IRQ1_EINT_2         0x00010014U
#define CS35L43_IRQ1_EINT_4         0x0001001CU
#define CS35L43_EINT1_SAFEMODE_MASK 0x0C700000U /* AMP_ERR | TEMP_ERR | BST_SHORT | BST_DCM_UVP | BST_OVP */
#define CS35L43_ERR_RLS_MASK        0x0000007EU /* TEMP_ERR | TEMP_WARN | BST_UVP | BST_OVP | BST_SHORT | AMP_SHORT */
#define CS35L43_AMP_CTRL_BASE       ((1U << 15) | 0x04U) /* HPF_EN | 4ms PCM soft ramp (mainline sheng HiFi.conf) */
#define CS35L43_AMP_CTRL_MUTE       (CS35L43_AMP_CTRL_BASE | (0x4CFU << 3))
#define CS35L43_AMP_GAIN_MAINLINE   ((1U << 10) | (18U << 5)) /* AMP_GAIN_ZC=1 | AMP_GAIN_PCM=18 (+18.5 dB, mainline sheng HiFi.conf) */
#define CS35L43_BST_IPK_MAINLINE    0x40U /* 1600 + (64-16)*50 = 4000 mA (sheng.dts cirrus,bst-ipk-ma = 0xfa0) */

/* ============================================================================
 * Bounded UVLO-Safe Append-Only File Logger (C:\Users\Public\qcom_audio.log)
 * Uses FILE_APPEND_DATA + FILE_OPEN_IF + FILE_WRITE_THROUGH so sudden power
 * loss / battery UVLO never truncates or zero-fills prior log lines.
 * ========================================================================== */
#ifndef QCOMAUD_VERBOSE_LOG
#define QCOMAUD_VERBOSE_LOG 0
#endif

#define LOG_CAP 32768U
#define QCOMAUD_LOG_MAX_BYTES (64ULL * 1024ULL)
static KSPIN_LOCK g_logLock;
static BOOLEAN    g_logLockInit = FALSE;
static char       g_logBuf[LOG_CAP];
static ULONG      g_logPos = 0U;

static VOID LogAppendLocked(const char *s) {
    while (*s && g_logPos < LOG_CAP - 1U) {
        g_logBuf[g_logPos++] = *s++;
    }
    g_logBuf[g_logPos] = 0;
}

VOID QcomAudLogFmt(const char *fmt, ...) {
    char tmp[320];
    va_list ap;
    va_start(ap, fmt);
    int n = _vsnprintf(tmp, sizeof(tmp) - 1U, fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    tmp[sizeof(tmp) - 1U] = 0;

    if (g_logLockInit) {
        KIRQL irql;
        KeAcquireSpinLock(&g_logLock, &irql);
        if (g_logPos + (ULONG)n >= LOG_CAP - 64U) {
            /* Keep tail half of unflushed staging buffer */
            ULONG half = LOG_CAP / 2U;
            RtlMoveMemory(g_logBuf, g_logBuf + half, g_logPos - half);
            g_logPos -= half;
        }
        LogAppendLocked(tmp);
        KeReleaseSpinLock(&g_logLock, irql);
    }
}

typedef struct _QCOM_AUD_FILE_RENAME_INFORMATION {
    BOOLEAN ReplaceIfExists;
    HANDLE  RootDirectory;
    ULONG   FileNameLength;
    WCHAR   FileName[96];
} QCOM_AUD_FILE_RENAME_INFORMATION;

/* Best-effort rotation: rename qcom_audio.log -> qcom_audio.prev.log (replace).
 * Called from QcomAudLogFlush only, at PASSIVE_LEVEL, after the writer handle
 * has been closed.  Returns TRUE only when the rename succeeded. */
static BOOLEAN QcomAudLogRotate(VOID) {
    UNICODE_STRING src, dst;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK isb;
    HANDLE h = NULL;
    NTSTATUS st;
    QCOM_AUD_FILE_RENAME_INFORMATION info;

    RtlInitUnicodeString(&src, L"\\??\\C:\\Users\\Public\\qcom_audio.log");
    RtlInitUnicodeString(&dst, L"\\??\\C:\\Users\\Public\\qcom_audio.prev.log");
    InitializeObjectAttributes(&oa, &src, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    st = ZwCreateFile(&h, DELETE | SYNCHRONIZE, &oa, &isb, NULL, FILE_ATTRIBUTE_NORMAL,
                      FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                      FILE_OPEN, FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
    if (!NT_SUCCESS(st)) return FALSE;

    RtlZeroMemory(&info, sizeof(info));
    info.ReplaceIfExists = TRUE;
    info.RootDirectory = NULL;
    info.FileNameLength = dst.Length;
    if (dst.Length <= (USHORT)(sizeof(info.FileName) - sizeof(WCHAR))) {
        RtlCopyMemory(info.FileName, dst.Buffer, dst.Length);
        st = ZwSetInformationFile(h, &isb, &info,
                                  FIELD_OFFSET(QCOM_AUD_FILE_RENAME_INFORMATION, FileName) + dst.Length,
                                  FileRenameInformation);
    } else {
        st = (NTSTATUS)0xC000000DU; /* STATUS_INVALID_PARAMETER */
    }
    ZwClose(h);
    return NT_SUCCESS(st) ? TRUE : FALSE;
}

VOID QcomAudLogFlush(VOID) {
    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !g_logLockInit) return;
    char *copy = (char *)ExAllocatePool2(POOL_FLAG_NON_PAGED, LOG_CAP, QCOM_AUDIO_TAG);
    if (!copy) return;

    ULONG len = 0U;
    KIRQL irql;
    KeAcquireSpinLock(&g_logLock, &irql);
    len = g_logPos;
    if (len > 0U) {
        RtlCopyMemory(copy, g_logBuf, len);
        g_logPos = 0U;
        g_logBuf[0] = 0;
    }
    KeReleaseSpinLock(&g_logLock, irql);

    if (len > 0U) {
        UNICODE_STRING u;
        OBJECT_ATTRIBUTES oa;
        IO_STATUS_BLOCK isb;
        HANDLE fh = NULL;
        BOOLEAN written = FALSE;
        RtlInitUnicodeString(&u, L"\\??\\C:\\Users\\Public\\qcom_audio.log");
        InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
        if (NT_SUCCESS(ZwCreateFile(&fh, FILE_APPEND_DATA | FILE_READ_ATTRIBUTES | SYNCHRONIZE, &oa, &isb, NULL,
                                    FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                    FILE_OPEN_IF, FILE_SYNCHRONOUS_IO_NONALERT | FILE_WRITE_THROUGH, NULL, 0))) {
            FILE_STANDARD_INFORMATION fsi;
            RtlZeroMemory(&fsi, sizeof(fsi));
            if (NT_SUCCESS(ZwQueryInformationFile(fh, &isb, &fsi, sizeof(fsi), FileStandardInformation)) &&
                (ULONGLONG)fsi.EndOfFile.QuadPart >= QCOMAUD_LOG_MAX_BYTES) {
                /* Rotate to a single qcom_audio.prev.log backup and start a
                 * fresh file; if rename fails, keep the old bounded-drop. */
                ZwClose(fh);
                fh = NULL;
                if (QcomAudLogRotate()) {
                    RtlInitUnicodeString(&u, L"\\??\\C:\\Users\\Public\\qcom_audio.log");
                    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
                    if (NT_SUCCESS(ZwCreateFile(&fh, FILE_APPEND_DATA | FILE_READ_ATTRIBUTES | SYNCHRONIZE, &oa, &isb, NULL,
                                                FILE_ATTRIBUTE_NORMAL, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                                                FILE_OPEN_IF, FILE_SYNCHRONOUS_IO_NONALERT | FILE_WRITE_THROUGH, NULL, 0))) {
                        if (NT_SUCCESS(ZwWriteFile(fh, NULL, NULL, NULL, &isb, copy, len, NULL, NULL))) {
                            written = TRUE;
                        }
                    }
                } else {
                    written = TRUE; /* rename failed (busy/denied): drop chunk, never block */
                }
            } else if (NT_SUCCESS(ZwWriteFile(fh, NULL, NULL, NULL, &isb, copy, len, NULL, NULL))) {
                written = TRUE;
            }
            if (fh) ZwClose(fh);
        }
        if (!written) {
            /* Early boot before C: volume is ready: re-prepend lost bytes if room */
            KeAcquireSpinLock(&g_logLock, &irql);
            if (len + g_logPos < LOG_CAP - 1U) {
                RtlMoveMemory(g_logBuf + len, g_logBuf, g_logPos);
                RtlCopyMemory(g_logBuf, copy, len);
                g_logPos += len;
                g_logBuf[g_logPos] = 0;
            }
            KeReleaseSpinLock(&g_logLock, irql);
        }
    }
    ExFreePoolWithTag(copy, QCOM_AUDIO_TAG);
}

/* ============================================================================
 * Basic MMIO, Timing & SCM Helpers
 * ========================================================================== */
static VOID SleepMs(ULONG ms) {
    LARGE_INTEGER li;
    li.QuadPart = -(LONGLONG)ms * 10000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &li);
}

static ULONG QcomAudReadRegDword(PCWSTR ValName, ULONG DefaultVal) {
    UNICODE_STRING uk, uv;
    OBJECT_ATTRIBUTES oa;
    HANDLE hk = NULL;
    ULONG val = DefaultVal;
    UCHAR kvBuf[64];
    ULONG rlen = 0U;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !ValName) {
        return val;
    }
    RtlInitUnicodeString(&uk, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\QcomAudio\\Parameters");
    InitializeObjectAttributes(&oa, &uk, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&hk, KEY_READ, &oa))) {
        return val;
    }
    RtlInitUnicodeString(&uv, ValName);
    if (NT_SUCCESS(ZwQueryValueKey(hk, &uv, KeyValuePartialInformation, kvBuf, sizeof(kvBuf), &rlen))) {
        KEY_VALUE_PARTIAL_INFORMATION *kv = (KEY_VALUE_PARTIAL_INFORMATION *)kvBuf;
        if (kv->Type == REG_DWORD && kv->DataLength >= sizeof(ULONG)) {
            RtlCopyMemory(&val, kv->Data, sizeof(ULONG));
        }
    }
    ZwClose(hk);
    return val;
}

static VOID QcomAudSaveEqBlobToReg(const QCOMAUD_SPK_EQ_BLOB *Blob);

/* Strip all removed non-official DSP flags (Loudness / Virtual Bass / Wide) and
 * legacy tweeter trim so upgrades from v1.8.0-v1.8.2-hotfix4 can never leave
 * hidden effects stuck ON after the UI switches were removed. */
static BOOLEAN QcomAudSanitizeEqBlob(QCOMAUD_SPK_EQ_BLOB *Blob) {
    if (!Blob) {
        return FALSE;
    }
    BOOLEAN changed = FALSE;
    uint32_t cleanFlags = Blob->flags & QCOMAUD_SPK_EQ_FLAG_SOFTCLIP;
    if (Blob->flags != cleanFlags) {
        Blob->flags = cleanFlags;
        changed = TRUE;
    }
    if (Blob->tweeter_trim_db != 0U) {
        Blob->tweeter_trim_db = 0U;
        changed = TRUE;
    }
    return changed;
}

static BOOLEAN QcomAudLoadEqBlobFromReg(QCOMAUD_SPK_EQ_BLOB *OutBlob) {
    UNICODE_STRING uk, uv;
    OBJECT_ATTRIBUTES oa;
    HANDLE hk = NULL;
    UCHAR kvBuf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + sizeof(QCOMAUD_SPK_EQ_BLOB) + 16U];
    ULONG rlen = 0U;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !OutBlob) {
        return FALSE;
    }
    RtlInitUnicodeString(&uk, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\QcomAudio\\Parameters");
    InitializeObjectAttributes(&oa, &uk, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&hk, KEY_READ, &oa))) {
        return FALSE;
    }
    BOOLEAN ok = FALSE;
    BOOLEAN needPersist = FALSE;
    RtlInitUnicodeString(&uv, L"SpeakerEqConfig");
    if (NT_SUCCESS(ZwQueryValueKey(hk, &uv, KeyValuePartialInformation, kvBuf, sizeof(kvBuf), &rlen))) {
        KEY_VALUE_PARTIAL_INFORMATION *kv = (KEY_VALUE_PARTIAL_INFORMATION *)kvBuf;
        if (kv->Type == REG_BINARY && kv->DataLength == sizeof(QCOMAUD_SPK_EQ_BLOB)) {
            QCOMAUD_SPK_EQ_BLOB tmp;
            RtlCopyMemory(&tmp, kv->Data, sizeof(tmp));
            if (qcomaud_spk_eq_validate_blob(&tmp)) {
                /* Auto-migrate untouched legacy v2.4.0 (-6dB 520Hz / trim=6), v2.4.1/v2.4.2
                 * (ViPER +2.8dB 125Hz / +1.5dB 10.5kHz / trim=3), or removed non-official
                 * built-in presets (IDs 1..6: Vocal/Rhythm/Cinema/Soft/Bypass/HiFiLoudness)
                 * to the official sheng dax-default.xml speaker_landscape tuning. */
                BOOLEAN isLegacyV240 = (tmp.preset_id == QCOMAUD_EQ_PRESET_PIXELOS &&
                    tmp.num_stages == 6U &&
                    tmp.meta[2].freq_hz == 520U &&
                    tmp.meta[2].gain_db_x10 == -60);
                BOOLEAN isLegacyV241 = (tmp.preset_id == QCOMAUD_EQ_PRESET_PIXELOS &&
                    tmp.num_stages == 6U &&
                    tmp.meta[1].freq_hz == 125U &&
                    tmp.meta[1].gain_db_x10 == 28 &&
                    tmp.meta[5].freq_hz == 10500U &&
                    tmp.meta[5].gain_db_x10 == 15);
                BOOLEAN isRemovedPreset = (tmp.preset_id != QCOMAUD_EQ_PRESET_PIXELOS &&
                    tmp.preset_id != QCOMAUD_EQ_PRESET_CUSTOM);
                if (isLegacyV240 || isLegacyV241 || isRemovedPreset) {
                    qcomaud_spk_eq_init_pixelos_default(&tmp);
                    needPersist = TRUE;
                }
                /* Always strip non-official DSP flags and tweeter trim, even for Custom EQ. */
                if (QcomAudSanitizeEqBlob(&tmp)) {
                    needPersist = TRUE;
                }
                *OutBlob = tmp;
                ok = TRUE;
            }
        }
    }
    ZwClose(hk);
    if (ok && needPersist) {
        QcomAudSaveEqBlobToReg(OutBlob);
    }
    return ok;
}

static VOID QcomAudSaveEqBlobToReg(const QCOMAUD_SPK_EQ_BLOB *Blob) {
    UNICODE_STRING uk, uv;
    OBJECT_ATTRIBUTES oa;
    HANDLE hk = NULL;
    ULONG disp = 0U;

    if (KeGetCurrentIrql() != PASSIVE_LEVEL || !Blob) {
        return;
    }
    RtlInitUnicodeString(&uk, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\QcomAudio\\Parameters");
    InitializeObjectAttributes(&oa, &uk, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwCreateKey(&hk, KEY_WRITE, &oa, 0U, NULL, REG_OPTION_NON_VOLATILE, &disp))) {
        return;
    }
    QCOMAUD_SPK_EQ_BLOB clean = *Blob;
    clean.flags &= ~QCOMAUD_SPK_EQ_FLAG_PERSIST;
    RtlInitUnicodeString(&uv, L"SpeakerEqConfig");
    (void)ZwSetValueKey(hk, &uv, 0U, REG_BINARY, &clean, sizeof(clean));
    ULONG modeVal = clean.mode;
    RtlInitUnicodeString(&uv, L"SpeakerEqMode");
    (void)ZwSetValueKey(hk, &uv, 0U, REG_DWORD, &modeVal, sizeof(modeVal));
    ULONG trimVal = clean.tweeter_trim_db;
    RtlInitUnicodeString(&uv, L"TweeterGainTrimDb");
    (void)ZwSetValueKey(hk, &uv, 0U, REG_DWORD, &trimVal, sizeof(trimVal));
    ZwClose(hk);
}

static volatile uint8_t *MapIo(uint64_t pa, SIZE_T sz) {
    PHYSICAL_ADDRESS p; p.QuadPart = (LONGLONG)pa;
    return (volatile uint8_t *)MmMapIoSpaceEx(p, sz, PAGE_READWRITE | PAGE_NOCACHE);
}

static volatile uint8_t *MapIoWc(uint64_t pa, SIZE_T sz) {
    PHYSICAL_ADDRESS p; p.QuadPart = (LONGLONG)pa;
    return (volatile uint8_t *)MmMapIoSpaceEx(p, sz, PAGE_READWRITE | PAGE_WRITECOMBINE);
}

static VOID UnmapIo(volatile uint8_t **pp, SIZE_T sz) {
    if (pp && *pp) {
        MmUnmapIoSpace((PVOID)*pp, sz);
        *pp = NULL;
    }
}

static uint32_t Rd32(const volatile uint8_t *b, uint32_t o) {
    __dmb(_ARM64_BARRIER_LD);
    return *(const volatile uint32_t *)(b + o);
}

static uint16_t Rd16(const volatile uint8_t *b, uint32_t o) {
    __dmb(_ARM64_BARRIER_LD);
    return *(const volatile uint16_t *)(b + o);
}

static VOID Wr32(volatile uint8_t *b, uint32_t o, uint32_t v) {
    __dmb(_ARM64_BARRIER_ST);
    *(volatile uint32_t *)(b + o) = v;
    __dmb(_ARM64_BARRIER_ST);
}

static uint32_t SmmuRd32(const volatile uint8_t *b, uint32_t o) {
    return (uint32_t)QcomMmioRd32(b + o);
}

static VOID SmmuWr32(volatile uint8_t *b, uint32_t o, uint32_t v) {
    QcomMmioWr32((volatile VOID *)(b + o), (ULONG)v);
}

static BOOLEAN SmmuPollMaskMs(const volatile uint8_t *b, uint32_t o, uint32_t mask, uint32_t expect, ULONG ms) {
    ULONG tries = ms * 10U + 1U;
    for (ULONG t = 0; t < tries; t++) {
        if ((SmmuRd32(b, o) & mask) == expect) return TRUE;
        KeStallExecutionProcessor(100U);
    }
    return FALSE;
}

static BOOLEAN PollMaskMs(const volatile uint8_t *b, uint32_t off, uint32_t mask, uint32_t expect, ULONG ms) {
    ULONG tries = ms * 10U + 1U;
    for (ULONG t = 0; t < tries; t++) {
        if ((Rd32(b, off) & mask) == expect) return TRUE;
        KeStallExecutionProcessor(100U);
    }
    return FALSE;
}

static uint32_t Le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint16_t Le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static VOID CopyFromIo(void *dst, const volatile uint8_t *src, SIZE_T n) {
    uint8_t *d = (uint8_t *)dst;
    for (SIZE_T i = 0; i < n; i++) d[i] = src[i];
}
static VOID CopyToIo(volatile uint8_t *dst, const void *src, SIZE_T n) {
    const uint8_t *s = (const uint8_t *)src;
    for (SIZE_T i = 0; i < n; i++) dst[i] = s[i];
}
static VOID CopyToIo64(volatile uint8_t *dst, const uint8_t *src, SIZE_T n) {
    SIZE_T i = 0;
    while (i < n && (((ULONG_PTR)(dst + i) & 7U) != 0U)) { dst[i] = src[i]; i++; }
    while (i + 8U <= n) {
        uint64_t v; RtlCopyMemory(&v, src + i, 8U);
        *(volatile uint64_t *)(dst + i) = v;
        i += 8U;
    }
    while (i < n) { dst[i] = src[i]; i++; }
}
static VOID ZeroIo64(volatile uint8_t *dst, SIZE_T n) {
    SIZE_T i = 0;
    while (i < n && (((ULONG_PTR)(dst + i) & 7U) != 0U)) { dst[i] = 0U; i++; }
    while (i + 8U <= n) { *(volatile uint64_t *)(dst + i) = 0ULL; i += 8U; }
    while (i < n) { dst[i] = 0U; i++; }
}

static PVOID AllocContig36(SIZE_T bytes, uint64_t *outPa) {
    PHYSICAL_ADDRESS lo, hi, bd;
    lo.QuadPart = 0; hi.QuadPart = 0xFFFFFFFFULL; bd.QuadPart = 0;
    PVOID va = MmAllocateContiguousMemorySpecifyCache(bytes, lo, hi, bd, MmNonCached);
    if (!va) return NULL;
    RtlZeroMemory(va, bytes);
    *outPa = (uint64_t)MmGetPhysicalAddress(va).QuadPart;
    return va;
}

static BOOLEAN ScmCall64(ULONGLONG fid, ULONGLONG arginfo,
                         ULONGLONG a0, ULONGLONG a1, ULONGLONG a2, ULONGLONG a3,
                         ULONGLONG *outR0, ULONGLONG *outR1) {
    ULONGLONG regs[8];
    ULONG busy = 0;
    regs[0] = fid; regs[1] = arginfo; regs[2] = a0; regs[3] = a1;
    regs[4] = a2;  regs[5] = a3;      regs[6] = 0;  regs[7] = 0;
    for (ULONG t = 0; t < 10000U; t++) {
        QcomSmcCall(regs);
        if (regs[0] == 1ULL) {
            /* QCOM_SCM_INTERRUPTED: resume same QSEE session with x0=1 and preserved x6 */
            regs[0] = 1ULL;
            continue;
        }
        if (regs[0] == (ULONGLONG)(LONGLONG)-12 && busy < 20U) {
            busy++;
            SleepMs(30U);
            regs[0] = fid; regs[1] = arginfo; regs[2] = a0; regs[3] = a1;
            regs[4] = a2;  regs[5] = a3;      regs[6] = 0;  regs[7] = 0;
            continue;
        }
        if (outR0) *outR0 = regs[0];
        if (outR1) *outR1 = regs[1];
        return (regs[0] == 0ULL && regs[1] == 0ULL);
    }
    if (outR0) *outR0 = regs[0];
    if (outR1) *outR1 = 0ULL;
    return FALSE;
}

/* ============================================================================
 * Context Structs
 * ========================================================================== */
#define MAX_GLINK_INTENTS        32U
#define MAX_REMOTE_INTENTS       64U
#define MAX_PMIC_LOCAL_INTENTS   16U
#define MAX_PMIC_REMOTE_INTENTS  32U
#define PMIC_RX_Q_CAP            16U
#define PMIC_RX_PKT_MAX          640U
#define MAX_IPCRTR_LOCAL_INTENTS  8U
#define MAX_IPCRTR_REMOTE_INTENTS 16U
#define IPCRTR_RX_Q_CAP          16U
#define IPCRTR_RX_PKT_MAX        1200U
#define MAX_ULOG_LOCAL_INTENTS    2U
#define MAX_ULOG_REMOTE_INTENTS   8U
#define ULOG_RX_PKT_MAX          8256U
#define MAX_FRPC_LOCAL_INTENTS    4U
#define MAX_FRPC_REMOTE_INTENTS   8U
#define FRPC_RX_Q_CAP             8U
#define FRPC_RX_PKT_MAX          256U
#define FRPC_HEAP_BYTES          (256U * 1024U)

/* GUID_CONSOLE_DISPLAY_STATE = {6fe69556-704a-47a0-8f24-c28d936fda47} */
static const GUID kQcomAudGuidConsoleDisplayState = {
    0x6fe69556U, 0x704aU, 0x47a0U,
    { 0x8f, 0x24, 0xc2, 0x8d, 0x93, 0x6f, 0xda, 0x47 }
};
/* GUID_LOW_POWER_EPOCH = {81cd32e0-7833-44f3-8737-7081f38d1f70} */
static const GUID kQcomAudGuidLowPowerEpoch = {
    0x81cd32e0U, 0x7833U, 0x44f3U,
    { 0x87, 0x37, 0x70, 0x81, 0xf3, 0x8d, 0x1f, 0x70 }
};

typedef struct _GLINK_CTX {
    PKMUTEX           lock;
    PKEVENT           pmic_rx_ev;
    PKEVENT           batt_wake_ev;
    BOOLEAN           active;

    volatile uint8_t  *smem;
    volatile uint8_t  *ipcc;
    volatile uint32_t *tx_tail;
    volatile uint32_t *tx_head;
    volatile uint32_t *rx_tail;
    volatile uint32_t *rx_head;
    volatile uint8_t  *tx_fifo;
    volatile uint8_t  *rx_fifo;
    uint32_t tx_len;
    uint32_t rx_len;

    BOOLEAN  ver_acked;
    BOOLEAN  ch_opened_local;
    BOOLEAN  ch_opened_remote;
    BOOLEAN  close_acked;
    uint16_t lcid;
    uint16_t rcid;

    uint32_t riid_id[MAX_REMOTE_INTENTS];
    uint32_t riid_sz[MAX_REMOTE_INTENTS];
    BOOLEAN  riid_used[MAX_REMOTE_INTENTS];
    uint32_t riid_cnt;

    uint8_t  liid_buf[MAX_GLINK_INTENTS][2048];
    uint32_t liid_off[MAX_GLINK_INTENTS];
    uint32_t liid_cnt;

    /* Logical channel 2: PMIC_RTR_ADSP_APPS (mainline qcom-battmgr + MiPPS, passive-open) */
    BOOLEAN  pmic_open_sent;
    BOOLEAN  pmic_opened_local;
    BOOLEAN  pmic_opened_remote;
    BOOLEAN  pmic_close_acked;
    uint16_t pmic_lcid;
    uint16_t pmic_rcid;

    uint32_t pmic_riid_id[MAX_PMIC_REMOTE_INTENTS];
    uint32_t pmic_riid_sz[MAX_PMIC_REMOTE_INTENTS];
    BOOLEAN  pmic_riid_used[MAX_PMIC_REMOTE_INTENTS];
    uint32_t pmic_riid_cnt;

    uint8_t  pmic_liid_buf[MAX_PMIC_LOCAL_INTENTS][PMIC_RX_PKT_MAX];
    uint32_t pmic_liid_off[MAX_PMIC_LOCAL_INTENTS];
    uint32_t pmic_liid_cnt;

    uint8_t  pmic_rx_q[PMIC_RX_Q_CAP][PMIC_RX_PKT_MAX];
    uint32_t pmic_rx_len[PMIC_RX_Q_CAP];
    uint32_t pmic_rx_head;
    uint32_t pmic_rx_tail;

    /* Logical channel 3: IPCRTR (QRTR v1 + QMI Service Locator 0x40 / pd-mapper for ADSP PDs) */
    BOOLEAN  ipcrtr_open_sent;
    BOOLEAN  ipcrtr_opened_local;
    BOOLEAN  ipcrtr_opened_remote;
    BOOLEAN  ipcrtr_close_acked;
    uint16_t ipcrtr_lcid;
    uint16_t ipcrtr_rcid;

    uint32_t ipcrtr_riid_id[MAX_IPCRTR_REMOTE_INTENTS];
    uint32_t ipcrtr_riid_sz[MAX_IPCRTR_REMOTE_INTENTS];
    BOOLEAN  ipcrtr_riid_used[MAX_IPCRTR_REMOTE_INTENTS];
    uint32_t ipcrtr_riid_cnt;

    uint8_t  ipcrtr_liid_buf[MAX_IPCRTR_LOCAL_INTENTS][IPCRTR_RX_PKT_MAX];
    uint32_t ipcrtr_liid_off[MAX_IPCRTR_LOCAL_INTENTS];
    uint32_t ipcrtr_liid_cnt;

    uint8_t  ipcrtr_rx_q[IPCRTR_RX_Q_CAP][IPCRTR_RX_PKT_MAX];
    uint32_t ipcrtr_rx_len[IPCRTR_RX_Q_CAP];
    uint32_t ipcrtr_rx_head;
    uint32_t ipcrtr_rx_tail;

    /* Logical channel 4: PMIC_LOGS_ADSP_APPS (mainline pmic_pdcharger_ulog, passive-open) */
    BOOLEAN  ulog_open_sent;
    BOOLEAN  ulog_opened_local;
    BOOLEAN  ulog_opened_remote;
    BOOLEAN  ulog_close_acked;
    uint16_t ulog_lcid;
    uint16_t ulog_rcid;

    uint32_t ulog_riid_id[MAX_ULOG_REMOTE_INTENTS];
    uint32_t ulog_riid_sz[MAX_ULOG_REMOTE_INTENTS];
    BOOLEAN  ulog_riid_used[MAX_ULOG_REMOTE_INTENTS];
    uint32_t ulog_riid_cnt;

    uint8_t  ulog_liid_buf[MAX_ULOG_LOCAL_INTENTS][ULOG_RX_PKT_MAX];
    uint32_t ulog_liid_off[MAX_ULOG_LOCAL_INTENTS];
    uint32_t ulog_liid_cnt;

    uint8_t  ulog_rx_buf[ULOG_RX_PKT_MAX];
    uint32_t ulog_rx_len;
    BOOLEAN  ulog_rx_ready;

    /* Logical channel 5: fastrpcglink-apps-dsp (SMMU-mapped compute-cb@3 sensorspd listener) */
    BOOLEAN  frpc_open_sent;
    BOOLEAN  frpc_opened_local;
    BOOLEAN  frpc_opened_remote;
    BOOLEAN  frpc_close_acked;
    uint16_t frpc_lcid;
    uint16_t frpc_rcid;

    uint32_t frpc_riid_id[MAX_FRPC_REMOTE_INTENTS];
    uint32_t frpc_riid_sz[MAX_FRPC_REMOTE_INTENTS];
    BOOLEAN  frpc_riid_used[MAX_FRPC_REMOTE_INTENTS];
    uint32_t frpc_riid_cnt;

    uint8_t  frpc_liid_buf[MAX_FRPC_LOCAL_INTENTS][FRPC_RX_PKT_MAX];
    uint32_t frpc_liid_off[MAX_FRPC_LOCAL_INTENTS];
    uint32_t frpc_liid_cnt;

    uint8_t  frpc_rx_q[FRPC_RX_Q_CAP][FRPC_RX_PKT_MAX];
    uint32_t frpc_rx_len[FRPC_RX_Q_CAP];
    uint32_t frpc_rx_head;
    uint32_t frpc_rx_tail;

    BOOLEAN  awaiting_rsp;
    uint32_t expected_token;
    uint32_t next_gpr_token;
    BOOLEAN  rsp_valid;
    uint32_t rsp_token;
    uint32_t rsp_hdr_op;
    uint32_t rsp_basic_op;
    uint32_t rsp_status;
    uint8_t  rsp_pay[256];
    uint32_t rsp_pay_len;

    uint32_t wr_done_cnt;
    uint32_t wr_done_err_cnt;
    uint32_t dp_wr_done_cnt;
    uint32_t dp_wr_done_err_cnt;

    /* Capture RD_SH_MEM_EP_DATA_BUFFER_DONE_V2 (0x05001005) ring */
    struct {
        uint32_t addr_lo;
        uint32_t data_sz;
        uint32_t data_off;
        uint32_t token;
    } rd_done_q[MAX_CAP_DONE_Q];
    volatile uint32_t rd_done_head;
    volatile uint32_t rd_done_tail;
    uint32_t rd_done_cnt;
    uint32_t rd_done_err_cnt;
} GLINK_CTX;

typedef struct _APPS_SMMU_AUDIO_CTX {
    volatile uint8_t *smmu;
    uint32_t pgSize;
    uint32_t cbBase;
    uint32_t cbIdx;
    uint32_t s0;
    uint32_t s1;
    uint32_t origS2cr0;
    uint32_t origS2cr1;
    BOOLEAN  active;
} APPS_SMMU_AUDIO_CTX;

struct _QCOM_AUD_HW {
    KMUTEX              CtrlLock;
    KMUTEX              I2cLock;
    KMUTEX              GlinkLock;
    KSPIN_LOCK          EventLock;
    KSPIN_LOCK          PosLock;
    KSPIN_LOCK          BattSnapLock;

    volatile uint8_t   *Gcc;
    volatile uint8_t   *Tlmm;
    volatile uint8_t   *Se6;    /* sheng QUP2 SE0 (0x00880000, bottom 3x CS35L43) */
    volatile uint8_t   *SeTop;  /* sheng QUP1 SE5 (0x00A94000, top 3x CS35L43) */
    volatile uint8_t   *LpiTlmm;/* sheng pinctrl@6e80000 (LPASS LPI TLMM) */
    volatile uint8_t   *LpiSlew;/* sheng pinctrl@7250000 (LPASS LPI Slew) */
    volatile uint8_t   *VaMacro;/* sheng codec@6d44000 (LPASS VA Macro fsgen) */
    volatile uint8_t   *TxMacro;/* sheng codec@6ae0000 (LPASS TX Macro DEC0/1) */
    volatile uint8_t   *SwrTx;  /* sheng soundwire@6d30000 (SoundWire TX v2.0.0) */
    QCOM_MIC_CTX        Mic;

    /* Microphone Capture WaveRT Ring, Staging DMA & Pump Thread */
    BOOLEAN             CapGraphOpen;
    uint32_t            CapMemHandle;
    uint8_t            *CapRingVa;
    uint64_t            CapRingPa;
    uint32_t            CapRingSize;
    uint32_t            CapAllocSize;
    uint32_t            CapNotifyCount;
    uint32_t            CapPeriodBytes;
    uint8_t            *CapStageVa;
    uint64_t            CapStagePa;
    uint64_t            CapStageDmaAddr;
    uint32_t            CapStageSize;
    LONG                CapVolFixedDb[2];
    BOOLEAN             CapMuted[2];
    KSPIN_LOCK          CapEventLock;
    KSPIN_LOCK          CapPosLock;
    PETHREAD            CapPumpThreadObj;
    KEVENT              CapPumpWakeEvent;
    KEVENT              CapPumpTickEvent;
    KEVENT              CapPumpStopEvent;
    KEVENT              CapPumpIdleEvent;
    volatile LONG       CapPumpTerminate;
    volatile LONG       CapStreamActive;
    volatile LONG       CapStreamStopReq;
    volatile LONG64     CapWriteBytes;
    volatile LONG64     CapLastDoneQpc;
    PKEVENT             CapNotifyEvents[QCOMAUD_MAX_NOTIFY_EVENTS];

    GLINK_CTX           Glink;
    APPS_SMMU_AUDIO_CTX Smmu;
    QAUD_SHARED_RES     SmmuRes;
    QAUD_SHARED_RES     LpassCoreRes;
    BOOLEAN             AdspReady;
    BOOLEAN             GlinkOpen;
    volatile LONG       AdspGen;
    BOOLEAN             ClocksOn;
    BOOLEAN             GraphOpen;
    BOOLEAN             AmpsPowered;
    BOOLEAN             HaloDspActive[6];
    uint32_t            HaloStateReg[6];
    uint32_t            AudioStateReg[6];
    uint32_t            MemHandle;
    ULONG               CaptureProbeMode;
    ULONG               InspectSpkProtFw;
    ULONG               SpeakerEqMode;
    ULONG               TweeterGainTrimDb;
    KSPIN_LOCK          EqLock;
    QCOMAUD_SPK_EQ_BLOB EqCfg;
    QCOMAUD_SPK_EQ_STATE SpkEq;
    ULONG               UcsiStartDelayMs;
    ULONG               FgInitDelayMs;
    ULONG               ChargeLimitPct;
    ULONG               ExperimentalChargeBypass;

    /* Attached WaveRT ring buffer */
    uint8_t            *RingVa;
    uint64_t            RingPa;
    uint64_t            DspDmaAddr;
    uint32_t            RingSize;
    uint32_t            AllocSize;
    uint32_t            NotifyCount;
    uint32_t            PeriodBytes;
    uint32_t            ChunkBytes;
    uint32_t            MaxInFlight;
    uint32_t            FifoBytes;

    /* Dedicated contiguous 8KB ADSP DMA staging ring (decouples ADSP in-flight queue from WaveRT RingVa) */
    uint8_t            *StageVa;
    uint64_t            StagePa;
    uint64_t            StageDmaAddr;
    uint32_t            StageSize;
    uint32_t            StageSlotIdx;

    /* Volume & Mute state (ch 0 = Left/@0x41, ch 1 = Right/@0x40) */
    LONG                VolFixedDb[2];
    BOOLEAN             Muted[2];

    /* Real-time streaming pump thread & position state */
    PETHREAD            PumpThreadObj;
    PEX_TIMER           PumpTimer;
    KEVENT              PumpWakeEvent;
    KEVENT              PumpTickEvent;
    KEVENT              PumpStopEvent;
    KEVENT              PumpIdleEvent;
    BOOLEAN             PumpHighResTimer;
    ULONG               PumpUnderruns;
    ULONG               PumpMaxPollGapUs;
    volatile LONG       PumpTerminate;
    volatile LONG       StreamActive;
    volatile LONG       StreamStopReq;

    volatile LONG64     CompletedBytes;
    volatile LONG64     LastDoneQpc;
    volatile LONG64     LastReportedPlay;
    LARGE_INTEGER       QpcFreq;
    uint32_t            NextSubmitOff;
    uint32_t            SubmitToken;

    /* Registered WaveRT notification events */
    PKEVENT             NotifyEvents[QCOMAUD_MAX_NOTIFY_EVENTS];

    /* DisplayPort Audio (SM8550 DP0) Playback WaveRT Ring, Staging DMA & Pump Thread */
    BOOLEAN             DpGraphOpen;
    uint32_t            DpMemHandle;
    uint8_t            *DpRingVa;
    uint64_t            DpRingPa;
    uint32_t            DpRingSize;
    uint32_t            DpAllocSize;
    uint32_t            DpNotifyCount;
    uint32_t            DpPeriodBytes;
    uint32_t            DpChunkBytes;
    uint32_t            DpMaxInFlight;
    uint32_t            DpFifoBytes;
    uint8_t            *DpStageVa;
    uint64_t            DpStagePa;
    uint64_t            DpStageDmaAddr;
    uint32_t            DpStageSize;
    uint32_t            DpStageSlotIdx;
    volatile LONG       DpVolFixedDb[2];
    volatile LONG       DpMuted[2];
    KSPIN_LOCK          DpEventLock;
    KSPIN_LOCK          DpPosLock;
    PETHREAD            DpPumpThreadObj;
    PEX_TIMER           DpPumpTimer;
    KEVENT              DpPumpWakeEvent;
    KEVENT              DpPumpTickEvent;
    KEVENT              DpPumpStopEvent;
    KEVENT              DpPumpIdleEvent;
    KEVENT              DpStreamQuiescedEvent;
    BOOLEAN             DpPumpHighResTimer;
    ULONG               DpPumpUnderruns;
    ULONG               DpPumpMaxPollGapUs;
    ULONG               DpIdleHoldSec;
    volatile LONG       DpPumpTerminate;
    volatile LONG       DpPumpRunning;
    volatile LONG       DpStreamActive;
    volatile LONG       DpStreamStopReq;
    volatile LONG       DpForceTeardown;
    volatile LONG       DpTeardownPending;
    volatile LONG64     DpIdleSinceQpc;
    volatile LONG64     DpCompletedBytes;
    volatile LONG64     DpLastDoneQpc;
    volatile LONG64     DpLastReportedPlay;
    uint32_t            DpNextSubmitOff;
    uint32_t            DpSubmitToken;
    PKEVENT             DpNotifyEvents[QCOMAUD_MAX_NOTIFY_EVENTS];
    KMUTEX              DpJackLock;
    QCOMAUD_DP_JACK_CB  DpJackCb;
    PVOID               DpJackCtx;
    volatile LONG       DpJackConnected;

    /* Shared ADSP PMIC_RTR_ADSP_APPS Battmgr + MiPPS 120W background worker */
    PETHREAD            BattmgrThreadObj;
    KEVENT              PmicRxEvent;
    KEVENT              BattmgrWakeEvent;
    KEVENT              BattmgrStopEvent;
    volatile LONG       BattmgrTerminate;
    volatile LONG       BattResyncReq;
    volatile LONG       BattChargeModeRequest;
    volatile LONG       DisplayOff;
    volatile LONG       LowPowerEpoch;
    PVOID               DispPowerReg;
    PVOID               LpePowerReg;
    uint8_t             QshPaused;
    PCALLBACK_OBJECT    BattmgrPubCb;
    PCALLBACK_OBJECT    BattmgrReqCb;
    PVOID               BattmgrReqReg;
    PCALLBACK_OBJECT    KbdPluginCb;
    PVOID               KbdPluginReg;
    PCALLBACK_OBJECT    KbdReqCb;
    volatile LONG       KbdAttached;       /* -1=unknown, 0=detached, 1=attached */
    volatile LONG       KbdStateGen;
    WINSHENG_BATTMGR_SNAPSHOT LastBattSnap;
    BOOLEAN             HasBattSnap;
    uint8_t             DrbgState[32];
    uint64_t            DrbgCounter;
    QAUD_QRTR           Qrtr;
    uint8_t             QrtrScratch[IPCRTR_RX_PKT_MAX];
    QCOM_TFTP_SERVER    Tftp;
    uint32_t            TftpLogs;
    /* Shared ADSP QSH Ambient Light Sensor (SNS_CLIENT_SVC 400) -> \\Callback\\WinShengAlsLux */
    PCALLBACK_OBJECT    AlsPubCb;
    PCALLBACK_OBJECT    AlsReqCb;
    PVOID               AlsReqReg;
    PCALLBACK_OBJECT    AlsCtlCb;
    PVOID               AlsCtlReg;
    volatile LONG       AlsHostDisabled;   /* 1 when Windows disables ALS / auto-brightness */
    uint32_t            AlsSvcNode;
    uint32_t            AlsSvcPort;
    uint16_t            AlsTxnId;
    uint8_t             AlsSvcFound;
    uint8_t             AlsSuidSent;
    uint8_t             AlsSuidValid;
    uint8_t             AlsEnabled;
    QSH_SUID            AlsSuid;
    uint32_t            AlsEvents;
    uint32_t            AlsLastLux;
    uint32_t            AlsLastAcc;
    BOOLEAN             AlsHasLive;
    /* Shared ADSP QSH 3D Accelerometer (SNS_CLIENT_SVC 400) -> \\Callback\\WinShengAccel */
    PCALLBACK_OBJECT    AccPubCb;
    PCALLBACK_OBJECT    AccReqCb;
    PVOID               AccReqReg;
    uint8_t             AccSuidSent;
    uint8_t             AccSuidValid;
    uint8_t             AccEnabled;
    QSH_SUID            AccSuid;
    uint32_t            AccEvents;
    uint64_t            AccLastPacked;
    int16_t             AccLastMg[3];
    uint32_t            AccLastAcc;
    BOOLEAN             AccHasLive;
    /* Shared ADSP PMIC GLink DP Alt-Mode publisher -> Adreno740-KMD (\\Callback\\WinShengDpAltMode) */
    PCALLBACK_OBJECT    DpAltPubCb;
    PCALLBACK_OBJECT    DpAltReqCb;
    PVOID               DpAltReqReg;
    volatile LONG       DpAltLastPacked;
    volatile LONG       DpAltSeq;
    volatile LONG       DpAltHasState;
    volatile LONG       VolLogCount;
    /* SMMU-mapped FastRPC sensorspd listener (compute-cb@3 SID 0x1003/0x1063) */
    APPS_SMMU_AUDIO_CTX FrpcSmmu;
    uint8_t            *FrpcDmaVa;
    uint64_t            FrpcDmaPa;
    uint8_t            *FrpcHeapVa;
    uint64_t            FrpcHeapPa;
    uint8_t             FrpcStage; /* 0=idle,1=root,2=wait_sl,4=sns,6=init2,7=open_def,8=reg_def,9=next2,10=err */
    uint8_t             FrpcTxPending;
    uint32_t            FrpcOut0Off;
    uint32_t            FrpcDefHandle;
    QCOM_FASTRPC_MSG    FrpcMsg;
    QCOM_FASTRPC_LISTENER FrpcLis;
    uint32_t            FrpcLogs;

    /* Optional hardware SM8550 IPCC LPASS GLink+SMP2P IRQ (GSIV 0x105) + USB event callback */
    volatile uint8_t   *IpccIrqVa;
    PKINTERRUPT         IpccIrqObj;
    KDPC                IpccDpc;
    volatile LONG       IpccIrqCount;
    PCALLBACK_OBJECT    UsbEventPubCb;
};

/* ============================================================================
 * SMEM / CMD_DB / RPMh / AOSS QMP / PIL Helpers
 * ========================================================================== */
static BOOLEAN SmemFindItem(const volatile uint8_t *smem, uint16_t tgt_h0, uint16_t tgt_h1,
                            uint32_t item_id, uint32_t *outOff, uint32_t *outSz) {
    uint32_t pt_off = SZ_SMEM - SZ_SMEM_PTABLE_TAIL;
    uint8_t magic[4]; CopyFromIo(magic, smem + pt_off, 4U);
    if (magic[0] != '$' || magic[1] != 'T' || magic[2] != 'O' || magic[3] != 'C') return FALSE;
    uint32_t pt_num = Rd32(smem, pt_off + 8U);
    uint32_t max_e  = (SZ_SMEM_PTABLE_TAIL - 32U) / 48U;
    if (pt_num > max_e) pt_num = max_e;

    for (uint32_t i = 0; i < pt_num; i++) {
        uint32_t eo   = pt_off + 32U + i * 48U;
        uint32_t poff = Rd32(smem, eo + 0U);
        uint32_t psz  = Rd32(smem, eo + 4U);
        uint16_t h0   = Rd16(smem, eo + 12U);
        uint16_t h1   = Rd16(smem, eo + 14U);
        uint32_t cl   = Rd32(smem, eo + 16U);
        if (poff == 0U || psz < 64U || poff + psz > SZ_SMEM) continue;
        if (!((h0 == tgt_h0 && h1 == tgt_h1) || (h0 == tgt_h1 && h1 == tgt_h0))) continue;

        uint8_t pm[4]; CopyFromIo(pm, smem + poff, 4U);
        if (pm[0] != '$' || pm[1] != 'P' || pm[2] != 'R' || pm[3] != 'T') continue;
        uint32_t lim = Rd32(smem, poff + 12U);
        if (lim > psz) lim = psz;
        uint32_t pos = 32U;
        for (uint32_t c = 0; c < 512U && pos + 16U <= lim; c++) {
            if (Rd16(smem, poff + pos) != SMEM_PRIVATE_CANARY) break;
            uint16_t it = Rd16(smem, poff + pos + 2U);
            uint32_t esz = Rd32(smem, poff + pos + 4U);
            uint16_t pad_d = Rd16(smem, poff + pos + 8U);
            uint16_t pad_h = Rd16(smem, poff + pos + 10U);
            uint32_t drel = pos + 16U + (uint32_t)pad_h;
            uint32_t next = drel + esz;
            if (esz > psz || next <= pos || next > lim) break;
            if (it == item_id) {
                *outOff = poff + drel;
                *outSz  = (esz >= pad_d) ? (esz - pad_d) : esz;
                return TRUE;
            }
            pos = next;
        }
        uint32_t free_cac = Rd32(smem, poff + 16U);
        uint32_t cli = (cl >= 16U && cl <= 1024U) ? cl : 32U;
        uint32_t hs = (16U + cli - 1U) & ~(cli - 1U);
        if (free_cac < psz && psz >= hs && free_cac >= lim) {
            uint32_t cp = psz - hs;
            for (uint32_t c = 0; c < 512U && cp > free_cac; c++) {
                if (Rd16(smem, poff + cp) != SMEM_PRIVATE_CANARY) break;
                uint16_t it = Rd16(smem, poff + cp + 2U);
                uint32_t esz = Rd32(smem, poff + cp + 4U);
                uint16_t pad_d = Rd16(smem, poff + cp + 8U);
                if (esz == 0U || esz > cp || cp - esz < free_cac) break;
                uint32_t drel = cp - esz;
                if (it == item_id) {
                    *outOff = poff + drel;
                    *outSz  = (esz >= pad_d) ? (esz - pad_d) : esz;
                    return TRUE;
                }
                if (drel < hs) break;
                cp = drel - hs;
            }
        }
    }
    return FALSE;
}

static BOOLEAN ReadSmp2pEntry(const volatile uint8_t *smem, uint32_t item_id, const char *ename, uint32_t *outVal) {
    uint32_t off = 0, sz = 0;
    if (!SmemFindItem(smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, item_id, &off, &sz)) return FALSE;
    if (sz < 20U || Rd32(smem, off) != SMP2P_MAGIC) return FALSE;
    uint16_t valid = Rd16(smem, off + 14U);
    if (valid > 16U) valid = 16U;
    for (uint16_t i = 0; i < valid; i++) {
        uint32_t eo = off + 20U + (uint32_t)i * 20U;
        if (eo + 20U > off + sz) break;
        char nm[17]; CopyFromIo(nm, smem + eo, 16U); nm[16] = 0;
        if (strcmp(nm, ename) == 0) {
            *outVal = Rd32(smem, eo + 16U);
            return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN SmemAllocUncachedItem(volatile uint8_t *smem, uint16_t tgt_h0, uint16_t tgt_h1,
                                     uint16_t item_id, uint32_t reqSize,
                                     uint32_t *outOff, uint32_t *outSz) {
    if (!smem || reqSize == 0U) return FALSE;
    if (SmemFindItem(smem, tgt_h0, tgt_h1, item_id, outOff, outSz)) return TRUE;

    volatile uint8_t *mtx = MapIo(PA_TCSR_MUTEX3, SZ_TCSR_MUTEX);
    if (!mtx) return FALSE;
    BOOLEAN locked = FALSE;
    for (uint32_t tries = 0; tries < 1000U; tries++) {
        Wr32(mtx, 0U, 1U);
        __dmb(_ARM64_BARRIER_SY);
        if (Rd32(mtx, 0U) == 1U) {
            locked = TRUE;
            break;
        }
        KeStallExecutionProcessor(10U);
    }
    if (!locked) {
        UnmapIo(&mtx, SZ_TCSR_MUTEX);
        return FALSE;
    }

    BOOLEAN ok = FALSE;
    if (SmemFindItem(smem, tgt_h0, tgt_h1, item_id, outOff, outSz)) {
        ok = TRUE;
    } else {
        uint32_t pt_off = SZ_SMEM - SZ_SMEM_PTABLE_TAIL;
        uint8_t magic[4]; CopyFromIo(magic, smem + pt_off, 4U);
        if (magic[0] == '$' && magic[1] == 'T' && magic[2] == 'O' && magic[3] == 'C') {
            uint32_t pt_num = Rd32(smem, pt_off + 8U);
            uint32_t max_e  = (SZ_SMEM_PTABLE_TAIL - 32U) / 48U;
            if (pt_num > max_e) pt_num = max_e;
            for (uint32_t i = 0; i < pt_num; i++) {
                uint32_t eo   = pt_off + 32U + i * 48U;
                uint32_t poff = Rd32(smem, eo + 0U);
                uint32_t psz  = Rd32(smem, eo + 4U);
                uint16_t h0   = Rd16(smem, eo + 12U);
                uint16_t h1   = Rd16(smem, eo + 14U);
                if (poff == 0U || psz < 64U || poff + psz > SZ_SMEM) continue;
                if (!((h0 == tgt_h0 && h1 == tgt_h1) || (h0 == tgt_h1 && h1 == tgt_h0))) continue;

                uint8_t pm[4]; CopyFromIo(pm, smem + poff, 4U);
                if (pm[0] != '$' || pm[1] != 'P' || pm[2] != 'R' || pm[3] != 'T') continue;

                uint32_t free_unc = Rd32(smem, poff + 12U);
                uint32_t free_cac = Rd32(smem, poff + 16U);
                uint32_t aligned  = (reqSize + 7U) & ~7U;
                uint16_t pad_d    = (uint16_t)(aligned - reqSize);
                if (free_unc < 32U || free_cac > psz || free_unc > free_cac) break;
                if ((free_cac - free_unc) < (16U + aligned)) break;

                uint32_t hdrOff  = poff + free_unc;
                uint32_t dataOff = hdrOff + 16U;
                for (uint32_t b = 0; b < aligned; b += 4U) {
                    Wr32(smem, dataOff + b, 0U);
                }
                Wr32(smem, hdrOff + 0U, (uint32_t)SMEM_PRIVATE_CANARY | ((uint32_t)item_id << 16));
                Wr32(smem, hdrOff + 4U, aligned);
                Wr32(smem, hdrOff + 8U, (uint32_t)pad_d);
                Wr32(smem, hdrOff + 12U, 0U);
                __dmb(_ARM64_BARRIER_SY);
                Wr32(smem, poff + 12U, free_unc + 16U + aligned);
                __dmb(_ARM64_BARRIER_SY);
                *outOff = dataOff;
                *outSz  = reqSize;
                ok = TRUE;
                break;
            }
        }
    }

    __dmb(_ARM64_BARRIER_SY);
    Wr32(mtx, 0U, 0U);
    __dmb(_ARM64_BARRIER_SY);
    UnmapIo(&mtx, SZ_TCSR_MUTEX);
    return ok;
}

static VOID KickSmp2pIpcc(volatile uint8_t *ipcc) {
    if (!ipcc) return;
    __dmb(_ARM64_BARRIER_SY);
    Wr32(ipcc, IPCC_SEND_ID_OFF, (IPCC_CLIENT_LPASS << 16) | IPCC_SIGNAL_SMP2P);
}

/* Acknowledge ADSP's SMP2P RESTART handshake (item 443 flags bit 0 -> item 429 flags bit 1)
 * matching Linux qcom_smp2p and UniXNU QcomSmp2p.h. */
static BOOLEAN ServiceSmp2pAck(volatile uint8_t *smem, volatile uint8_t *ipcc) {
    if (!smem) return FALSE;
    uint32_t inOff = 0, inSz = 0, outOff = 0, outSz = 0;
    if (!SmemFindItem(smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_SMP2P_ADSP_IN, &inOff, &inSz)) return FALSE;
    if (!SmemFindItem(smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_SMP2P_ADSP_OUT, &outOff, &outSz)) return FALSE;
    if (inSz < 20U || outSz < 20U) return FALSE;
    if (Rd32(smem, inOff) != SMP2P_MAGIC || Rd32(smem, outOff) != SMP2P_MAGIC) return FALSE;

    uint32_t inFlags  = Rd32(smem, inOff + 16U);
    uint32_t outFlags = Rd32(smem, outOff + 16U);
    uint32_t inRestart = inFlags & 1U;
    uint32_t outAck    = (outFlags >> 1) & 1U;
    if (inRestart != outAck) {
        if (inRestart) outFlags |= (1U << 1);
        else           outFlags &= ~(1U << 1);
        Wr32(smem, outOff + 16U, outFlags);
        KickSmp2pIpcc(ipcc);
        return TRUE;
    }
    return FALSE;
}

static VOID EnsureSmp2pMasterKernel(volatile uint8_t *smem, volatile uint8_t *ipcc) {
    if (!smem) return;
    uint32_t off = 0, sz = 0;
    BOOLEAN existed = SmemFindItem(smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_SMP2P_ADSP_OUT, &off, &sz);
    if (!existed) {
        if (!SmemAllocUncachedItem(smem, SMEM_HOST_APPS, SMEM_HOST_ADSP,
                                   SMEM_SMP2P_ADSP_OUT, SMP2P_ITEM_BYTES, &off, &sz)) {
            QcomAudLogFmt("[PIL] SMP2P item %u alloc failed\r\n", SMEM_SMP2P_ADSP_OUT);
            return;
        }
    }
    if (sz < 40U) return;
    if (Rd32(smem, off) != SMP2P_MAGIC) {
        for (uint32_t b = 0; b + 4U <= sz; b += 4U) {
            Wr32(smem, off + b, 0U);
        }
        /* version=1, features=SMP2P_FEATURE_SSR_ACK(1), local_pid=APPS(0), remote_pid=ADSP(2), total=16, valid=1 */
        Wr32(smem, off + 0U,  SMP2P_MAGIC);
        Wr32(smem, off + 4U,  1U | (1U << 8));
        Wr32(smem, off + 8U,  (uint32_t)SMEM_HOST_APPS | ((uint32_t)SMEM_HOST_ADSP << 16));
        Wr32(smem, off + 12U, 16U | (0U << 16));
        Wr32(smem, off + 16U, 0U);
        static const uint8_t kName[16] = "master-kernel";
        for (uint32_t i = 0; i < 16U; i++) {
            smem[off + 20U + i] = kName[i];
        }
        Wr32(smem, off + 36U, 0U);
        __dmb(_ARM64_BARRIER_SY);
        Wr32(smem, off + 12U, 16U | (1U << 16));
        __dmb(_ARM64_BARRIER_SY);
    }
    KickSmp2pIpcc(ipcc);
    QcomAudLogFmt("[PIL] SMP2P item %u master-kernel ready + kicked (existed=%d off=0x%x sz=%u)\r\n",
                  SMEM_SMP2P_ADSP_OUT, existed ? 1 : 0, off, sz);
}

typedef struct _CMD_DB_ARC {
    uint32_t Addr;
    uint16_t Vlvls[16];
    uint32_t NumVlvls;
} CMD_DB_ARC;

static uint32_t CmdDbLookup(const volatile uint8_t *db, const char *name) {
    if (!db || db[4] != 0xDB || db[5] != 0x30 || db[6] != 0x03 || db[7] != 0x0C) return 0U;
    uint32_t nlen = (uint32_t)strlen(name);
    if (nlen > 8U) nlen = 8U;
    for (uint32_t i = 0; i < 8U; i++) {
        const volatile uint8_t *r = db + 8U + 16U * i;
        uint16_t slv = *(const volatile uint16_t *)(r + 0);
        uint16_t ho  = *(const volatile uint16_t *)(r + 2);
        uint16_t cnt = *(const volatile uint16_t *)(r + 6);
        if (slv == 0U || 144U + (uint32_t)ho + 24U * (uint32_t)cnt > SZ_CMD_DB) break;
        const volatile uint8_t *e = db + 144U + ho;
        for (uint32_t j = 0; j < cnt; j++, e += 24U) {
            BOOLEAN ok = TRUE;
            for (uint32_t k = 0; k < 8U; k++) {
                uint8_t c = (k < nlen) ? (uint8_t)name[k] : 0U;
                if (e[k] != c) { ok = FALSE; break; }
            }
            if (ok) return *(const volatile uint32_t *)(e + 16U);
        }
    }
    return 0U;
}

static BOOLEAN CmdDbLookupArc(const volatile uint8_t *db, const char *name, CMD_DB_ARC *out) {
    RtlZeroMemory(out, sizeof(*out));
    if (!db || db[4] != 0xDB || db[5] != 0x30 || db[6] != 0x03 || db[7] != 0x0C) return FALSE;
    uint32_t nlen = (uint32_t)strlen(name);
    if (nlen > 8U) nlen = 8U;
    for (uint32_t i = 0; i < 8U; i++) {
        const volatile uint8_t *r = db + 8U + 16U * i;
        uint16_t slv  = *(const volatile uint16_t *)(r + 0);
        uint16_t ho   = *(const volatile uint16_t *)(r + 2);
        uint16_t doff = *(const volatile uint16_t *)(r + 4);
        uint16_t cnt  = *(const volatile uint16_t *)(r + 6);
        if (slv == 0U || 144U + (uint32_t)ho + 24U * (uint32_t)cnt > SZ_CMD_DB) break;
        const volatile uint8_t *e = db + 144U + ho;
        for (uint32_t j = 0; j < cnt; j++, e += 24U) {
            BOOLEAN ok = TRUE;
            for (uint32_t k = 0; k < 8U; k++) {
                uint8_t c = (k < nlen) ? (uint8_t)name[k] : 0U;
                if (e[k] != c) { ok = FALSE; break; }
            }
            if (ok) {
                out->Addr = *(const volatile uint32_t *)(e + 16U);
                uint16_t alen = *(const volatile uint16_t *)(e + 20U);
                uint16_t aoff = *(const volatile uint16_t *)(e + 22U);
                uint32_t absOff = 144U + (uint32_t)doff + (uint32_t)aoff;
                if (alen >= 2U && absOff + alen <= SZ_CMD_DB) {
                    uint32_t max16 = alen >> 1;
                    const volatile uint16_t *aux = (const volatile uint16_t *)(db + absOff);
                    if (max16 > 16U) max16 = 16U;
                    for (uint32_t idx = 0; idx < max16; idx++) {
                        out->Vlvls[idx] = aux[idx];
                        if (idx > 0U && out->Vlvls[idx - 1U] != 0U && aux[idx] == 0U) break;
                        out->NumVlvls = idx + 1U;
                    }
                }
                return TRUE;
            }
        }
    }
    return FALSE;
}

static uint32_t FindArcIdx(const CMD_DB_ARC *arc, uint16_t minVlvl) {
    for (uint32_t i = 0; i < arc->NumVlvls; i++) {
        if (arc->Vlvls[i] >= minVlvl) return i;
    }
    for (INT32 i = (INT32)arc->NumVlvls - 1; i >= 0; i--) {
        if (arc->Vlvls[i] != 0U) return (uint32_t)i;
    }
    return 0U;
}

/* Use active TCS 1 (+0x2A0 stride on SM8550 RSC v3) so QcomAudio never contends
 * with WiFi/keyboard/power drivers using TCS 0 (UniXNU AdspProbe parity). */
static BOOLEAN RpmhWriteTcs(volatile uint8_t *rscDrv2, uint32_t tcsIdx, uint32_t addr, uint32_t data) {
    if (!rscDrv2 || addr == 0U || tcsIdx > 2U) return FALSE;
    volatile uint8_t *irqBase = rscDrv2 + 0xD00U;
    volatile uint8_t *tcs     = irqBase + tcsIdx * 0x2A0U;
    uint32_t irqBit           = 1U << tcsIdx;
    if (!PollMaskMs(tcs, 0x28U, 1U, 1U, 10U)) return FALSE;
    uint32_t svIrq = Rd32(irqBase, 0x00U), svW = Rd32(tcs, 0x20U), svEn = Rd32(tcs, 0x2CU);
    uint32_t svM = Rd32(tcs, 0x34U), svA = Rd32(tcs, 0x38U), svD = Rd32(tcs, 0x3CU);
    Wr32(irqBase, 0x08U, irqBit);
    if ((svIrq & irqBit) == 0U) Wr32(irqBase, 0x00U, svIrq | irqBit);
    Wr32(tcs, 0x2CU, 0U);
    Wr32(tcs, 0x34U, 8U | 0x100U | 0x10000U);
    Wr32(tcs, 0x38U, addr);
    Wr32(tcs, 0x3CU, data);
    Wr32(tcs, 0x20U, 1U);
    Wr32(tcs, 0x2CU, 1U);
    uint32_t c = Rd32(tcs, 0x24U);
    c &= ~(1U << 24); Wr32(tcs, 0x24U, c); (void)Rd32(tcs, 0x24U);
    c &= ~(1U << 16); Wr32(tcs, 0x24U, c); (void)Rd32(tcs, 0x24U);
    c |=  (1U << 16); Wr32(tcs, 0x24U, c); (void)Rd32(tcs, 0x24U);
    c |=  (1U << 24); Wr32(tcs, 0x24U, c);
    BOOLEAN ok = PollMaskMs(irqBase, 0x04U, irqBit, irqBit, 100U);
    BOOLEAN id = PollMaskMs(tcs, 0x28U, 1U, 1U, 10U);
    if (id) {
        Wr32(tcs, 0x2CU, 0U); Wr32(tcs, 0x20U, svW);
        Wr32(tcs, 0x34U, svM); Wr32(tcs, 0x38U, svA); Wr32(tcs, 0x3CU, svD);
        Wr32(tcs, 0x2CU, svEn);
    }
    Wr32(irqBase, 0x08U, irqBit);
    if (svIrq != Rd32(irqBase, 0x00U)) Wr32(irqBase, 0x00U, svIrq);
    return (ok && id);
}

static uint32_t g_AdspLcxAddr = 0U;
static uint32_t g_AdspLmxAddr = 0U;
static BOOLEAN  g_AdspHandedOver = FALSE;

static VOID ServiceAdspSmp2pAndHandover(volatile uint8_t *smem, volatile uint8_t *ipcc) {
    if (!smem) return;
    (void)ServiceSmp2pAck(smem, ipcc);
    if (g_AdspHandedOver) return;
    uint32_t sv = 0U;
    if (ReadSmp2pEntry(smem, SMEM_SMP2P_ADSP_IN, "slave-kernel", &sv) && (sv & (1U << 2))) {
        g_AdspHandedOver = TRUE;
        if (g_AdspLcxAddr != 0U || g_AdspLmxAddr != 0U) {
            volatile uint8_t *rsc = MapIo(PA_RSC_DRV2_BASE, SZ_RSC_DRV2);
            if (rsc) {
                BOOLEAN okLcx = (g_AdspLcxAddr == 0U) || RpmhWriteTcs(rsc, 1U, g_AdspLcxAddr, 0U);
                BOOLEAN okLmx = (g_AdspLmxAddr == 0U) || RpmhWriteTcs(rsc, 1U, g_AdspLmxAddr, 0U);
                UnmapIo(&rsc, SZ_RSC_DRV2);
                QcomAudLogFmt("[PIL] SMP2P handover (sv=0x%x) -> released lcx/lmx proxy votes (ok=%d/%d)\r\n",
                              sv, okLcx ? 1 : 0, okLmx ? 1 : 0);
                QcomAudLogFlush();
            }
        }
    }
}

static VOID PollAdspSmp2pHandoverOnce(VOID) {
    if (g_AdspHandedOver) return;
    volatile uint8_t *smem = MapIo(PA_SMEM_BASE, SZ_SMEM);
    volatile uint8_t *ipcc = MapIo(PA_IPCC_BASE, SZ_IPCC);
    if (smem) {
        ServiceAdspSmp2pAndHandover(smem, ipcc);
    }
    UnmapIo(&ipcc, SZ_IPCC);
    UnmapIo(&smem, SZ_SMEM);
}

static BOOLEAN AossQmpSend(const char *msg) {
    volatile uint8_t *qmp  = MapIo(PA_QMP_BASE, SZ_QMP);
    volatile uint8_t *ipcc = MapIo(PA_IPCC_BASE, SZ_IPCC);
    BOOLEAN ok = FALSE;
    if (qmp && ipcc) {
        uint32_t magic = Rd32(qmp, 0x00U), ver = Rd32(qmp, 0x04U);
        uint32_t mlink = Rd32(qmp, 0x24U), mlack = Rd32(qmp, 0x28U);
        uint32_t mch   = Rd32(qmp, 0x2CU), mcack = Rd32(qmp, 0x30U);
        uint32_t msz   = Rd32(qmp, 0x34U), off   = Rd32(qmp, 0x38U);
        if (magic == 0x4D41494CU && ver == 1U && off >= 0x3CU && off + 100U <= 0x400U) {
            BOOLEAN rdy = TRUE;
            if ((mlink & 0xFFFFU) != 0xFFFFU || (mlack & 0xFFFFU) != 0xFFFFU) {
                Wr32(qmp, 0x10U, Rd32(qmp, 0x0CU));
                Wr32(qmp, 0x24U, 0x0000FFFFU);
                __dmb(_ARM64_BARRIER_SY);
                Wr32(ipcc, IPCC_SEND_ID_OFF, 0U);
                rdy = PollMaskMs(qmp, 0x28U, 0xFFFFU, 0xFFFFU, 500U);
            }
            if (rdy && ((mch & 0xFFFFU) != 0xFFFFU || (mcack & 0xFFFFU) != 0xFFFFU)) {
                Wr32(qmp, 0x2CU, 0x0000FFFFU);
                __dmb(_ARM64_BARRIER_SY);
                Wr32(ipcc, IPCC_SEND_ID_OFF, 0U);
                rdy = PollMaskMs(qmp, 0x14U, 0xFFFFU, 0xFFFFU, 500U);
                if (rdy) {
                    Wr32(qmp, 0x18U, 0x0000FFFFU);
                    __dmb(_ARM64_BARRIER_SY);
                    Wr32(ipcc, IPCC_SEND_ID_OFF, 0U);
                    rdy = PollMaskMs(qmp, 0x30U, 0xFFFFU, 0xFFFFU, 500U);
                }
            }
            if (rdy && PollMaskMs(qmp, off, 0xFFFFFFFFU, 0U, 200U)) {
                uint8_t buf[96]; RtlZeroMemory(buf, sizeof(buf));
                ULONG len = 0U;
                while (len < 92U && msg[len]) { buf[len] = (uint8_t)msg[len]; len++; }
                ULONG txLen = (len + 4U) & ~3U;
                if (txLen < 64U) txLen = 64U;
                if (msz >= 4U && txLen + 4U > msz) txLen = (msz - 4U) & ~3U;
                for (ULONG i = 0; i < txLen; i += 4U) {
                    uint32_t w = (uint32_t)buf[i] | ((uint32_t)buf[i+1] << 8) |
                                 ((uint32_t)buf[i+2] << 16) | ((uint32_t)buf[i+3] << 24);
                    Wr32(qmp, off + 4U + i, w);
                }
                __dmb(_ARM64_BARRIER_ST);
                Wr32(qmp, off, txLen);
                (void)Rd32(qmp, off);
                Wr32(ipcc, IPCC_SEND_ID_OFF, 0U);
                ok = PollMaskMs(qmp, off, 0xFFFFFFFFU, 0U, 1000U);
                if (!ok) Wr32(qmp, off, 0U);
            }
        }
    }
    UnmapIo(&ipcc, SZ_IPCC);
    UnmapIo(&qmp, SZ_QMP);
    return ok;
}

static BOOLEAN LoadElfSplitSegments(PCWSTR dirPrefix, PCWSTR imgName, uint64_t pasId,
                                    uint64_t carvePa, uint32_t carveSz,
                                    PVOID *outMetaVa, SIZE_T *outMetaSz) {
    WCHAR *pathBuf = (WCHAR *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 320U * sizeof(WCHAR), QCOM_AUDIO_TAG);
    if (!pathBuf) return FALSE;
    _snwprintf(pathBuf, 319, L"%s\\%s.mdt", dirPrefix, imgName);
    pathBuf[319] = 0;

    UNICODE_STRING u; OBJECT_ATTRIBUTES oa; IO_STATUS_BLOCK isb; HANDLE fh = NULL;
    RtlInitUnicodeString(&u, pathBuf);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    NTSTATUS st = ZwCreateFile(&fh, GENERIC_READ, &oa, &isb, NULL, 0,
                               FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
                               FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
    if (!NT_SUCCESS(st)) {
        QcomAudLogFmt("[PIL] Open %S failed st=0x%08x\r\n", pathBuf, st);
        ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG);
        return FALSE;
    }

    uint8_t *mdt = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 65536U, QCOM_AUDIO_TAG);
    if (!mdt) { ZwClose(fh); ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG); return FALSE; }
    LARGE_INTEGER off0; off0.QuadPart = 0;
    st = ZwReadFile(fh, NULL, NULL, NULL, &isb, mdt, 65536U, &off0, NULL);
    ZwClose(fh);
    ULONG mdtLen = (ULONG)isb.Information;
    if (!NT_SUCCESS(st) || mdtLen < 52U || mdt[0] != 0x7F || mdt[1] != 'E' || mdt[2] != 'L' || mdt[3] != 'F') {
        QcomAudLogFmt("[PIL] Invalid ELF mdt %S len=%u\r\n", imgName, mdtLen);
        ExFreePoolWithTag(mdt, QCOM_AUDIO_TAG);
        ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG);
        return FALSE;
    }

    uint32_t phoff = Le32(mdt + 28), phnum = Le16(mdt + 44);
    if (phoff + phnum * 32U > mdtLen) {
        ExFreePoolWithTag(mdt, QCOM_AUDIO_TAG);
        ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG);
        return FALSE;
    }

    uint64_t minPa = 0xFFFFFFFFFFFFFFFFULL, maxPa = 0ULL;
    BOOLEAN reloc = FALSE;
    for (uint32_t i = 0; i < phnum; i++) {
        const uint8_t *ph = mdt + phoff + i * 32U;
        uint32_t pt = Le32(ph + 0), fl = Le32(ph + 24), pa = Le32(ph + 12), ms = Le32(ph + 20);
        if (pt != 1U || ((fl >> 24) & 7U) == 2U || ms == 0U) continue;
        if (fl & (1U << 27)) reloc = TRUE;
        if ((uint64_t)pa < minPa) minPa = (uint64_t)pa;
        uint64_t e = ((uint64_t)pa + (uint64_t)ms + 0xFFFULL) & ~0xFFFULL;
        if (e > maxPa) maxPa = e;
    }
    if (minPa >= maxPa || (maxPa - minPa) > (uint64_t)carveSz) {
        ExFreePoolWithTag(mdt, QCOM_AUDIO_TAG);
        ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG);
        return FALSE;
    }

    SIZE_T metaBytes = ((SIZE_T)mdtLen + 0xFFFU) & ~(SIZE_T)0xFFFU;
    uint64_t metaPa = 0;
    PVOID metaVa = AllocContig36(metaBytes, &metaPa);
    if (!metaVa) {
        ExFreePoolWithTag(mdt, QCOM_AUDIO_TAG);
        ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG);
        return FALSE;
    }
    RtlCopyMemory(metaVa, mdt, mdtLen);
    __dmb(_ARM64_BARRIER_SY);

    ULONGLONG r0 = ~0ULL, r1 = 0;
    (void)ScmCall64(0x42000201ULL, 2ULL | (2ULL << 6), pasId, metaPa, 0ULL, 0ULL, &r0, &r1);
    if (r0 != 0 || r1 != 0) {
        QcomAudLogFmt("[PIL] PAS_INIT_IMAGE(%llu) failed r0=0x%llx r1=0x%llx\r\n", pasId, r0, r1);
        MmFreeContiguousMemorySpecifyCache(metaVa, metaBytes, MmNonCached);
        ExFreePoolWithTag(mdt, QCOM_AUDIO_TAG);
        ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG);
        return FALSE;
    }
    if (reloc) {
        (void)ScmCall64(0x42000202ULL, 3ULL, pasId, carvePa, maxPa - minPa, 0ULL, &r0, &r1);
        if (r0 != 0 || r1 != 0) {
            QcomAudLogFmt("[PIL] PAS_MEM_SETUP(%llu) failed r0=0x%llx r1=0x%llx\r\n", pasId, r0, r1);
            MmFreeContiguousMemorySpecifyCache(metaVa, metaBytes, MmNonCached);
            ExFreePoolWithTag(mdt, QCOM_AUDIO_TAG);
            ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG);
            return FALSE;
        }
    }

    uint8_t *chunk = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 65536U, QCOM_AUDIO_TAG);
    BOOLEAN ok = (chunk != NULL);
    uint64_t baseOffset = reloc ? minPa : carvePa;
    for (uint32_t i = 0; i < phnum && ok; i++) {
        const uint8_t *ph = mdt + phoff + i * 32U;
        uint32_t pt = Le32(ph + 0), fl = Le32(ph + 24), pa32 = Le32(ph + 12);
        uint32_t fs = Le32(ph + 16), ms = Le32(ph + 20);
        if (pt != 1U || ((fl >> 24) & 7U) == 2U || ms == 0U) continue;

        uint64_t dstPhys = carvePa + ((uint64_t)pa32 - baseOffset);
        uint64_t mapPhys = dstPhys & ~0xFFFULL;
        uint32_t lead    = (uint32_t)(dstPhys - mapPhys);
        SIZE_T mapSz     = ((SIZE_T)lead + (SIZE_T)ms + 0xFFFU) & ~(SIZE_T)0xFFFU;
        volatile uint8_t *dst = MapIoWc(mapPhys, mapSz);
        if (!dst) { ok = FALSE; break; }

        if (fs > 0U) {
            _snwprintf(pathBuf, 319, L"%s\\%s.b%02u", dirPrefix, imgName, i);
            pathBuf[319] = 0;
            UNICODE_STRING su; OBJECT_ATTRIBUTES soa; IO_STATUS_BLOCK sisb; HANDLE sh = NULL;
            RtlInitUnicodeString(&su, pathBuf);
            InitializeObjectAttributes(&soa, &su, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
            if (!NT_SUCCESS(ZwCreateFile(&sh, GENERIC_READ, &soa, &sisb, NULL, 0,
                                         FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
                                         FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
                UnmapIo(&dst, mapSz);
                ok = FALSE;
                break;
            }
            ULONG rdTotal = 0;
            while (rdTotal < fs) {
                LARGE_INTEGER roff; roff.QuadPart = (LONGLONG)rdTotal;
                ULONG want = fs - rdTotal;
                if (want > 65536U) want = 65536U;
                NTSTATUS rst = ZwReadFile(sh, NULL, NULL, NULL, &sisb, chunk, want, &roff, NULL);
                if (!NT_SUCCESS(rst) || sisb.Information == 0U) break;
                CopyToIo64(dst + lead + rdTotal, chunk, (SIZE_T)sisb.Information);
                rdTotal += (ULONG)sisb.Information;
            }
            ZwClose(sh);
            if (rdTotal != fs) { UnmapIo(&dst, mapSz); ok = FALSE; break; }
        }
        if (ms > fs) ZeroIo64(dst + lead + fs, (SIZE_T)(ms - fs));
        __dmb(_ARM64_BARRIER_SY);
        UnmapIo(&dst, mapSz);
    }

    if (chunk) ExFreePoolWithTag(chunk, QCOM_AUDIO_TAG);
    ExFreePoolWithTag(mdt, QCOM_AUDIO_TAG);
    ExFreePoolWithTag(pathBuf, QCOM_AUDIO_TAG);
    if (!ok) {
        MmFreeContiguousMemorySpecifyCache(metaVa, metaBytes, MmNonCached);
        return FALSE;
    }
    *outMetaVa = metaVa;
    *outMetaSz = metaBytes;
    return TRUE;
}

static BOOLEAN AdspFileExists(PCWSTR dirPrefix, PCWSTR fileName) {
    WCHAR path[320];
    _snwprintf(path, 319, L"%s\\%s", dirPrefix, fileName);
    path[319] = 0;
    UNICODE_STRING u; OBJECT_ATTRIBUTES oa; IO_STATUS_BLOCK isb; HANDLE h = NULL;
    RtlInitUnicodeString(&u, path);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwCreateFile(&h, FILE_READ_ATTRIBUTES | SYNCHRONIZE, &oa, &isb, NULL, 0,
                                 FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
                                 FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0))) {
        return FALSE;
    }
    ZwClose(h);
    return TRUE;
}

static VOID NotifyAdspOwnerHandover(VOID) {
    UNICODE_STRING cbName;
    OBJECT_ATTRIBUTES oa;
    PCALLBACK_OBJECT cbObj = NULL;
    RtlInitUnicodeString(&cbName, L"\\Callback\\WinShengAdspOwner");
    InitializeObjectAttributes(&oa, &cbName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
    if (NT_SUCCESS(ExCreateCallback(&cbObj, &oa, TRUE, TRUE)) && cbObj) {
        ExNotifyCallback(cbObj, (PVOID)(ULONG_PTR)1U, NULL);
        ObDereferenceObject(cbObj);
        SleepMs(60U); /* allow QcomSensors SnsAdspThread to cleanly detach from SMEM GLink + IPCC */
    }
}

static VOID DumpPm8550bChargerSpmi(const char *tag);
static VOID PrepareSdamBootReasonForAdsp(VOID);

static BOOLEAN BootAdspFresh(VOID) {
    static const PCWSTR kFwDirs[] = {
        L"\\??\\C:\\Windows\\System32\\drivers\\sheng_adsp",
        L"\\??\\C:\\Windows\\System32\\drivers\\WinShengFw\\fw_adsp",
        L"\\??\\C:\\Windows\\System32\\drivers\\s23audio\\fw"
    };
    PCWSTR fwDir = NULL;
    for (uint32_t d = 0; d < 3U; d++) {
        if (AdspFileExists(kFwDirs[d], L"adsp_dtb.mdt") && AdspFileExists(kFwDirs[d], L"adsp.mdt")) {
            fwDir = kFwDirs[d];
            break;
        }
    }
    if (!fwDir) {
        QcomAudLogFmt("[PIL] Missing adsp_dtb.mdt/adsp.mdt in sheng_adsp, WinShengFw\\fw_adsp, and s23audio\\fw\r\n");
        QcomAudLogFlush();
        return FALSE;
    }

    /* Ask QcomSensors to cleanly release SMEM GLink items 478/479/480 BEFORE resetting ADSP */
    NotifyAdspOwnerHandover();

    /* If ADSP was previously booted in this session, shut it down cleanly and zero GLink descriptors */
    volatile uint8_t *smemPre = MapIo(PA_SMEM_BASE, SZ_SMEM);
    if (smemPre) {
        uint32_t doff = 0, dsz = 0, f1o = 0, f1s = 0;
        BOOLEAN hasF1 = SmemFindItem(smemPre, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_GLINK_FIFO_1, &f1o, &f1s);
        if (hasF1 && f1s >= 4096U) {
            ULONGLONG r0 = 0, r1 = 0;
            (void)ScmCall64(0x42000206ULL, 1ULL, PAS_ID_ADSP, 0ULL, 0ULL, 0ULL, &r0, &r1);
            (void)ScmCall64(0x42000206ULL, 1ULL, PAS_ID_ADSP_DTB, 0ULL, 0ULL, 0ULL, &r0, &r1);
            if (SmemFindItem(smemPre, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_GLINK_DESC, &doff, &dsz) && dsz >= 16U) {
                volatile uint32_t *descs = (volatile uint32_t *)(smemPre + doff);
                descs[0] = 0U; descs[1] = 0U; descs[2] = 0U; descs[3] = 0U;
                __dmb(_ARM64_BARRIER_SY);
            }
            SleepMs(50U);
            QcomAudLogFmt("[PIL] Clean reset of prior ADSP session\r\n");
        }
        /* Allocate SMP2P APPS->ADSP item 429 ("master-kernel") and ring SMP2P doorbell BEFORE
         * PAS_AUTH_AND_RESET, matching Linux qcom_smp2p_probe() and UniXNU AdspProbe.cpp. */
        volatile uint8_t *ipccPre = MapIo(PA_IPCC_BASE, SZ_IPCC);
        EnsureSmp2pMasterKernel(smemPre, ipccPre);
        UnmapIo(&ipccPre, SZ_IPCC);
        UnmapIo(&smemPre, SZ_SMEM);
    }

    /* Vote ADSP proxy rails on active TCS 1 (never colliding with WiFi/keyboard TCS 0) and
     * release lcx.lvl/lmx.lvl upon ADSP SMP2P kHandover (bit 2), matching UniXNU AdspProbe. */
    g_AdspLcxAddr = 0U;
    g_AdspLmxAddr = 0U;
    g_AdspHandedOver = FALSE;
    const volatile uint8_t *db = MapIo(PA_CMD_DB_BASE, SZ_CMD_DB);
    volatile uint8_t *rsc = MapIo(PA_RSC_DRV2_BASE, SZ_RSC_DRV2);
    if (!db || !rsc) {
        UnmapIo(&rsc, SZ_RSC_DRV2);
        UnmapIo((volatile uint8_t **)&db, SZ_CMD_DB);
        return FALSE;
    }
    static const struct { const char *name; uint16_t minVlvl; } arcVotes[3] = {
        { "xo.lvl",  0x080U },
        { "lcx.lvl", 0x180U },
        { "lmx.lvl", 0x180U }
    };
    for (uint32_t i = 0; i < 3U; i++) {
        CMD_DB_ARC info;
        if (CmdDbLookupArc(db, arcVotes[i].name, &info) && info.Addr != 0U) {
            if (i == 1U) g_AdspLcxAddr = info.Addr;
            if (i == 2U) g_AdspLmxAddr = info.Addr;
            (void)RpmhWriteTcs(rsc, 1U, info.Addr, FindArcIdx(&info, arcVotes[i].minVlvl));
        }
    }
    /* USB-C / Type-C / USB PHY / eUSB2-repeater PM8550 rails matching BOTH TWRP and UniXNU:
     * NOTE: pm_humu_l1 (ldob1) and pm_humu_bob1 (bobb1) are DISABLED (users=0) in working TWRP
     *       and NEVER voted in UniXNU — do NOT force them ON!
     * - ldob5 (3104mV, NPM=7): pm8550b-eusb2-repeater vdd3-supply
     * - ldob15 (1800mV, NPM=7): pm8550b-eusb2-repeater vdd18-supply
     * - ldoe1 (880mV, NPM=7): USB QMP/eUSB2 PHY vdda-phy
     * - ldoe3 (1200mV, NPM=7): USB QMP/eUSB2 PHY vdda-pll
     * - ldof3 (912mV, NPM=7): USB eUSB2 PHY vdda-qref */
    uint32_t ldob5 = CmdDbLookup(db, "ldob5");
    if (ldob5 != 0U) {
        (void)RpmhWriteTcs(rsc, 1U, ldob5 + 0x0U, 3104U);
        (void)RpmhWriteTcs(rsc, 1U, ldob5 + 0x8U, 7U);
        (void)RpmhWriteTcs(rsc, 1U, ldob5 + 0x4U, 1U);
    }
    uint32_t ldob15 = CmdDbLookup(db, "ldob15");
    if (ldob15 != 0U) {
        (void)RpmhWriteTcs(rsc, 1U, ldob15 + 0x0U, 1800U);
        (void)RpmhWriteTcs(rsc, 1U, ldob15 + 0x8U, 7U);
        (void)RpmhWriteTcs(rsc, 1U, ldob15 + 0x4U, 1U);
    }
    uint32_t ldoe1 = CmdDbLookup(db, "ldoe1");
    if (ldoe1 != 0U) {
        (void)RpmhWriteTcs(rsc, 1U, ldoe1 + 0x0U, 880U);
        (void)RpmhWriteTcs(rsc, 1U, ldoe1 + 0x8U, 7U);
        (void)RpmhWriteTcs(rsc, 1U, ldoe1 + 0x4U, 1U);
    }
    uint32_t ldoe3 = CmdDbLookup(db, "ldoe3");
    if (ldoe3 != 0U) {
        (void)RpmhWriteTcs(rsc, 1U, ldoe3 + 0x0U, 1200U);
        (void)RpmhWriteTcs(rsc, 1U, ldoe3 + 0x8U, 7U);
        (void)RpmhWriteTcs(rsc, 1U, ldoe3 + 0x4U, 1U);
    }
    uint32_t ldof3 = CmdDbLookup(db, "ldof3");
    if (ldof3 != 0U) {
        (void)RpmhWriteTcs(rsc, 1U, ldof3 + 0x0U, 912U);
        (void)RpmhWriteTcs(rsc, 1U, ldof3 + 0x8U, 7U);
        (void)RpmhWriteTcs(rsc, 1U, ldof3 + 0x4U, 1U);
    }
    UnmapIo(&rsc, SZ_RSC_DRV2);
    UnmapIo((volatile uint8_t **)&db, SZ_CMD_DB);

    if (!AossQmpSend("{class: image, res: load_state, name: adsp, val: on}")) {
        QcomAudLogFmt("[PIL] AOSS QMP adsp=on failed\r\n");
        QcomAudLogFlush();
        return FALSE;
    }
    QcomAudLogFmt("[PIL] fwDir=%ws RPMh (ldob5=0x%x ldob15=0x%x ldoe1=0x%x ldoe3=0x%x ldof3=0x%x; ldob1/bobb1 untouched) + AOSS QMP adsp=on OK\r\n",
                  fwDir, ldob5, ldob15, ldoe1, ldoe3, ldof3);
    QcomAudLogFlush();

    PVOID dtbMetaVa = NULL; SIZE_T dtbMetaSz = 0;
    if (!LoadElfSplitSegments(fwDir, L"adsp_dtb", PAS_ID_ADSP_DTB, PA_ADSP_DTB_BASE, SZ_ADSP_DTB_REGION,
                              &dtbMetaVa, &dtbMetaSz)) {
        QcomAudLogFlush();
        return FALSE;
    }
    ULONGLONG r0 = ~0ULL, r1 = 0;
    (void)ScmCall64(0x42000205ULL, 1ULL, PAS_ID_ADSP_DTB, 0ULL, 0ULL, 0ULL, &r0, &r1);
    QcomAudLogFmt("[PIL] PAS_AUTH_AND_RESET(36) r0=0x%llx r1=0x%llx\r\n", r0, r1);
    QcomAudLogFlush();
    if (r0 != 0 || r1 != 0) {
        MmFreeContiguousMemorySpecifyCache(dtbMetaVa, dtbMetaSz, MmNonCached);
        return FALSE;
    }

    PVOID fwMetaVa = NULL; SIZE_T fwMetaSz = 0;
    if (!LoadElfSplitSegments(fwDir, L"adsp", PAS_ID_ADSP, PA_ADSP_FW_BASE, SZ_ADSP_FW_REGION,
                              &fwMetaVa, &fwMetaSz)) {
        MmFreeContiguousMemorySpecifyCache(dtbMetaVa, dtbMetaSz, MmNonCached);
        QcomAudLogFlush();
        return FALSE;
    }
    /* Strictly READ-ONLY SPMI snapshot right BEFORE ADSP charger_pd boots (while still charging!) */
    DumpPm8550bChargerSpmi("PRE-ADSP");
    /* Leave PMK8550 SDAM32 0x7f5e untouched (chgpd_boot_reason=0) so PDPHY initializes cleanly for
     * full 33W PD / 120W MiPPS / DP Alt-Mode; SC8581 WPCGATE lockout is prevented by sending
     * XM_BATT_KEYBOARD_PLUGIN (0xe4=1) via PMIC_RTR_ADSP_APPS matching Xiaomi sheng-u-oss. */
    (void)PrepareSdamBootReasonForAdsp;

    (void)ScmCall64(0x42000205ULL, 1ULL, PAS_ID_ADSP, 0ULL, 0ULL, 0ULL, &r0, &r1);
    QcomAudLogFmt("[PIL] PAS_AUTH_AND_RESET(1) r0=0x%llx r1=0x%llx\r\n", r0, r1);
    QcomAudLogFlush();
    MmFreeContiguousMemorySpecifyCache(fwMetaVa, fwMetaSz, MmNonCached);
    MmFreeContiguousMemorySpecifyCache(dtbMetaVa, dtbMetaSz, MmNonCached);
    if (r0 != 0 || r1 != 0) {
        return FALSE;
    }

    SleepMs(350U);

    volatile uint8_t *smem = MapIo(PA_SMEM_BASE, SZ_SMEM);
    volatile uint8_t *ipcc = MapIo(PA_IPCC_BASE, SZ_IPCC);
    if (!smem) {
        UnmapIo(&ipcc, SZ_IPCC);
        return FALSE;
    }
    BOOLEAN ready = FALSE;
    for (ULONG w = 0; w < 500U; w++) {
        uint32_t sv = 0, fo = 0, fs = 0;
        ServiceAdspSmp2pAndHandover(smem, ipcc);
        BOOLEAN smpOk = ReadSmp2pEntry(smem, SMEM_SMP2P_ADSP_IN, "slave-kernel", &sv);
        BOOLEAN f1Ok  = SmemFindItem(smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_GLINK_FIFO_1, &fo, &fs);
        if (smpOk && (sv & 1U)) {
            QcomAudLogFmt("[PIL] ADSP fatal SMP2P bit set sv=0x%x\r\n", sv);
            break;
        }
        if (f1Ok && fs >= 4096U) {
            QcomAudLogFmt("[PIL] ADSP ready in %ums (FIFO1 sz=%u smp2p=0x%x handover=%d)\r\n",
                          w * 10U + 350U, fs, smpOk ? sv : 0xFFFFFFFFU, g_AdspHandedOver ? 1 : 0);
            ready = TRUE;
            break;
        }
        SleepMs(10U);
    }
    UnmapIo(&ipcc, SZ_IPCC);
    UnmapIo(&smem, SZ_SMEM);
    if (ready) {
        DumpPm8550bChargerSpmi("POST-ADSP");
    }
    return ready;
}

/* ============================================================================
 * GLink SMEM Native + GPRv2 + PRM + AudioReach Graph Helpers
 * ========================================================================== */
static uint32_t GlinkRxAvail(GLINK_CTX *g) {
    if (!g->rx_fifo || g->rx_len == 0U) return 0U;
    uint32_t h = *g->rx_head, t = *g->rx_tail;
    if (h >= g->rx_len || t >= g->rx_len) return 0U;
    return (h >= t) ? (h - t) : (g->rx_len - t + h);
}

static VOID GlinkRxPeek(GLINK_CTX *g, void *dst, uint32_t off, uint32_t cnt) {
    uint32_t t = (*g->rx_tail + off) % g->rx_len;
    uint32_t n1 = g->rx_len - t;
    if (n1 > cnt) n1 = cnt;
    CopyFromIo(dst, g->rx_fifo + t, n1);
    if (n1 < cnt) CopyFromIo((uint8_t *)dst + n1, g->rx_fifo, cnt - n1);
}

static VOID GlinkRxAdv(GLINK_CTX *g, uint32_t cnt) {
    uint32_t adv = (cnt + 7U) & ~7U;
    uint32_t t = (*g->rx_tail + adv) % g->rx_len;
    __dmb(_ARM64_BARRIER_SY);
    *g->rx_tail = t;
    __dmb(_ARM64_BARRIER_ST);
}

static uint32_t GlinkTxAvail(GLINK_CTX *g) {
    uint32_t h = *g->tx_head, t = *g->tx_tail;
    if (h >= g->tx_len || t >= g->tx_len) return 0U;
    uint32_t av = (t <= h) ? (g->tx_len - h + t) : (t - h);
    return (av > 16U) ? (av - 16U) : 0U;
}

static BOOLEAN GlinkTxWriteRaw(GLINK_CTX *g, const void *h, uint32_t hlen, const void *d, uint32_t dlen) {
    uint32_t tot = (hlen + dlen + 7U) & ~7U;
    for (ULONG w = 0; w < 200U; w++) {
        if (GlinkTxAvail(g) >= tot) break;
        KeStallExecutionProcessor(100U);
    }
    if (GlinkTxAvail(g) < tot) return FALSE;
    uint32_t hd = *g->tx_head;
    if (hlen > 0U) {
        uint32_t n1 = g->tx_len - hd; if (n1 > hlen) n1 = hlen;
        CopyToIo(g->tx_fifo + hd, h, n1);
        if (n1 < hlen) CopyToIo(g->tx_fifo, (const uint8_t *)h + n1, hlen - n1);
        hd = (hd + hlen) % g->tx_len;
    }
    if (dlen > 0U && d) {
        uint32_t n1 = g->tx_len - hd; if (n1 > dlen) n1 = dlen;
        CopyToIo(g->tx_fifo + hd, d, n1);
        if (n1 < dlen) CopyToIo(g->tx_fifo, (const uint8_t *)d + n1, dlen - n1);
        hd = (hd + dlen) % g->tx_len;
    }
    hd = (hd + 7U) & ~7U;
    if (hd >= g->tx_len) hd -= g->tx_len;
    __dmb(_ARM64_BARRIER_ST);
    *g->tx_head = hd;
    __dmb(_ARM64_BARRIER_SY);
    Wr32(g->ipcc, IPCC_SEND_ID_OFF, (IPCC_CLIENT_LPASS << 16) | 0U);
    return TRUE;
}

static VOID GlinkLockAcquire(GLINK_CTX *g) {
    if (g && g->lock) {
        KeWaitForSingleObject(g->lock, Executive, KernelMode, FALSE, NULL);
    }
}

static VOID GlinkLockRelease(GLINK_CTX *g) {
    if (g && g->lock) {
        KeReleaseMutex(g->lock, FALSE);
    }
}

static VOID GlinkSendMsg8(GLINK_CTX *g, uint16_t cmd, uint16_t p1, uint32_t p2) {
    uint8_t msg[8];
    msg[0] = (uint8_t)(cmd & 0xFFU); msg[1] = (uint8_t)(cmd >> 8);
    msg[2] = (uint8_t)(p1 & 0xFFU);  msg[3] = (uint8_t)(p1 >> 8);
    msg[4] = (uint8_t)(p2 & 0xFFU);  msg[5] = (uint8_t)((p2 >> 8) & 0xFFU);
    msg[6] = (uint8_t)((p2 >> 16) & 0xFFU); msg[7] = (uint8_t)(p2 >> 24);
    (void)GlinkTxWriteRaw(g, msg, 8U, NULL, 0U);
}

static uint32_t GlinkAdvertiseIntents(GLINK_CTX *g, uint32_t cnt) {
    uint32_t added = 0U;
    for (uint32_t i = 0; i < cnt && g->liid_cnt < MAX_GLINK_INTENTS; i++) {
        uint32_t idx = g->liid_cnt++;
        g->liid_off[idx] = 0U;
        uint8_t pkt[16];
        uint16_t cmd = GLINK_CMD_INTENT;
        uint32_t c1 = 1U, sz = 2048U, id = idx + 1U;
        RtlCopyMemory(pkt + 0,  &cmd, 2);
        RtlCopyMemory(pkt + 2,  &g->lcid, 2);
        RtlCopyMemory(pkt + 4,  &c1, 4);
        RtlCopyMemory(pkt + 8,  &sz, 4);
        RtlCopyMemory(pkt + 12, &id, 4);
        if (GlinkTxWriteRaw(g, pkt, 16U, NULL, 0U)) {
            added++;
        } else {
            g->liid_cnt--;
            break;
        }
    }
    return added;
}

static BOOLEAN GlinkSendOpenLocked(GLINK_CTX *g, uint16_t lcid, const char *name) {
    uint8_t pkt[48];
    uint32_t nlen = (uint32_t)strlen(name) + 1U;
    uint32_t tot  = (8U + nlen + 7U) & ~7U;
    if (nlen > 36U || tot > sizeof(pkt)) return FALSE;
    RtlZeroMemory(pkt, tot);
    uint16_t cmd = GLINK_CMD_OPEN;
    RtlCopyMemory(pkt + 0, &cmd, 2);
    RtlCopyMemory(pkt + 2, &lcid, 2);
    RtlCopyMemory(pkt + 4, &nlen, 4);
    RtlCopyMemory(pkt + 8, name, nlen);
    return GlinkTxWriteRaw(g, pkt, tot, NULL, 0U);
}

static uint32_t GlinkAdvertisePmicIntents(GLINK_CTX *g, uint32_t cnt) {
    uint32_t added = 0U;
    for (uint32_t i = 0; i < cnt && g->pmic_liid_cnt < MAX_PMIC_LOCAL_INTENTS; i++) {
        uint32_t idx = g->pmic_liid_cnt++;
        g->pmic_liid_off[idx] = 0U;
        uint8_t pkt[16];
        uint16_t cmd = GLINK_CMD_INTENT;
        uint32_t c1 = 1U, sz = PMIC_RX_PKT_MAX, id = idx + 1U;
        RtlCopyMemory(pkt + 0,  &cmd, 2);
        RtlCopyMemory(pkt + 2,  &g->pmic_lcid, 2);
        RtlCopyMemory(pkt + 4,  &c1, 4);
        RtlCopyMemory(pkt + 8,  &sz, 4);
        RtlCopyMemory(pkt + 12, &id, 4);
        if (GlinkTxWriteRaw(g, pkt, 16U, NULL, 0U)) {
            added++;
        } else {
            g->pmic_liid_cnt--;
            break;
        }
    }
    return added;
}

static uint32_t GlinkAdvertiseIpcrtrIntents(GLINK_CTX *g, uint32_t cnt) {
    uint32_t added = 0U;
    for (uint32_t i = 0; i < cnt && g->ipcrtr_liid_cnt < MAX_IPCRTR_LOCAL_INTENTS; i++) {
        uint32_t idx = g->ipcrtr_liid_cnt++;
        g->ipcrtr_liid_off[idx] = 0U;
        uint8_t pkt[16];
        uint16_t cmd = GLINK_CMD_INTENT;
        uint32_t c1 = 1U, sz = IPCRTR_RX_PKT_MAX, id = idx + 1U;
        RtlCopyMemory(pkt + 0,  &cmd, 2);
        RtlCopyMemory(pkt + 2,  &g->ipcrtr_lcid, 2);
        RtlCopyMemory(pkt + 4,  &c1, 4);
        RtlCopyMemory(pkt + 8,  &sz, 4);
        RtlCopyMemory(pkt + 12, &id, 4);
        if (GlinkTxWriteRaw(g, pkt, 16U, NULL, 0U)) {
            added++;
        } else {
            g->ipcrtr_liid_cnt--;
            break;
        }
    }
    return added;
}

static uint32_t GlinkAdvertiseUlogIntents(GLINK_CTX *g, uint32_t cnt) {
    uint32_t added = 0U;
    for (uint32_t i = 0; i < cnt && g->ulog_liid_cnt < MAX_ULOG_LOCAL_INTENTS; i++) {
        uint32_t idx = g->ulog_liid_cnt++;
        g->ulog_liid_off[idx] = 0U;
        uint8_t pkt[16];
        uint16_t cmd = GLINK_CMD_INTENT;
        uint32_t c1 = 1U, sz = ULOG_RX_PKT_MAX, id = idx + 1U;
        RtlCopyMemory(pkt + 0,  &cmd, 2);
        RtlCopyMemory(pkt + 2,  &g->ulog_lcid, 2);
        RtlCopyMemory(pkt + 4,  &c1, 4);
        RtlCopyMemory(pkt + 8,  &sz, 4);
        RtlCopyMemory(pkt + 12, &id, 4);
        if (GlinkTxWriteRaw(g, pkt, 16U, NULL, 0U)) {
            added++;
        } else {
            g->ulog_liid_cnt--;
            break;
        }
    }
    return added;
}

static VOID OnUlogPacketLocked(GLINK_CTX *g, const uint8_t *buf, uint32_t len) {
    if (!buf || len == 0U) return;
    uint32_t copy = (len > ULOG_RX_PKT_MAX) ? ULOG_RX_PKT_MAX : len;
    RtlCopyMemory(g->ulog_rx_buf, buf, copy);
    g->ulog_rx_len   = copy;
    g->ulog_rx_ready = TRUE;
}

static VOID OnPmicPacketLocked(GLINK_CTX *g, const uint8_t *buf, uint32_t len) {
    if (!buf || len == 0U || len > PMIC_RX_PKT_MAX) return;
    uint32_t nextTail = (g->pmic_rx_tail + 1U) % PMIC_RX_Q_CAP;
    if (nextTail == g->pmic_rx_head) {
        g->pmic_rx_head = (g->pmic_rx_head + 1U) % PMIC_RX_Q_CAP;
    }
    RtlCopyMemory(g->pmic_rx_q[g->pmic_rx_tail], buf, len);
    g->pmic_rx_len[g->pmic_rx_tail] = len;
    g->pmic_rx_tail = nextTail;
    if (g->pmic_rx_ev) {
        KeSetEvent(g->pmic_rx_ev, IO_NO_INCREMENT, FALSE);
    }
}

static VOID OnIpcrtrPacketLocked(GLINK_CTX *g, const uint8_t *buf, uint32_t len) {
    if (!buf || len == 0U || len > IPCRTR_RX_PKT_MAX) return;
    uint32_t nextTail = (g->ipcrtr_rx_tail + 1U) % IPCRTR_RX_Q_CAP;
    if (nextTail == g->ipcrtr_rx_head) {
        g->ipcrtr_rx_head = (g->ipcrtr_rx_head + 1U) % IPCRTR_RX_Q_CAP;
    }
    RtlCopyMemory(g->ipcrtr_rx_q[g->ipcrtr_rx_tail], buf, len);
    g->ipcrtr_rx_len[g->ipcrtr_rx_tail] = len;
    g->ipcrtr_rx_tail = nextTail;
    if (g->batt_wake_ev) {
        KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
    }
}

static uint32_t GlinkAdvertiseFrpcIntents(GLINK_CTX *g, uint32_t cnt) {
    uint32_t added = 0U;
    for (uint32_t i = 0; i < cnt && g->frpc_liid_cnt < MAX_FRPC_LOCAL_INTENTS; i++) {
        uint32_t idx = g->frpc_liid_cnt++;
        g->frpc_liid_off[idx] = 0U;
        uint8_t pkt[16];
        uint16_t cmd = GLINK_CMD_INTENT;
        uint32_t c1 = 1U, sz = FRPC_RX_PKT_MAX, id = idx + 1U;
        RtlCopyMemory(pkt + 0,  &cmd, 2);
        RtlCopyMemory(pkt + 2,  &g->frpc_lcid, 2);
        RtlCopyMemory(pkt + 4,  &c1, 4);
        RtlCopyMemory(pkt + 8,  &sz, 4);
        RtlCopyMemory(pkt + 12, &id, 4);
        if (GlinkTxWriteRaw(g, pkt, 16U, NULL, 0U)) {
            added++;
        } else {
            g->frpc_liid_cnt--;
            break;
        }
    }
    return added;
}

static VOID OnFrpcPacketLocked(GLINK_CTX *g, const uint8_t *buf, uint32_t len) {
    if (!buf || len == 0U || len > FRPC_RX_PKT_MAX) return;
    uint32_t nextTail = (g->frpc_rx_tail + 1U) % FRPC_RX_Q_CAP;
    if (nextTail == g->frpc_rx_head) {
        g->frpc_rx_head = (g->frpc_rx_head + 1U) % FRPC_RX_Q_CAP;
    }
    RtlCopyMemory(g->frpc_rx_q[g->frpc_rx_tail], buf, len);
    g->frpc_rx_len[g->frpc_rx_tail] = len;
    g->frpc_rx_tail = nextTail;
    if (g->batt_wake_ev) {
        KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
    }
}

static VOID OnGprPacket(GLINK_CTX *g, const uint8_t *buf, uint32_t len) {
    if (len < 24U) return;
    uint32_t hdr0    = Le32(buf + 0);
    uint32_t hwords  = (hdr0 >> 4) & 0xFU;
    uint32_t hbytes  = hwords * 4U;
    uint32_t srcPort = Le32(buf + 8);
    uint32_t dstPort = Le32(buf + 12);
    uint32_t tok     = Le32(buf + 16);
    uint32_t op      = Le32(buf + 20);
    if (hbytes < 24U || hbytes > len) hbytes = 24U;
    const uint8_t *pay = buf + hbytes;
    uint32_t plen = len - hbytes;

    if (op == DATA_CMD_RSP_WR_SH_MEM_EP_DATA_DONE_V2 && plen >= 16U) {
        uint32_t st = Le32(pay + 12);
        if (srcPort == MIID_DP_WR_SHMEM || dstPort == CLIENT_DP_GPR_PORT) {
            if (st == 0U) g->dp_wr_done_cnt++; else g->dp_wr_done_err_cnt++;
        } else {
            if (st == 0U) g->wr_done_cnt++; else g->wr_done_err_cnt++;
        }
        return;
    }
    if (op == AR_DATA_CMD_RSP_RD_SH_MEM_EP_DONE_V2 && plen >= 24U) {
        uint32_t st      = Le32(pay + 0);
        uint32_t addrLo  = Le32(pay + 4);
        uint32_t dataSz  = Le32(pay + 16);
        /* DATA_BUFFER_DONE_V2 has no data offset. pay+20 is timestamp_lsw. */
        uint32_t dataOff = 0U;
        if (st == 0U) {
            uint32_t next = (g->rd_done_head + 1U) % MAX_CAP_DONE_Q;
            if (next != g->rd_done_tail) {
                g->rd_done_q[g->rd_done_head].addr_lo  = addrLo;
                g->rd_done_q[g->rd_done_head].data_sz  = dataSz;
                g->rd_done_q[g->rd_done_head].data_off = dataOff;
                g->rd_done_q[g->rd_done_head].token    = tok;
                g->rd_done_head = next;
            }
            g->rd_done_cnt++;
        } else {
            g->rd_done_err_cnt++;
        }
        return;
    }

    if (!g->awaiting_rsp || tok != g->expected_token) {
        return;
    }

    g->rsp_token   = tok;
    g->rsp_hdr_op  = op;
    g->rsp_pay_len = (plen > sizeof(g->rsp_pay)) ? sizeof(g->rsp_pay) : plen;
    if (g->rsp_pay_len > 0U) RtlCopyMemory(g->rsp_pay, pay, g->rsp_pay_len);
    if (op == GPR_IBASIC_RSP_RESULT && plen >= 8U) {
        g->rsp_basic_op = Le32(pay + 0);
        g->rsp_status   = Le32(pay + 4);
    } else if ((op == PRM_CMD_RSP_REQUEST_HW_RSC || op == PRM_CMD_RSP_RELEASE_HW_RSC) && plen >= 8U) {
        g->rsp_basic_op = op;
        g->rsp_status   = Le32(pay + 4);
    } else if (op == APM_CMD_RSP_GET_SPF_STATE && plen >= 4U) {
        g->rsp_basic_op = op;
        g->rsp_status   = Le32(pay + 0);
    } else {
        g->rsp_basic_op = op;
        g->rsp_status   = 0U;
    }
    g->rsp_valid = TRUE;
}

static VOID GlinkStoreRemoteIntent(uint32_t *ids, uint32_t *szs, BOOLEAN *used, uint32_t *cnt,
                                   uint32_t maxCnt, uint32_t iid, uint32_t isz) {
    for (uint32_t r = 0; r < *cnt; r++) {
        if (szs[r] == 0U) {
            ids[r] = iid; szs[r] = isz; used[r] = FALSE;
            return;
        }
    }
    if (*cnt < maxCnt) {
        ids[*cnt]  = iid;
        szs[*cnt]  = isz;
        used[*cnt] = FALSE;
        (*cnt)++;
        return;
    }
    for (uint32_t r = 0; r < maxCnt; r++) {
        if (!used[r] && szs[r] < isz) {
            ids[r] = iid; szs[r] = isz; used[r] = FALSE;
            return;
        }
    }
}

static VOID GlinkPollOnceLocked(GLINK_CTX *g) {
    if (!g || !g->active) return;
    while (GlinkRxAvail(g) >= 8U) {
        uint32_t avail = GlinkRxAvail(g);
        uint8_t h8[8]; GlinkRxPeek(g, h8, 0U, 8U);
        uint16_t cmd = Le16(h8 + 0), p1 = Le16(h8 + 2);
        uint32_t p2  = Le32(h8 + 4);

        if (cmd == GLINK_CMD_VERSION) {
            GlinkRxAdv(g, 8U);
            GlinkSendMsg8(g, GLINK_CMD_VERSION_ACK, 1U, (p2 & GLINK_FEATURE_INTENT_REUSE));
            g->ver_acked = TRUE;
        } else if (cmd == GLINK_CMD_VERSION_ACK) {
            GlinkRxAdv(g, 8U);
            g->ver_acked = TRUE;
        } else if (cmd == GLINK_CMD_OPEN) {
            uint32_t nlen = p2 & 0xFFFFU;
            if (nlen == 0U || nlen > g->rx_len) { GlinkRxAdv(g, 8U); break; }
            if (avail < 8U + nlen) break;
            char cname[64]; uint32_t cn = (nlen < 63U) ? nlen : 63U;
            if (cn > 0U) GlinkRxPeek(g, cname, 8U, cn);
            cname[cn] = 0;
            GlinkRxAdv(g, 8U + nlen);
            GlinkSendMsg8(g, GLINK_CMD_OPEN_ACK, p1, 0U);
            QcomAudLogFmt("[GLINK] remote OPEN rcid=%u name='%s'\r\n", p1, cname);
            if (strcmp(cname, "adsp_apps") == 0) {
                g->rcid = p1;
                g->ch_opened_remote = TRUE;
                if (g->ch_opened_local && g->liid_cnt == 0U) {
                    (void)GlinkAdvertiseIntents(g, 16U);
                }
            } else if (strcmp(cname, "PMIC_RTR_ADSP_APPS") == 0) {
                g->pmic_rcid = p1;
                g->pmic_opened_remote = TRUE;
                if (g->ver_acked && !g->pmic_open_sent) {
                    if (GlinkSendOpenLocked(g, g->pmic_lcid, "PMIC_RTR_ADSP_APPS")) {
                        g->pmic_open_sent = TRUE;
                    }
                }
                if (g->pmic_opened_local && g->pmic_liid_cnt == 0U) {
                    (void)GlinkAdvertisePmicIntents(g, 16U);
                }
                if (g->pmic_rx_ev)   KeSetEvent(g->pmic_rx_ev, IO_NO_INCREMENT, FALSE);
                if (g->batt_wake_ev) KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
            } else if (strcmp(cname, "IPCRTR") == 0) {
                g->ipcrtr_rcid = p1;
                g->ipcrtr_opened_remote = TRUE;
                if (g->ver_acked && !g->ipcrtr_open_sent) {
                    if (GlinkSendOpenLocked(g, g->ipcrtr_lcid, "IPCRTR")) {
                        g->ipcrtr_open_sent = TRUE;
                    }
                }
                if (g->ipcrtr_opened_local && g->ipcrtr_liid_cnt == 0U) {
                    (void)GlinkAdvertiseIpcrtrIntents(g, 8U);
                }
                if (g->batt_wake_ev) KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
            } else if (strcmp(cname, "PMIC_LOGS_ADSP_APPS") == 0) {
                g->ulog_rcid = p1;
                g->ulog_opened_remote = TRUE;
                if (g->ver_acked && !g->ulog_open_sent) {
                    if (GlinkSendOpenLocked(g, g->ulog_lcid, "PMIC_LOGS_ADSP_APPS")) {
                        g->ulog_open_sent = TRUE;
                    }
                }
                if (g->ulog_opened_local && g->ulog_liid_cnt == 0U) {
                    (void)GlinkAdvertiseUlogIntents(g, MAX_ULOG_LOCAL_INTENTS);
                }
                if (g->batt_wake_ev) KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
            } else if (strcmp(cname, "fastrpcglink-apps-dsp") == 0) {
                g->frpc_rcid = p1;
                g->frpc_opened_remote = TRUE;
                if (g->ver_acked && !g->frpc_open_sent) {
                    if (GlinkSendOpenLocked(g, g->frpc_lcid, "fastrpcglink-apps-dsp")) {
                        g->frpc_open_sent = TRUE;
                    }
                }
                if (g->frpc_opened_local && g->frpc_liid_cnt == 0U) {
                    (void)GlinkAdvertiseFrpcIntents(g, MAX_FRPC_LOCAL_INTENTS);
                }
                if (g->batt_wake_ev) KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
            }
        } else if (cmd == GLINK_CMD_OPEN_ACK) {
            GlinkRxAdv(g, 8U);
            if (p1 == g->lcid) {
                g->ch_opened_local = TRUE;
                if (g->ch_opened_remote && g->liid_cnt == 0U) {
                    (void)GlinkAdvertiseIntents(g, 16U);
                }
            } else if (p1 == g->pmic_lcid) {
                g->pmic_opened_local = TRUE;
                if (g->pmic_opened_remote && g->pmic_liid_cnt == 0U) {
                    (void)GlinkAdvertisePmicIntents(g, 16U);
                }
                if (g->batt_wake_ev) KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
            } else if (p1 == g->ipcrtr_lcid) {
                g->ipcrtr_opened_local = TRUE;
                if (g->ipcrtr_opened_remote && g->ipcrtr_liid_cnt == 0U) {
                    (void)GlinkAdvertiseIpcrtrIntents(g, 8U);
                }
                if (g->batt_wake_ev) KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
            } else if (p1 == g->ulog_lcid) {
                g->ulog_opened_local = TRUE;
                if (g->ulog_opened_remote && g->ulog_liid_cnt == 0U) {
                    (void)GlinkAdvertiseUlogIntents(g, MAX_ULOG_LOCAL_INTENTS);
                }
                if (g->batt_wake_ev) KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
            } else if (p1 == g->frpc_lcid) {
                g->frpc_opened_local = TRUE;
                if (g->frpc_opened_remote && g->frpc_liid_cnt == 0U) {
                    (void)GlinkAdvertiseFrpcIntents(g, MAX_FRPC_LOCAL_INTENTS);
                }
                if (g->batt_wake_ev) KeSetEvent(g->batt_wake_ev, IO_NO_INCREMENT, FALSE);
            }
        } else if (cmd == GLINK_CMD_INTENT) {
            if (avail < 8U + p2 * 8U) break;
            for (uint32_t i = 0; i < p2; i++) {
                uint8_t ip[8]; GlinkRxPeek(g, ip, 8U + i * 8U, 8U);
                uint32_t isz = Le32(ip + 0), iid = Le32(ip + 4);
                if (g->ch_opened_remote && p1 == g->rcid) {
                    GlinkStoreRemoteIntent(g->riid_id, g->riid_sz, g->riid_used, &g->riid_cnt,
                                           MAX_REMOTE_INTENTS, iid, isz);
                } else if (g->pmic_opened_remote && p1 == g->pmic_rcid) {
                    GlinkStoreRemoteIntent(g->pmic_riid_id, g->pmic_riid_sz, g->pmic_riid_used, &g->pmic_riid_cnt,
                                           MAX_PMIC_REMOTE_INTENTS, iid, isz);
                } else if (g->ipcrtr_opened_remote && p1 == g->ipcrtr_rcid) {
                    GlinkStoreRemoteIntent(g->ipcrtr_riid_id, g->ipcrtr_riid_sz, g->ipcrtr_riid_used, &g->ipcrtr_riid_cnt,
                                           MAX_IPCRTR_REMOTE_INTENTS, iid, isz);
                } else if (g->ulog_opened_remote && p1 == g->ulog_rcid) {
                    GlinkStoreRemoteIntent(g->ulog_riid_id, g->ulog_riid_sz, g->ulog_riid_used, &g->ulog_riid_cnt,
                                           MAX_ULOG_REMOTE_INTENTS, iid, isz);
                } else if (g->frpc_opened_remote && p1 == g->frpc_rcid) {
                    GlinkStoreRemoteIntent(g->frpc_riid_id, g->frpc_riid_sz, g->frpc_riid_used, &g->frpc_riid_cnt,
                                           MAX_FRPC_REMOTE_INTENTS, iid, isz);
                }
            }
            GlinkRxAdv(g, 8U + p2 * 8U);
        } else if (cmd == GLINK_CMD_RX_INTENT_REQ) {
            GlinkRxAdv(g, 8U);
            if (g->ch_opened_remote && p1 == g->rcid) {
                uint32_t added = GlinkAdvertiseIntents(g, 1U);
                GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ_ACK, g->lcid, (added > 0U) ? 1U : 0U);
            } else if (g->pmic_opened_remote && p1 == g->pmic_rcid) {
                uint32_t added = GlinkAdvertisePmicIntents(g, 1U);
                GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ_ACK, g->pmic_lcid, (added > 0U) ? 1U : 0U);
            } else if (g->ipcrtr_opened_remote && p1 == g->ipcrtr_rcid) {
                uint32_t added = GlinkAdvertiseIpcrtrIntents(g, 1U);
                GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ_ACK, g->ipcrtr_lcid, (added > 0U) ? 1U : 0U);
            } else if (g->ulog_opened_remote && p1 == g->ulog_rcid) {
                uint32_t added = GlinkAdvertiseUlogIntents(g, 1U);
                GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ_ACK, g->ulog_lcid, (added > 0U) ? 1U : 0U);
            } else if (g->frpc_opened_remote && p1 == g->frpc_rcid) {
                uint32_t added = GlinkAdvertiseFrpcIntents(g, 1U);
                GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ_ACK, g->frpc_lcid, (added > 0U) ? 1U : 0U);
            }
        } else if (cmd == GLINK_CMD_RX_DONE_W_REUSE) {
            GlinkRxAdv(g, 8U);
            if (g->ch_opened_remote && p1 == g->rcid) {
                for (uint32_t i = 0; i < g->riid_cnt; i++) {
                    if (g->riid_id[i] == p2) g->riid_used[i] = FALSE;
                }
            } else if (g->pmic_opened_remote && p1 == g->pmic_rcid) {
                for (uint32_t i = 0; i < g->pmic_riid_cnt; i++) {
                    if (g->pmic_riid_id[i] == p2) g->pmic_riid_used[i] = FALSE;
                }
            } else if (g->ipcrtr_opened_remote && p1 == g->ipcrtr_rcid) {
                for (uint32_t i = 0; i < g->ipcrtr_riid_cnt; i++) {
                    if (g->ipcrtr_riid_id[i] == p2) g->ipcrtr_riid_used[i] = FALSE;
                }
            } else if (g->ulog_opened_remote && p1 == g->ulog_rcid) {
                for (uint32_t i = 0; i < g->ulog_riid_cnt; i++) {
                    if (g->ulog_riid_id[i] == p2) g->ulog_riid_used[i] = FALSE;
                }
            } else if (g->frpc_opened_remote && p1 == g->frpc_rcid) {
                for (uint32_t i = 0; i < g->frpc_riid_cnt; i++) {
                    if (g->frpc_riid_id[i] == p2) g->frpc_riid_used[i] = FALSE;
                }
            }
        } else if (cmd == GLINK_CMD_RX_DONE) {
            GlinkRxAdv(g, 8U);
            if (g->ch_opened_remote && p1 == g->rcid) {
                for (uint32_t i = 0; i < g->riid_cnt; i++) {
                    if (g->riid_id[i] == p2) {
                        g->riid_sz[i] = 0U;
                        g->riid_used[i] = TRUE;
                    }
                }
            } else if (g->pmic_opened_remote && p1 == g->pmic_rcid) {
                for (uint32_t i = 0; i < g->pmic_riid_cnt; i++) {
                    if (g->pmic_riid_id[i] == p2) {
                        g->pmic_riid_sz[i] = 0U;
                        g->pmic_riid_used[i] = TRUE;
                    }
                }
            } else if (g->ipcrtr_opened_remote && p1 == g->ipcrtr_rcid) {
                for (uint32_t i = 0; i < g->ipcrtr_riid_cnt; i++) {
                    if (g->ipcrtr_riid_id[i] == p2) {
                        g->ipcrtr_riid_sz[i] = 0U;
                        g->ipcrtr_riid_used[i] = TRUE;
                    }
                }
            } else if (g->ulog_opened_remote && p1 == g->ulog_rcid) {
                for (uint32_t i = 0; i < g->ulog_riid_cnt; i++) {
                    if (g->ulog_riid_id[i] == p2) {
                        g->ulog_riid_sz[i] = 0U;
                        g->ulog_riid_used[i] = TRUE;
                    }
                }
            } else if (g->frpc_opened_remote && p1 == g->frpc_rcid) {
                for (uint32_t i = 0; i < g->frpc_riid_cnt; i++) {
                    if (g->frpc_riid_id[i] == p2) {
                        g->frpc_riid_sz[i] = 0U;
                        g->frpc_riid_used[i] = TRUE;
                    }
                }
            }
        } else if (cmd == GLINK_CMD_RX_INTENT_REQ_ACK || cmd == GLINK_CMD_SIGNALS) {
            GlinkRxAdv(g, 8U);
        } else if (cmd == GLINK_CMD_READ_NOTIF) {
            GlinkRxAdv(g, 8U);
            Wr32(g->ipcc, IPCC_SEND_ID_OFF, (IPCC_CLIENT_LPASS << 16) | 0U);
        } else if (cmd == GLINK_CMD_CLOSE) {
            GlinkRxAdv(g, 8U);
            GlinkSendMsg8(g, GLINK_CMD_CLOSE_ACK, p1, 0U);
            if (g->ch_opened_remote && p1 == g->rcid) {
                g->ch_opened_remote = FALSE;
            } else if (g->pmic_opened_remote && p1 == g->pmic_rcid) {
                if (g->pmic_opened_local) GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->pmic_lcid, 0U);
                g->pmic_opened_remote = FALSE;
                g->pmic_opened_local  = FALSE;
                g->pmic_open_sent     = FALSE;
                g->pmic_liid_cnt      = 0U;
                g->pmic_riid_cnt      = 0U;
            } else if (g->ipcrtr_opened_remote && p1 == g->ipcrtr_rcid) {
                if (g->ipcrtr_opened_local) GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->ipcrtr_lcid, 0U);
                g->ipcrtr_opened_remote = FALSE;
                g->ipcrtr_opened_local  = FALSE;
                g->ipcrtr_open_sent     = FALSE;
                g->ipcrtr_liid_cnt      = 0U;
                g->ipcrtr_riid_cnt      = 0U;
            } else if (g->ulog_opened_remote && p1 == g->ulog_rcid) {
                if (g->ulog_opened_local) GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->ulog_lcid, 0U);
                g->ulog_opened_remote = FALSE;
                g->ulog_opened_local  = FALSE;
                g->ulog_open_sent     = FALSE;
                g->ulog_liid_cnt      = 0U;
                g->ulog_riid_cnt      = 0U;
            } else if (g->frpc_opened_remote && p1 == g->frpc_rcid) {
                if (g->frpc_opened_local) GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->frpc_lcid, 0U);
                g->frpc_opened_remote = FALSE;
                g->frpc_opened_local  = FALSE;
                g->frpc_open_sent     = FALSE;
                g->frpc_liid_cnt      = 0U;
                g->frpc_riid_cnt      = 0U;
            }
        } else if (cmd == GLINK_CMD_CLOSE_ACK) {
            GlinkRxAdv(g, 8U);
            if (p1 == g->lcid) { g->close_acked = TRUE; g->ch_opened_local = FALSE; }
            else if (p1 == g->pmic_lcid) { g->pmic_close_acked = TRUE; g->pmic_opened_local = FALSE; }
            else if (p1 == g->ipcrtr_lcid) { g->ipcrtr_close_acked = TRUE; g->ipcrtr_opened_local = FALSE; }
            else if (p1 == g->ulog_lcid) { g->ulog_close_acked = TRUE; g->ulog_opened_local = FALSE; }
            else if (p1 == g->frpc_lcid) { g->frpc_close_acked = TRUE; g->frpc_opened_local = FALSE; }
        } else if (cmd == GLINK_CMD_TX_DATA || cmd == GLINK_CMD_TX_DATA_CONT) {
            if (avail < 16U) break;
            uint8_t h16[16]; GlinkRxPeek(g, h16, 0U, 16U);
            uint32_t csz = Le32(h16 + 8), lsz = Le32(h16 + 12);
            if (avail < 16U + csz) break;
            uint32_t liid = p2;
            if (g->ch_opened_remote && p1 == g->rcid) {
                uint32_t idx = (liid >= 1U && liid <= g->liid_cnt) ? (liid - 1U) : 0xFFFFFFFFU;
                if (idx != 0xFFFFFFFFU && csz <= sizeof(g->liid_buf[idx]) - g->liid_off[idx]) {
                    GlinkRxPeek(g, g->liid_buf[idx] + g->liid_off[idx], 16U, csz);
                    g->liid_off[idx] += csz;
                    GlinkRxAdv(g, 16U + csz);
                    if (lsz == 0U) {
                        OnGprPacket(g, g->liid_buf[idx], g->liid_off[idx]);
                        g->liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->lcid, liid);
                    }
                } else {
                    GlinkRxAdv(g, 16U + csz);
                    if (idx != 0xFFFFFFFFU && lsz == 0U) {
                        g->liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->lcid, liid);
                    }
                }
            } else if (g->pmic_opened_remote && p1 == g->pmic_rcid) {
                uint32_t idx = (liid >= 1U && liid <= g->pmic_liid_cnt) ? (liid - 1U) : 0xFFFFFFFFU;
                if (idx != 0xFFFFFFFFU && csz <= sizeof(g->pmic_liid_buf[idx]) - g->pmic_liid_off[idx]) {
                    GlinkRxPeek(g, g->pmic_liid_buf[idx] + g->pmic_liid_off[idx], 16U, csz);
                    g->pmic_liid_off[idx] += csz;
                    GlinkRxAdv(g, 16U + csz);
                    if (lsz == 0U) {
                        OnPmicPacketLocked(g, g->pmic_liid_buf[idx], g->pmic_liid_off[idx]);
                        g->pmic_liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->pmic_lcid, liid);
                    }
                } else {
                    GlinkRxAdv(g, 16U + csz);
                    if (idx != 0xFFFFFFFFU && lsz == 0U) {
                        g->pmic_liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->pmic_lcid, liid);
                    }
                }
            } else if (g->ipcrtr_opened_remote && p1 == g->ipcrtr_rcid) {
                uint32_t idx = (liid >= 1U && liid <= g->ipcrtr_liid_cnt) ? (liid - 1U) : 0xFFFFFFFFU;
                if (idx != 0xFFFFFFFFU && csz <= sizeof(g->ipcrtr_liid_buf[idx]) - g->ipcrtr_liid_off[idx]) {
                    GlinkRxPeek(g, g->ipcrtr_liid_buf[idx] + g->ipcrtr_liid_off[idx], 16U, csz);
                    g->ipcrtr_liid_off[idx] += csz;
                    GlinkRxAdv(g, 16U + csz);
                    if (lsz == 0U) {
                        OnIpcrtrPacketLocked(g, g->ipcrtr_liid_buf[idx], g->ipcrtr_liid_off[idx]);
                        g->ipcrtr_liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->ipcrtr_lcid, liid);
                    }
                } else {
                    GlinkRxAdv(g, 16U + csz);
                    if (idx != 0xFFFFFFFFU && lsz == 0U) {
                        g->ipcrtr_liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->ipcrtr_lcid, liid);
                    }
                }
            } else if (g->ulog_opened_remote && p1 == g->ulog_rcid) {
                uint32_t idx = (liid >= 1U && liid <= g->ulog_liid_cnt) ? (liid - 1U) : 0xFFFFFFFFU;
                if (idx != 0xFFFFFFFFU && csz <= sizeof(g->ulog_liid_buf[idx]) - g->ulog_liid_off[idx]) {
                    GlinkRxPeek(g, g->ulog_liid_buf[idx] + g->ulog_liid_off[idx], 16U, csz);
                    g->ulog_liid_off[idx] += csz;
                    GlinkRxAdv(g, 16U + csz);
                    if (lsz == 0U) {
                        OnUlogPacketLocked(g, g->ulog_liid_buf[idx], g->ulog_liid_off[idx]);
                        g->ulog_liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->ulog_lcid, liid);
                    }
                } else {
                    GlinkRxAdv(g, 16U + csz);
                    if (idx != 0xFFFFFFFFU && lsz == 0U) {
                        g->ulog_liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->ulog_lcid, liid);
                    }
                }
            } else if (g->frpc_opened_remote && p1 == g->frpc_rcid) {
                uint32_t idx = (liid >= 1U && liid <= g->frpc_liid_cnt) ? (liid - 1U) : 0xFFFFFFFFU;
                if (idx != 0xFFFFFFFFU && csz <= sizeof(g->frpc_liid_buf[idx]) - g->frpc_liid_off[idx]) {
                    GlinkRxPeek(g, g->frpc_liid_buf[idx] + g->frpc_liid_off[idx], 16U, csz);
                    g->frpc_liid_off[idx] += csz;
                    GlinkRxAdv(g, 16U + csz);
                    if (lsz == 0U) {
                        OnFrpcPacketLocked(g, g->frpc_liid_buf[idx], g->frpc_liid_off[idx]);
                        g->frpc_liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->frpc_lcid, liid);
                    }
                } else {
                    GlinkRxAdv(g, 16U + csz);
                    if (idx != 0xFFFFFFFFU && lsz == 0U) {
                        g->frpc_liid_off[idx] = 0U;
                        GlinkSendMsg8(g, GLINK_CMD_RX_DONE_W_REUSE, g->frpc_lcid, liid);
                    }
                }
            } else {
                GlinkRxAdv(g, 16U + csz);
            }
        } else {
            GlinkRxAdv(g, 8U);
        }
    }
}

static VOID GlinkPollOnce(GLINK_CTX *g) {
    GlinkLockAcquire(g);
    GlinkPollOnceLocked(g);
    GlinkLockRelease(g);
}

static BOOLEAN GlinkInitAndOpen(GLINK_CTX *g, PKMUTEX lock, PKEVENT pmicRxEv, PKEVENT battWakeEv) {
    if (lock) KeWaitForSingleObject(lock, Executive, KernelMode, FALSE, NULL);
    RtlZeroMemory(g, sizeof(*g));
    g->lock         = lock;
    g->pmic_rx_ev   = pmicRxEv;
    g->batt_wake_ev = battWakeEv;
    g->lcid         = 1U;
    g->pmic_lcid    = 2U;
    g->ipcrtr_lcid  = 3U;
    g->ulog_lcid    = 4U;
    g->frpc_lcid    = 5U;
    g->smem = MapIo(PA_SMEM_BASE, SZ_SMEM);
    g->ipcc = MapIo(PA_IPCC_BASE, SZ_IPCC);
    if (!g->smem || !g->ipcc) {
        if (lock) KeReleaseMutex(lock, FALSE);
        return FALSE;
    }

    uint32_t doff = 0, dsz = 0, f0o = 0, f0s = 0, f1o = 0, f1s = 0;
    if (!SmemFindItem(g->smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_GLINK_DESC, &doff, &dsz) ||
        !SmemFindItem(g->smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_GLINK_FIFO_0, &f0o, &f0s) ||
        !SmemFindItem(g->smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_GLINK_FIFO_1, &f1o, &f1s)) {
        if (lock) KeReleaseMutex(lock, FALSE);
        return FALSE;
    }
    volatile uint32_t *descs = (volatile uint32_t *)(g->smem + doff);
    g->tx_tail = &descs[0]; g->tx_head = &descs[1];
    g->rx_tail = &descs[2]; g->rx_head = &descs[3];
    g->tx_fifo = g->smem + f0o; g->tx_len = f0s;
    g->rx_fifo = g->smem + f1o; g->rx_len = f1s;
    g->active  = TRUE;

    GlinkPollOnceLocked(g);
    if (!g->ver_acked) {
        GlinkSendMsg8(g, GLINK_CMD_VERSION, 1U, GLINK_FEATURE_INTENT_REUSE);
    }
    if (lock) KeReleaseMutex(lock, FALSE);

    for (ULONG w = 0; w < 100U && !g->ver_acked; w++) { GlinkPollOnce(g); SleepMs(5U); }
    if (!g->ver_acked) return FALSE;

    /* Actively open channel 1 ("adsp_apps") for AudioReach GPRv2 / PRM.
     * Channels 2 ("PMIC_RTR_ADSP_APPS") and 3 ("IPCRTR") use mainline passive-open:
     * respond with local OPEN only AFTER ADSP announces the remote channel, and NEVER
     * send GLINK_CMD_SIGNALS on them (sending SIGNALS on a half-open channel stalls ADSP). */
    GlinkLockAcquire(g);
    (void)GlinkSendOpenLocked(g, g->lcid, "adsp_apps");
    if (g->ipcrtr_opened_remote && !g->ipcrtr_open_sent) {
        if (GlinkSendOpenLocked(g, g->ipcrtr_lcid, "IPCRTR")) g->ipcrtr_open_sent = TRUE;
    }
    if (g->pmic_opened_remote && !g->pmic_open_sent) {
        if (GlinkSendOpenLocked(g, g->pmic_lcid, "PMIC_RTR_ADSP_APPS")) g->pmic_open_sent = TRUE;
    }
    if (g->ulog_opened_remote && !g->ulog_open_sent) {
        if (GlinkSendOpenLocked(g, g->ulog_lcid, "PMIC_LOGS_ADSP_APPS")) g->ulog_open_sent = TRUE;
    }
    if (g->frpc_opened_remote && !g->frpc_open_sent) {
        if (GlinkSendOpenLocked(g, g->frpc_lcid, "fastrpcglink-apps-dsp")) g->frpc_open_sent = TRUE;
    }
    GlinkLockRelease(g);

    for (ULONG w = 0; w < 160U; w++) {
        GlinkPollOnce(g);
        if (g->ch_opened_local && g->ch_opened_remote && g->riid_cnt >= 4U) break;
        SleepMs(5U);
    }

    GlinkLockAcquire(g);
    if (g->ch_opened_local && g->ch_opened_remote) {
        GlinkSendMsg8(g, GLINK_CMD_SIGNALS, g->lcid, NATIVE_DTR_SIG | NATIVE_CTS_SIG);
    }
    GlinkLockRelease(g);

    QcomAudLogFmt("[GLINK] open(adsp_apps)=%d/%d rcid=%u ri=%u | open(PMIC_RTR)=%d/%d rcid=%u ri=%u | open(IPCRTR)=%d/%d rcid=%u ri=%u | open(FRPC)=%d/%d rcid=%u ri=%u\r\n",
                  g->ch_opened_local ? 1 : 0, g->ch_opened_remote ? 1 : 0, g->rcid, g->riid_cnt,
                  g->pmic_opened_local ? 1 : 0, g->pmic_opened_remote ? 1 : 0, g->pmic_rcid, g->pmic_riid_cnt,
                  g->ipcrtr_opened_local ? 1 : 0, g->ipcrtr_opened_remote ? 1 : 0, g->ipcrtr_rcid, g->ipcrtr_riid_cnt,
                  g->frpc_opened_local ? 1 : 0, g->frpc_opened_remote ? 1 : 0, g->frpc_rcid, g->frpc_riid_cnt);
    return (g->ch_opened_local && g->ch_opened_remote && g->riid_cnt > 0U);
}

static VOID GlinkClose(GLINK_CTX *g) {
    BOOLEAN doCloseAud = FALSE, doClosePmic = FALSE, doCloseIpc = FALSE, doCloseUlog = FALSE, doCloseFrpc = FALSE;
    GlinkLockAcquire(g);
    if (g->active && g->smem && g->ipcc) {
        if (g->frpc_opened_local) {
            g->frpc_close_acked = FALSE;
            GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->frpc_lcid, 0U);
            doCloseFrpc = TRUE;
        }
        if (g->ulog_opened_local) {
            g->ulog_close_acked = FALSE;
            GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->ulog_lcid, 0U);
            doCloseUlog = TRUE;
        }
        if (g->ipcrtr_opened_local) {
            g->ipcrtr_close_acked = FALSE;
            GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->ipcrtr_lcid, 0U);
            doCloseIpc = TRUE;
        }
        if (g->pmic_opened_local) {
            g->pmic_close_acked = FALSE;
            GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->pmic_lcid, 0U);
            doClosePmic = TRUE;
        }
        if (g->ch_opened_local) {
            g->close_acked = FALSE;
            GlinkSendMsg8(g, GLINK_CMD_CLOSE, g->lcid, 0U);
            doCloseAud = TRUE;
        }
    }
    GlinkLockRelease(g);

    if (doCloseAud || doClosePmic || doCloseIpc || doCloseUlog || doCloseFrpc) {
        for (ULONG w = 0; w < 60U; w++) {
            BOOLEAN doneAud  = (!doCloseAud  || (g->close_acked && !g->ch_opened_remote));
            BOOLEAN donePmic = (!doClosePmic || (g->pmic_close_acked && !g->pmic_opened_remote));
            BOOLEAN doneIpc  = (!doCloseIpc  || (g->ipcrtr_close_acked && !g->ipcrtr_opened_remote));
            BOOLEAN doneUlog = (!doCloseUlog || (g->ulog_close_acked && !g->ulog_opened_remote));
            BOOLEAN doneFrpc = (!doCloseFrpc || (g->frpc_close_acked && !g->frpc_opened_remote));
            if (doneAud && donePmic && doneIpc && doneUlog && doneFrpc) break;
            GlinkPollOnce(g);
            SleepMs(5U);
        }
    }

    GlinkLockAcquire(g);
    g->active = FALSE;
    UnmapIo(&g->ipcc, SZ_IPCC);
    UnmapIo(&g->smem, SZ_SMEM);
    GlinkLockRelease(g);
}

static VOID GlinkCloseFast(GLINK_CTX *g) {
    PKMUTEX lock = g->lock;
    PKEVENT rxEv = g->pmic_rx_ev;
    PKEVENT wkEv = g->batt_wake_ev;
    if (lock) KeWaitForSingleObject(lock, Executive, KernelMode, FALSE, NULL);
    g->active = FALSE;
    UnmapIo(&g->ipcc, SZ_IPCC);
    UnmapIo(&g->smem, SZ_SMEM);
    RtlZeroMemory(g, sizeof(*g));
    g->lock         = lock;
    g->pmic_rx_ev   = rxEv;
    g->batt_wake_ev = wkEv;
    if (lock) KeReleaseMutex(lock, FALSE);
}

static BOOLEAN GlinkSendFrpcData(GLINK_CTX *g, const void *buf, uint32_t len) {
    GlinkLockAcquire(g);
    if (!g->active || !g->frpc_opened_local || !g->frpc_opened_remote) {
        GlinkLockRelease(g);
        return FALSE;
    }
    GlinkPollOnceLocked(g);
    uint32_t sel = 0xFFFFFFFFU, bestSz = 0xFFFFFFFFU;
    for (uint32_t i = 0; i < g->frpc_riid_cnt; i++) {
        if (!g->frpc_riid_used[i] && g->frpc_riid_sz[i] >= len && g->frpc_riid_sz[i] < bestSz) {
            bestSz = g->frpc_riid_sz[i]; sel = i;
        }
    }
    if (sel != 0xFFFFFFFFU) {
        g->frpc_riid_used[sel] = TRUE;
        uint8_t hdr16[16];
        uint16_t cmd = GLINK_CMD_TX_DATA;
        uint32_t left = 0U;
        RtlCopyMemory(hdr16 + 0,  &cmd, 2);
        RtlCopyMemory(hdr16 + 2,  &g->frpc_lcid, 2);
        RtlCopyMemory(hdr16 + 4,  &g->frpc_riid_id[sel], 4);
        RtlCopyMemory(hdr16 + 8,  &len, 4);
        RtlCopyMemory(hdr16 + 12, &left, 4);
        BOOLEAN ok = GlinkTxWriteRaw(g, hdr16, 16U, buf, len);
        if (!ok) g->frpc_riid_used[sel] = FALSE;
        GlinkLockRelease(g);
        return ok;
    }
    static uint32_t reqCount = 0U;
    if ((reqCount++ % 8U) == 0U) {
        GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ, g->frpc_lcid, len);
    }
    GlinkLockRelease(g);
    return FALSE;
}

static int GlinkPopFrpcPacket(GLINK_CTX *g, uint8_t *outBuf, uint32_t cap) {
    GlinkLockAcquire(g);
    if (!g->active) { GlinkLockRelease(g); return 0; }
    GlinkPollOnceLocked(g);
    if (g->frpc_rx_head != g->frpc_rx_tail) {
        uint32_t len = g->frpc_rx_len[g->frpc_rx_head];
        if (len > cap) len = cap;
        RtlCopyMemory(outBuf, g->frpc_rx_q[g->frpc_rx_head], len);
        g->frpc_rx_head = (g->frpc_rx_head + 1U) % FRPC_RX_Q_CAP;
        GlinkLockRelease(g);
        return (int)len;
    }
    GlinkLockRelease(g);
    return 0;
}

static BOOLEAN GlinkSendIpcrtrData(GLINK_CTX *g, const void *buf, uint32_t len) {
    for (ULONG retry = 0; retry < 3U; retry++) {
        GlinkLockAcquire(g);
        if (!g->active || !g->ipcrtr_opened_local || !g->ipcrtr_opened_remote) {
            GlinkLockRelease(g);
            return FALSE;
        }
        GlinkPollOnceLocked(g);
        uint32_t sel = 0xFFFFFFFFU, bestSz = 0xFFFFFFFFU;
        for (uint32_t i = 0; i < g->ipcrtr_riid_cnt; i++) {
            if (!g->ipcrtr_riid_used[i] && g->ipcrtr_riid_sz[i] >= len && g->ipcrtr_riid_sz[i] < bestSz) {
                bestSz = g->ipcrtr_riid_sz[i]; sel = i;
            }
        }
        if (sel != 0xFFFFFFFFU) {
            g->ipcrtr_riid_used[sel] = TRUE;
            uint8_t hdr16[16];
            uint16_t cmd = GLINK_CMD_TX_DATA;
            uint32_t left = 0U;
            RtlCopyMemory(hdr16 + 0,  &cmd, 2);
            RtlCopyMemory(hdr16 + 2,  &g->ipcrtr_lcid, 2);
            RtlCopyMemory(hdr16 + 4,  &g->ipcrtr_riid_id[sel], 4);
            RtlCopyMemory(hdr16 + 8,  &len, 4);
            RtlCopyMemory(hdr16 + 12, &left, 4);
            BOOLEAN ok = GlinkTxWriteRaw(g, hdr16, 16U, buf, len);
            if (!ok) g->ipcrtr_riid_used[sel] = FALSE;
            GlinkLockRelease(g);
            return ok;
        }
        GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ, g->ipcrtr_lcid, len);
        GlinkLockRelease(g);
        for (ULONG w = 0; w < 20U; w++) {
            GlinkPollOnce(g);
            GlinkLockAcquire(g);
            BOOLEAN found = FALSE;
            for (uint32_t i = 0; i < g->ipcrtr_riid_cnt; i++) {
                if (!g->ipcrtr_riid_used[i] && g->ipcrtr_riid_sz[i] >= len) { found = TRUE; break; }
            }
            GlinkLockRelease(g);
            if (found) break;
            SleepMs(5U);
        }
    }
    return FALSE;
}

static int GlinkPopIpcrtrPacket(GLINK_CTX *g, uint8_t *outBuf, uint32_t cap) {
    GlinkLockAcquire(g);
    if (!g->active) {
        GlinkLockRelease(g);
        return -1;
    }
    GlinkPollOnceLocked(g);
    if (g->ipcrtr_rx_head != g->ipcrtr_rx_tail) {
        uint32_t len = g->ipcrtr_rx_len[g->ipcrtr_rx_head];
        if (len > cap) len = cap;
        RtlCopyMemory(outBuf, g->ipcrtr_rx_q[g->ipcrtr_rx_head], len);
        g->ipcrtr_rx_head = (g->ipcrtr_rx_head + 1U) % IPCRTR_RX_Q_CAP;
        GlinkLockRelease(g);
        return (int)len;
    }
    GlinkLockRelease(g);
    return 0;
}

static BOOLEAN GlinkSendData(GLINK_CTX *g, const void *buf, uint32_t len) {
    for (ULONG retry = 0; retry < 2U; retry++) {
        GlinkLockAcquire(g);
        if (!g->active || !g->ch_opened_local || !g->ch_opened_remote) {
            GlinkLockRelease(g);
            return FALSE;
        }
        uint32_t sel = 0xFFFFFFFFU, bestSz = 0xFFFFFFFFU;
        for (uint32_t i = 0; i < g->riid_cnt; i++) {
            if (!g->riid_used[i] && g->riid_sz[i] >= len && g->riid_sz[i] < bestSz) {
                bestSz = g->riid_sz[i]; sel = i;
            }
        }
        if (sel != 0xFFFFFFFFU) {
            g->riid_used[sel] = TRUE;
            uint8_t hdr16[16];
            uint16_t cmd = GLINK_CMD_TX_DATA;
            uint32_t left = 0U;
            RtlCopyMemory(hdr16 + 0,  &cmd, 2);
            RtlCopyMemory(hdr16 + 2,  &g->lcid, 2);
            RtlCopyMemory(hdr16 + 4,  &g->riid_id[sel], 4);
            RtlCopyMemory(hdr16 + 8,  &len, 4);
            RtlCopyMemory(hdr16 + 12, &left, 4);
            BOOLEAN ok = GlinkTxWriteRaw(g, hdr16, 16U, buf, len);
            if (!ok) g->riid_used[sel] = FALSE;
            GlinkLockRelease(g);
            return ok;
        }
        GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ, g->lcid, len);
        GlinkLockRelease(g);
        for (ULONG w = 0; w < 200U; w++) {
            GlinkPollOnce(g);
            GlinkLockAcquire(g);
            BOOLEAN found = FALSE;
            for (uint32_t i = 0; i < g->riid_cnt; i++) {
                if (!g->riid_used[i] && g->riid_sz[i] >= len) { found = TRUE; break; }
            }
            GlinkLockRelease(g);
            if (found) break;
            KeStallExecutionProcessor(100U);
        }
    }
    return FALSE;
}

static BOOLEAN GlinkSendPmicData(GLINK_CTX *g, const void *buf, uint32_t len) {
    for (ULONG retry = 0; retry < 3U; retry++) {
        GlinkLockAcquire(g);
        if (!g->active || !g->pmic_opened_local || !g->pmic_opened_remote) {
            GlinkLockRelease(g);
            return FALSE;
        }
        GlinkPollOnceLocked(g);
        uint32_t sel = 0xFFFFFFFFU, bestSz = 0xFFFFFFFFU;
        for (uint32_t i = 0; i < g->pmic_riid_cnt; i++) {
            if (!g->pmic_riid_used[i] && g->pmic_riid_sz[i] >= len && g->pmic_riid_sz[i] < bestSz) {
                bestSz = g->pmic_riid_sz[i]; sel = i;
            }
        }
        if (sel != 0xFFFFFFFFU) {
            g->pmic_riid_used[sel] = TRUE;
            uint8_t hdr16[16];
            uint16_t cmd = GLINK_CMD_TX_DATA;
            uint32_t left = 0U;
            RtlCopyMemory(hdr16 + 0,  &cmd, 2);
            RtlCopyMemory(hdr16 + 2,  &g->pmic_lcid, 2);
            RtlCopyMemory(hdr16 + 4,  &g->pmic_riid_id[sel], 4);
            RtlCopyMemory(hdr16 + 8,  &len, 4);
            RtlCopyMemory(hdr16 + 12, &left, 4);
            BOOLEAN ok = GlinkTxWriteRaw(g, hdr16, 16U, buf, len);
            if (!ok) g->pmic_riid_used[sel] = FALSE;
            GlinkLockRelease(g);
            return ok;
        }
        GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ, g->pmic_lcid, len);
        GlinkLockRelease(g);
        for (ULONG w = 0; w < 30U; w++) {
            GlinkPollOnce(g);
            GlinkLockAcquire(g);
            BOOLEAN found = FALSE;
            for (uint32_t i = 0; i < g->pmic_riid_cnt; i++) {
                if (!g->pmic_riid_used[i] && g->pmic_riid_sz[i] >= len) { found = TRUE; break; }
            }
            GlinkLockRelease(g);
            if (found) break;
            SleepMs(5U);
        }
    }
    return FALSE;
}

static int GlinkRecvPmicData(GLINK_CTX *g, uint8_t *outBuf, uint32_t cap, uint32_t timeoutMs, PKEVENT stopEv) {
    LARGE_INTEGER freq;
    LONGLONG startQpc = KeQueryPerformanceCounter(&freq).QuadPart;
    if (freq.QuadPart <= 0) freq.QuadPart = 19200000LL;
    LONGLONG deadlineQpc = startQpc + ((LONGLONG)timeoutMs * freq.QuadPart) / 1000LL;

    for (;;) {
        GlinkLockAcquire(g);
        if (!g->active) {
            GlinkLockRelease(g);
            return -1;
        }
        GlinkPollOnceLocked(g);
        if (g->pmic_rx_head != g->pmic_rx_tail) {
            uint32_t len = g->pmic_rx_len[g->pmic_rx_head];
            if (len > cap) len = cap;
            RtlCopyMemory(outBuf, g->pmic_rx_q[g->pmic_rx_head], len);
            g->pmic_rx_head = (g->pmic_rx_head + 1U) % PMIC_RX_Q_CAP;
            GlinkLockRelease(g);
            return (int)len;
        }
        /* Clear NotificationEvent under GlinkLock once RX ring is empty so
         * Step 7's KeWaitForMultipleObjects sleeps cleanly instead of spinning. */
        if (g->pmic_rx_ev) KeClearEvent(g->pmic_rx_ev);
        GlinkLockRelease(g);

        LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
        if (nowQpc >= deadlineQpc) return 0;

        LONGLONG remMs = ((deadlineQpc - nowQpc) * 1000LL) / freq.QuadPart;
        if (remMs <= 0) remMs = 1;
        if (remMs > 10) remMs = 10;
        LARGE_INTEGER to;
        to.QuadPart = -remMs * 10000LL;
        PVOID objs[2];
        ULONG cnt = 0;
        if (g->pmic_rx_ev) objs[cnt++] = g->pmic_rx_ev;
        if (stopEv)        objs[cnt++] = stopEv;
        if (cnt > 0U) {
            NTSTATUS wt = KeWaitForMultipleObjects(cnt, objs, WaitAny, Executive, KernelMode, FALSE, &to, NULL);
            if (stopEv && wt == (NTSTATUS)(STATUS_WAIT_0 + (cnt - 1U))) {
                return -2;
            }
        } else {
            SleepMs((ULONG)remMs);
        }
    }
}

static uint32_t GlinkGetWrDoneTotal(GLINK_CTX *g) {
    uint32_t total = 0U;
    GlinkLockAcquire(g);
    total = g->wr_done_cnt + g->wr_done_err_cnt;
    GlinkLockRelease(g);
    return total;
}

static uint32_t GlinkGetDpWrDoneTotal(GLINK_CTX *g) {
    uint32_t total = 0U;
    GlinkLockAcquire(g);
    total = g->dp_wr_done_cnt + g->dp_wr_done_err_cnt;
    GlinkLockRelease(g);
    return total;
}

static BOOLEAN GlinkPopCapDone(GLINK_CTX *g, uint32_t *outAddrLo, uint32_t *outDataSz,
                               uint32_t *outDataOff, uint32_t *outToken) {
    BOOLEAN got = FALSE;
    GlinkLockAcquire(g);
    if (g->rd_done_tail != g->rd_done_head) {
        uint32_t ti = g->rd_done_tail;
        if (outAddrLo)  *outAddrLo  = g->rd_done_q[ti].addr_lo;
        if (outDataSz)  *outDataSz  = g->rd_done_q[ti].data_sz;
        if (outDataOff) *outDataOff = g->rd_done_q[ti].data_off;
        if (outToken)   *outToken   = g->rd_done_q[ti].token;
        g->rd_done_tail = (ti + 1U) % MAX_CAP_DONE_Q;
        got = TRUE;
    }
    GlinkLockRelease(g);
    return got;
}

static BOOLEAN GprSendSync(GLINK_CTX *g, uint32_t dstPort, uint32_t srcPort, uint32_t token,
                           uint32_t opcode, const void *pay, uint32_t plen, uint32_t expRspOp) {
    UNREFERENCED_PARAMETER(token);

    uint32_t total = 24U + plen;
    uint8_t *pkt = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, total, QCOM_AUDIO_TAG);
    if (!pkt) return FALSE;

    /* Atomically allocate sequence token, drain stale packets, and arm response matcher under GlinkLock
     * so concurrent playback/capture/battmgr GlinkPollOnce() threads cannot race on awaiting_rsp/rsp_valid. */
    GlinkLockAcquire(g);
    uint32_t seqTok = ++g->next_gpr_token;
    if (seqTok == 0U) seqTok = ++g->next_gpr_token;
    g->awaiting_rsp = FALSE;
    GlinkPollOnceLocked(g);
    g->expected_token = seqTok;
    g->rsp_valid      = FALSE;
    g->awaiting_rsp   = TRUE;
    GlinkLockRelease(g);

    uint32_t hdr0 = (6U << 4) | ((total & 0xFFFFFFU) << 8);
    RtlCopyMemory(pkt + 0, &hdr0, 4);
    pkt[4] = GPR_DOMAIN_ADSP; pkt[5] = GPR_DOMAIN_APPS; pkt[6] = 0; pkt[7] = 0;
    RtlCopyMemory(pkt + 8,  &srcPort, 4);
    RtlCopyMemory(pkt + 12, &dstPort, 4);
    RtlCopyMemory(pkt + 16, &seqTok,  4);
    RtlCopyMemory(pkt + 20, &opcode,  4);
    if (plen > 0U && pay) RtlCopyMemory(pkt + 24, pay, plen);

    BOOLEAN ok = GlinkSendData(g, pkt, total);
    ExFreePoolWithTag(pkt, QCOM_AUDIO_TAG);
    if (!ok) {
        GlinkLockAcquire(g);
        g->awaiting_rsp = FALSE;
        GlinkLockRelease(g);
        return FALSE;
    }

    BOOLEAN  gotRsp    = FALSE;
    uint32_t rspHdrOp  = 0U;
    uint32_t rspStatus = 0U;
    for (ULONG w = 0; w < 150U; w++) {
        GlinkLockAcquire(g);
        GlinkPollOnceLocked(g);
        if (g->rsp_valid) {
            gotRsp    = TRUE;
            rspHdrOp  = g->rsp_hdr_op;
            rspStatus = g->rsp_status;
            g->awaiting_rsp = FALSE;
            GlinkLockRelease(g);
            break;
        }
        GlinkLockRelease(g);
        SleepMs(5U);
    }
    if (!gotRsp) {
        uint32_t freeRiid = 0U, smp2p = 0U, riidCnt = 0U, liidCnt = 0U;
        uint32_t txH = 0U, txT = 0U, rxH = 0U, rxT = 0U;
        BOOLEAN chLoc = FALSE, chRem = FALSE;
        GlinkLockAcquire(g);
        g->awaiting_rsp = FALSE;
        riidCnt = g->riid_cnt;
        liidCnt = g->liid_cnt;
        chLoc   = g->ch_opened_local;
        chRem   = g->ch_opened_remote;
        txH = g->tx_head ? *g->tx_head : 0U; txT = g->tx_tail ? *g->tx_tail : 0U;
        rxH = g->rx_head ? *g->rx_head : 0U; rxT = g->rx_tail ? *g->rx_tail : 0U;
        for (uint32_t i = 0; i < g->riid_cnt; i++) {
            if (!g->riid_used[i] && g->riid_sz[i] > 0U) freeRiid++;
        }
        if (g->smem) (void)ReadSmp2pEntry(g->smem, SMEM_SMP2P_ADSP_IN, "slave-kernel", &smp2p);
        GlinkLockRelease(g);
        QcomAudLogFmt("[GPR] Timeout op=0x%08x dst=0x%x tok=%u tx=(%u/%u) rx=(%u/%u) freeRiid=%u/%u liid=%u ch=(%d/%d) smp2p=0x%x\r\n",
                      opcode, dstPort, seqTok, txH, txT, rxH, rxT,
                      freeRiid, riidCnt, liidCnt, chLoc ? 1 : 0, chRem ? 1 : 0, smp2p);
        return FALSE;
    }
    if (expRspOp != 0U && rspHdrOp != expRspOp && rspHdrOp != GPR_IBASIC_RSP_RESULT) return FALSE;
    if (opcode != APM_CMD_GET_SPF_STATE && rspStatus != 0U) {
        QcomAudLogFmt("[GPR] Err op=0x%08x st=0x%x\r\n", opcode, rspStatus);
        return FALSE;
    }
    return TRUE;
}

static BOOLEAN PrmHwCoreReq(GLINK_CTX *g, uint32_t paramId, uint32_t hwCoreId, BOOLEAN enable) {
    uint8_t p[36]; RtlZeroMemory(p, sizeof(p));
    uint32_t szCmd = 20U, mod = PRM_MODULE_INSTANCE_ID, ps = 4U;
    RtlCopyMemory(p + 12, &szCmd, 4);
    RtlCopyMemory(p + 16, &mod, 4);
    RtlCopyMemory(p + 20, &paramId, 4);
    RtlCopyMemory(p + 24, &ps, 4);
    RtlCopyMemory(p + 32, &hwCoreId, 4);
    return GprSendSync(g, PRM_MODULE_INSTANCE_ID, 7U, 1U,
                       enable ? PRM_CMD_REQUEST_HW_RSC : PRM_CMD_RELEASE_HW_RSC,
                       p, sizeof(p),
                       enable ? PRM_CMD_RSP_REQUEST_HW_RSC : PRM_CMD_RSP_RELEASE_HW_RSC);
}

static BOOLEAN PrmAudioClkReq(GLINK_CTX *g, uint32_t clkId, uint32_t freqHz, BOOLEAN enable) {
    if (enable) {
        uint8_t p[52]; RtlZeroMemory(p, sizeof(p));
        uint32_t szCmd = 36U, mod = PRM_MODULE_INSTANCE_ID, pid = PARAM_ID_RSC_AUDIO_HW_CLK, ps = 20U;
        uint32_t nclk = 1U, attri = 1U, root = 0U;
        RtlCopyMemory(p + 12, &szCmd, 4);
        RtlCopyMemory(p + 16, &mod, 4);
        RtlCopyMemory(p + 20, &pid, 4);
        RtlCopyMemory(p + 24, &ps, 4);
        RtlCopyMemory(p + 32, &nclk, 4);
        RtlCopyMemory(p + 36, &clkId, 4);
        RtlCopyMemory(p + 40, &freqHz, 4);
        RtlCopyMemory(p + 44, &attri, 4);
        RtlCopyMemory(p + 48, &root, 4);
        return GprSendSync(g, PRM_MODULE_INSTANCE_ID, 7U, 2U, PRM_CMD_REQUEST_HW_RSC,
                           p, sizeof(p), PRM_CMD_RSP_REQUEST_HW_RSC);
    } else {
        uint8_t p[40]; RtlZeroMemory(p, sizeof(p));
        uint32_t szCmd = 24U, mod = PRM_MODULE_INSTANCE_ID, pid = PARAM_ID_RSC_AUDIO_HW_CLK, ps = 8U;
        uint32_t nclk = 1U;
        RtlCopyMemory(p + 12, &szCmd, 4);
        RtlCopyMemory(p + 16, &mod, 4);
        RtlCopyMemory(p + 20, &pid, 4);
        RtlCopyMemory(p + 24, &ps, 4);
        RtlCopyMemory(p + 32, &nclk, 4);
        RtlCopyMemory(p + 36, &clkId, 4);
        return GprSendSync(g, PRM_MODULE_INSTANCE_ID, 7U, 3U, PRM_CMD_RELEASE_HW_RSC,
                           p, sizeof(p), PRM_CMD_RSP_RELEASE_HW_RSC);
    }
}

static uint32_t PutU32(uint8_t *p, uint32_t off, uint32_t v) {
    RtlCopyMemory(p + off, &v, 4); return off + 4U;
}
static uint32_t PutU16(uint8_t *p, uint32_t off, uint16_t v) {
    RtlCopyMemory(p + off, &v, 2); return off + 2U;
}
static uint32_t PutProp(uint8_t *p, uint32_t off, uint32_t id, uint32_t val) {
    off = PutU32(p, off, id); off = PutU32(p, off, 4U); return PutU32(p, off, val);
}

static BOOLEAN TryGraphOpenCfg(GLINK_CTX *g, uint32_t streamCap, uint32_t devCap, uint32_t devDir) {
    uint8_t *buf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 1024U, QCOM_AUDIO_TAG);
    if (!buf) return FALSE;
    uint32_t o = 16U;

    uint32_t sgStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_SUB_GRAPH_CONFIG);
    uint32_t sgPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    uint32_t sgs[2]  = { SG_STREAM_ID, SG_DEV_ID };
    uint32_t dirs[2] = { 2U, devDir };
    for (int i = 0; i < 2; i++) {
        o = PutU32(buf, o, sgs[i]); o = PutU32(buf, o, 3U);
        o = PutProp(buf, o, APM_SG_PROP_PERF_MODE,   2U);
        o = PutProp(buf, o, APM_SG_PROP_DIRECTION,   dirs[i]);
        o = PutProp(buf, o, APM_SG_PROP_SCENARIO_ID, 1U);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, sgPsizeOff, o - sgStart - 16U);

    uint32_t cStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_CONTAINER_CONFIG);
    uint32_t cPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    uint32_t caps[2] = { streamCap, devCap };
    for (int i = 0; i < 2; i++) {
        o = PutU32(buf, o, (i == 0) ? CONT_STREAM_ID : CONT_DEV_ID);
        o = PutU32(buf, o, 4U);
        o = PutU32(buf, o, APM_CONT_PROP_CAP_LIST); o = PutU32(buf, o, 8U);
        o = PutU32(buf, o, 1U); o = PutU32(buf, o, caps[i]);
        o = PutProp(buf, o, APM_CONT_PROP_GRAPH_POS,   (i == 0) ? 1U : 4U);
        o = PutProp(buf, o, APM_CONT_PROP_STACK_SIZE,  8192U);
        o = PutProp(buf, o, APM_CONT_PROP_PROC_DOMAIN, 2U);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, cPsizeOff, o - cStart - 16U);

    uint32_t mlStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_LIST);
    uint32_t mlPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, SG_STREAM_ID); o = PutU32(buf, o, CONT_STREAM_ID); o = PutU32(buf, o, 3U);
    o = PutU32(buf, o, MODULE_ID_WR_SHARED_MEM_EP); o = PutU32(buf, o, MIID_WR_SHMEM);
    o = PutU32(buf, o, MODULE_ID_PCM_DEC);          o = PutU32(buf, o, MIID_PCM_DEC);
    o = PutU32(buf, o, MODULE_ID_PCM_CNV);          o = PutU32(buf, o, MIID_PCM_CNV);
    o = PutU32(buf, o, SG_DEV_ID);    o = PutU32(buf, o, CONT_DEV_ID);    o = PutU32(buf, o, 1U);
    o = PutU32(buf, o, MODULE_ID_I2S_SINK);         o = PutU32(buf, o, MIID_I2S_SINK);
    o = (o + 7U) & ~7U;
    PutU32(buf, mlPsizeOff, o - mlStart - 16U);

    uint32_t mpStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_PROP);
    uint32_t mpPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 4U);
    static const uint32_t miids[4] = { MIID_WR_SHMEM, MIID_PCM_DEC, MIID_PCM_CNV, MIID_I2S_SINK };
    static const uint32_t maxIp[4] = { 0U, 1U, 1U, 1U };
    static const uint32_t maxOp[4] = { 1U, 1U, 1U, 0U };
    for (int i = 0; i < 4; i++) {
        o = PutU32(buf, o, miids[i]); o = PutU32(buf, o, 1U);
        o = PutU32(buf, o, APM_MOD_PROP_PORT_INFO); o = PutU32(buf, o, 8U);
        o = PutU32(buf, o, maxIp[i]); o = PutU32(buf, o, maxOp[i]);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, mpPsizeOff, o - mpStart - 16U);

    uint32_t mcStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_CONN);
    uint32_t mcPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 3U);
    o = PutU32(buf, o, MIID_WR_SHMEM); o = PutU32(buf, o, 1U); o = PutU32(buf, o, MIID_PCM_DEC);  o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, MIID_PCM_DEC);  o = PutU32(buf, o, 1U); o = PutU32(buf, o, MIID_PCM_CNV);  o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, MIID_PCM_CNV);  o = PutU32(buf, o, 1U); o = PutU32(buf, o, MIID_I2S_SINK); o = PutU32(buf, o, 2U);
    o = (o + 7U) & ~7U;
    PutU32(buf, mcPsizeOff, o - mcStart - 16U);

    PutU32(buf, 12U, o - 16U);
    BOOLEAN ok = GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x10U,
                             APM_CMD_GRAPH_OPEN, buf, o, 0U);
    ExFreePoolWithTag(buf, QCOM_AUDIO_TAG);
    return ok;
}

static BOOLEAN ArOpenAndStartGraph(GLINK_CTX *g, uint64_t dspDmaAddr, uint32_t allocSz, uint32_t *outMemHandle) {
    if (!TryGraphOpenCfg(g, APM_CONTAINER_TYPE_ID_GC, APM_CONTAINER_TYPE_ID_GC, 2U)) {
        QcomAudLogFmt("[AR] GRAPH_OPEN failed\r\n");
        return FALSE;
    }

    uint8_t mp[20]; RtlZeroMemory(mp, sizeof(mp));
    uint16_t pool = 3U, nreg = 1U; uint32_t propf = 0U;
    uint32_t paLo = (uint32_t)(dspDmaAddr & 0xFFFFFFFFULL), paHi = (uint32_t)(dspDmaAddr >> 32);
    RtlCopyMemory(mp + 0, &pool, 2); RtlCopyMemory(mp + 2, &nreg, 2); RtlCopyMemory(mp + 4, &propf, 4);
    RtlCopyMemory(mp + 8, &paLo, 4); RtlCopyMemory(mp + 12, &paHi, 4); RtlCopyMemory(mp + 16, &allocSz, 4);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x11U,
                     APM_CMD_SHARED_MEM_MAP_REGIONS, mp, sizeof(mp), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS) ||
        g->rsp_pay_len < 4U) {
        QcomAudLogFmt("[AR] SHARED_MEM_MAP failed\r\n");
        return FALSE;
    }
    *outMemHandle = Le32(g->rsp_pay);

    uint8_t cfg[120]; RtlZeroMemory(cfg, sizeof(cfg));
    uint32_t k = 16U;
    k = PutU32(cfg, k, MIID_I2S_SINK); k = PutU32(cfg, k, PARAM_ID_I2S_INTF_CFG);
    k = PutU32(cfg, k, 16U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, 0U); k = PutU32(cfg, k, 1U); /* sheng LPAIF=0, I2S_SECONDARY=1 */
    k = PutU16(cfg, k, 2U); k = PutU16(cfg, k, 1U); k += 4U; /* I2S_SD1=2, WS_INTERNAL=1 */
    k = PutU32(cfg, k, MIID_I2S_SINK); k = PutU32(cfg, k, PARAM_ID_HW_EP_MF_CFG);
    k = PutU32(cfg, k, 16U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, QCOMAUD_SAMPLE_RATE);
    k = PutU16(cfg, k, 16U); k = PutU16(cfg, k, 2U);
    k = PutU32(cfg, k, 1U); k += 4U;
    k = PutU32(cfg, k, MIID_I2S_SINK); k = PutU32(cfg, k, PARAM_ID_HW_EP_FS_FACTOR);
    k = PutU32(cfg, k, 8U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, 1U); k += 4U;
    PutU32(cfg, 12U, k - 16U);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, CLIENT_GPR_PORT, 0x12U, APM_CMD_SET_CFG, cfg, k, 0U)) return FALSE;

    uint8_t pfmt[112]; RtlZeroMemory(pfmt, sizeof(pfmt));
    k = 16U;
    static const uint32_t fmtMiids[2] = { MIID_PCM_DEC, MIID_PCM_CNV };
    static const uint16_t fmtIntlv[2] = { 1U, 3U };
    for (int i = 0; i < 2; i++) {
        k = PutU32(pfmt, k, fmtMiids[i]); k = PutU32(pfmt, k, PARAM_ID_PCM_OUTPUT_FORMAT_CFG);
        k = PutU32(pfmt, k, 32U); k = PutU32(pfmt, k, 0U);
        k = PutU32(pfmt, k, 1U); k = PutU32(pfmt, k, MEDIA_FMT_ID_PCM); k = PutU32(pfmt, k, 20U);
        k = PutU16(pfmt, k, 16U); k = PutU16(pfmt, k, 1U); k = PutU16(pfmt, k, 16U); k = PutU16(pfmt, k, 15U);
        k = PutU16(pfmt, k, 1U);  k = PutU16(pfmt, k, fmtIntlv[i]); k = PutU16(pfmt, k, 0U); k = PutU16(pfmt, k, 2U);
        pfmt[k++] = 1U; pfmt[k++] = 2U; k += 2U;
    }
    PutU32(pfmt, 12U, k - 16U);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, CLIENT_GPR_PORT, 0x13U, APM_CMD_SET_CFG, pfmt, k, 0U)) return FALSE;

    uint8_t mf[64]; RtlZeroMemory(mf, sizeof(mf));
    k = 16U;
    k = PutU32(mf, k, MIID_WR_SHMEM); k = PutU32(mf, k, PARAM_ID_MEDIA_FORMAT);
    k = PutU32(mf, k, 32U); k = PutU32(mf, k, 0U);
    k = PutU32(mf, k, 1U); k = PutU32(mf, k, MEDIA_FMT_ID_PCM); k = PutU32(mf, k, 20U);
    k = PutU32(mf, k, QCOMAUD_SAMPLE_RATE);
    k = PutU16(mf, k, 16U); k = PutU16(mf, k, 1U); k = PutU16(mf, k, 16U);
    k = PutU16(mf, k, 15U); k = PutU16(mf, k, 1U); k = PutU16(mf, k, 2U);
    mf[k++] = 1U; mf[k++] = 2U;
    k = (k + 7U) & ~7U;
    PutU32(mf, 12U, k - 16U);
    if (!GprSendSync(g, MIID_WR_SHMEM, CLIENT_GPR_PORT, 0x14U, APM_CMD_SET_CFG, mf, k, 0U)) return FALSE;

    uint8_t gm2[48]; RtlZeroMemory(gm2, sizeof(gm2));
    PutU32(gm2, 12U, 32U);
    PutU32(gm2, 16U, APM_MODULE_INSTANCE_ID); PutU32(gm2, 20U, APM_PARAM_ID_SUB_GRAPH_LIST); PutU32(gm2, 24U, 16U);
    PutU32(gm2, 32U, 2U); PutU32(gm2, 36U, SG_STREAM_ID); PutU32(gm2, 40U, SG_DEV_ID);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x15U, APM_CMD_GRAPH_PREPARE, gm2, 48U, 0U) ||
        !GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x16U, APM_CMD_GRAPH_START, gm2, 48U, 0U)) {
        return FALSE;
    }
    return TRUE;
}

static VOID ArStopAndCloseGraph(GLINK_CTX *g, uint32_t memHandle) {
    uint8_t gm2[48]; RtlZeroMemory(gm2, sizeof(gm2));
    PutU32(gm2, 12U, 32U);
    PutU32(gm2, 16U, APM_MODULE_INSTANCE_ID); PutU32(gm2, 20U, APM_PARAM_ID_SUB_GRAPH_LIST); PutU32(gm2, 24U, 16U);
    PutU32(gm2, 32U, 2U); PutU32(gm2, 36U, SG_STREAM_ID); PutU32(gm2, 40U, SG_DEV_ID);
    (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x1EU, APM_CMD_GRAPH_STOP, gm2, 48U, 0U);
    (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x1FU, APM_CMD_GRAPH_CLOSE, gm2, 48U, 0U);
    if (memHandle != 0U) {
        (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x20U,
                          APM_CMD_SHARED_MEM_UNMAP_REGIONS, &memHandle, 4U, 0U);
    }
}

/* ============================================================================
 * Gunyah-safe APPS-SMMU (0x15000000) Identity Bypass for ADSP SIDs 0x1001/0x1061
 * ========================================================================== */
static VOID AppsSmmuUnmapAudio(APPS_SMMU_AUDIO_CTX *ctx) {
    if (!ctx) return;
    if (ctx->active && ctx->smmu) {
        if (ctx->s0 != 0xFFFFFFFFU) {
            SmmuWr32(ctx->smmu, 0x0800U + 4U * ctx->s0, 0U);
            SmmuWr32(ctx->smmu, 0x0C00U + 4U * ctx->s0, ctx->origS2cr0);
        }
        if (ctx->s1 != 0xFFFFFFFFU) {
            SmmuWr32(ctx->smmu, 0x0800U + 4U * ctx->s1, 0U);
            SmmuWr32(ctx->smmu, 0x0C00U + 4U * ctx->s1, ctx->origS2cr1);
        }
        if (ctx->cbIdx != 0xFFFFFFFFU) {
            uint32_t cbOff = ctx->cbBase + ctx->cbIdx * ctx->pgSize;
            SmmuWr32(ctx->smmu, cbOff + 0x000U, 0U);
        }
        if (ctx->s0 != 0xFFFFFFFFU || ctx->s1 != 0xFFFFFFFFU) {
            SmmuWr32(ctx->smmu, 0x070U, 0U);
            (void)SmmuPollMaskMs(ctx->smmu, 0x074U, 1U, 0U, 10U);
        }
        ctx->active = FALSE;
    }
    UnmapIo(&ctx->smmu, SZ_APPS_SMMU);
}

static BOOLEAN AppsSmmuMapSids(APPS_SMMU_AUDIO_CTX *ctx, uint32_t sid0, uint32_t mask0,
                               uint32_t sid1, const char *tag) {
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->s0 = 0xFFFFFFFFU;
    ctx->s1 = 0xFFFFFFFFU;
    ctx->cbIdx = 0xFFFFFFFFU;
    ctx->smmu = MapIo(PA_APPS_SMMU, SZ_APPS_SMMU);
    if (!ctx->smmu) return FALSE;

    uint32_t sidr0 = SmmuRd32(ctx->smmu, 0x020U);
    uint32_t sidr1 = SmmuRd32(ctx->smmu, 0x024U);
    if (sidr0 == 0U || sidr0 == 0xFFFFFFFFU) { UnmapIo(&ctx->smmu, SZ_APPS_SMMU); return FALSE; }
    uint32_t pgSize  = (sidr1 & (1U << 31)) ? 0x10000U : 0x1000U;
    uint32_t numPage = 1U << (((sidr1 >> 28) & 7U) + 1U);
    uint32_t numCb   = sidr1 & 0xFFU;
    uint32_t numSmr  = sidr0 & 0xFFU;
    if (numSmr > 128U) numSmr = 128U;
    uint32_t cbBase  = numPage * pgSize;
    if (cbBase + pgSize > SZ_APPS_SMMU || numCb < 10U) { UnmapIo(&ctx->smmu, SZ_APPS_SMMU); return FALSE; }

    uint32_t cbUsedMask[8] = { 0 };
    uint32_t s0 = 0xFFFFFFFFU, s1 = 0xFFFFFFFFU;
    BOOLEAN cov0 = FALSE, cov1 = FALSE, conflict = FALSE;
    for (uint32_t i = 0U; i < numSmr; i++) {
        uint32_t smr  = SmmuRd32(ctx->smmu, 0x0800U + 4U * i);
        uint32_t s2cr = SmmuRd32(ctx->smmu, 0x0C00U + 4U * i);
        if (smr & 0x80000000U) {
            uint32_t id   = smr & 0x7FFFU;
            uint32_t mask = (smr >> 16) & 0x7FFFU;
            BOOLEAN hit0 = (((sid0 ^ id) & ~(mask | mask0)) == 0U);
            BOOLEAN hit1 = (((sid1 ^ id) & ~mask) == 0U);
            if (hit0 || hit1) {
                uint32_t s2type = (s2cr >> 16) & 3U;
                uint32_t cb = s2cr & 0xFFU;
                uint32_t sctlr = (s2type == 0U && cb < numCb) ? SmmuRd32(ctx->smmu, cbBase + cb * pgSize + 0x00U) : 0xFFFFFFFFU;
                uint32_t cbar  = (s2type == 0U && cb < numCb) ? SmmuRd32(ctx->smmu, pgSize + 4U * cb) : 0xFFFFFFFFU;
                uint32_t ttbr0 = (s2type == 0U && cb < numCb) ? SmmuRd32(ctx->smmu, cbBase + cb * pgSize + 0x20U) : 0xFFFFFFFFU;
                QcomAudLogFmt("[SMMU] (%s) existing SMR[%u]=0x%08x (id=0x%x mask=0x%x hit=%u/%u) S2CR=0x%08x (type=%u cb=%u) SCTLR=0x%08x CBAR=0x%08x TTBR0L=0x%08x\r\n",
                              tag, i, smr, id, mask, hit0 ? 1U : 0U, hit1 ? 1U : 0U, s2cr, s2type, cb, sctlr, cbar, ttbr0);
                QcomAudLogFlush();
                if (s2type == 1U || (s2type == 0U && (sctlr & 1U) == 0U)) {
                    if (hit0) cov0 = TRUE;
                    if (hit1) cov1 = TRUE;
                } else {
                    conflict = TRUE;
                }
            }
            if (((s2cr >> 16) & 3U) == 0U) {
                uint32_t cb = s2cr & 0xFFU;
                cbUsedMask[cb >> 5] |= (1U << (cb & 31U));
            }
        } else if (smr == 0U && s2cr == 0x00020000U) {
            if (s0 == 0xFFFFFFFFU) s0 = i;
            else if (s1 == 0xFFFFFFFFU) s1 = i;
        }
    }
    if (conflict) { UnmapIo(&ctx->smmu, SZ_APPS_SMMU); return FALSE; }
    if (cov0 && cov1) {
        ctx->active = TRUE;
        QcomAudLogFmt("[SMMU] (%s) SID(0x%x/0x%x) already covered in bypass! sGFSR=0x%x\r\n",
                      tag, sid0, sid1, SmmuRd32(ctx->smmu, 0x048U));
        QcomAudLogFlush();
        return TRUE;
    }
    if ((!cov0 && s0 == 0xFFFFFFFFU) || (!cov1 && ((cov0 ? s0 : s1) == 0xFFFFFFFFU))) {
        UnmapIo(&ctx->smmu, SZ_APPS_SMMU);
        return FALSE;
    }

    uint32_t cbIdx = 0xFFFFFFFFU;
    for (INT32 c = (INT32)numCb - 2; c >= 8; c--) {
        uint32_t uc = (uint32_t)c;
        if (cbBase + (uc + 1U) * pgSize > SZ_APPS_SMMU) continue;
        if (cbUsedMask[uc >> 5] & (1U << (uc & 31U))) continue;
        uint32_t sctlr = SmmuRd32(ctx->smmu, cbBase + uc * pgSize + 0x00U);
        uint32_t fsr   = SmmuRd32(ctx->smmu, cbBase + uc * pgSize + 0x58U);
        uint32_t cbar  = SmmuRd32(ctx->smmu, pgSize + 4U * uc);
        uint32_t cba2r = SmmuRd32(ctx->smmu, pgSize + 0x800U + 4U * uc);
        if ((sctlr & 0x61U) == 0U && (fsr & ~0x400U) == 0U &&
            ((cbar == 0U && cba2r == 0U) || (cbar == 0x0001F300U && cba2r == 1U))) {
            cbIdx = uc;
            break;
        }
    }
    if (cbIdx == 0xFFFFFFFFU) { UnmapIo(&ctx->smmu, SZ_APPS_SMMU); return FALSE; }

    uint32_t cbOff = cbBase + cbIdx * pgSize;
    ctx->pgSize = pgSize; ctx->cbBase = cbBase; ctx->cbIdx = cbIdx;

    SmmuWr32(ctx->smmu, cbOff + 0x000U, 0U);
    SmmuWr32(ctx->smmu, pgSize + 0x800U + 4U * cbIdx, 0x00000001U);
    SmmuWr32(ctx->smmu, pgSize + 0x000U + 4U * cbIdx, 0x0001F300U);
    SmmuWr32(ctx->smmu, cbOff + 0x010U, 0x00000060U);
    SmmuWr32(ctx->smmu, cbOff + 0x020U, 0U); SmmuWr32(ctx->smmu, cbOff + 0x024U, 0U);
    SmmuWr32(ctx->smmu, cbOff + 0x028U, 0U); SmmuWr32(ctx->smmu, cbOff + 0x02CU, 0U);
    SmmuWr32(ctx->smmu, cbOff + 0x030U, 0x80A000A0U);
    SmmuWr32(ctx->smmu, cbOff + 0x034U, 0U); SmmuWr32(ctx->smmu, cbOff + 0x038U, 0U); SmmuWr32(ctx->smmu, cbOff + 0x03CU, 0U);
    SmmuWr32(ctx->smmu, cbOff + 0x000U, 0x0A5F00E0U);

    if (!cov0) {
        ctx->s0 = s0;
        ctx->origS2cr0 = SmmuRd32(ctx->smmu, 0x0C00U + 4U * s0);
        SmmuWr32(ctx->smmu, 0x0C00U + 4U * s0, cbIdx);
        SmmuWr32(ctx->smmu, 0x0800U + 4U * s0, 0x80000000U | ((mask0 & 0x7FFFU) << 16) | (sid0 & 0x7FFFU));
    }
    if (!cov1) {
        uint32_t useS1 = cov0 ? s0 : s1;
        ctx->s1 = useS1;
        ctx->origS2cr1 = SmmuRd32(ctx->smmu, 0x0C00U + 4U * useS1);
        SmmuWr32(ctx->smmu, 0x0C00U + 4U * useS1, cbIdx);
        SmmuWr32(ctx->smmu, 0x0800U + 4U * useS1, 0x80000000U | (sid1 & 0x7FFFU));
    }
    SmmuWr32(ctx->smmu, 0x070U, 0U);
    (void)SmmuPollMaskMs(ctx->smmu, 0x074U, 1U, 0U, 10U);
    ctx->active = TRUE;
    QcomAudLogFmt("[SMMU] (%s) Identity bypass CB[%u] SMR(%u,%u) cov=(%u,%u) SID(0x%x/0x%x) ready sGFSR=0x%x\r\n",
                 tag, cbIdx, ctx->s0, ctx->s1, cov0 ? 1U : 0U, cov1 ? 1U : 0U, sid0, sid1, SmmuRd32(ctx->smmu, 0x048U));
    QcomAudLogFlush();
    return TRUE;
}

static BOOLEAN AppsSmmuMapAudio(APPS_SMMU_AUDIO_CTX *ctx) {
    return AppsSmmuMapSids(ctx, 0x1001U, 0x0080U, 0x1061U, "Audio");
}

static BOOLEAN AppsSmmuMapFastrpc(APPS_SMMU_AUDIO_CTX *ctx) {
    return AppsSmmuMapSids(ctx, 0x1003U, 0x0080U, 0x1063U, "FastRPC-cb3");
}

/* ============================================================================
 * I2C_HUB SE6 & Dual CS35L43 Helpers (Hardware Safety Clamps Enforced)
 * ========================================================================== */
static VOID EnableHubSe6AndPins(volatile uint8_t *gcc, volatile uint8_t *tlmm) {
    /* sheng: enable QUP2 SE0 (0x880000) & QUP1 SE5 (0xA94000) clocks + I2C pins GPIO 52/53 & GPIO 0/1 */
    Wr32(gcc, GCC_VOTE_1, Rd32(gcc, GCC_VOTE_1) | WRAP1_AMP_VOTE_BITS);
    Wr32(gcc, GCC_VOTE_2, Rd32(gcc, GCC_VOTE_2) | WRAP2_AMP_VOTE_BITS);
    PollMaskMs(gcc, 0x2327CU, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, 0x23280U, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, 0x23284U, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, 0x23294U, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, SE5_CBCR_OFF, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, 0x233CCU, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, 0x233D0U, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, 0x233D4U, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, 0x23004U, 0x80000000U, 0U, 20U);
    PollMaskMs(gcc, SE6_CBCR_OFF, 0x80000000U, 0U, 20U);

    static const uint32_t kI2cPins[4] = { 52U, 53U, 0U, 1U };
    for (uint32_t i = 0; i < 4U; i++) {
        uint32_t g = kI2cPins[i];
        uint32_t v = Rd32(tlmm, g * 0x1000U);
        Wr32(tlmm, g * 0x1000U, (v & ~0x3FU) | (2U << 2) | 3U);
    }
    KeStallExecutionProcessor(50U);
}

static VOID GeniI2cAbort(volatile uint8_t *se) {
    Wr32(se, SE_GENI_M_CMD_CTRL_REG, M_GENI_CMD_ABORT);
    PollMaskMs(se, SE_GENI_STATUS, M_GENI_CMD_ACTIVE, 0U, 10U);
    Wr32(se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFU);
}

static VOID GeniI2cSetupSpeed(volatile uint8_t *se, uint32_t clkCfg, uint32_t sclCounters) {
    Wr32(se, SE_GSI_EVENT_EN, 0U);
    Wr32(se, SE_IRQ_EN, 0U);
    Wr32(se, SE_GENI_M_IRQ_CLEAR, 0xFFFFFFFFU);
    Wr32(se, SE_GENI_S_IRQ_CLEAR, 0xFFFFFFFFU);
    Wr32(se, SE_DMA_TX_IRQ_CLR, 0xFFFFFFFFU);
    Wr32(se, SE_DMA_RX_IRQ_CLR, 0xFFFFFFFFU);
    Wr32(se, GENI_CGC_CTRL, Rd32(se, GENI_CGC_CTRL) | 0x7FU);
    Wr32(se, SE_DMA_GENERAL_CFG, Rd32(se, SE_DMA_GENERAL_CFG) | 0x0FU);
    Wr32(se, GENI_OUTPUT_CTRL, 0x7FU);
    Wr32(se, GENI_FORCE_DEFAULT_REG, 1U);
    Wr32(se, SE_GENI_DMA_MODE_EN, 0U);
    for (uint32_t d = 0U; d < 16U; d++) {
        if ((Rd32(se, SE_GENI_RX_FIFO_STATUS) & 0x01FFFFFFU) == 0U) break;
        (void)Rd32(se, SE_GENI_RX_FIFOn);
    }
    Wr32(se, SE_GENI_BYTE_GRAN, 0U);
    Wr32(se, SE_GENI_TX_PACKING_CFG0, PACKING_4X8_MSB_CFG0);
    Wr32(se, SE_GENI_TX_PACKING_CFG1, PACKING_4X8_MSB_CFG1);
    Wr32(se, SE_GENI_RX_PACKING_CFG0, PACKING_4X8_MSB_CFG0);
    Wr32(se, SE_GENI_RX_PACKING_CFG1, PACKING_4X8_MSB_CFG1);
    Wr32(se, SE_GENI_CLK_SEL, 0U);
    Wr32(se, GENI_SER_M_CLK_CFG, clkCfg);
    Wr32(se, SE_I2C_SCL_COUNTERS, sclCounters);
    Wr32(se, SE_GENI_TX_WATERMARK, 0U);
    Wr32(se, SE_GENI_RX_WATERMARK, 1U);
}

static VOID GeniI2cSetup(volatile uint8_t *se) {
    GeniI2cSetupSpeed(se, I2C_400K_SER_M_CLK_CFG, I2C_400K_SCL_COUNTERS);
}

static uint32_t CsWriteBurstChunk(volatile uint8_t *se, uint8_t addr7, uint32_t reg,
                                  const uint8_t *data, uint32_t chunkLen,
                                  uint32_t clkCfg, uint32_t sclCounters) {
    if (Rd32(se, SE_GENI_STATUS) & M_GENI_CMD_ACTIVE) return 0xE0000002U;
    GeniI2cSetupSpeed(se, clkCfg, sclCounters);

    uint32_t w0 = ((reg >> 24) & 0xFFU) | (((reg >> 16) & 0xFFU) << 8) |
                  (((reg >> 8) & 0xFFU) << 16) | ((reg & 0xFFU) << 24);
    uint32_t mp = ((uint32_t)(addr7 & 0x7FU) << I2C_SLV_ADDR_SHFT);
    Wr32(se, SE_I2C_TX_TRANS_LEN, 4U + chunkLen);
    Wr32(se, SE_GENI_M_CMD0, (I2C_OP_WRITE << 27) | mp);
    Wr32(se, SE_GENI_TX_FIFOn, w0);
    for (uint32_t off = 0U; off < chunkLen; off += 4U) {
        uint32_t w = (uint32_t)data[off] | ((uint32_t)data[off + 1U] << 8) |
                     ((uint32_t)data[off + 2U] << 16) | ((uint32_t)data[off + 3U] << 24);
        Wr32(se, SE_GENI_TX_FIFOn, w);
    }

    uint32_t st = 0; BOOLEAN done = FALSE;
    for (ULONG t = 0; t < 8000U; t++) {
        st = Rd32(se, SE_GENI_M_IRQ_STATUS);
        if (st & (M_CMD_DONE_EN | M_I2C_ERR_MASK)) { Wr32(se, SE_GENI_M_IRQ_CLEAR, st); done = TRUE; break; }
        KeStallExecutionProcessor(5U);
    }
    if (!done || (st & M_I2C_ERR_MASK)) { GeniI2cAbort(se); return done ? st : 0xE0000040U; }
    return 0U;
}

/* Write raw big-endian WMFW/WMDR bytes to CS35L43 Halo DSP memory in 48-byte bursts
 * (13 FIFO words <= 16-word GENI TX FIFO) at 1 MHz (per sheng.dts) with 400 kHz fallback. */
static uint32_t CsWriteBurst(volatile uint8_t *se, uint8_t addr7, uint32_t reg,
                             const uint8_t *data, uint32_t len) {
    if (!data || (len & 3U) != 0U) return 0xE0000050U;
    uint32_t pos = 0U;
    while (pos < len) {
        uint32_t chunk = len - pos;
        if (chunk > 48U) chunk = 48U;
        uint32_t err = CsWriteBurstChunk(se, addr7, reg + pos, data + pos, chunk,
                                         I2C_1M_SER_M_CLK_CFG, I2C_1M_SCL_COUNTERS);
        if (err != 0U) {
            err = CsWriteBurstChunk(se, addr7, reg + pos, data + pos, chunk,
                                    I2C_400K_SER_M_CLK_CFG, I2C_400K_SCL_COUNTERS);
            if (err != 0U) return err;
        }
        pos += chunk;
    }
    return 0U;
}

static uint32_t CsReadReg32(volatile uint8_t *se, uint8_t addr7, uint32_t reg, uint32_t *valOut) {
    if (Rd32(se, SE_GENI_STATUS) & M_GENI_CMD_ACTIVE) return 0xE0000002U;
    GeniI2cSetup(se);

    uint32_t txw = ((reg >> 24) & 0xFFU) | (((reg >> 16) & 0xFFU) << 8) |
                   (((reg >> 8) & 0xFFU) << 16) | ((reg & 0xFFU) << 24);
    uint32_t mp = ((uint32_t)(addr7 & 0x7FU) << I2C_SLV_ADDR_SHFT) | I2C_STOP_STRETCH;
    Wr32(se, SE_I2C_TX_TRANS_LEN, 4U);
    Wr32(se, SE_GENI_M_CMD0, (I2C_OP_WRITE << 27) | mp);
    Wr32(se, SE_GENI_TX_FIFOn, txw);

    uint32_t st = 0; BOOLEAN done = FALSE;
    for (ULONG t = 0; t < 4000U; t++) {
        st = Rd32(se, SE_GENI_M_IRQ_STATUS);
        if (st & (M_CMD_DONE_EN | M_I2C_ERR_MASK)) { Wr32(se, SE_GENI_M_IRQ_CLEAR, st); done = TRUE; break; }
        KeStallExecutionProcessor(5U);
    }
    if (!done || (st & M_I2C_ERR_MASK)) { GeniI2cAbort(se); return done ? st : 0xE0000010U; }

    mp = ((uint32_t)(addr7 & 0x7FU) << I2C_SLV_ADDR_SHFT);
    Wr32(se, SE_I2C_RX_TRANS_LEN, 4U);
    Wr32(se, SE_GENI_M_CMD0, (I2C_OP_READ << 27) | mp);
    done = FALSE;
    for (ULONG t = 0; t < 4000U; t++) {
        st = Rd32(se, SE_GENI_M_IRQ_STATUS);
        if (st & (M_CMD_DONE_EN | M_I2C_ERR_MASK)) { Wr32(se, SE_GENI_M_IRQ_CLEAR, st); done = TRUE; break; }
        KeStallExecutionProcessor(5U);
    }
    if (!done || (st & M_I2C_ERR_MASK)) { GeniI2cAbort(se); return done ? st : 0xE0000020U; }
    if ((Rd32(se, SE_GENI_RX_FIFO_STATUS) & 0x01FFFFFFU) == 0U) return 0xE0000030U;
    uint32_t rxw = Rd32(se, SE_GENI_RX_FIFOn);
    *valOut = ((rxw & 0xFFU) << 24) | (((rxw >> 8) & 0xFFU) << 16) |
              (((rxw >> 16) & 0xFFU) << 8) | ((rxw >> 24) & 0xFFU);
    return 0U;
}

static uint32_t CsWriteReg32(volatile uint8_t *se, uint8_t addr7, uint32_t reg, uint32_t val) {
    if (Rd32(se, SE_GENI_STATUS) & M_GENI_CMD_ACTIVE) return 0xE0000002U;
    GeniI2cSetup(se);

    uint32_t w0 = ((reg >> 24) & 0xFFU) | (((reg >> 16) & 0xFFU) << 8) |
                  (((reg >> 8) & 0xFFU) << 16) | ((reg & 0xFFU) << 24);
    uint32_t w1 = ((val >> 24) & 0xFFU) | (((val >> 16) & 0xFFU) << 8) |
                  (((val >> 8) & 0xFFU) << 16) | ((val & 0xFFU) << 24);
    uint32_t mp = ((uint32_t)(addr7 & 0x7FU) << I2C_SLV_ADDR_SHFT);
    Wr32(se, SE_I2C_TX_TRANS_LEN, 8U);
    Wr32(se, SE_GENI_M_CMD0, (I2C_OP_WRITE << 27) | mp);
    Wr32(se, SE_GENI_TX_FIFOn, w0);
    Wr32(se, SE_GENI_TX_FIFOn, w1);

    uint32_t st = 0; BOOLEAN done = FALSE;
    for (ULONG t = 0; t < 4000U; t++) {
        st = Rd32(se, SE_GENI_M_IRQ_STATUS);
        if (st & (M_CMD_DONE_EN | M_I2C_ERR_MASK)) { Wr32(se, SE_GENI_M_IRQ_CLEAR, st); done = TRUE; break; }
        KeStallExecutionProcessor(5U);
    }
    if (!done || (st & M_I2C_ERR_MASK)) { GeniI2cAbort(se); return done ? st : 0xE0000040U; }
    return 0U;
}

static uint32_t CsUpdateBits32(volatile uint8_t *se, uint8_t addr7, uint32_t reg, uint32_t mask, uint32_t val) {
    uint32_t cur = 0;
    uint32_t err = CsReadReg32(se, addr7, reg, &cur);
    if (err != 0U) return err;
    return CsWriteReg32(se, addr7, reg, (cur & ~mask) | (val & mask));
}

/* Convert Windows 1/65536 dB + mute to CS35L43 AMP_CTRL (0x6000) with 0.0 dB ceiling & 4ms soft ramp */
static uint32_t ComputeCsAmpCtrl(LONG fixedDb, BOOLEAN muted) {
    return qcomaud_cs35l43_amp_ctrl((int32_t)fixedDb, muted ? 1 : 0);
}

static VOID CsApplyTweeterGainLocked(QCOM_AUD_HW *Hw, ULONG Mode, ULONG TrimDb) {
    if (!Hw || !Hw->AmpsPowered) return;
    if (Hw->SeTop) {
        /* When Halo DSP Tweeter-2K5 crossover is active, use TrimDb directly (default 0 dB -> +18.5 dB).
         * Only apply -6 dB protective fallback trim if Halo DSP failed to load (raw ASP bypass). */
        ULONG effTlh = (!Hw->HaloDspActive[1] && Mode == QCOMAUD_SPK_EQ_MODE_ACTIVE && TrimDb == 0U) ? 6U : TrimDb;
        uint32_t regTlh = qcomaud_cs35l43_amp_gain_reg(0, 0x41U, Mode, effTlh);
        (void)CsUpdateBits32(Hw->SeTop, 0x41U, CS35L43_AMP_GAIN, (1U << 10) | (0x1FU << 5), regTlh);
    }
    if (Hw->Se6) {
        ULONG effBlh = (!Hw->HaloDspActive[3] && Mode == QCOMAUD_SPK_EQ_MODE_ACTIVE && TrimDb == 0U) ? 6U : TrimDb;
        uint32_t regBlh = qcomaud_cs35l43_amp_gain_reg(1, 0x40U, Mode, effBlh);
        (void)CsUpdateBits32(Hw->Se6, 0x40U, CS35L43_AMP_GAIN, (1U << 10) | (0x1FU << 5), regBlh);
    }
}

static VOID CsApplyChannelVolumeLocked(QCOM_AUD_HW *Hw, int ch) {
    if (!Hw->AmpsPowered) return;
    volatile uint8_t *bus = (ch == 0) ? Hw->SeTop : Hw->Se6;
    if (!bus) return;
    uint32_t regVal = ComputeCsAmpCtrl(Hw->VolFixedDb[ch], Hw->Muted[ch]);
    for (uint8_t a = 0x40U; a <= 0x42U; a++) {
        (void)CsWriteReg32(bus, a, CS35L43_AMP_CTRL, regVal);
    }
}

static VOID LockMutex(PKMUTEX m) {
    (void)KeWaitForSingleObject(m, Executive, KernelMode, FALSE, NULL);
}
static VOID UnlockMutex(PKMUTEX m) {
    (void)KeReleaseMutex(m, FALSE);
}

#define QCOMAUD_SPKPROT_MAX_FW_BYTES 65536U
#define QCOMAUD_HALO_MAX_ALGS        48U

typedef struct _QCOMAUD_HALO_ALG_ENTRY {
    uint32_t Id;
    uint32_t XmBase;
    uint32_t YmBase;
} QCOMAUD_HALO_ALG_ENTRY;

typedef struct _QCOMAUD_HALO_SCRATCH {
    cirrus_wmfw_summary    WmfwSum;
    cirrus_wmfw_iter       WmfwIter;
    cirrus_wmfw_region     WmfwReg;
    cirrus_wmdr_summary    WmdrSum;
    cirrus_wmdr_iter       WmdrIter;
    cirrus_wmdr_block      WmdrBlk;
    QCOMAUD_HALO_ALG_ENTRY Algs[QCOMAUD_HALO_MAX_ALGS];
    uint8_t                WmfwBuf[QCOMAUD_SPKPROT_MAX_FW_BYTES];
    uint8_t                WmdrBuf[QCOMAUD_SPKPROT_MAX_FW_BYTES];
} QCOMAUD_HALO_SCRATCH;

static BOOLEAN CsReadFwFile(PCWSTR Path1, PCWSTR Path2, uint8_t *Dst, ULONG Cap, ULONG *OutLen) {
    PCWSTR paths[2] = { Path1, Path2 };
    for (int i = 0; i < 2; i++) {
        if (!paths[i]) continue;
        UNICODE_STRING u;
        OBJECT_ATTRIBUTES oa;
        IO_STATUS_BLOCK isb;
        HANDLE fh = NULL;
        LARGE_INTEGER off0;

        RtlInitUnicodeString(&u, paths[i]);
        InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
        NTSTATUS st = ZwCreateFile(&fh, GENERIC_READ, &oa, &isb, NULL, 0,
                                   FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
                                   FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0);
        if (!NT_SUCCESS(st)) continue;

        off0.QuadPart = 0;
        st = ZwReadFile(fh, NULL, NULL, NULL, &isb, Dst, Cap, &off0, NULL);
        ZwClose(fh);
        if (NT_SUCCESS(st) && isb.Information > 0U) {
            *OutLen = (ULONG)isb.Information;
            return TRUE;
        }
    }
    return FALSE;
}

static uint32_t CsHaloConfigureMpu(volatile uint8_t *se, uint8_t addr7) {
    uint32_t err = 0U;
    err |= CsWriteReg32(se, addr7, CS35L43_DSP1_MPU_LOCK_CFG, 0x00005555U);
    err |= CsWriteReg32(se, addr7, CS35L43_DSP1_MPU_LOCK_CFG, 0x0000AAAAU);
    for (uint32_t b = 0U; b < 4U; b++) {
        uint32_t base = CS35L43_DSP1_MPU_BASE + b * 0x18U;
        err |= CsWriteReg32(se, addr7, base + 0x00U, 0xFFFFFFFFU); /* XMEM */
        err |= CsWriteReg32(se, addr7, base + 0x04U, 0xFFFFFFFFU); /* YMEM */
        err |= CsWriteReg32(se, addr7, base + 0x08U, 0xFFFFFFFFU); /* WINDOW */
        err |= CsWriteReg32(se, addr7, base + 0x0CU, 0xFFFFFFFFU); /* XREG */
        err |= CsWriteReg32(se, addr7, base + 0x14U, 0xFFFFFFFFU); /* YREG */
    }
    err |= CsWriteReg32(se, addr7, CS35L43_DSP1_MPU_LOCK_CFG, 0x00000000U);
    return err;
}

/* Boot official Xiaomi sheng CS35L43 Halo DSP (.wmfw + per-speaker .bin) 1:1 with Linux cs_dsp.c & cs35l43.c.
 * Provides authentic 2.5 kHz hardware 2-way crossover (Tweeter-2K5 / Woofer-2K5), Protect Lite, PDL, and PICL. */
static BOOLEAN CsBootHaloDspOneLocked(volatile uint8_t *se, uint8_t addr7, const char *prefix,
                                      const uint8_t *wmfwBuf, ULONG wmfwLen,
                                      const uint8_t *wmdrBuf, ULONG wmdrLen,
                                      QCOMAUD_HALO_SCRATCH *sc,
                                      uint32_t *outHaloStateReg, uint32_t *outAudioStateReg) {
    /* 1. Force PLL clock during Halo preload, stop & soft-reset Halo core (preserve bit 7 = 0x80 1:1 Linux cs35l43.c) */
    (void)CsUpdateBits32(se, addr7, CS35L43_REFCLK_INPUT, CS35L43_PLL_FORCE_EN_MASK, CS35L43_PLL_FORCE_EN_MASK);
    uint32_t err = CsWriteReg32(se, addr7, CS35L43_DSP1_CCM_CORE_CTRL, CS35L43_HALO_CORE_WAKE_EN);
    err |= CsWriteReg32(se, addr7, CS35L43_DSP1_CORE_SOFT_RST, 1U);
    if (err != 0U) {
        QcomAudLogFmt("[CS35L43 %s @0x%02x] Halo reset err=0x%x\r\n", prefix, addr7, err);
        return FALSE;
    }

    /* 2. Stream WMFW memory regions into Halo PM/XM/YM */
    int irc = cirrus_wmfw_iter_init(&sc->WmfwIter, wmfwBuf, (size_t)wmfwLen);
    while (irc == CIRRUS_FW_OK) {
        irc = cirrus_wmfw_iter_next(&sc->WmfwIter, &sc->WmfwReg);
        if (irc != CIRRUS_FW_OK) break;
        if (!cirrus_wmfw_is_mem_region(sc->WmfwReg.type)) continue;
        uint32_t reg = cirrus_halo_dsp_addr(sc->WmfwReg.type, sc->WmfwReg.offset);
        if (reg == 0U || sc->WmfwReg.len == 0U) continue;
        err = CsWriteBurst(se, addr7, reg, sc->WmfwReg.data, sc->WmfwReg.len);
        if (err != 0U) {
            QcomAudLogFmt("[CS35L43 %s @0x%02x] WMFW write reg=0x%08x len=%u err=0x%x\r\n",
                          prefix, addr7, reg, sc->WmfwReg.len, err);
            return FALSE;
        }
    }

    /* 3. Read unpacked Halo v3 ID header + algorithm table from XM_UNPACKED24 (0x02800000) */
    uint32_t idHdr[10] = { 0 };
    for (uint32_t i = 0U; i < 10U; i++) {
        err |= CsReadReg32(se, addr7, CIRRUS_HALO_XM_UNPACKED_BASE + i * 4U, &idHdr[i]);
    }
    uint32_t fwId    = idHdr[3] & 0x00FFFFFFU;
    uint32_t fwXm    = idHdr[5] & 0x00FFFFFFU;
    uint32_t fwYm    = idHdr[7] & 0x00FFFFFFU;
    uint32_t nAlgs   = idHdr[9] & 0x00FFFFFFU;
    if (err != 0U || fwId == 0U || nAlgs == 0U || (nAlgs + 1U) > QCOMAUD_HALO_MAX_ALGS) {
        QcomAudLogFmt("[CS35L43 %s @0x%02x] Bad Halo ID hdr err=0x%x core=0x%x fw=0x%x nAlgs=%u\r\n",
                      prefix, addr7, err, idHdr[0], fwId, nAlgs);
        return FALSE;
    }

    uint32_t algCount = 0U;
    sc->Algs[algCount].Id     = fwId;
    sc->Algs[algCount].XmBase = fwXm;
    sc->Algs[algCount].YmBase = fwYm;
    algCount++;

    uint32_t haloStateReg  = cirrus_halo_dsp_addr(CIRRUS_WMFW_XM, fwXm);
    uint32_t audioStateReg = 0U;
    for (uint32_t i = 0U; i < nAlgs; i++) {
        uint32_t baseOff = CIRRUS_HALO_XM_UNPACKED_BASE + (10U + i * 6U) * 4U;
        uint32_t aId = 0U, aXm = 0U, aYm = 0U;
        err |= CsReadReg32(se, addr7, baseOff + 0x00U, &aId);
        err |= CsReadReg32(se, addr7, baseOff + 0x08U, &aXm);
        err |= CsReadReg32(se, addr7, baseOff + 0x10U, &aYm);
        if (err != 0U) return FALSE;
        aId &= 0x00FFFFFFU; aXm &= 0x00FFFFFFU; aYm &= 0x00FFFFFFU;
        sc->Algs[algCount].Id     = aId;
        sc->Algs[algCount].XmBase = aXm;
        sc->Algs[algCount].YmBase = aYm;
        algCount++;
        if (aId == CS35L43_ALG_ID_AUDIO_SYSTEM) {
            /* AUDIO_STATE is coeff offset 0x0B in XM_UNPACKED24 */
            audioStateReg = cirrus_halo_dsp_addr(CIRRUS_WMFW_XM, aXm) + (0x0BU * 4U);
        }
    }

    /* 4. Stream per-speaker WMDR (.bin) tuning blocks (relocated by algorithm XM/YM base) */
    uint32_t blkWritten = 0U;
    irc = cirrus_wmdr_iter_init(&sc->WmdrIter, wmdrBuf, (size_t)wmdrLen);
    while (irc == CIRRUS_FW_OK) {
        irc = cirrus_wmdr_iter_next(&sc->WmdrIter, &sc->WmdrBlk);
        if (irc != CIRRUS_FW_OK) break;
        if (cirrus_wmdr_is_text_block(sc->WmdrBlk.type) || sc->WmdrBlk.len == 0U) continue;
        uint16_t rawType = sc->WmdrBlk.type;
        uint32_t blkOff  = (uint32_t)sc->WmdrBlk.offset;
        if ((rawType & 0xFF00U) == 0x0100U) {
            /* Extended *_LONG block: 32-bit offset stored in sr/offset32 field */
            blkOff = sc->WmdrBlk.sr;
            rawType &= 0x00FFU;
        }
        uint32_t reg = 0U;
        if (rawType == CIRRUS_WMDR_ABSOLUTE) {
            reg = blkOff;
        } else {
            uint32_t algBase = 0U;
            BOOLEAN found = FALSE;
            for (uint32_t k = 0U; k < algCount; k++) {
                if (sc->Algs[k].Id == sc->WmdrBlk.alg_id) {
                    algBase = (rawType == CIRRUS_WMFW_YM || rawType == CIRRUS_WMFW_HALO_YM_PACKED)
                              ? sc->Algs[k].YmBase : sc->Algs[k].XmBase;
                    found = TRUE;
                    break;
                }
            }
            if (!found) continue;
            uint32_t baseReg = cirrus_halo_dsp_addr(rawType, algBase);
            if (baseReg == 0U) continue;
            reg = baseReg + blkOff;
        }
        err = CsWriteBurst(se, addr7, reg, sc->WmdrBlk.data, sc->WmdrBlk.len);
        if (err != 0U) {
            QcomAudLogFmt("[CS35L43 %s @0x%02x] WMDR write alg=0x%x reg=0x%08x len=%u err=0x%x\r\n",
                          prefix, addr7, sc->WmdrBlk.alg_id, reg, sc->WmdrBlk.len, err);
            return FALSE;
        }
        blkWritten++;
    }

    /* 5. Configure Halo MPU + MEM_RDY + start core (1:1 cs_dsp_halo_start_core + cs35l43.c bit 7 = 0x80 preserved!) */
    err = CsHaloConfigureMpu(se, addr7);
    err |= CsWriteReg32(se, addr7, CS35L43_PWRMGT_CTL, CS35L43_MEM_RDY);
    err |= CsWriteReg32(se, addr7, CS35L43_DSP1_CCM_CORE_CTRL,
                        CS35L43_HALO_CORE_RESET | CS35L43_HALO_CORE_WAKE_EN | CS35L43_HALO_CORE_EN);
    err |= CsUpdateBits32(se, addr7, CS35L43_DSP1_CCM_CORE_CTRL, CS35L43_HALO_CORE_RESET, 0U);
    if (err != 0U) {
        QcomAudLogFmt("[CS35L43 %s @0x%02x] Halo start err=0x%x\r\n", prefix, addr7, err);
        return FALSE;
    }

    uint32_t hState = 0U;
    for (ULONG ms = 0U; ms < 80U; ms++) {
        if (CsReadReg32(se, addr7, haloStateReg, &hState) == 0U && hState == CS35L43_HALO_STATE_BOOT_DONE) {
            break;
        }
        SleepMs(2U);
    }
    if (hState != CS35L43_HALO_STATE_BOOT_DONE) {
        QcomAudLogFmt("[CS35L43 %s @0x%02x] Halo boot timeout (HALO_STATE=0x%x reg=0x%08x)\r\n",
                      prefix, addr7, hState, haloStateReg);
        (void)CsWriteReg32(se, addr7, CS35L43_DSP1_CCM_CORE_CTRL, CS35L43_HALO_CORE_WAKE_EN);
        return FALSE;
    }

    /* Keep Halo awake (prevent hibernation), reinit audio params per .bin requires_reinit=true, restore PLL gating */
    (void)CsWriteReg32(se, addr7, CS35L43_DSP_VIRTUAL1_MBOX_1, CS35L43_MBOX_CMD_PREVENT_HIB);
    SleepMs(2U);
    (void)CsWriteReg32(se, addr7, CS35L43_DSP_VIRTUAL1_MBOX_1, CS35L43_MBOX_CMD_AUDIO_REINIT);
    SleepMs(2U);
    (void)CsUpdateBits32(se, addr7, CS35L43_REFCLK_INPUT, CS35L43_PLL_FORCE_EN_MASK, 0U);
    *outHaloStateReg  = haloStateReg;
    *outAudioStateReg = audioStateReg;
    QcomAudLogFmt("[CS35L43 %s @0x%02x] Halo DSP BOOT_DONE: fw=0x%x algs=%u wmdr_blks=%u halo_st=%u\r\n",
                  prefix, addr7, fwId, nAlgs, blkWritten, hState);
    return TRUE;
}

static BOOLEAN InitCs35l43PairLocked(QCOM_AUD_HW *Hw) {
    /* sheng 6x CS35L43:
     *   ch=0 -> SeTop (QUP1 SE5, slot 0): 0x40=TRL(Woofer), 0x41=TLH(Tweeter), 0x42=TLL(Woofer)
     *   ch=1 -> Se6   (QUP2 SE0, slot 1): 0x40=BLH(Tweeter), 0x41=BLL(Woofer), 0x42=BRL(Woofer) */
    static const char * const kPrefixes[6] = { "TRL", "TLH", "TLL", "BLH", "BLL", "BRL" };
    static PCWSTR const kBinPaths1[6] = {
        L"\\SystemRoot\\System32\\drivers\\cirrus\\trl-cs35l43-dsp1-spk-prot.bin",
        L"\\SystemRoot\\System32\\drivers\\cirrus\\tlh-cs35l43-dsp1-spk-prot.bin",
        L"\\SystemRoot\\System32\\drivers\\cirrus\\tll-cs35l43-dsp1-spk-prot.bin",
        L"\\SystemRoot\\System32\\drivers\\cirrus\\blh-cs35l43-dsp1-spk-prot.bin",
        L"\\SystemRoot\\System32\\drivers\\cirrus\\bll-cs35l43-dsp1-spk-prot.bin",
        L"\\SystemRoot\\System32\\drivers\\cirrus\\brl-cs35l43-dsp1-spk-prot.bin"
    };
    static PCWSTR const kBinPaths2[6] = {
        L"\\??\\C:\\WinSheng\\firmware\\cirrus\\trl-cs35l43-dsp1-spk-prot.bin",
        L"\\??\\C:\\WinSheng\\firmware\\cirrus\\tlh-cs35l43-dsp1-spk-prot.bin",
        L"\\??\\C:\\WinSheng\\firmware\\cirrus\\tll-cs35l43-dsp1-spk-prot.bin",
        L"\\??\\C:\\WinSheng\\firmware\\cirrus\\blh-cs35l43-dsp1-spk-prot.bin",
        L"\\??\\C:\\WinSheng\\firmware\\cirrus\\bll-cs35l43-dsp1-spk-prot.bin",
        L"\\??\\C:\\WinSheng\\firmware\\cirrus\\brl-cs35l43-dsp1-spk-prot.bin"
    };

    volatile uint8_t *buses[2] = { Hw->SeTop, Hw->Se6 };
    ULONG upCount = 0;

    ULONG eqMode = QCOMAUD_SPK_EQ_MODE_ACTIVE;
    ULONG twTrim = QCOMAUD_CS35L43_TWEETER_TRIM_DEFAULT_DB;
    {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->EqLock, &irql);
        eqMode = Hw->EqCfg.mode;
        twTrim = Hw->EqCfg.tweeter_trim_db;
        KeReleaseSpinLock(&Hw->EqLock, irql);
    }
    Hw->SpeakerEqMode     = eqMode;
    Hw->TweeterGainTrimDb = twTrim;

    /* Lazily allocate WMFW/WMDR scratch only if any amp does not already have Halo running */
    QCOMAUD_HALO_SCRATCH *haloSc = NULL;
    ULONG wmfwLen = 0U;
    BOOLEAN wmfwLoaded = FALSE;
    BOOLEAN wmfwTried  = FALSE;

    for (int ch = 0; ch < 2; ch++) {
        volatile uint8_t *se = buses[ch];
        if (!se) continue;
        for (uint8_t a = 0x40U; a <= 0x42U; a++) {
            uint32_t idx = (uint32_t)(ch * 3 + (int)(a - 0x40U));
            uint32_t did = 0, err = 0;
            if ((err = CsReadReg32(se, a, CS35L43_DEVID, &did)) != 0U || (did & 0xFFFFFFU) != 0x035A42U) {
                QcomAudLogFmt("[CS35L43 bus%d @0x%02x] Bad DEVID=0x%08x err=0x%x\r\n", ch, a, did, err);
                continue;
            }
            uint32_t preE1 = 0U;
            if (CsReadReg32(se, a, CS35L43_IRQ1_EINT_1, &preE1) == 0U && (preE1 & CS35L43_EINT1_SAFEMODE_MASK) != 0U) {
                QcomAudLogFmt("[CS35L43 bus%d @0x%02x] Clearing latched fault preE1=0x%08x\r\n", ch, a, preE1);
                (void)CsWriteReg32(se, a, CS35L43_IRQ1_EINT_1, preE1 & CS35L43_EINT1_SAFEMODE_MASK);
                (void)CsWriteReg32(se, a, CS35L43_ERROR_RELEASE, 0U);
                (void)CsUpdateBits32(se, a, CS35L43_ERROR_RELEASE, CS35L43_ERR_RLS_MASK, CS35L43_ERR_RLS_MASK);
                (void)CsUpdateBits32(se, a, CS35L43_ERROR_RELEASE, CS35L43_ERR_RLS_MASK, 0U);
            }
            err |= CsWriteReg32(se, a, CS35L43_TST_DAC_MSM_CFG, 0x11330000U);
            err |= CsWriteReg32(se, a, CS35L43_BST_RSVD_1, 0x50000802U);
            err |= CsWriteReg32(se, a, CS35L43_AMP_CTRL, CS35L43_AMP_CTRL_MUTE);
            err |= CsUpdateBits32(se, a, CS35L43_ALIVE_DCIN_WD, 0x03U, 0x03U);
            err |= CsUpdateBits32(se, a, CS35L43_GPIO_PAD_CTRL, 0x07U << 24, 0x04U << 24);
            err |= CsUpdateBits32(se, a, CS35L43_VPBR_CONFIG, 0xFF1FU, 8U | (3U << 8) | (5U << 12));
            err |= CsUpdateBits32(se, a, CS35L43_BLOCK_ENABLES2, 1U << 12, 1U << 12);
            /* Match mainline sheng.dts: Class-H default (LIM_EN=0) + 4000 mA BST_IPK */
            err |= CsUpdateBits32(se, a, CS35L43_VBST_CTL_2, 0x04U, 0U);
            err |= CsUpdateBits32(se, a, CS35L43_BST_IPK_CTL, 0x7FU, CS35L43_BST_IPK_MAINLINE);

            /* Check if Halo DSP is already booted & healthy BEFORE touching PLL (avoid PLL glitch under running DSP) */
            BOOLEAN haloOk = FALSE;
            if (Hw->HaloDspActive[idx] && Hw->HaloStateReg[idx] != 0U) {
                uint32_t ccm = 0U, hs = 0U;
                if (CsReadReg32(se, a, CS35L43_DSP1_CCM_CORE_CTRL, &ccm) == 0U &&
                    (ccm & (CS35L43_HALO_CORE_EN | CS35L43_HALO_CORE_WAKE_EN)) == (CS35L43_HALO_CORE_EN | CS35L43_HALO_CORE_WAKE_EN) &&
                    CsReadReg32(se, a, Hw->HaloStateReg[idx], &hs) == 0U &&
                    hs == CS35L43_HALO_STATE_BOOT_DONE) {
                    haloOk = TRUE;
                }
            }
            if (!haloOk) {
                err |= CsUpdateBits32(se, a, CS35L43_REFCLK_INPUT, 1U << 11, 1U << 11);
                err |= CsUpdateBits32(se, a, CS35L43_REFCLK_INPUT, 0x3FU << 5, 0x1BU << 5);
                err |= CsUpdateBits32(se, a, CS35L43_REFCLK_INPUT, 1U << 4, 0U);
                err |= CsUpdateBits32(se, a, CS35L43_REFCLK_INPUT, 0x07U, 0U);
                err |= CsUpdateBits32(se, a, CS35L43_REFCLK_INPUT, 1U << 11, 0U);
                err |= CsUpdateBits32(se, a, CS35L43_REFCLK_INPUT, 1U << 4, 1U << 4);
                err |= CsUpdateBits32(se, a, CS35L43_GLOBAL_SAMPLE_RATE, 0x1FU, 0x03U);
                err |= CsWriteReg32(se, a, CS35L43_FS_MON_0, 71U | (115U << 12));
            }
            err |= CsWriteReg32(se, a, CS35L43_ASP_CONTROL2, (16U << 24) | (16U << 16) | (2U << 8));
            err |= CsWriteReg32(se, a, CS35L43_ASP_CONTROL3, 0x03U);
            err |= CsUpdateBits32(se, a, CS35L43_ASP_FRAME_CTRL5, 0x3FU, (ch == 0) ? 0U : 1U);
            err |= CsUpdateBits32(se, a, CS35L43_ASP_DATA_CTRL5, 0x3FU, 16U);
            err |= CsWriteReg32(se, a, CS35L43_ASP_ENABLES1, 1U << 16);

            if (!haloOk) {
                if (!wmfwTried) {
                    wmfwTried = TRUE;
                    haloSc = (QCOMAUD_HALO_SCRATCH *)ExAllocatePool2(
                        POOL_FLAG_NON_PAGED, sizeof(QCOMAUD_HALO_SCRATCH), QCOM_AUDIO_TAG);
                    if (haloSc &&
                        CsReadFwFile(L"\\SystemRoot\\System32\\drivers\\cirrus\\cs35l43-dsp1-spk-prot.wmfw",
                                     L"\\??\\C:\\WinSheng\\firmware\\cirrus\\cs35l43-dsp1-spk-prot.wmfw",
                                     haloSc->WmfwBuf, QCOMAUD_SPKPROT_MAX_FW_BYTES, &wmfwLen) &&
                        cirrus_wmfw_validate(haloSc->WmfwBuf, (size_t)wmfwLen, &haloSc->WmfwSum, NULL, NULL) == CIRRUS_FW_OK) {
                        wmfwLoaded = TRUE;
                    } else {
                        QcomAudLogFmt("[CS35L43] Official Halo WMFW unavailable (falling back to ASP bypass 0x08)\r\n");
                    }
                }
                if (wmfwLoaded && haloSc) {
                    ULONG binLen = 0U;
                    if (CsReadFwFile(kBinPaths1[idx], kBinPaths2[idx],
                                     haloSc->WmdrBuf, QCOMAUD_SPKPROT_MAX_FW_BYTES, &binLen) &&
                        cirrus_wmdr_validate(haloSc->WmdrBuf, (size_t)binLen, &haloSc->WmdrSum, NULL, NULL) == CIRRUS_FW_OK) {
                        uint32_t hReg = 0U, aReg = 0U;
                        if (CsBootHaloDspOneLocked(se, a, kPrefixes[idx],
                                                   haloSc->WmfwBuf, wmfwLen,
                                                   haloSc->WmdrBuf, binLen,
                                                   haloSc, &hReg, &aReg)) {
                            Hw->HaloStateReg[idx]  = hReg;
                            Hw->AudioStateReg[idx] = aReg;
                            haloOk = TRUE;
                        }
                    } else {
                        QcomAudLogFmt("[CS35L43 %s @0x%02x] Missing/invalid WMDR .bin (ASP fallback)\r\n", kPrefixes[idx], a);
                    }
                }
            }
            Hw->HaloDspActive[idx] = haloOk;

            if (haloOk) {
                /* 1:1 Linux cs35l43.c + sheng HiFi.conf DSP routing: ASPRX1 + VI/VPMON/VBSTMON -> Halo DSP -> DACPCM1 */
                err |= CsWriteReg32(se, a, CS35L43_DSP1RX1_INPUT, CS35L43_INPUT_SRC_ASPRX1);
                err |= CsWriteReg32(se, a, CS35L43_DSP1RX2_INPUT, CS35L43_INPUT_SRC_ASPRX1);
                err |= CsWriteReg32(se, a, CS35L43_DSP1RX3_INPUT, CS35L43_INPUT_SRC_VBSTMON);
                err |= CsWriteReg32(se, a, CS35L43_DSP1RX4_INPUT, CS35L43_INPUT_SRC_IMON);
                err |= CsWriteReg32(se, a, CS35L43_DSP1RX5_INPUT, CS35L43_INPUT_SRC_VMON);
                err |= CsWriteReg32(se, a, CS35L43_DSP1RX6_INPUT, CS35L43_INPUT_SRC_VPMON);
                err |= CsWriteReg32(se, a, CS35L43_DACPCM1_INPUT, CS35L43_INPUT_DSP_TX5);
            } else {
                err |= CsWriteReg32(se, a, CS35L43_DACPCM1_INPUT, CS35L43_INPUT_SRC_ASPRX1);
            }

            ULONG effTrim = (!haloOk && Hw->SpeakerEqMode == QCOMAUD_SPK_EQ_MODE_ACTIVE && Hw->TweeterGainTrimDb == 0U)
                            ? 6U : Hw->TweeterGainTrimDb;
            uint32_t ampGainReg = qcomaud_cs35l43_amp_gain_reg(ch, a, Hw->SpeakerEqMode, effTrim);
            err |= CsUpdateBits32(se, a, CS35L43_AMP_GAIN, (1U << 10) | (0x1FU << 5), ampGainReg);
            (void)CsWriteReg32(se, a, CS35L43_IRQ1_EINT_1, 0xFFFFFFFFU);
            (void)CsWriteReg32(se, a, CS35L43_IRQ1_EINT_2, 0xFFFFFFFFU);
            (void)CsWriteReg32(se, a, CS35L43_IRQ1_EINT_4, 0xFFFFFFFFU);
            err |= CsUpdateBits32(se, a, CS35L43_BLOCK_ENABLES,
                                  0x30U | CS35L43_BLK_MON_ADCS_MASK,
                                  0x20U | (haloOk ? CS35L43_BLK_MON_ADCS_MASK : 0U));
            /* 1:1 Linux DAPM order: DSP1 POST_PMU (MBOX_CMD_AUDIO_PLAY) BEFORE Main AMP POST_PMU (pup_patch + GLOBAL_EN + AMP_EN) */
            if (haloOk) {
                (void)CsWriteReg32(se, a, CS35L43_DSP_VIRTUAL1_MBOX_1, CS35L43_MBOX_CMD_AUDIO_PLAY);
                SleepMs(3U);
            }
            err |= CsWriteReg32(se, a, CS35L43_TEST_KEY_CTRL, 0x55U);
            err |= CsWriteReg32(se, a, CS35L43_TEST_KEY_CTRL, 0xAAU);
            err |= CsWriteReg32(se, a, CS35L43_TST_OSC, 0x000F1AA0U);
            err |= CsWriteReg32(se, a, CS35L43_TEST_KEY_CTRL, 0xCCU);
            err |= CsWriteReg32(se, a, CS35L43_TEST_KEY_CTRL, 0x33U);
            err |= CsWriteReg32(se, a, CS35L43_GLOBAL_ENABLES, 1U);
            err |= CsUpdateBits32(se, a, CS35L43_BLOCK_ENABLES, 0x01U, 0x01U);
            SleepMs(4U);

            uint32_t aSt = 0xFFU;
            if (haloOk && Hw->AudioStateReg[idx] != 0U) {
                (void)CsReadReg32(se, a, Hw->AudioStateReg[idx], &aSt);
                if (aSt != 1U && aSt != 2U && aSt != 6U && aSt != 7U) {
                    /* Retry AUDIO_PLAY once after GLOBAL_ENABLES=1 in case DSP waited for BCLK/GLOBAL_EN */
                    (void)CsWriteReg32(se, a, CS35L43_DSP_VIRTUAL1_MBOX_1, CS35L43_MBOX_CMD_AUDIO_PLAY);
                    SleepMs(4U);
                    (void)CsReadReg32(se, a, Hw->AudioStateReg[idx], &aSt);
                }
                if (aSt != 1U && aSt != 2U && aSt != 6U && aSt != 7U) {
                    /* Safety guard: NEVER leave speakers silent if Halo DSP did not enter WAITING/RUNNING! */
                    uint32_t ccmV = 0U, clkOk = 0U, lastCmd = 0U, aErr = 0U;
                    (void)CsReadReg32(se, a, CS35L43_DSP1_CCM_CORE_CTRL, &ccmV);
                    (void)CsReadReg32(se, a, Hw->AudioStateReg[idx] - 4U, &clkOk);
                    (void)CsReadReg32(se, a, Hw->AudioStateReg[idx] + 4U, &lastCmd);
                    (void)CsReadReg32(se, a, Hw->AudioStateReg[idx] + 20U, &aErr);
                    QcomAudLogFmt("[CS35L43 %s bus%d @0x%02x] Halo PLAY failed (aSt=%u ccm=0x%x clkOk=%u cmd=0x%x aErr=0x%x) -> ASP bypass fallback\r\n",
                                  kPrefixes[idx], ch, a, aSt, ccmV, clkOk, lastCmd, aErr);
                    haloOk = FALSE;
                    Hw->HaloDspActive[idx] = FALSE;
                    err |= CsWriteReg32(se, a, CS35L43_DACPCM1_INPUT, CS35L43_INPUT_SRC_ASPRX1);
                }
            }
            err |= CsWriteReg32(se, a, CS35L43_AMP_CTRL, ComputeCsAmpCtrl(Hw->VolFixedDb[ch], Hw->Muted[ch]));
            QcomAudLogFmt("[CS35L43 %s bus%d @0x%02x] up halo=%u aSt=%u gain=0x%x eq=%u err=0x%x\r\n",
                          kPrefixes[idx], ch, a, haloOk ? 1U : 0U, aSt, ampGainReg, Hw->SpeakerEqMode, err);
            if (err == 0U) upCount++;
        }
    }
    if (haloSc) {
        ExFreePoolWithTag(haloSc, QCOM_AUDIO_TAG);
    }
    if (upCount > 0) Hw->AmpsPowered = TRUE;
    return (upCount > 0);
}

static BOOLEAN CsPowerUpPair(QCOM_AUD_HW *Hw) {
    LockMutex(&Hw->I2cLock);
    BOOLEAN ok = InitCs35l43PairLocked(Hw);
    UnlockMutex(&Hw->I2cLock);
    return ok;
}

static VOID CsPowerDownPair(QCOM_AUD_HW *Hw) {
    LockMutex(&Hw->I2cLock);
    if (Hw->AmpsPowered) {
        volatile uint8_t *buses[2] = { Hw->SeTop, Hw->Se6 };
        for (int ch = 0; ch < 2; ch++) {
            volatile uint8_t *se = buses[ch];
            if (!se) continue;
            for (uint8_t a = 0x40U; a <= 0x42U; a++) {
                uint32_t idx = (uint32_t)(ch * 3 + (int)(a - 0x40U));
                if (Hw->HaloDspActive[idx]) {
                    (void)CsWriteReg32(se, a, CS35L43_DSP_VIRTUAL1_MBOX_1, CS35L43_MBOX_CMD_AUDIO_PAUSE);
                    SleepMs(2U);
                }
                (void)CsWriteReg32(se, a, CS35L43_AMP_CTRL, CS35L43_AMP_CTRL_MUTE);
                SleepMs(4U);
                (void)CsUpdateBits32(se, a, CS35L43_BLOCK_ENABLES, 0x31U | CS35L43_BLK_MON_ADCS_MASK, 0U);
                (void)CsWriteReg32(se, a, CS35L43_TEST_KEY_CTRL, 0x55U);
                (void)CsWriteReg32(se, a, CS35L43_TEST_KEY_CTRL, 0xAAU);
                (void)CsWriteReg32(se, a, CS35L43_TST_OSC, 0x000F1AA3U);
                (void)CsWriteReg32(se, a, CS35L43_TEST_KEY_CTRL, 0xCCU);
                (void)CsWriteReg32(se, a, CS35L43_TEST_KEY_CTRL, 0x33U);
                SleepMs(2U);
                (void)CsWriteReg32(se, a, CS35L43_GLOBAL_ENABLES, 0U);
            }
        }
        Hw->AmpsPowered = FALSE;
    }
    UnlockMutex(&Hw->I2cLock);
}

/* ============================================================================
 * Real-Time Pump Thread (0% CPU when idle, 1ms polling during KSSTATE_RUN)
 * ========================================================================== */
static VOID SignalNotificationEvents(QCOM_AUD_HW *Hw) {
    KIRQL irql;
    KeAcquireSpinLock(&Hw->EventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->NotifyEvents[i]) {
            KeSetEvent(Hw->NotifyEvents[i], IO_SOUND_INCREMENT, FALSE);
        }
    }
    KeReleaseSpinLock(&Hw->EventLock, irql);
}

static BOOLEAN SubmitStageChunk(QCOM_AUD_HW *Hw, BOOLEAN Silence) {
    uint32_t sz = Hw->ChunkBytes;
    if (!Hw->StageVa || sz == 0U || sz > Hw->StageSize) {
        return FALSE;
    }
    uint32_t numSlots = Hw->StageSize / sz;
    if (numSlots == 0U) {
        return FALSE;
    }
    uint32_t slot     = Hw->StageSlotIdx % numSlots;
    uint32_t stageOff = slot * sz;
    uint8_t *dst      = Hw->StageVa + stageOff;
    uint32_t ringOff  = Hw->NextSubmitOff;

    if (Silence) {
        RtlZeroMemory(dst, sz);
    } else {
        if (!Hw->RingVa || Hw->RingSize == 0U) {
            return FALSE;
        }
        if (ringOff + sz > Hw->RingSize) {
            ringOff = 0U;
        }
        /* Copy WaveRT PCM into dedicated ADSP staging slot with live 10-band PixelOS/user speaker EQ */
        QCOMAUD_SPK_EQ_BLOB eqSnap;
        {
            KIRQL irql;
            KeAcquireSpinLock(&Hw->EqLock, &irql);
            eqSnap = Hw->EqCfg;
            KeReleaseSpinLock(&Hw->EqLock, irql);
        }
        int32_t liveVolFixedDb = (int32_t)(((int64_t)Hw->VolFixedDb[0] + (int64_t)Hw->VolFixedDb[1]) / 2LL);
        qcomaud_spk_eq_process_blob_s16_stereo_vol(
            &Hw->SpkEq,
            &eqSnap,
            (int16_t *)dst,
            (const int16_t *)(Hw->RingVa + ringOff),
            (size_t)(sz / 4U),
            liveVolFixedDb);
    }
    /* Clean CPU D-cache lines for this staging slot to PoC so non-coherent ADSP DMA sees fresh PCM */
    QcomCleanCacheRange(dst, sz);

    uint64_t bpa = Hw->StageDmaAddr + (uint64_t)stageOff;
    uint8_t db[44]; RtlZeroMemory(db, sizeof(db));
    uint32_t blo = (uint32_t)bpa, bhi = (uint32_t)(bpa >> 32);
    RtlCopyMemory(db + 0,  &blo, 4);
    RtlCopyMemory(db + 4,  &bhi, 4);
    RtlCopyMemory(db + 8,  &Hw->MemHandle, 4);
    RtlCopyMemory(db + 12, &sz, 4);

    uint8_t gp[68];
    uint32_t hdr0 = (6U << 4) | (68U << 8);
    uint32_t sp = CLIENT_GPR_PORT, dp = MIID_WR_SHMEM;
    uint32_t tok = Hw->SubmitToken++;
    uint32_t op = DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2;
    RtlCopyMemory(gp + 0,  &hdr0, 4);
    gp[4] = GPR_DOMAIN_ADSP; gp[5] = GPR_DOMAIN_APPS; gp[6] = 0; gp[7] = 0;
    RtlCopyMemory(gp + 8,  &sp, 4);
    RtlCopyMemory(gp + 12, &dp, 4);
    RtlCopyMemory(gp + 16, &tok, 4);
    RtlCopyMemory(gp + 20, &op, 4);
    RtlCopyMemory(gp + 24, db, 44);

    if (!GlinkSendData(&Hw->Glink, gp, 68U)) {
        return FALSE;
    }
    Hw->StageSlotIdx = (slot + 1U) % numSlots;
    if (!Silence) {
        Hw->NextSubmitOff = (ringOff + sz) % Hw->RingSize;
    }
    return TRUE;
}

static VOID QcomAudPumpTimerCb(_In_ PEX_TIMER Timer, _In_opt_ PVOID Context) {
    UNREFERENCED_PARAMETER(Timer);
    PKEVENT ev = (PKEVENT)Context;
    if (ev) {
        KeSetEvent(ev, IO_SOUND_INCREMENT, FALSE);
    }
}

static VOID QcomAudPumpThreadProc(PVOID Context) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)Context;
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY + 4);

    EXT_SET_PARAMETERS timerParams;
    ExInitializeSetTimerParameters(&timerParams);
    PVOID waitObjs[2];
    waitObjs[0] = &Hw->PumpTickEvent;
    waitObjs[1] = &Hw->PumpStopEvent;

    while (!InterlockedCompareExchange(&Hw->PumpTerminate, 0, 0)) {
        KeSetEvent(&Hw->PumpIdleEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(&Hw->PumpWakeEvent, Executive, KernelMode, FALSE, NULL);
        if (InterlockedCompareExchange(&Hw->PumpTerminate, 0, 0)) break;
        if (!InterlockedCompareExchange(&Hw->StreamActive, 0, 0)) continue;

        KeClearEvent(&Hw->PumpIdleEvent);

        uint32_t inFlight = 0U;
        uint32_t lastDoneSeen = GlinkGetWrDoneTotal(&Hw->Glink);
        Hw->PumpUnderruns = 0U;
        Hw->PumpMaxPollGapUs = 0U;

        LONGLONG startQpc = KeQueryPerformanceCounter(NULL).QuadPart;
        LONGLONG prevPollQpc = startQpc;
        {
            KIRQL irql;
            KeAcquireSpinLock(&Hw->PosLock, &irql);
            Hw->LastDoneQpc = startQpc;
            KeReleaseSpinLock(&Hw->PosLock, irql);
        }

        /* Prime ADSP staging pipeline with silence so zero RingVa bytes are pre-fetched ahead of PlayOffset,
         * startup ADSP container buffering drains silence instead of jumping PlayOffset, and amp unmute is pop-free. */
        while (inFlight < Hw->MaxInFlight && !InterlockedCompareExchange(&Hw->StreamStopReq, 0, 0)) {
            if (SubmitStageChunk(Hw, TRUE)) {
                inFlight++;
            } else {
                break;
            }
        }

        while (!InterlockedCompareExchange(&Hw->StreamStopReq, 0, 0) &&
               !InterlockedCompareExchange(&Hw->PumpTerminate, 0, 0)) {
            LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
            if (nowQpc > prevPollQpc && Hw->QpcFreq.QuadPart > 0) {
                ULONGLONG gapUs = ((ULONGLONG)(nowQpc - prevPollQpc) * 1000000ULL) / (ULONGLONG)Hw->QpcFreq.QuadPart;
                if (gapUs > (ULONGLONG)Hw->PumpMaxPollGapUs) {
                    Hw->PumpMaxPollGapUs = (gapUs > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (ULONG)gapUs;
                }
            }
            prevPollQpc = nowQpc;

            GlinkPollOnce(&Hw->Glink);
            uint32_t curDone = GlinkGetWrDoneTotal(&Hw->Glink);
            if (curDone != lastDoneSeen) {
                uint32_t delta = curDone - lastDoneSeen;
                lastDoneSeen = curDone;
                if (delta < inFlight) {
                    inFlight -= delta;
                } else {
                    if (inFlight > 0U) Hw->PumpUnderruns++;
                    inFlight = 0U;
                }
            }

            /* Top up ADSP staging pipeline from WaveRT RingVa; advance CompletedBytes (=RingReadBytes)
             * in lockstep with NextSubmitOff so AudioDG always gets the full period write window (10-12ms). */
            uint32_t submittedNow = 0U;
            while (inFlight < Hw->MaxInFlight && !InterlockedCompareExchange(&Hw->StreamStopReq, 0, 0)) {
                if (SubmitStageChunk(Hw, FALSE)) {
                    inFlight++;
                    submittedNow++;
                } else {
                    break;
                }
            }

            if (submittedNow > 0U) {
                LONGLONG prevBytes = 0;
                LONGLONG newBytes  = 0;
                {
                    KIRQL irql;
                    LONGLONG doneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
                    KeAcquireSpinLock(&Hw->PosLock, &irql);
                    prevBytes = Hw->CompletedBytes;
                    newBytes  = prevBytes + (LONGLONG)submittedNow * (LONGLONG)Hw->ChunkBytes;
                    Hw->CompletedBytes = newBytes;
                    Hw->LastDoneQpc    = doneQpc;
                    KeReleaseSpinLock(&Hw->PosLock, irql);
                }

                if (Hw->PeriodBytes > 0U &&
                    ((ULONGLONG)prevBytes / Hw->PeriodBytes) != ((ULONGLONG)newBytes / Hw->PeriodBytes)) {
                    SignalNotificationEvents(Hw);
                }
            }

            if (InterlockedCompareExchange(&Hw->StreamStopReq, 0, 0) ||
                InterlockedCompareExchange(&Hw->PumpTerminate, 0, 0)) {
                break;
            }

            if (Hw->PumpTimer) {
                int ipccActive = (Hw->IpccIrqObj != NULL &&
                                  InterlockedCompareExchange(&Hw->IpccIrqCount, 0, 0) > 0) ? 1 : 0;
                LONGLONG wait100ns = bm_compute_pump_wait_100ns(
                    Hw->ChunkBytes, QCOMAUD_1MS_BYTES, inFlight, Hw->MaxInFlight, ipccActive);
                KeClearEvent(&Hw->PumpTickEvent);
                (void)ExSetTimer(Hw->PumpTimer, -wait100ns, 0LL, &timerParams);
                (void)KeWaitForMultipleObjects(2U, waitObjs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
            } else {
                SleepMs(1U);
            }
        }

        if (Hw->PumpTimer) {
            (void)ExCancelTimer(Hw->PumpTimer, NULL);
        }
        QcomAudLogFmt("[PUMP] stop chunk=%u inflightMax=%u underruns=%u maxGapUs=%u ipccIrq=%ld\r\n",
                      Hw->ChunkBytes, Hw->MaxInFlight, Hw->PumpUnderruns, Hw->PumpMaxPollGapUs,
                      InterlockedCompareExchange(&Hw->IpccIrqCount, 0, 0));
        QcomAudLogFlush();
        KeSetEvent(&Hw->PumpIdleEvent, IO_NO_INCREMENT, FALSE);
    }

    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* ============================================================================
 * Ensure ADSP + GLink + SPF Ready (Idempotent / Lazy-capable)
 * ========================================================================== */
static BOOLEAN EnsureAdspReadyLocked(QCOM_AUD_HW *Hw) {
    if (Hw->AdspReady && Hw->GlinkOpen) return TRUE;

    if (!BootAdspFresh()) {
        QcomAudLogFmt("[HW] BootAdspFresh failed\r\n");
        QcomAudLogFlush();
        return FALSE;
    }
    if (!GlinkInitAndOpen(&Hw->Glink, &Hw->GlinkLock, &Hw->PmicRxEvent, &Hw->BattmgrWakeEvent)) {
        QcomAudLogFmt("[HW] GlinkInitAndOpen failed\r\n");
        GlinkClose(&Hw->Glink);
        QcomAudLogFlush();
        return FALSE;
    }
    Hw->GlinkOpen = TRUE;

    BOOLEAN spfUp = FALSE;
    for (int t = 0; t < 20; t++) {
        if (GprSendSync(&Hw->Glink, APM_MODULE_INSTANCE_ID, CLIENT_GPR_PORT, (uint32_t)(100 + t),
                        APM_CMD_GET_SPF_STATE, NULL, 0U, APM_CMD_RSP_GET_SPF_STATE) &&
            Hw->Glink.rsp_status == 1U) {
            spfUp = TRUE;
            break;
        }
        SleepMs(100U);
    }
    if (!spfUp) {
        QcomAudLogFmt("[HW] SPF not ready\r\n");
        GlinkClose(&Hw->Glink);
        Hw->GlinkOpen = FALSE;
        QcomAudLogFlush();
        return FALSE;
    }

    Hw->AdspReady = TRUE;
    InterlockedIncrement(&Hw->AdspGen);
    KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
    QcomAudLogFmt("[HW] ADSP + GLink + SPF READY (gen=%ld pmic=%d/%d ipcrtr=%d/%d)!\r\n",
                  InterlockedCompareExchange(&Hw->AdspGen, 0, 0),
                  Hw->Glink.pmic_opened_local ? 1 : 0,
                  Hw->Glink.pmic_opened_remote ? 1 : 0,
                  Hw->Glink.ipcrtr_opened_local ? 1 : 0,
                  Hw->Glink.ipcrtr_opened_remote ? 1 : 0);
    QcomAudLogFlush();
    return TRUE;
}

/* ============================================================================
 * Shared ADSP IPCRTR (QRTR + pd-mapper 0x40) & PMIC_RTR_ADSP_APPS Battmgr+MiPPS
 * ========================================================================== */
static int QrtrIoSend(void *ctx, const uint8_t *pkt, uint32_t len) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    return GlinkSendIpcrtrData(&Hw->Glink, pkt, len) ? 0 : -1;
}

/* ---- TFTP-over-QRTR (svc 4096) file server for ADSP sensor_pd / audio_pd ---- */
static int QaudTftpStartsWithCi(const char *s, const char *pfx) {
    while (*pfx) {
        char a = *s++, b = *pfx++;
        if (a >= 'A' && a <= 'Z') a = (char)(a + 32);
        if (b >= 'A' && b <= 'Z') b = (char)(b + 32);
        if (a != b) return 0;
    }
    return 1;
}

static int QaudTftpTryRead(const WCHAR *fullPath, uint8_t **outBuf, uint32_t *outLen) {
    UNICODE_STRING us;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK isb;
    HANDLE h = NULL;
    RtlInitUnicodeString(&us, fullPath);
    InitializeObjectAttributes(&oa, &us, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwCreateFile(&h, FILE_GENERIC_READ, &oa, &isb, NULL, FILE_ATTRIBUTE_NORMAL,
                                 FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
                                 FILE_SYNCHRONOUS_IO_NONALERT | FILE_NON_DIRECTORY_FILE, NULL, 0))) {
        return -1;
    }
    FILE_STANDARD_INFORMATION fsi;
    RtlZeroMemory(&fsi, sizeof(fsi));
    if (!NT_SUCCESS(ZwQueryInformationFile(h, &isb, &fsi, sizeof(fsi), FileStandardInformation)) ||
        fsi.EndOfFile.QuadPart < 0 || fsi.EndOfFile.QuadPart > (LONGLONG)QCOM_TFTP_MAX_FILE_SZ) {
        ZwClose(h);
        return -1;
    }
    uint32_t sz = (uint32_t)fsi.EndOfFile.QuadPart;
    uint8_t *buf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sz ? sz : 1U, QCOM_AUDIO_TAG);
    if (!buf) { ZwClose(h); return -1; }
    if (sz > 0U) {
        LARGE_INTEGER off; off.QuadPart = 0;
        if (!NT_SUCCESS(ZwReadFile(h, NULL, NULL, NULL, &isb, buf, sz, &off, NULL))) {
            ExFreePoolWithTag(buf, QCOM_AUDIO_TAG);
            ZwClose(h);
            return -1;
        }
        sz = (uint32_t)isb.Information;
    }
    ZwClose(h);
    *outBuf = buf;
    *outLen = sz;
    return 0;
}

static int QaudStrEqCi(const char *a, const char *b) {
    while (*a && *b) {
        char ca = *a++, cb = *b++;
        if (ca >= 'A' && ca <= 'Z') ca = (char)(ca + 32);
        if (cb >= 'A' && cb <= 'Z') cb = (char)(cb + 32);
        if (ca != cb) return 0;
    }
    return (*a == 0 && *b == 0);
}

static int QaudLookupVirtualFile(const char *reqPath, const char **outData, uint32_t *outLen) {
    if (!reqPath) return -1;
    while (*reqPath == '/' || *reqPath == '\\') reqPath++;
    static const char kSnsRegCfg[] =
        "version=14\n"
        "file=hw_platform=/sys/devices/soc0/hw_platform\n"
        "file=platform_subtype=/sys/devices/soc0/platform_subtype\n"
        "file=platform_subtype_id=/sys/devices/soc0/platform_subtype_id\n"
        "file=platform_version=/sys/devices/soc0/platform_version\n"
        "file=soc_id=/sys/devices/soc0/soc_id\n"
        "file=revision=/sys/devices/soc0/revision\n"
        "file=output=/mnt/vendor/persist/sensors/registry/registry\n"
        "property=persist.vendor.sensors.enable.property=/mnt/vendor/persist/sensors/registry/file1\n"
        "property=persist.vendor.sensors.enable.property1=/mnt/vendor/persist/sensors/registry/file2\n";
    static const struct { const char *path; const char *data; uint32_t len; } kVirt[] = {
        { "vendor/etc/sensors/sns_reg_config", kSnsRegCfg, (uint32_t)(sizeof(kSnsRegCfg) - 1U) },
        { "sys/devices/soc0/hw_platform",         "QRD\n",     4U },
        { "sys/devices/soc0/platform_subtype",    "Unknown\n", 8U },
        { "sys/devices/soc0/platform_subtype_id", "0\n",       2U },
        { "sys/devices/soc0/platform_version",    "65536\n",   6U },
        { "sys/devices/soc0/soc_id",              "519\n",     4U },
        { "sys/devices/soc0/revision",            "2.0\n",     4U },
    };
    for (uint32_t i = 0; i < (uint32_t)(sizeof(kVirt) / sizeof(kVirt[0])); i++) {
        if (QaudStrEqCi(reqPath, kVirt[i].path)) {
            if (outData) *outData = kVirt[i].data;
            if (outLen)  *outLen  = kVirt[i].len;
            return 0;
        }
    }
    return -1;
}

static void QaudBuildWpath(WCHAR *dst, size_t cap, const WCHAR *root, const WCHAR *sub, const char *rel) {
    size_t n = 0;
    for (size_t i = 0; root[i] && n + 2 < cap; i++) dst[n++] = root[i];
    if (sub && sub[0]) {
        for (size_t i = 0; sub[i] && n + 2 < cap; i++) dst[n++] = sub[i];
        if (rel && rel[0] && n + 2 < cap && dst[n - 1U] != L'\\') dst[n++] = L'\\';
    }
    size_t base_n = n;
    if (rel) {
        size_t i = 0;
        while (rel[i] && n + 2 < cap) {
            while (rel[i] == '/' || rel[i] == '\\') i++;
            if (!rel[i]) break;
            size_t start = i;
            while (rel[i] && rel[i] != '/' && rel[i] != '\\') i++;
            size_t slen = i - start;
            if (slen == 1U && rel[start] == '.') continue;
            if (slen == 2U && rel[start] == '.' && rel[start + 1U] == '.') {
                if (n > base_n) {
                    if (dst[n - 1U] == L'\\') n--;
                    while (n > base_n && dst[n - 1U] != L'\\') n--;
                }
                continue;
            }
            if (n > 0 && dst[n - 1U] != L'\\' && n + 2 < cap) dst[n++] = L'\\';
            for (size_t k = 0; k < slen && n + 2 < cap; k++) {
                dst[n++] = (WCHAR)(uint8_t)rel[start + k];
            }
        }
    }
    while (n > 7U && dst[n - 1U] == L'\\') n--;
    dst[n] = 0;
}

static const char *const g_QaudFsStrip[] = {
    "", "readonly/vendor/firmware/", "readonly/firmware/", "readonly/",
    "readwrite/", "mnt/vendor/persist/", "persist/", "vendor/etc/", "odm/etc/"
};
static const WCHAR *const g_QaudFsRoots[] = {
    L"\\??\\C:\\Windows\\System32\\drivers\\sheng_persist\\",
    L"\\??\\C:\\WinSheng\\firmware\\sheng_persist\\"
};
static const WCHAR *const g_QaudFsSubs[] = {
    L"", L"sensors", L"sensors\\config", L"sensors\\registry", L"sensors\\registry\\registry"
};

static int QaudTftpReadCb(void *ctx, const char *reqPath, uint8_t **outBuf, uint32_t *outLen) {
    UNREFERENCED_PARAMETER(ctx);
    if (!reqPath || !reqPath[0]) return -1;
    const char *vdata = NULL; uint32_t vlen = 0;
    if (QaudLookupVirtualFile(reqPath, &vdata, &vlen) == 0) {
        uint8_t *buf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, vlen ? vlen : 1U, QCOM_AUDIO_TAG);
        if (!buf) return -1;
        if (vlen > 0U) RtlCopyMemory(buf, vdata, vlen);
        *outBuf = buf;
        *outLen = vlen;
        return 0;
    }
    while (*reqPath == '/' || *reqPath == '\\') reqPath++;
    WCHAR wpath[320];
    for (uint32_t r = 0; r < (uint32_t)(sizeof(g_QaudFsRoots) / sizeof(g_QaudFsRoots[0])); r++) {
        for (uint32_t p = 0; p < (uint32_t)(sizeof(g_QaudFsStrip) / sizeof(g_QaudFsStrip[0])); p++) {
            const char *rel = reqPath;
            if (g_QaudFsStrip[p][0]) {
                if (!QaudTftpStartsWithCi(reqPath, g_QaudFsStrip[p])) continue;
                rel = reqPath + strlen(g_QaudFsStrip[p]);
                while (*rel == '/' || *rel == '\\') rel++;
            }
            if (!rel[0]) continue;
            for (uint32_t s = 0; s < (uint32_t)(sizeof(g_QaudFsSubs) / sizeof(g_QaudFsSubs[0])); s++) {
                QaudBuildWpath(wpath, 320U, g_QaudFsRoots[r], g_QaudFsSubs[s], rel);
                if (QaudTftpTryRead(wpath, outBuf, outLen) == 0) return 0;
            }
        }
    }
    return -1;
}

static void QaudTftpFreeCb(void *ctx, uint8_t *buf) {
    UNREFERENCED_PARAMETER(ctx);
    if (buf) ExFreePoolWithTag(buf, QCOM_AUDIO_TAG);
}

static void QaudTftpLogCb(void *ctx, const char *op, const char *path, uint32_t a, uint32_t b) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
#if QCOMAUD_VERBOSE_LOG
    if (!Hw || Hw->TftpLogs >= 24U) return;
    Hw->TftpLogs++;
    QcomAudLogFmt("[TFTP] %s '%s' (%u, %u)\r\n", op ? op : "", path ? path : "", a, b);
    QcomAudLogFlush();
#else
    UNREFERENCED_PARAMETER(Hw); UNREFERENCED_PARAMETER(op); UNREFERENCED_PARAMETER(path);
    UNREFERENCED_PARAMETER(a); UNREFERENCED_PARAMETER(b);
#endif
}

/* ---- Shared ADSP QSH ALS Client (SNS_CLIENT_SVC = 400) -> \\Callback\\WinShengAlsLux ---- */
static void QaudAlsSendPb(QCOM_AUD_HW *Hw, const uint8_t *pb, uint16_t pbLen) {
    uint8_t qmi[256];
    if (!Hw || !Hw->AlsSvcFound || pbLen == 0U || pbLen > 220U) return;
    Hw->AlsTxnId++;
    if (Hw->AlsTxnId == 0U) Hw->AlsTxnId = 1U;
    size_t qlen = qsh_qmi_encode_sns_req(qmi, sizeof(qmi), Hw->AlsTxnId, pb, pbLen);
    if (qlen > 0U) {
        (void)qaud_qrtr_send_data(&Hw->Qrtr, QRTR_CLIENT_PORT, Hw->AlsSvcNode, Hw->AlsSvcPort, qmi, (uint32_t)qlen);
    }
}

static void QaudQrtrOnNewSvc(void *ctx, uint32_t svc, uint32_t ins, uint32_t node, uint32_t port) {
    UNREFERENCED_PARAMETER(ins);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    if (!Hw || svc != QMI_SNS_CLIENT_SVC_ID || Hw->AlsSvcFound) return;
    Hw->AlsSvcFound = 1U;
    Hw->AlsSvcNode  = node;
    Hw->AlsSvcPort  = port;
    QcomAudLogFmt("[SNS] SNS_CLIENT_SVC(400) found at node=%u port=%u -> querying ambient_light + accel SUIDs\r\n", node, port);
    QcomAudLogFlush();
    uint8_t req[128];
    size_t rlen = qsh_pb_encode_suid_lookup(req, sizeof(req), "ambient_light");
    if (rlen > 0U) {
        QaudAlsSendPb(Hw, req, (uint16_t)rlen);
        Hw->AlsSuidSent = 1U;
    }
    rlen = qsh_pb_encode_suid_lookup(req, sizeof(req), "accel");
    if (rlen > 0U) {
        QaudAlsSendPb(Hw, req, (uint16_t)rlen);
        Hw->AccSuidSent = 1U;
    }
}

static void QaudQrtrOnData(void *ctx, uint32_t dstPort, uint32_t srcNode, uint32_t srcPort,
                           const uint8_t *data, uint32_t len) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    if (!Hw) return;
    if ((dstPort >= QCOM_TFTP_LISTEN_PORT0 && dstPort < QCOM_TFTP_PORT_MIN) ||
        (dstPort >= QCOM_TFTP_PORT_MIN && dstPort <= QCOM_TFTP_PORT_MAX)) {
        qcom_tftp_on_packet(&Hw->Tftp, dstPort, srcNode, srcPort, data, len);
        return;
    }
    if (dstPort == QRTR_CLIENT_PORT) {
        uint64_t cid = 0;
        const uint8_t *pb = NULL;
        size_t pbLen = 0;
        if (qsh_qmi_extract_ind_pb(data, len, &cid, &pb, &pbLen) != 0) return;
        QSH_EVENT_PARSED ev;
        if (qsh_pb_parse_client_event(pb, pbLen, &ev) != 0) return;
        if (ev.has_suid_resp && !Hw->AlsSuidValid && strcmp(ev.suid_data_type, "ambient_light") == 0 &&
            (ev.found_suid.low || ev.found_suid.high)) {
            Hw->AlsSuid = ev.found_suid;
            Hw->AlsSuidValid = 1U;
            if (InterlockedCompareExchange(&Hw->DisplayOff, 0, 0) == 0 &&
                InterlockedCompareExchange(&Hw->LowPowerEpoch, 0, 0) == 0 &&
                InterlockedCompareExchange(&Hw->AlsHostDisabled, 0, 0) == 0) {
                QcomAudLogFmt("[ALS] ambient_light SUID=0x%016llx_%016llx -> enabling ON_CHANGE\r\n",
                              (unsigned long long)Hw->AlsSuid.high, (unsigned long long)Hw->AlsSuid.low);
                QcomAudLogFlush();
                uint8_t cfg[96];
                size_t clen = qsh_pb_encode_on_change_enable(cfg, sizeof(cfg), Hw->AlsSuid);
                if (clen > 0U) {
                    QaudAlsSendPb(Hw, cfg, (uint16_t)clen);
                    Hw->AlsEnabled = 1U;
                }
            } else {
                QcomAudLogFmt("[ALS] ambient_light SUID=0x%016llx_%016llx (deferred: disabled/standby)\r\n",
                              (unsigned long long)Hw->AlsSuid.high, (unsigned long long)Hw->AlsSuid.low);
                QcomAudLogFlush();
            }
        }
        if (ev.has_suid_resp && !Hw->AccSuidValid && strcmp(ev.suid_data_type, "accel") == 0 &&
            (ev.found_suid.low || ev.found_suid.high)) {
            Hw->AccSuid = ev.found_suid;
            Hw->AccSuidValid = 1U;
            QcomAudLogFmt("[ACCEL] accel SUID=0x%016llx_%016llx -> enabling STD_SENSOR_CFG 10 Hz\r\n",
                          (unsigned long long)Hw->AccSuid.high, (unsigned long long)Hw->AccSuid.low);
            QcomAudLogFlush();
            uint8_t cfg[96];
            size_t clen = qsh_pb_encode_std_sensor_cfg(cfg, sizeof(cfg), Hw->AccSuid, 10.0f);
            if (clen > 0U) {
                QaudAlsSendPb(Hw, cfg, (uint16_t)clen);
                Hw->AccEnabled = 1U;
            }
        }
        if (ev.has_sensor_data) {
            if (Hw->AccSuidValid && qsh_suid_eq(ev.src_suid, Hw->AccSuid) && ev.data_count >= 3U) {
                int16_t mg[3];
                qsh_accel_ms2_to_win_mg(ev.data[0], ev.data[1], ev.data[2], mg);
                uint64_t packed = qsh_accel_pack(mg);
                int dx = (int)mg[0] - (int)Hw->AccLastMg[0]; if (dx < 0) dx = -dx;
                int dy = (int)mg[1] - (int)Hw->AccLastMg[1]; if (dy < 0) dy = -dy;
                int dz = (int)mg[2] - (int)Hw->AccLastMg[2]; if (dz < 0) dz = -dz;
                BOOLEAN notify = (!Hw->AccHasLive) || (Hw->AccEvents < 5U) ||
                                 (dx >= 15 || dy >= 15 || dz >= 15) ||
                                 ((Hw->AccEvents % 10U) == 0U);
                Hw->AccEvents++;
                Hw->AccLastPacked = packed;
                Hw->AccLastMg[0] = mg[0]; Hw->AccLastMg[1] = mg[1]; Hw->AccLastMg[2] = mg[2];
                Hw->AccLastAcc = ev.accuracy;
                Hw->AccHasLive = TRUE;
#if QCOMAUD_VERBOSE_LOG
                if (Hw->AccEvents <= 5U) {
                    int rx = (int)(ev.data[0] * 1000.0f), ry = (int)(ev.data[1] * 1000.0f), rz = (int)(ev.data[2] * 1000.0f);
                    QcomAudLogFmt("[ACCEL] live raw_mms2=(%d,%d,%d) win_mg=(%d,%d,%d) acc=%u (ev=%u)\r\n",
                                  rx, ry, rz, (int)mg[0], (int)mg[1], (int)mg[2], ev.accuracy, Hw->AccEvents);
                    QcomAudLogFlush();
                }
#endif
                if (notify && Hw->AccPubCb) {
                    ExNotifyCallback(Hw->AccPubCb, (PVOID)(ULONG_PTR)packed, (PVOID)(ULONG_PTR)ev.accuracy);
                }
            } else if ((!Hw->AlsSuidValid || qsh_suid_eq(ev.src_suid, Hw->AlsSuid)) && ev.data_count >= 1U) {
                float lf = ev.data[0];
                if (lf < 0.0f) lf = 0.0f;
                if (lf > 100000.0f) lf = 100000.0f;
                uint32_t lux = (uint32_t)(lf + 0.5f);
                Hw->AlsEvents++;
                Hw->AlsLastLux = lux;
                Hw->AlsLastAcc = ev.accuracy;
                Hw->AlsHasLive = TRUE;
#if QCOMAUD_VERBOSE_LOG
                if (Hw->AlsEvents <= 5U) {
                    QcomAudLogFmt("[ALS] live lux=%u acc=%u (ev=%u)\r\n", lux, ev.accuracy, Hw->AlsEvents);
                    QcomAudLogFlush();
                }
#endif
                if (Hw->AlsPubCb) {
                    ExNotifyCallback(Hw->AlsPubCb, (PVOID)(ULONG_PTR)lux, (PVOID)(ULONG_PTR)ev.accuracy);
                }
            }
        }
    }
}

static VOID QcomAudAlsReqCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    UNREFERENCED_PARAMETER(Argument1);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)CallbackContext;
    if (Hw && Hw->AlsHasLive && Hw->AlsPubCb &&
        InterlockedCompareExchange(&Hw->AlsHostDisabled, 0, 0) == 0) {
        ExNotifyCallback(Hw->AlsPubCb, (PVOID)(ULONG_PTR)Hw->AlsLastLux, (PVOID)(ULONG_PTR)Hw->AlsLastAcc);
    }
}

static VOID QcomAudAlsCtlCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    UNREFERENCED_PARAMETER(Argument2);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)CallbackContext;
    if (!Hw) return;
    LONG disabled = (Argument1 == NULL) ? 1L : 0L;
    if (InterlockedExchange(&Hw->AlsHostDisabled, disabled) != disabled) {
        KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
    }
}

static VOID QcomAudAccReqCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    UNREFERENCED_PARAMETER(Argument1);
    UNREFERENCED_PARAMETER(Argument2);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)CallbackContext;
    if (Hw && Hw->AccHasLive && Hw->AccPubCb) {
        ExNotifyCallback(Hw->AccPubCb, (PVOID)(ULONG_PTR)Hw->AccLastPacked, (PVOID)(ULONG_PTR)Hw->AccLastAcc);
    }
}

static void QcomAudOnAltmodeInd(void *ctx, uint32_t packed) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    if (!Hw) return;
    ULONG seq = (ULONG)InterlockedIncrement(&Hw->DpAltSeq);
    InterlockedExchange(&Hw->DpAltLastPacked, (LONG)packed);
    InterlockedExchange(&Hw->DpAltHasState, 1L);
    if (Hw->DpAltPubCb) {
        ExNotifyCallback(Hw->DpAltPubCb, (PVOID)(ULONG_PTR)packed, (PVOID)(ULONG_PTR)seq);
    }
    LONG newConn  = qcomaud_dp_altmode_is_connected(packed) ? 1L : 0L;
    LONG prevConn = InterlockedExchange(&Hw->DpJackConnected, newConn);
    if (prevConn != newConn) {
        QcomAudLogFmt("[DP-AUD] Jack HPD state changed: %ld -> %ld (packed=0x%08x)\r\n",
                      prevConn, newConn, packed);
        QcomAudLogFlush();
        if (newConn == 0L) {
            InterlockedExchange(&Hw->DpTeardownPending, 1L);
            KeSetEvent(&Hw->DpPumpTickEvent, IO_NO_INCREMENT, FALSE);
        }
        LockMutex(&Hw->DpJackLock);
        if (Hw->DpJackCb) {
            Hw->DpJackCb(Hw->DpJackCtx, (newConn != 0L) ? TRUE : FALSE);
        }
        UnlockMutex(&Hw->DpJackLock);
    }
}

static VOID QcomAudDpAltReqCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    UNREFERENCED_PARAMETER(Argument1);
    UNREFERENCED_PARAMETER(Argument2);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)CallbackContext;
    if (Hw && InterlockedCompareExchange(&Hw->DpAltHasState, 0L, 0L) != 0L && Hw->DpAltPubCb) {
        ULONG packed = (ULONG)InterlockedCompareExchange(&Hw->DpAltLastPacked, 0L, 0L);
        ULONG seq    = (ULONG)InterlockedCompareExchange(&Hw->DpAltSeq, 0L, 0L);
        ExNotifyCallback(Hw->DpAltPubCb, (PVOID)(ULONG_PTR)packed, (PVOID)(ULONG_PTR)seq);
    }
}

/* ---- SMMU-mapped FastRPC sensorspd listener (compute-cb@3 SID 0x1003/0x1063) ---- */
extern void QcomCleanInvCacheRange(const void *addr, size_t len);

static void QaudFrpcCleanPoC(const void *addr, size_t len) {
    if (!addr || len == 0U) return;
#if defined(_MSC_VER) && !defined(__clang__)
    QcomCleanInvCacheRange(addr, len);
#else
    uintptr_t p   = (uintptr_t)addr & ~(uintptr_t)63U;
    uintptr_t end = (uintptr_t)addr + len;
    for (; p < end; p += 64U) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __dsb(_ARM64_BARRIER_SY);
#endif
}

static int QaudFsTryStat(const WCHAR *fullPath, int *outIsDir, uint64_t *outSize) {
    UNICODE_STRING u;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK isb;
    HANDLE fh = NULL;
    RtlInitUnicodeString(&u, fullPath);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwCreateFile(&fh, 0x00100080U, &oa, &isb, NULL, 0, 7U, 1U, 0x20U, NULL, 0))) {
        return -1;
    }
    FILE_STANDARD_INFORMATION fsi;
    RtlZeroMemory(&fsi, sizeof(fsi));
    NTSTATUS st = ZwQueryInformationFile(fh, &isb, &fsi, sizeof(fsi), FileStandardInformation);
    ZwClose(fh);
    if (!NT_SUCCESS(st)) return -1;
    if (outIsDir) *outIsDir = fsi.Directory ? 1 : 0;
    if (outSize)  *outSize  = fsi.Directory ? 0ULL : (uint64_t)fsi.EndOfFile.QuadPart;
    return 0;
}

static int QaudIsVirtualEmptyDir(const char *reqPath) {
    if (!reqPath) return 0;
    while (*reqPath == '/' || *reqPath == '\\') reqPath++;
    return QaudStrEqCi(reqPath, "odm/etc/sensors/config") ||
           QaudStrEqCi(reqPath, "vendor/etc/sensors/config") ||
           QaudStrEqCi(reqPath, "etc/sensors/config") ||
           QaudStrEqCi(reqPath, "sensors/config");
}

static int QaudFsStatCb(void *ctx, const char *reqPath, int *outIsDir, uint64_t *outSize) {
    UNREFERENCED_PARAMETER(ctx);
    if (!reqPath || !reqPath[0]) return -1;
    uint32_t vlen = 0;
    if (QaudLookupVirtualFile(reqPath, NULL, &vlen) == 0) {
        if (outIsDir) *outIsDir = 0;
        if (outSize)  *outSize  = (uint64_t)vlen;
        return 0;
    }
    if (QaudIsVirtualEmptyDir(reqPath)) {
        if (outIsDir) *outIsDir = 1;
        if (outSize)  *outSize  = 0ULL;
        return 0;
    }
    while (*reqPath == '/' || *reqPath == '\\') reqPath++;
    WCHAR wpath[320];
    for (uint32_t r = 0; r < (uint32_t)(sizeof(g_QaudFsRoots) / sizeof(g_QaudFsRoots[0])); r++) {
        for (uint32_t p = 0; p < (uint32_t)(sizeof(g_QaudFsStrip) / sizeof(g_QaudFsStrip[0])); p++) {
            const char *rel = reqPath;
            if (g_QaudFsStrip[p][0]) {
                if (!QaudTftpStartsWithCi(reqPath, g_QaudFsStrip[p])) continue;
                rel = reqPath + strlen(g_QaudFsStrip[p]);
                while (*rel == '/' || *rel == '\\') rel++;
            }
            for (uint32_t s = 0; s < (uint32_t)(sizeof(g_QaudFsSubs) / sizeof(g_QaudFsSubs[0])); s++) {
                if (!rel[0] && !g_QaudFsSubs[s][0]) continue;
                QaudBuildWpath(wpath, 320U, g_QaudFsRoots[r], g_QaudFsSubs[s], rel);
                if (QaudFsTryStat(wpath, outIsDir, outSize) == 0) return 0;
            }
        }
    }
    return -1;
}

typedef struct _QAUD_FILE_DIR_INFO {
    ULONG         NextEntryOffset;
    ULONG         FileIndex;
    LARGE_INTEGER CreationTime;
    LARGE_INTEGER LastAccessTime;
    LARGE_INTEGER LastWriteTime;
    LARGE_INTEGER ChangeTime;
    LARGE_INTEGER EndOfFile;
    LARGE_INTEGER AllocationSize;
    ULONG         FileAttributes;
    ULONG         FileNameLength;
    WCHAR         FileName[1];
} QAUD_FILE_DIR_INFO;

NTSYSAPI NTSTATUS NTAPI ZwQueryDirectoryFile(
    HANDLE FileHandle, HANDLE Event, PIO_APC_ROUTINE ApcRoutine, PVOID ApcContext,
    PIO_STATUS_BLOCK IoStatusBlock, PVOID FileInformation, ULONG Length,
    FILE_INFORMATION_CLASS FileInformationClass, BOOLEAN ReturnSingleEntry,
    PUNICODE_STRING FileName, BOOLEAN RestartScan);

static int QaudFsTryListDir(const WCHAR *fullPath, uint8_t **outNames, uint32_t *outLen) {
    UNICODE_STRING u;
    OBJECT_ATTRIBUTES oa;
    IO_STATUS_BLOCK isb;
    HANDLE fh = NULL;
    RtlInitUnicodeString(&u, fullPath);
    InitializeObjectAttributes(&oa, &u, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    if (!NT_SUCCESS(ZwCreateFile(&fh, 0x00100001U, &oa, &isb, NULL, 0, 7U, 1U, 0x21U, NULL, 0))) {
        return -1;
    }
    const uint32_t qsz = 4096U, cap = 32768U;
    uint8_t *qbuf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, qsz, QCOM_AUDIO_TAG);
    uint8_t *nbuf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, cap, QCOM_AUDIO_TAG);
    if (!qbuf || !nbuf) {
        if (qbuf) ExFreePoolWithTag(qbuf, QCOM_AUDIO_TAG);
        if (nbuf) ExFreePoolWithTag(nbuf, QCOM_AUDIO_TAG);
        ZwClose(fh);
        return -1;
    }
    uint32_t npos = 0;
    BOOLEAN restart = TRUE;
    for (unsigned iter = 0; iter < 64U; iter++) {
        NTSTATUS st = ZwQueryDirectoryFile(fh, NULL, NULL, NULL, &isb, qbuf, qsz,
                                           (FILE_INFORMATION_CLASS)1 /* FileDirectoryInformation */,
                                           FALSE, NULL, restart);
        restart = FALSE;
        if (!NT_SUCCESS(st) || isb.Information == 0U) break;
        uint32_t off = 0;
        for (;;) {
            QAUD_FILE_DIR_INFO *e = (QAUD_FILE_DIR_INFO *)(qbuf + off);
            uint32_t chars = e->FileNameLength / 2U;
            int isDot = (chars == 1U && e->FileName[0] == L'.') ||
                        (chars == 2U && e->FileName[0] == L'.' && e->FileName[1] == L'.');
            if (!isDot && chars > 0U && npos + chars + 1U <= cap) {
                for (uint32_t k = 0; k < chars; k++) {
                    WCHAR wc = e->FileName[k];
                    nbuf[npos++] = (wc < 128U) ? (uint8_t)wc : (uint8_t)'_';
                }
                nbuf[npos++] = 0;
            }
            if (e->NextEntryOffset == 0U || off + e->NextEntryOffset >= qsz) break;
            off += e->NextEntryOffset;
        }
    }
    ExFreePoolWithTag(qbuf, QCOM_AUDIO_TAG);
    ZwClose(fh);
    *outNames = nbuf;
    *outLen   = npos;
    return 0;
}

static int QaudFsListDirCb(void *ctx, const char *reqPath, uint8_t **outNames, uint32_t *outLen) {
    UNREFERENCED_PARAMETER(ctx);
    if (!reqPath || !reqPath[0]) return -1;
    if (QaudIsVirtualEmptyDir(reqPath)) {
        *outNames = NULL;
        *outLen   = 0U;
        return 0;
    }
    while (*reqPath == '/' || *reqPath == '\\') reqPath++;
    WCHAR wpath[320];
    for (uint32_t r = 0; r < (uint32_t)(sizeof(g_QaudFsRoots) / sizeof(g_QaudFsRoots[0])); r++) {
        for (uint32_t p = 0; p < (uint32_t)(sizeof(g_QaudFsStrip) / sizeof(g_QaudFsStrip[0])); p++) {
            const char *rel = reqPath;
            if (g_QaudFsStrip[p][0]) {
                if (!QaudTftpStartsWithCi(reqPath, g_QaudFsStrip[p])) continue;
                rel = reqPath + strlen(g_QaudFsStrip[p]);
                while (*rel == '/' || *rel == '\\') rel++;
            }
            for (uint32_t s = 0; s < (uint32_t)(sizeof(g_QaudFsSubs) / sizeof(g_QaudFsSubs[0])); s++) {
                if (!rel[0] && !g_QaudFsSubs[s][0]) continue;
                QaudBuildWpath(wpath, 320U, g_QaudFsRoots[r], g_QaudFsSubs[s], rel);
                if (QaudFsTryListDir(wpath, outNames, outLen) == 0) return 0;
            }
        }
    }
    return -1;
}

static void QaudFrpcLogCb(void *ctx, const char *op, const char *s, uint32_t a, uint32_t b) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    if (!Hw) return;
    BOOLEAN isMiss = (op && (strstr(op, "MISS") != NULL || strstr(op, "UNSUP") != NULL));
    if (!isMiss && Hw->FrpcLogs >= 48U) return;
    if (Hw->FrpcLogs >= 120U) return;
    Hw->FrpcLogs++;
    QcomAudLogFmt("[FASTRPC-LIS] %s '%s' (%u, 0x%x)\r\n", op ? op : "", s ? s : "", a, b);
    QcomAudLogFlush();
}

static void QaudFrpcCleanup(QCOM_AUD_HW *Hw) {
    if (!Hw) return;
    qcom_flis_shutdown(&Hw->FrpcLis);
    Hw->FrpcStage = 0U;
    Hw->FrpcTxPending = 0U;
    if (Hw->FrpcSmmu.active || Hw->FrpcSmmu.smmu) {
        AppsSmmuUnmapAudio(&Hw->FrpcSmmu);
    }
    if (Hw->FrpcHeapVa) {
        MmFreeContiguousMemorySpecifyCache(Hw->FrpcHeapVa, FRPC_HEAP_BYTES, MmNonCached);
        Hw->FrpcHeapVa = NULL;
        Hw->FrpcHeapPa = 0ULL;
    }
    if (Hw->FrpcDmaVa) {
        MmFreeContiguousMemorySpecifyCache(Hw->FrpcDmaVa, QCOM_FASTRPC_PAGE_SIZE, MmNonCached);
        Hw->FrpcDmaVa = NULL;
        Hw->FrpcDmaPa = 0ULL;
    }
}

static void QaudFrpcQueueStage(QCOM_AUD_HW *Hw, uint8_t stage) {
    if (!Hw || !Hw->FrpcDmaVa || !Hw->FrpcDmaPa) return;
    int rc = -1;
    if (stage == 1U) {
        rc = qcom_fastrpc_build_attach_pd(Hw->FrpcDmaVa, Hw->FrpcDmaPa, 1U, 100, QCOM_FASTRPC_PD_ROOT, &Hw->FrpcMsg);
    } else if (stage == 4U) {
        rc = qcom_fastrpc_build_attach_sns(Hw->FrpcDmaVa, Hw->FrpcDmaPa, 4U, 103, &Hw->FrpcMsg);
    } else if (stage == 6U) {
        rc = qcom_fastrpc_build_invoke0(Hw->FrpcDmaVa, Hw->FrpcDmaPa, 6U, 103, QCOM_FASTRPC_PD_SENSORS,
                                        3U, 3U /* adsp_listener_init2 */, &Hw->FrpcMsg);
    } else if (stage == 7U) {
        rc = qcom_fastrpc_build_remotectl_open(Hw->FrpcDmaVa, Hw->FrpcDmaPa, 7U, 103, QCOM_FASTRPC_PD_SENSORS,
                                               "adsp_default_listener", &Hw->FrpcOut0Off, &Hw->FrpcMsg);
    } else if (stage == 8U) {
        rc = qcom_fastrpc_build_invoke0(Hw->FrpcDmaVa, Hw->FrpcDmaPa, 8U, 103, QCOM_FASTRPC_PD_SENSORS,
                                        Hw->FrpcDefHandle, 0U /* adsp_default_listener_register */, &Hw->FrpcMsg);
    } else if (stage == 9U && Hw->FrpcHeapVa && Hw->FrpcHeapPa) {
        rc = qcom_flis_build_next2(&Hw->FrpcLis, Hw->FrpcHeapVa, Hw->FrpcHeapPa,
                                   103, QCOM_FASTRPC_PD_SENSORS, 0U, 0, 0U, &Hw->FrpcMsg);
        if (rc == 0) {
            QaudFrpcCleanPoC(Hw->FrpcHeapVa + FLIS_META_OFF, QCOM_FASTRPC_PAGE_SIZE);
            Hw->FrpcStage = stage;
            Hw->FrpcTxPending = 1U;
        }
        return;
    }
    if (rc == 0) {
        QaudFrpcCleanPoC(Hw->FrpcDmaVa, QCOM_FASTRPC_PAGE_SIZE);
        Hw->FrpcStage = stage;
        Hw->FrpcTxPending = 1U;
    }
}

static VOID ServiceFastrpc(QCOM_AUD_HW *Hw) {
    if (!Hw || !Hw->Glink.active) return;
    if (!Hw->Glink.frpc_opened_local || !Hw->Glink.frpc_opened_remote) return;

    /* Lazy-init SMMU compute-cb@3 (SID 0x1003/0x1063) + <4GB DMA pages BEFORE stage 1 */
    if (Hw->FrpcStage == 0U) {
        if (!Hw->FrpcDmaVa) {
            PHYSICAL_ADDRESS lo, hi, bd;
            lo.QuadPart = 0; hi.QuadPart = 0x00000000FFFFFFFFLL; bd.QuadPart = 0;
            PVOID dva = MmAllocateContiguousMemorySpecifyCache(QCOM_FASTRPC_PAGE_SIZE, lo, hi, bd, MmNonCached);
            PVOID hva = MmAllocateContiguousMemorySpecifyCache(FRPC_HEAP_BYTES, lo, hi, bd, MmNonCached);
            if (!dva || !hva) {
                if (dva) MmFreeContiguousMemorySpecifyCache(dva, QCOM_FASTRPC_PAGE_SIZE, MmNonCached);
                if (hva) MmFreeContiguousMemorySpecifyCache(hva, FRPC_HEAP_BYTES, MmNonCached);
                QcomAudLogFmt("[FASTRPC] <4GB DMA alloc failed -> sensorspd disabled\r\n");
                QcomAudLogFlush();
                Hw->FrpcStage = 10U;
                return;
            }
            Hw->FrpcDmaVa  = (uint8_t *)dva;
            Hw->FrpcDmaPa  = (uint64_t)MmGetPhysicalAddress(dva).QuadPart;
            Hw->FrpcHeapVa = (uint8_t *)hva;
            Hw->FrpcHeapPa = (uint64_t)MmGetPhysicalAddress(hva).QuadPart;
            RtlZeroMemory(dva, QCOM_FASTRPC_PAGE_SIZE);
            RtlZeroMemory(hva, FRPC_HEAP_BYTES);
            QaudFrpcCleanPoC(dva, QCOM_FASTRPC_PAGE_SIZE);
            QaudFrpcCleanPoC(hva, FRPC_HEAP_BYTES);
        }
        if (!Hw->FrpcSmmu.active) {
            if (!AppsSmmuMapFastrpc(&Hw->FrpcSmmu)) {
                QcomAudLogFmt("[FASTRPC] SMMU compute-cb@3 map failed -> refusing unmapped FastRPC!\r\n");
                QcomAudLogFlush();
                Hw->FrpcStage = 10U;
                return;
            }
        }
        QcomAudLogFmt("[FASTRPC] ready dma=0x%llx heap=0x%llx smmu_cb=%u -> stage 1\r\n",
                      (unsigned long long)Hw->FrpcDmaPa, (unsigned long long)Hw->FrpcHeapPa, Hw->FrpcSmmu.cbIdx);
        QcomAudLogFlush();
        QaudFrpcQueueStage(Hw, 1U);
    }

    /* Advance stage 2 -> 4 once SERVLOC answered >= 7 */
    if (Hw->FrpcStage == 2U && Hw->Qrtr.servloc_ans >= 7U && !Hw->FrpcTxPending) {
        QaudFrpcQueueStage(Hw, 4U);
    }

    /* Pump pending TX */
    if (Hw->FrpcTxPending) {
        if (GlinkSendFrpcData(&Hw->Glink, &Hw->FrpcMsg, (uint32_t)sizeof(Hw->FrpcMsg))) {
            Hw->FrpcTxPending = 0U;
        }
    }

    /* Drain RX responses (burst up to 128 back-to-back next2 syscalls so 1200 registry RPCs finish in ~1-2s!) */
    for (ULONG n = 0; n < 128U; n++) {
        uint8_t rx[FRPC_RX_PKT_MAX];
        int len = GlinkPopFrpcPacket(&Hw->Glink, rx, sizeof(rx));
        if (len <= 0 && n > 0U && Hw->FrpcStage == 9U) {
            for (ULONG w = 0; w < 20U; w++) {
                KeStallExecutionProcessor(150U);
                GlinkPollOnce(&Hw->Glink);
                len = GlinkPopFrpcPacket(&Hw->Glink, rx, sizeof(rx));
                if (len > 0) break;
            }
        }
        if (len <= 0) break;
        uint64_t rctx = 0;
        int32_t rv = -1;
        if (qcom_fastrpc_parse_rsp(rx, (uint32_t)len, &rctx, &rv) != 0) continue;

        uint8_t st = Hw->FrpcStage;
        if (st == 9U && Hw->FrpcHeapVa && Hw->FrpcHeapPa) {
            if (rv != 0) {
                QcomAudLogFmt("[FASTRPC] next2 err rv=0x%x\r\n", (unsigned)rv);
                QcomAudLogFlush();
                Hw->FrpcStage = 10U;
                continue;
            }
            QaudFrpcCleanPoC(Hw->FrpcHeapVa + FLIS_META_OFF, QCOM_FASTRPC_PAGE_SIZE);
            const uint32_t *out0 = (const uint32_t *)(Hw->FrpcHeapVa + FLIS_META_OFF + Hw->FrpcLis.out0_off);
            uint32_t lctx = out0[0], lhandle = out0[1], lsc = out0[2], lreq = out0[3];
            if (lreq > 0U && lreq <= FLIS_IN_CAP) {
                QaudFrpcCleanPoC(Hw->FrpcHeapVa + FLIS_IN_OFF, lreq);
            }
            uint32_t prevLen = 0U;
            int32_t prevRes = qcom_flis_dispatch(&Hw->FrpcLis, Hw->FrpcHeapVa, lhandle, lsc, lreq, &prevLen);
            if (Hw->FrpcLis.calls <= 6U || prevRes != 0) {
                QcomAudLogFmt("[FASTRPC] next2 #%u h=0x%x sc=0x%x req=%u res=0x%x olen=%u\r\n",
                              Hw->FrpcLis.calls, lhandle, lsc, lreq, (unsigned)prevRes, prevLen);
                QcomAudLogFlush();
            }
            if (prevLen > 0U) QaudFrpcCleanPoC(Hw->FrpcHeapVa + FLIS_PREV_OFF, prevLen);
            if (qcom_flis_build_next2(&Hw->FrpcLis, Hw->FrpcHeapVa, Hw->FrpcHeapPa,
                                      103, QCOM_FASTRPC_PD_SENSORS, lctx, prevRes, prevLen, &Hw->FrpcMsg) == 0) {
                QaudFrpcCleanPoC(Hw->FrpcHeapVa + FLIS_META_OFF, QCOM_FASTRPC_PAGE_SIZE);
                Hw->FrpcTxPending = 1U;
            }
            if (Hw->FrpcTxPending && GlinkSendFrpcData(&Hw->Glink, &Hw->FrpcMsg, (uint32_t)sizeof(Hw->FrpcMsg))) {
                Hw->FrpcTxPending = 0U;
            }
            continue;
        }

        uint32_t w0 = 0, w1 = 0;
        if (Hw->FrpcDmaVa && Hw->FrpcOut0Off + 8U <= QCOM_FASTRPC_PAGE_SIZE) {
            QaudFrpcCleanPoC(Hw->FrpcDmaVa, QCOM_FASTRPC_PAGE_SIZE);
            const uint32_t *out0 = (const uint32_t *)(Hw->FrpcDmaVa + Hw->FrpcOut0Off);
            w0 = out0[0]; w1 = out0[1];
        }
        QcomAudLogFmt("[FASTRPC] rsp stage=%u rv=0x%x o0=0x%x o1=0x%x\r\n", st, (unsigned)rv, w0, w1);
        QcomAudLogFlush();
        if (st == 1U) {
            Hw->FrpcStage = 2U;
        } else if (st == 4U && rv == 0) {
            QaudFrpcQueueStage(Hw, 6U);
        } else if (st == 6U && rv == 0) {
            QaudFrpcQueueStage(Hw, 7U);
        } else if (st == 7U && rv == 0 && w1 == 0U) {
            Hw->FrpcDefHandle = w0;
            QaudFrpcQueueStage(Hw, 8U);
        } else if (st == 8U && rv == 0) {
            qcom_flis_init(&Hw->FrpcLis, QaudTftpReadCb, QaudTftpFreeCb,
                           QaudFsStatCb, QaudFsListDirCb, QaudFrpcLogCb, Hw);
            QaudFrpcQueueStage(Hw, 9U);
        } else {
            Hw->FrpcStage = 10U;
        }
        if (Hw->FrpcTxPending && GlinkSendFrpcData(&Hw->Glink, &Hw->FrpcMsg, (uint32_t)sizeof(Hw->FrpcMsg))) {
            Hw->FrpcTxPending = 0U;
        }
    }
}

static VOID ServiceIpcrtr(QCOM_AUD_HW *Hw) {
    if (!Hw || !Hw->Glink.active || !Hw->Qrtr.send_fn) return;
    if (Hw->Glink.ipcrtr_opened_local && Hw->Glink.ipcrtr_opened_remote && Hw->Glink.ipcrtr_riid_cnt > 0U) {
        if (!Hw->Qrtr.hello_sent) {
            qaud_qrtr_start(&Hw->Qrtr);
            QcomAudLogFmt("[QRTR] IPCRTR up (rcid=%u ri=%u li=%u), HELLO sent=%u\r\n",
                          Hw->Glink.ipcrtr_rcid, Hw->Glink.ipcrtr_riid_cnt,
                          Hw->Glink.ipcrtr_liid_cnt, Hw->Qrtr.hello_sent);
            QcomAudLogFlush();
        }
    }
    for (ULONG n = 0; n < 32U; n++) {
        int len = GlinkPopIpcrtrPacket(&Hw->Glink, Hw->QrtrScratch, sizeof(Hw->QrtrScratch));
        if (len <= 0) break;
        (void)qaud_qrtr_receive(&Hw->Qrtr, Hw->QrtrScratch, (uint32_t)len);
    }
}

/* ============================================================================
 * Strictly READ-ONLY PM8550B SPMI Observer Diagnostic Dump (ZERO SPMI WRITES)
 * Uses SM8550 SPMI Arbiter v7 observer mapping; never maps PA_SPMI_CHNLS (0x0C500000).
 * ========================================================================== */
static int SpmiObsFindApid(const volatile uint8_t *core, const volatile uint8_t *cnfg,
                           uint32_t apids, uint32_t ppid) {
    int found = -1;
    for (uint32_t i = 0; i < apids; i++) {
        uint32_t map = Rd32(core, SPMI_APID_MAP_OFF + 4U * i);
        if (!map || ((map >> 8) & 0xFFFU) != ppid) continue;
        uint32_t owner = Rd32(cnfg, 4U * i) & 7U;
        if (found < 0 || owner == 0U) {
            found = (int)i;
        }
    }
    return found;
}

static BOOLEAN SpmiObsRead8(volatile uint8_t *obs, SIZE_T obsSz, int apid, uint8_t reg, uint8_t *outVal) {
    if (!obs || !outVal || apid < 0) return FALSE;
    uint32_t off = (uint32_t)apid * SPMI_OBS_STRIDE;
    if ((SIZE_T)off + SPMI_OBS_STRIDE > obsSz) return FALSE;
    /* Observer block supports read opcodes only (EXT_READL = 1, bc = 0 -> 1 byte). */
    Wr32(obs, off + SPMI_OBS_CMD_OFF, (SPMI_OP_EXT_READL << 27) | ((uint32_t)reg << 4));
    for (uint32_t t = 0; t < 1000U; t++) {
        uint32_t st = Rd32(obs, off + SPMI_OBS_STATUS_OFF);
        if ((st & 1U) != 0U) {
            if ((st & 0xFEU) != 0U) return FALSE;
            *outVal = (uint8_t)(Rd32(obs, off + SPMI_OBS_RDATA0_OFF) & 0xFFU);
            return TRUE;
        }
        KeStallExecutionProcessor(5U);
    }
    return FALSE;
}

static VOID DumpSpmiPageRegs(volatile uint8_t *obs, SIZE_T obsSz,
                             const volatile uint8_t *core, const volatile uint8_t *cnfg,
                             uint32_t apids, const char *tag, uint32_t sid, uint8_t page,
                             const uint8_t first[4]) {
    int apid = SpmiObsFindApid(core, cnfg, apids, (sid << 8) | (uint32_t)page);
    if (apid < 0) return;

    uint8_t ptype = 0xEEU, psub = 0xEEU;
    (void)SpmiObsRead8(obs, obsSz, apid, 0x04U, &ptype);
    (void)SpmiObsRead8(obs, obsSz, apid, 0x05U, &psub);

    uint32_t w[4];
    for (uint32_t g = 0; g < 4U; g++) {
        uint32_t word = 0U;
        for (uint32_t i = 0; i < 4U; i++) {
            uint8_t v = 0xEEU;
            (void)SpmiObsRead8(obs, obsSz, apid, (uint8_t)(first[g] + i), &v);
            word |= ((uint32_t)v << (8U * i));
        }
        w[g] = word;
    }

    QcomAudLogFmt("[PMIC-OBS] (%s) s%x p%02x apid=%d t%02x/%02x r[%02x]=%08x r[%02x]=%08x r[%02x]=%08x r[%02x]=%08x\r\n",
                  tag, sid, (uint32_t)page, apid, (uint32_t)ptype, (uint32_t)psub,
                  (uint32_t)first[0], w[0], (uint32_t)first[1], w[1],
                  (uint32_t)first[2], w[2], (uint32_t)first[3], w[3]);
}

static VOID DumpPm8550bChargerSpmi(const char *tag) {
    /* PM8550B (sid=7) charger/Type-C/PDPHY/GPIO9 pages */
    static const uint8_t kPm8550bPages[8] = { 0x26U, 0x27U, 0x28U, 0x29U, 0x2bU, 0x2cU, 0x2dU, 0x90U };
    static const uint8_t kStdRegs[4]      = { 0x06U, 0x0aU, 0x40U, 0x44U };
    static const uint8_t kTypecCidRegs[4] = { 0x0eU, 0x48U, 0x80U, 0x84U };
    static const uint8_t kTypecIrqRegs[4] = { 0x10U, 0x14U, 0x18U, 0x1cU };
    static const uint8_t kTypecExtRegs[4] = { 0x4cU, 0x50U, 0x5eU, 0x62U };
    static const uint8_t kTypecLpdRegs[4] = { 0x68U, 0x6cU, 0x70U, 0x74U };
    static const uint8_t kSdamRegs[4]     = { 0x40U, 0x44U, 0x5cU, 0x60U };

    volatile uint8_t *core = MapIo(PA_SPMI_CORE, SZ_SPMI_CORE);
    volatile uint8_t *cnfg = MapIo(PA_SPMI_CNFG, SZ_SPMI_CNFG);
    volatile uint8_t *obs  = NULL;
    SIZE_T obsSz = 0U;

    if (!core || !cnfg) {
        QcomAudLogFmt("[PMIC-OBS] (%s) MapIo core/cnfg failed\r\n", tag);
        goto out;
    }

    uint32_t ver   = Rd32(core, 0x0000U);
    uint32_t apids = Rd32(core, SPMI_FEATURES_OFF) & 0x7FFU;
    if (ver < SPMI_ARB_V7_MIN || ver >= SPMI_ARB_V8_MIN || apids == 0U || apids > 1024U) {
        QcomAudLogFmt("[PMIC-OBS] (%s) unsupported arbiter ver=0x%08x apids=%u\r\n", tag, ver, apids);
        goto out;
    }

    obsSz = ((SIZE_T)SPMI_OBS_STRIDE * (SIZE_T)apids + 0xFFFU) & ~(SIZE_T)0xFFFU;
    obs = MapIo(PA_SPMI_OBSRVR, obsSz);
    if (!obs) {
        QcomAudLogFmt("[PMIC-OBS] (%s) MapIo obs failed sz=%u\r\n", tag, (uint32_t)obsSz);
        goto out;
    }

    /* Prefer PM8550B sid=7 directly; fallback to scanning for real charger peripheral type (NOT PMK8550 sid=0 clk 0x14/temp 0x07). */
    int chgSid = -1;
    {
        int apid7 = SpmiObsFindApid(core, cnfg, apids, (7U << 8) | 0x2bU);
        if (apid7 >= 0) {
            uint8_t pt7 = 0xEEU;
            if (SpmiObsRead8(obs, obsSz, apid7, 0x04U, &pt7) && pt7 != 0x14U && pt7 != 0x07U && pt7 != 0x00U && pt7 != 0xFFU) {
                chgSid = 7;
            }
        }
    }
    if (chgSid < 0) {
        for (uint32_t sid = 0; sid < 16U; sid++) {
            int apid29 = SpmiObsFindApid(core, cnfg, apids, (sid << 8) | 0x29U);
            int apid2b = SpmiObsFindApid(core, cnfg, apids, (sid << 8) | 0x2bU);
            if (apid29 < 0 || apid2b < 0) continue;
            uint8_t pt2b = 0xEEU;
            if (SpmiObsRead8(obs, obsSz, apid2b, 0x04U, &pt2b) &&
                (pt2b == 0x1bU || pt2b == 0x1cU || pt2b == 0x3bU || pt2b == 0x27U)) {
                chgSid = (int)sid;
                break;
            }
        }
    }
    if (chgSid < 0) {
        QcomAudLogFmt("[PMIC-OBS] (%s) PM8550B charger SID not found (apids=%u)\r\n", tag, apids);
        goto out;
    }

    for (uint32_t k = 0; k < 8U; k++) {
        DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, kPm8550bPages[k], kStdRegs);
    }
    /* Extra PM8550B SCHG_USB (0x2950/54/80/84) + SCHG_WLS (0x2a40/44/50/54) + Type-C CID/IRQ/LPD regs */
    static const uint8_t kUsbExtRegs[4]   = { 0x50U, 0x54U, 0x80U, 0x84U };
    static const uint8_t kWlsCtlRegs[4]   = { 0x40U, 0x44U, 0x50U, 0x54U };
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, 0x29U, kUsbExtRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, 0x2aU, kWlsCtlRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, 0x2bU, kTypecCidRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, 0x2bU, kTypecIrqRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, 0x2bU, kTypecExtRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, 0x2bU, kTypecLpdRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, 0x2dU, kTypecIrqRegs);

    /* PMIC2 GPIO2 (0x89 usb-switch), GPIO3 (0x8a wls-load-switch), PMIC3 GPIO5 (0x8c ext-gpio-boost) */
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, 2U, 0x89U, kStdRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, 2U, 0x8aU, kStdRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, 3U, 0x8cU, kStdRegs);

    /* SDAM 0x7e (ULOG properties 0x7e51..0x7e5c) + SDAM 0x7f (PmSdamBm_GetOS 0x7f5e) + eUSB2 repeater (0xfd) */
    static const uint8_t kSdamLogRegs[4]  = { 0x50U, 0x54U, 0x58U, 0x5cU };
    static const uint8_t kEusb2Regs[4]    = { 0x40U, 0x44U, 0x50U, 0x54U };
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, 0U, 0x7eU, kSdamLogRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, 0U, 0x7fU, kSdamRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, 1U, 0x7fU, kSdamRegs);
    DumpSpmiPageRegs(obs, obsSz, core, cnfg, apids, tag, (uint32_t)chgSid, 0xfdU, kEusb2Regs);

    /* Strictly READ-ONLY DWC3 mode observer (clock-gated on GCC_USB30_PRIM_MSTR_CBCR 0x39018) */
    volatile uint8_t *gccObs = MapIo(PA_GCC_BASE, SZ_GCC);
    if (gccObs) {
        uint32_t cbcr = Rd32(gccObs, 0x39018U);
        if ((cbcr & 1U) != 0U && (cbcr & (1U << 31)) == 0U) {
            volatile uint8_t *dwc3Obs = MapIo(0x0A600000ULL, 0x10000U);
            if (dwc3Obs) {
                uint32_t gctl = Rd32(dwc3Obs, 0xC110U);
                uint32_t gusb2 = Rd32(dwc3Obs, 0xC200U);
                uint32_t dctl = Rd32(dwc3Obs, 0xC704U);
                uint32_t usbcmd = Rd32(dwc3Obs, 0x0020U);
                uint32_t portsc1 = Rd32(dwc3Obs, 0x0420U);
                QcomAudLogFmt("[DWC3-OBS] (%s) cbcr=%08x gctl=%08x(prtcap=%u) gusb2=%08x dctl=%08x usbcmd=%08x portsc1=%08x\r\n",
                              tag, cbcr, gctl, (gctl >> 12) & 3U, gusb2, dctl, usbcmd, portsc1);
                UnmapIo(&dwc3Obs, 0x10000U);
            }
        } else {
            QcomAudLogFmt("[DWC3-OBS] (%s) clock-gated cbcr=%08x\r\n", tag, cbcr);
        }
        UnmapIo(&gccObs, SZ_GCC);
    }

out:
    UnmapIo(&obs, obsSz);
    UnmapIo(&cnfg, SZ_SPMI_CNFG);
    UnmapIo(&core, SZ_SPMI_CORE);
    QcomAudLogFlush();
}

/* Advance APPS-owned PMK8550 SDAM32 reg 0x5e (s0 0x7f5e) from 0x01 -> 0x11 while ADSP is in reset.
 * Maps ONLY the single 4 KiB EE=0 channel page for s0 p7f after verifying owner==0 and SDAM type 0x2e/0x01. */
static VOID PrepareSdamBootReasonForAdsp(VOID) {
    volatile uint8_t *core = MapIo(PA_SPMI_CORE, SZ_SPMI_CORE);
    volatile uint8_t *cnfg = MapIo(PA_SPMI_CNFG, SZ_SPMI_CNFG);
    volatile uint8_t *obs  = NULL;
    volatile uint8_t *chn  = NULL;
    SIZE_T obsSz = 0U;

    if (!core || !cnfg) goto out;

    uint32_t ver   = Rd32(core, 0x0000U);
    uint32_t apids = Rd32(core, SPMI_FEATURES_OFF) & 0x7FFU;
    if (ver < SPMI_ARB_V7_MIN || ver >= SPMI_ARB_V8_MIN || apids == 0U || apids > 1024U) goto out;

    obsSz = ((SIZE_T)SPMI_OBS_STRIDE * (SIZE_T)apids + 0xFFFU) & ~(SIZE_T)0xFFFU;
    obs = MapIo(PA_SPMI_OBSRVR, obsSz);
    if (!obs) goto out;

    int apid = SpmiObsFindApid(core, cnfg, apids, (0U << 8) | 0x7fU);
    if (apid < 0) {
        QcomAudLogFmt("[PMIC-FIX] s0 p7f APID not found\r\n");
        goto out;
    }
    uint32_t owner = Rd32(cnfg, 4U * (uint32_t)apid) & 7U;
    uint8_t ptype = 0U, psub = 0U, cur = 0U;
    if (!SpmiObsRead8(obs, obsSz, apid, 0x04U, &ptype) ||
        !SpmiObsRead8(obs, obsSz, apid, 0x05U, &psub) ||
        !SpmiObsRead8(obs, obsSz, apid, 0x5eU, &cur)) {
        QcomAudLogFmt("[PMIC-FIX] s0 p7f apid=%d observer read failed\r\n", apid);
        goto out;
    }
    if (owner != 0U || ptype != 0x2eU || psub != 0x01U) {
        QcomAudLogFmt("[PMIC-FIX] s0 p7f apid=%d skipped (owner=%u t=%02x/%02x val=0x%02x)\r\n",
                      apid, owner, (uint32_t)ptype, (uint32_t)psub, (uint32_t)cur);
        goto out;
    }
    if (cur != 0x01U && cur != 0x11U && cur != 0x21U) {
        QcomAudLogFmt("[PMIC-FIX] s0 p7f apid=%d 0x7f5e already 0x%02x (no write needed)\r\n",
                      apid, (uint32_t)cur);
        goto out;
    }

    chn = MapIo(PA_SPMI_CHNLS + (uint64_t)(uint32_t)apid * (uint64_t)SPMI_CHNL_STRIDE, SPMI_CHNL_STRIDE);
    if (!chn) {
        QcomAudLogFmt("[PMIC-FIX] s0 p7f apid=%d MapIo chnl failed\r\n", apid);
        goto out;
    }
    Wr32(chn, SPMI_CHNL_WDATA0_OFF, 0x31U);
    Wr32(chn, SPMI_OBS_CMD_OFF, (SPMI_OP_EXT_WRITEL << 27) | (0x5eU << 4));
    uint32_t st = 0U;
    BOOLEAN wrOk = FALSE;
    for (uint32_t t = 0; t < 1000U; t++) {
        st = Rd32(chn, SPMI_OBS_STATUS_OFF);
        if ((st & 1U) != 0U) {
            wrOk = ((st & 0xFEU) == 0U);
            break;
        }
        KeStallExecutionProcessor(5U);
    }
    UnmapIo(&chn, SPMI_CHNL_STRIDE);

    uint8_t after = 0xEEU;
    (void)SpmiObsRead8(obs, obsSz, apid, 0x5eU, &after);
    QcomAudLogFmt("[PMIC-FIX] s0 p7f apid=%d 0x7f5e: 0x%02x -> 0x%02x (wrOk=%u st=0x%x)\r\n",
                  apid, (uint32_t)cur, (uint32_t)after, wrOk ? 1U : 0U, st);

out:
    UnmapIo(&chn, SPMI_CHNL_STRIDE);
    UnmapIo(&obs, obsSz);
    UnmapIo(&cnfg, SZ_SPMI_CNFG);
    UnmapIo(&core, SZ_SPMI_CORE);
    QcomAudLogFlush();
}

/* Send a request on PMIC_LOGS_ADSP_APPS and wait for one reply into outBuf (<= outCap). */
static uint32_t UlogTransact(QCOM_AUD_HW *Hw, const uint8_t *req, uint32_t reqLen,
                             uint8_t *outBuf, uint32_t outCap) {
    if (!Hw || !Hw->Glink.active || !req || reqLen == 0U) return 0U;
    GLINK_CTX *g = &Hw->Glink;
    if (!g->ulog_opened_local || !g->ulog_opened_remote) return 0U;

    BOOLEAN sent = FALSE;
    for (ULONG retry = 0; retry < 3U && !sent; retry++) {
        GlinkLockAcquire(g);
        if (!g->active || !g->ulog_opened_local || !g->ulog_opened_remote) {
            GlinkLockRelease(g);
            return 0U;
        }
        g->ulog_rx_ready = FALSE;
        g->ulog_rx_len   = 0U;
        GlinkPollOnceLocked(g);
        uint32_t sel = 0xFFFFFFFFU, bestSz = 0xFFFFFFFFU;
        for (uint32_t i = 0; i < g->ulog_riid_cnt; i++) {
            if (!g->ulog_riid_used[i] && g->ulog_riid_sz[i] >= reqLen && g->ulog_riid_sz[i] < bestSz) {
                bestSz = g->ulog_riid_sz[i]; sel = i;
            }
        }
        if (sel != 0xFFFFFFFFU) {
            g->ulog_riid_used[sel] = TRUE;
            uint8_t hdr16[16];
            uint16_t cmd = GLINK_CMD_TX_DATA;
            uint32_t left = 0U;
            RtlCopyMemory(hdr16 + 0,  &cmd, 2);
            RtlCopyMemory(hdr16 + 2,  &g->ulog_lcid, 2);
            RtlCopyMemory(hdr16 + 4,  &g->ulog_riid_id[sel], 4);
            RtlCopyMemory(hdr16 + 8,  &reqLen, 4);
            RtlCopyMemory(hdr16 + 12, &left, 4);
            sent = GlinkTxWriteRaw(g, hdr16, 16U, req, reqLen);
            if (!sent) g->ulog_riid_used[sel] = FALSE;
            GlinkLockRelease(g);
            break;
        }
        GlinkSendMsg8(g, GLINK_CMD_RX_INTENT_REQ, g->ulog_lcid, reqLen);
        GlinkLockRelease(g);
        for (ULONG w = 0; w < 20U; w++) {
            GlinkPollOnce(g);
            ServiceIpcrtr(Hw);
            SleepMs(5U);
        }
    }
    if (!sent) return 0U;

    uint32_t rlen = 0U;
    for (ULONG w = 0; w < 80U; w++) {
        GlinkLockAcquire(g);
        GlinkPollOnceLocked(g);
        if (g->ulog_rx_ready) {
            rlen = g->ulog_rx_len;
            if (rlen > outCap) rlen = outCap;
            if (outBuf && rlen > 0U) RtlCopyMemory(outBuf, g->ulog_rx_buf, rlen);
            g->ulog_rx_ready = FALSE;
            GlinkLockRelease(g);
            break;
        }
        GlinkLockRelease(g);
        ServiceIpcrtr(Hw);
        SleepMs(10U);
    }
    return rlen;
}

static VOID SetAdspChargerUlogProps(QCOM_AUD_HW *Hw, uint64_t categories, uint32_t level) {
    uint8_t req[28];
    uint32_t owner = PMIC_GLINK_OWNER_BATTMGR;
    uint32_t type  = PMIC_GLINK_REQ_RESP;
    uint32_t op    = PMIC_ULOG_SET_PROP_REQ;
    uint32_t pad   = 0U;
    RtlCopyMemory(req + 0,  &owner, 4U);
    RtlCopyMemory(req + 4,  &type,  4U);
    RtlCopyMemory(req + 8,  &op,    4U);
    RtlCopyMemory(req + 12, &pad,   4U);
    RtlCopyMemory(req + 16, &categories, 8U);
    RtlCopyMemory(req + 24, &level, 4U);
    uint8_t rsp[32];
    uint32_t rlen = UlogTransact(Hw, req, (uint32_t)sizeof(req), rsp, (uint32_t)sizeof(rsp));
    QcomAudLogFmt("[ADSP-ULOG] set_props cats=0x%llx lvl=%u rlen=%u\r\n", categories, level, rlen);
    QcomAudLogFlush();
}

static uint32_t DumpAdspChargerUlogOp(QCOM_AUD_HW *Hw, const char *tag, uint32_t op, uint32_t maxLines) {
    if (!Hw || !Hw->Glink.active) return 0U;
    GLINK_CTX *g = &Hw->Glink;
    if (!g->ulog_opened_local || !g->ulog_opened_remote) {
        QcomAudLogFmt("[ADSP-ULOG] (%s) channel not open (loc=%d rem=%d ri=%u li=%u)\r\n",
                      tag, g->ulog_opened_local ? 1 : 0, g->ulog_opened_remote ? 1 : 0,
                      g->ulog_riid_cnt, g->ulog_liid_cnt);
        QcomAudLogFlush();
        return 0U;
    }

    uint8_t req[16];
    uint32_t owner = PMIC_GLINK_OWNER_BATTMGR;
    uint32_t type  = PMIC_GLINK_REQ_RESP;
    uint32_t sz    = PMIC_ULOG_MAX_SIZE;
    RtlCopyMemory(req + 0,  &owner, 4U);
    RtlCopyMemory(req + 4,  &type,  4U);
    RtlCopyMemory(req + 8,  &op,    4U);
    RtlCopyMemory(req + 12, &sz,    4U);

    uint8_t *copy = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, ULOG_RX_PKT_MAX + 1U, QCOM_AUDIO_TAG);
    if (!copy) return 0U;
    uint32_t rlen = UlogTransact(Hw, req, (uint32_t)sizeof(req), copy, ULOG_RX_PKT_MAX);

    uint32_t capturedLines = 0U;
    if (rlen <= 12U) {
        QcomAudLogFmt("[ADSP-ULOG] (%s op=0x%x) timeout/short rlen=%u\r\n", tag, op, rlen);
    } else {
        uint32_t rop = Le32(copy + 8);
        copy[rlen] = 0U;
        char *text = (char *)(copy + 12U);
        uint32_t tlen = rlen - 12U;
        uint32_t nonNul = 0U;
        for (uint32_t k = 0; k < tlen; k++) {
            if (text[k] != 0) nonNul++;
        }
        uint32_t linesLogged = 0U;
        QcomAudLogFmt("[ADSP-ULOG] === %s (op=0x%x bytes=%u nonnul=%u) ===\r\n", tag, rop, tlen, nonNul);
        uint32_t pos = 0U;
        while (pos < tlen && linesLogged < maxLines) {
            /* Skip leading/embedded NUL padding as well as CR/LF so sparse ULOG buffers still print */
            while (pos < tlen && (text[pos] == 0 || text[pos] == '\r' || text[pos] == '\n')) pos++;
            if (pos >= tlen) break;
            uint32_t start = pos;
            while (pos < tlen && text[pos] != 0 && text[pos] != '\r' && text[pos] != '\n') pos++;
            uint32_t ll = pos - start;
            if (ll > 0U) {
                char lineBuf[240];
                if (ll >= sizeof(lineBuf)) ll = sizeof(lineBuf) - 1U;
                RtlCopyMemory(lineBuf, text + start, ll);
                lineBuf[ll] = 0;
                QcomAudLogFmt("[ADSP-ULOG] %s\r\n", lineBuf);
                linesLogged++;
            }
        }
        capturedLines = linesLogged;
        if (linesLogged == 0U && nonNul == 0U) {
            QcomAudLogFmt("[ADSP-ULOG] (%s op=0x%x) buffer empty (all NUL)\r\n", tag, rop);
        }
    }
    ExFreePoolWithTag(copy, QCOM_AUDIO_TAG);
    QcomAudLogFlush();
    return capturedLines;
}

/* Drains INIT buffer plus up to 3 runtime ULOG chunks (8KB each) so boot-time
 * Type-C / UCSI detach lines are never truncated behind a full single 8KB read. */
static uint32_t DumpAdspChargerUlog(QCOM_AUD_HW *Hw, const char *tag) {
    uint32_t total = DumpAdspChargerUlogOp(Hw, tag, PMIC_ULOG_GET_INIT_REQ, 200U);
    for (uint32_t chunk = 0U; chunk < 3U; chunk++) {
        uint32_t n = DumpAdspChargerUlogOp(Hw, tag, PMIC_ULOG_GET_REQ, 200U);
        total += n;
        if (n < 20U) break;
    }
    return total;
}

static int BmIoSend(void *ctx, const uint8_t *buf, uint32_t len) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    return GlinkSendPmicData(&Hw->Glink, buf, len) ? 0 : -1;
}

static int BmIoRecv(void *ctx, uint8_t *buf, uint32_t cap, uint32_t timeoutMs) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    ServiceIpcrtr(Hw);
    int n = GlinkRecvPmicData(&Hw->Glink, buf, cap, timeoutMs, &Hw->BattmgrStopEvent);
    ServiceIpcrtr(Hw);
    return n;
}

static void BmIoSleepMs(void *ctx, uint32_t ms) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    if (!Hw) return;
    ServiceIpcrtr(Hw);
    if (ms == 0U) return;

    LONGLONG freq = (Hw->QpcFreq.QuadPart > 0) ? Hw->QpcFreq.QuadPart : 19200000LL;
    LONGLONG startQpc = KeQueryPerformanceCounter(NULL).QuadPart;
    LONGLONG deadlineQpc = startQpc + ((LONGLONG)ms * freq) / 1000LL;
    for (;;) {
        LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
        if (nowQpc >= deadlineQpc) break;
        LONGLONG remMs = ((deadlineQpc - nowQpc) * 1000LL) / freq;
        if (remMs <= 0) remMs = 1;
        if (remMs > 50) remMs = 50;
        LARGE_INTEGER to;
        to.QuadPart = -remMs * 10000LL;
        if (KeWaitForSingleObject(&Hw->BattmgrStopEvent, Executive, KernelMode, FALSE, &to) == STATUS_SUCCESS) {
            break;
        }
        ServiceIpcrtr(Hw);
    }
}

static uint64_t BmIoNowMs(void *ctx) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    LONGLONG qpc = KeQueryPerformanceCounter(NULL).QuadPart;
    LONGLONG freq = (Hw->QpcFreq.QuadPart > 0) ? Hw->QpcFreq.QuadPart : 19200000LL;
    return (qpc > 0) ? (((uint64_t)qpc * 1000ULL) / (uint64_t)freq) : 0ULL;
}

static void BmIoRandBytes(void *ctx, uint8_t *out, size_t len) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    size_t pos = 0U;
    while (pos < len) {
        uint8_t in[48];
        uint8_t dig[32];
        LONGLONG qpc = KeQueryPerformanceCounter(NULL).QuadPart;
        ULONGLONG it = KeQueryInterruptTime();
        uint64_t ctr = ++Hw->DrbgCounter;
        RtlCopyMemory(in + 0,  Hw->DrbgState, 32U);
        RtlCopyMemory(in + 32, &qpc, 8U);
        RtlCopyMemory(in + 40, &ctr, 8U);
        in[32] ^= (uint8_t)(it & 0xFFULL);
        in[33] ^= (uint8_t)((it >> 8) & 0xFFULL);
        bm_sha256(in, sizeof(in), dig);
        RtlCopyMemory(Hw->DrbgState, dig, 32U);

        uint8_t outBlk[32];
        in[0] ^= 0x5CU;
        bm_sha256(in, sizeof(in), outBlk);
        size_t take = len - pos;
        if (take > sizeof(outBlk)) take = sizeof(outBlk);
        RtlCopyMemory(out + pos, outBlk, take);
        pos += take;
    }
}

static int BmIoIsStopping(void *ctx) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    return (InterlockedCompareExchange(&Hw->BattmgrTerminate, 0, 0) != 0) ? 1 : 0;
}

/* Publish one little-endian sample from the PASSIVE_LEVEL
 * battmgr worker. A volatile key keeps refreshes out of the capped audio log. */
static void BmIoPenSample(uint32_t valid, const uint32_t raw[7]) {
    UNICODE_STRING path, value;
    OBJECT_ATTRIBUTES oa;
    HANDLE key;
    ULONGLONG stamp = KeQueryInterruptTime();
    UCHAR sample[40];
    RtlCopyMemory(sample, &stamp, 8);
    RtlCopyMemory(sample + 8, &valid, 4);
    RtlCopyMemory(sample + 12, raw, 28);
    RtlInitUnicodeString(&path, L"\\Registry\\Machine\\SYSTEM\\CurrentControlSet\\Services\\QcomAudio\\PenTelemetry");
    InitializeObjectAttributes(&oa, &path, OBJ_KERNEL_HANDLE | OBJ_CASE_INSENSITIVE, NULL, NULL);
    if (NT_SUCCESS(ZwCreateKey(&key, KEY_SET_VALUE, &oa, 0, NULL, REG_OPTION_VOLATILE, NULL))) {
        RtlInitUnicodeString(&value, L"SampleV1");
        (void)ZwSetValueKey(key, &value, 0, REG_BINARY, sample, sizeof(sample));
        ZwClose(key);
    }
}

static void BmIoLogLine(void *ctx, const char *line) {
    UNREFERENCED_PARAMETER(ctx);
    if (line) {
        QcomAudLogFmt("%s", line);
        QcomAudLogFlush();
    }
}

static VOID PublishBattSnapshot(QCOM_AUD_HW *Hw, const WINSHENG_BATTMGR_SNAPSHOT *Snap) {
    if (!Hw || !Snap) return;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->BattSnapLock, &irql);
    Hw->LastBattSnap = *Snap;
    Hw->HasBattSnap  = TRUE;
    KeReleaseSpinLock(&Hw->BattSnapLock, irql);

    if (Hw->BattmgrPubCb) {
        WINSHENG_BATTMGR_SNAPSHOT copy = *Snap;
        ExNotifyCallback(Hw->BattmgrPubCb, &copy, NULL);
    }
}

static VOID QcomAudBattmgrReqCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    UNREFERENCED_PARAMETER(Argument2);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)CallbackContext;
    if (!Hw) return;
    if ((ULONG_PTR)Argument1 == WINSHENG_BATTMGR_REQ_CHARGE_MODE) {
        ULONG_PTR mode = (ULONG_PTR)Argument2;
        if (!Hw->ExperimentalChargeBypass || mode > WINSHENG_CHARGE_MODE_BYPASS) return;
        InterlockedExchange(&Hw->BattChargeModeRequest, (LONG)mode + 1);
        KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
        return;
    }
    InterlockedExchange(&Hw->BattResyncReq, 1);
    KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
}

static VOID QcomAudKbdPluginCb(PVOID CallbackContext, PVOID Argument1, PVOID Argument2) {
    UNREFERENCED_PARAMETER(Argument2);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)CallbackContext;
    if (!Hw) return;
    LONG attached = ((ULONG_PTR)Argument1 != 0U) ? 1L : 0L;
    InterlockedExchange(&Hw->KbdAttached, attached);
    InterlockedIncrement(&Hw->KbdStateGen);
    KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
}

static VOID QcomAudHwDpTeardownIfIdle(QCOM_AUD_HW *Hw);

static NTSTATUS QcomAudDispPowerCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    UNREFERENCED_PARAMETER(SettingGuid);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)Context;
    if (!Hw || !Value || ValueLength < sizeof(ULONG)) return STATUS_SUCCESS;
    ULONG st = *(const ULONG *)Value;
    LONG off = (st == 0U) ? 1 : 0;
    if (InterlockedExchange(&Hw->DisplayOff, off) != off) {
        if (off != 0 && (Hw->DpGraphOpen || InterlockedCompareExchange(&Hw->DpPumpRunning, 0, 0) != 0)) {
            InterlockedExchange(&Hw->DpTeardownPending, 1L);
            KeSetEvent(&Hw->DpPumpTickEvent, IO_NO_INCREMENT, FALSE);
        }
        /* Always wake Battmgr thread on display state change to pause/resume QSH sensors promptly */
        KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS QcomAudLpePowerCb(LPCGUID SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    UNREFERENCED_PARAMETER(SettingGuid);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)Context;
    if (!Hw || !Value || ValueLength < sizeof(ULONG)) return STATUS_SUCCESS;
    LONG lpe = (*(const ULONG *)Value != 0U) ? 1 : 0;
    if (InterlockedExchange(&Hw->LowPowerEpoch, lpe) != lpe) {
        KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
    }
    return STATUS_SUCCESS;
}

static VOID QcomAudBattmgrThreadProc(PVOID Context) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)Context;
    KeSetPriorityThread(KeGetCurrentThread(), LOW_PRIORITY + 2);

    /* Wait 3s after PnP StartDevice so boot stays fast & QcomSensors settles cleanly */
    {
        LARGE_INTEGER initWait;
        initWait.QuadPart = -3000LL * 10000LL;
        if (KeWaitForSingleObject(&Hw->BattmgrStopEvent, Executive, KernelMode, FALSE, &initWait) == STATUS_SUCCESS) {
            PsTerminateSystemThread(STATUS_SUCCESS);
            return;
        }
    }

    BM_IO_OPS ops;
    ops.ctx         = Hw;
    ops.send_pkt    = BmIoSend;
    ops.recv_pkt    = BmIoRecv;
    ops.sleep_ms    = BmIoSleepMs;
    ops.now_ms      = BmIoNowMs;
    ops.rand_bytes  = BmIoRandBytes;
    ops.is_stopping = BmIoIsStopping;
    ops.log_line    = BmIoLogLine;
    ops.pen_sample  = BmIoPenSample;

    BM_CLIENT cli;
    bm_client_init(&cli, &ops);

    WINSHENG_BATTMGR_SNAPSHOT snap;
    RtlZeroMemory(&snap, sizeof(snap));
    LONG lastGen = -1;
    LONG qrtrGen = -1;
    LONG lastKbdGen = -1;
    ULONG bootRetries = 0U;
    ULONG pmicWaitTicks = 0U;
    ULONG pollTicks = 0U;
    ULONG ulogDumps = 0U;
    BOOLEAN initUlogDone = FALSE;
    BOOLEAN kbdUlogDumped = FALSE;
    BOOLEAN ovpRecoverTried = FALSE;
    ULONG initUlogAttempts = 0U;
    ULONG initUlogLastTick = 0U;
    ULONG pmicObsDumps = 0U;
    uint64_t reactorStartMs = 0ULL;
    BOOLEAN periodic25Done = FALSE;
    BOOLEAN periodic55Done = FALSE;
    BOOLEAN ucsiReadyDumped = FALSE;
    uint32_t prevPct = 0xFFFFFFFFU, prevUsb = 0xFFFFFFFFU, prevSt = 0xFFFFFFFFU;
    uint32_t prevPdVer = 0xFFFFFFFFU, prevFast = 0xFFFFFFFFU, prevPmax = 0xFFFFFFFFU;
    uint32_t prevUcsiIndCount = 0U, prevAttachGen = 0U;

    while (!InterlockedCompareExchange(&Hw->BattmgrTerminate, 0, 0)) {
        /* 1. Ensure ADSP + GLink are up (serialised with audio via CtrlLock) */
        if (!Hw->AdspReady || !Hw->GlinkOpen) {
            LockMutex(&Hw->CtrlLock);
            BOOLEAN ok = EnsureAdspReadyLocked(Hw);
            UnlockMutex(&Hw->CtrlLock);
            if (!ok) {
                bootRetries++;
                LARGE_INTEGER retryWait;
                retryWait.QuadPart = -(LONGLONG)((bootRetries < 5U) ? 3000LL : 10000LL) * 10000LL;
                (void)KeWaitForSingleObject(&Hw->BattmgrStopEvent, Executive, KernelMode, FALSE, &retryWait);
                continue;
            }
            bootRetries = 0U;
        }

        /* 1b. Service IPCRTR QRTR + pd-mapper (0x40) immediately on each ADSP generation
         *     so root_pd / audio_pd / charger_pd / sensor_pd get SERVLOC replies right away */
        LONG curGen = InterlockedCompareExchange(&Hw->AdspGen, 0, 0);
        if (curGen != qrtrGen) {
            qrtrGen = curGen;
            pmicWaitTicks = 0U;
            qcom_tftp_shutdown(&Hw->Tftp);
            Hw->TftpLogs = 0U;
            QaudFrpcCleanup(Hw);
            Hw->FrpcLogs = 0U;
            Hw->AlsSvcFound = 0U; Hw->AlsSuidSent = 0U; Hw->AlsSuidValid = 0U; Hw->AlsEnabled = 0U;
            qaud_qrtr_init(&Hw->Qrtr, QrtrIoSend, BmIoLogLine, Hw);
            Hw->Qrtr.data_fn    = QaudQrtrOnData;
            Hw->Qrtr.new_svc_fn = QaudQrtrOnNewSvc;
            qcom_tftp_init(&Hw->Tftp, &Hw->Qrtr, QaudTftpReadCb, QaudTftpFreeCb, QaudTftpLogCb, Hw);
            (void)qaud_qrtr_add_local(&Hw->Qrtr, QCOM_TFTP_SVC_ID, 0x0001U, QCOM_TFTP_LISTEN_PORT0);
            (void)qaud_qrtr_add_local(&Hw->Qrtr, QCOM_TFTP_SVC_ID, 0x0101U, QCOM_TFTP_LISTEN_PORT1);
            (void)qaud_qrtr_add_local(&Hw->Qrtr, QCOM_TFTP_SVC_ID, 0x0201U, QCOM_TFTP_LISTEN_PORT2);
            (void)qaud_qrtr_add_local(&Hw->Qrtr, QCOM_TFTP_SVC_ID, 0x0301U, QCOM_TFTP_LISTEN_PORT3);
            (void)qaud_qrtr_add_local(&Hw->Qrtr, 0U, 0U, QRTR_CLIENT_PORT);
        }
        GlinkPollOnce(&Hw->Glink);
        ServiceIpcrtr(Hw);
        if (reactorStartMs != 0ULL && (BmIoNowMs(Hw) - reactorStartMs) >= 3500ULL) {
            ServiceFastrpc(Hw);
        }

        /* 2. Wait cleanly for ADSP charger_pd to announce PMIC_RTR_ADSP_APPS (passive-open);
         *    after 4s (80 x 50ms) try one safe active OPEN (still NEVER sending SIGNALS). */
        PollAdspSmp2pHandoverOnce();
        if (!Hw->Glink.pmic_opened_local || !Hw->Glink.pmic_opened_remote || Hw->Glink.pmic_riid_cnt == 0U) {
            pmicWaitTicks++;
            if (pmicWaitTicks == 80U && !Hw->Glink.pmic_open_sent) {
                GlinkLockAcquire(&Hw->Glink);
                if (Hw->Glink.active && !Hw->Glink.pmic_open_sent) {
                    if (GlinkSendOpenLocked(&Hw->Glink, Hw->Glink.pmic_lcid, "PMIC_RTR_ADSP_APPS")) {
                        Hw->Glink.pmic_open_sent = TRUE;
                    }
                }
                GlinkLockRelease(&Hw->Glink);
                QcomAudLogFmt("[GLINK] PMIC_RTR not opened by ADSP in 4s -> sent fallback OPEN (no SIGNALS, servloc=%u/%u)\r\n",
                              Hw->Qrtr.servloc_reqs, Hw->Qrtr.servloc_ans);
                QcomAudLogFlush();
            } else if ((pmicWaitTicks % 200U) == 0U) {
                QcomAudLogFmt("[GLINK] waiting PMIC_RTR: loc=%d rem=%d ri=%u li=%u | ipcrtr=%d/%d qrtr_rx=%u servloc=%u/%u\r\n",
                              Hw->Glink.pmic_opened_local ? 1 : 0, Hw->Glink.pmic_opened_remote ? 1 : 0,
                              Hw->Glink.pmic_riid_cnt, Hw->Glink.pmic_liid_cnt,
                              Hw->Glink.ipcrtr_opened_local ? 1 : 0, Hw->Glink.ipcrtr_opened_remote ? 1 : 0,
                              Hw->Qrtr.rx_packets, Hw->Qrtr.servloc_reqs, Hw->Qrtr.servloc_ans);
                QcomAudLogFlush();
            }
            LARGE_INTEGER w; w.QuadPart = -50LL * 10000LL;
            PVOID wObjs[3];
            wObjs[0] = &Hw->BattmgrStopEvent;
            wObjs[1] = &Hw->BattmgrWakeEvent;
            wObjs[2] = &Hw->PmicRxEvent;
            (void)KeWaitForMultipleObjects(3U, wObjs, WaitAny, Executive, KernelMode, FALSE, &w, NULL);
            continue;
        }

        /* 3. Handle fresh ADSP boot or recovery generation */
        if (curGen != lastGen) {
            lastGen = curGen;
            ulogDumps = 0U;
            initUlogDone = FALSE;
            kbdUlogDumped = FALSE;
            ovpRecoverTried = FALSE;
            initUlogAttempts = 0U;
            initUlogLastTick = 0U;
            pmicObsDumps = 0U;
            pollTicks = 0U;
            reactorStartMs = BmIoNowMs(Hw);
            InterlockedExchange(&Hw->BattChargeModeRequest, 0);
            periodic25Done = FALSE;
            periodic55Done = FALSE;
            ucsiReadyDumped = FALSE;
            prevPct = 0xFFFFFFFFU; prevUsb = 0xFFFFFFFFU; prevSt = 0xFFFFFFFFU;
            prevPdVer = 0xFFFFFFFFU; prevFast = 0xFFFFFFFFU; prevPmax = 0xFFFFFFFFU;
            prevUcsiIndCount = 0U; prevAttachGen = 0U;
            RtlZeroMemory(&snap, sizeof(snap));
            bm_client_init(&cli, &ops);
            bm_reactor_set_ucsi_delay(&cli, Hw->UcsiStartDelayMs);
            bm_reactor_set_fg_init_delay(&cli, Hw->FgInitDelayMs);
            if (Hw->ChargeLimitPct >= 60U && Hw->ChargeLimitPct <= 95U) {
                bm_reactor_set_charge_limit(&cli, Hw->ChargeLimitPct);
            }
            /* Enable Alt-Mode PAN 200ms post-reactor-start (BEFORE UCSI at 1500ms, matching Linux
             * pmic_glink_altmode.c) so cold-boot C2DP cables never miss ADSP PAN notification! */
            bm_reactor_enable_altmode_pan(&cli, 200U, QcomAudOnAltmodeInd, Hw);
            bm_reactor_start(&cli, reactorStartMs);
            /* Query NanosicKeyboard synchronously if already loaded; fallback to TLMM GPIO 56 (KBD_STATUS) */
            if (Hw->KbdReqCb) {
                ExNotifyCallback(Hw->KbdReqCb, NULL, NULL);
            }
            LONG cbKbd = InterlockedCompareExchange(&Hw->KbdAttached, 0, 0);
            uint32_t g56 = Hw->Tlmm ? (Rd32(Hw->Tlmm, 56U * 0x1000U + 4U) & 1U) : 0U;
            int kbdInit = (cbKbd >= 0) ? (cbKbd ? 1 : 0) : (g56 ? 1 : 0);
            lastKbdGen = InterlockedCompareExchange(&Hw->KbdStateGen, 0, 0);
            bm_reactor_set_keyboard_plugin(&cli, kbdInit);
            QcomAudLogFmt("[BATTMGR] gen=%ld reactor started (pmic_rcid=%u ri=%u ulog=%d/%d ucsiDelay=%u fgDelay=%u chgLim=%u kbd=%d cb=%ld g56=%u)\r\n",
                          curGen, Hw->Glink.pmic_rcid, Hw->Glink.pmic_riid_cnt,
                          Hw->Glink.ulog_opened_local ? 1 : 0, Hw->Glink.ulog_opened_remote ? 1 : 0,
                          Hw->UcsiStartDelayMs, Hw->FgInitDelayMs, Hw->ChargeLimitPct,
                          kbdInit, cbKbd, g56);
            QcomAudLogFlush();
        }

        /* 3b. Handle NanosicKeyboard attach/detach notifications -> XM_BATT_KEYBOARD_PLUGIN (0xe4) */
        {
            LONG curKbdGen = InterlockedCompareExchange(&Hw->KbdStateGen, 0, 0);
            if (curKbdGen != lastKbdGen) {
                lastKbdGen = curKbdGen;
                LONG cbKbd = InterlockedCompareExchange(&Hw->KbdAttached, 0, 0);
                if (cbKbd >= 0) {
                    bm_reactor_set_keyboard_plugin(&cli, cbKbd ? 1 : 0);
                }
            }
        }

        /* 4. Handle QcomPower resync ping (boot-order independent) */
        if (InterlockedExchange(&Hw->BattResyncReq, 0) != 0) {
            WINSHENG_BATTMGR_SNAPSHOT cached;
            BOOLEAN has = FALSE;
            KIRQL irql;
            KeAcquireSpinLock(&Hw->BattSnapLock, &irql);
            has = Hw->HasBattSnap;
            if (has) cached = Hw->LastBattSnap;
            KeReleaseSpinLock(&Hw->BattSnapLock, irql);
            if (has && Hw->BattmgrPubCb) {
                ExNotifyCallback(Hw->BattmgrPubCb, &cached, NULL);
            }
            bm_reactor_request_refresh(&cli, 0);
        }

        /* 5. Drain all immediately available PMIC GLink packets & advance non-blocking reactor */
        uint32_t waitMs = 5000U;
        for (ULONG burst = 0U; burst < 64U; burst++) {
            uint8_t tmp[PMIC_RX_PKT_MAX];
            uint64_t nowMs = BmIoNowMs(Hw);
            int rxCount = 0;
            int rxLen;
            while ((rxLen = GlinkRecvPmicData(&Hw->Glink, tmp, sizeof(tmp), 0U, &Hw->BattmgrStopEvent)) > 0) {
                bm_reactor_on_packet(&cli, tmp, (uint32_t)rxLen, nowMs);
                rxCount++;
            }

            if (cli.ucsi_ind_count != prevUcsiIndCount || cli.attach_gen != prevAttachGen) {
                prevUcsiIndCount = cli.ucsi_ind_count;
                prevAttachGen    = cli.attach_gen;
                if (Hw->UsbEventPubCb) {
                    ExNotifyCallback(Hw->UsbEventPubCb, (PVOID)(ULONG_PTR)1U, NULL);
                }
            }

            int dispOff = (InterlockedCompareExchange(&Hw->DisplayOff, 0, 0) != 0) ? 1 : 0;
            LONG request = InterlockedExchange(&Hw->BattChargeModeRequest, 0);
            ULONG required = WINSHENG_BM_VALID_SOC | WINSHENG_BM_VALID_TEMP | WINSHENG_BM_VALID_USB;
            BOOLEAN eligible = !dispOff && !InterlockedCompareExchange(&Hw->LowPowerEpoch, 0, 0) &&
                (snap.ValidMask & required) == required && snap.UsbOnline == 1U &&
                snap.Percent >= 25U && snap.TempC_x100 >= 0 && snap.TempC_x100 < 4200;
            if (!eligible || request == (LONG)WINSHENG_CHARGE_MODE_AUTO + 1) {
                bm_reactor_set_charge_bypass(&cli, 0);
            } else if (request == (LONG)WINSHENG_CHARGE_MODE_BYPASS + 1 &&
                       !cli.charge_bypass_needs_clear) {
                bm_reactor_set_charge_bypass(&cli, 1);
            }
            if (InterlockedCompareExchange(&Hw->DpTeardownPending, 0, 0) != 0) {
                QcomAudHwDpTeardownIfIdle(Hw);
            }
            int snapUpdated = 0;
            waitMs = bm_reactor_tick(&cli, &snap, nowMs, dispOff, &snapUpdated);

            if (snapUpdated) {
                PublishBattSnapshot(Hw, &snap);
                pollTicks++;
                BOOLEAN isFirst = (pollTicks == 1U);
                if (isFirst && snap.UsbOnline == 0U && pmicObsDumps < 4U) {
                    DumpPm8550bChargerSpmi("INIT_USB0");
                    pmicObsDumps++;
                }
                if (prevUsb == 1U && snap.UsbOnline == 0U) {
                    if (pmicObsDumps < 5U) {
                        DumpPm8550bChargerSpmi("USB_DROP");
                        pmicObsDumps++;
                    }
                    if (ulogDumps < 6U && DumpAdspChargerUlog(Hw, "USB_DROP") > 0U) {
                        ulogDumps++;
                    }
                }
                if (cli.ucsi_ready && !ucsiReadyDumped) {
                    ucsiReadyDumped = TRUE;
                    if (snap.UsbOnline == 0U && pmicObsDumps < 5U) {
                        DumpPm8550bChargerSpmi("POST-UCSI");
                        pmicObsDumps++;
                    }
                }
                BOOLEAN changed = (isFirst || snap.Percent != prevPct || snap.UsbOnline != prevUsb ||
                                   snap.BattStatus != prevSt || snap.PdVerified != prevPdVer ||
                                   snap.FastchgMode != prevFast || snap.PowerMaxW != prevPmax);
                if (changed || (pollTicks % 12U) == 0U) {
                    prevPct = snap.Percent; prevUsb = snap.UsbOnline; prevSt = snap.BattStatus;
                    prevPdVer = snap.PdVerified; prevFast = snap.FastchgMode; prevPmax = snap.PowerMaxW;
#if QCOMAUD_VERBOSE_LOG
                    BOOLEAN doBattLog = TRUE;
#else
                    BOOLEAN doBattLog = isFirst;
#endif
                    if (doBattLog) {
                        QcomAudLogFmt("[BATTMGR] %ssoc=%u%% fg1=%u/%u fg2=%u/%u mv=%u ma=%d T=%d.%02dC st=%u usb=%u rtype=%u pmax=%uW uv=%u ui=%u ulim=%u ut=%u/%u moist=%u/%u susp=%u hlth=%u soh=%u schg=%u inh=%u pdo2=%08x svid=%04x bq=%u/%u+%u auth=%u/%u pdv=%u fast=%u ucsi=%u/%u/%u\r\n",
                                      isFirst ? "INIT " : "",
                                      snap.Percent, snap.Fg1RmMah, snap.Fg1FccMah, snap.Fg2RmMah, snap.Fg2FccMah,
                                      snap.VoltageMv, snap.CurrentMa, snap.TempC_x100 / 100,
                                      (snap.TempC_x100 >= 0 ? snap.TempC_x100 : -snap.TempC_x100) % 100,
                                      snap.BattStatus, snap.UsbOnline, snap.RealType, snap.PowerMaxW,
                                      snap.UsbVoltageMv, snap.UsbCurrentMa, snap.UsbInputLimitMa,
                                      snap.UsbType, snap.UsbAdapType, cli.usb_moisture_en, cli.usb_moisture_sts,
                                      cli.input_suspend, snap.Health, snap.SohPercent, snap.SmartChgRaw,
                                      snap.ChargeInhibited, snap.Pdo2, snap.AdapterSvid,
                                      cli.bq_vbus_mv, cli.bq_ibus_ma, cli.bq_sibus_ma,
                                      snap.Authentic, snap.SlaveAuthentic, snap.PdVerified, snap.FastchgMode,
                                      (unsigned)cli.ucsi_connected, (unsigned)cli.ucsi_power_op_mode,
                                      (unsigned)cli.ucsi_partner_type);
                        QcomAudLogFlush();
                    }
                }

                /* If SC8581 latched WPCGATE before PMIC_RTR opened and VBUS is still 0V after 0xe4=1, pulse OVPGATE once */
                if (!ovpRecoverTried && cli.kbd_last_sent == 1 && snap.UsbOnline == 0U &&
                    snap.UsbVoltageMv < 2000U && nowMs >= reactorStartMs && (nowMs - reactorStartMs) >= 2500ULL) {
                    ovpRecoverTried = TRUE;
                    QcomAudLogFmt("[BATTMGR] usb=0 uv=%u after XM_BATT_KEYBOARD_PLUGIN(1) -> triggering 1-shot DAM_OVPGATE unlatch pulse\r\n",
                                  snap.UsbVoltageMv);
                    QcomAudLogFlush();
                    bm_reactor_request_ovp_recover(&cli, nowMs);
                }

                /* Drain ADSP ULOG right after XM_BATT_KEYBOARD_PLUGIN(1) is acknowledged to verify SC8581 manual mode */
                if (!kbdUlogDumped && cli.kbd_ack_count > 0U && ulogDumps < 10U &&
                    Hw->Glink.ulog_opened_local && Hw->Glink.ulog_opened_remote) {
                    if (DumpAdspChargerUlog(Hw, "POST_KBD") > 0U) {
                        kbdUlogDumped = TRUE;
                        ulogDumps++;
                    }
                }

                /* Capture initial ADSP charger_pd ULOG once PMIC_LOGS_ADSP_APPS opens */
                if (!initUlogDone && ulogDumps < 8U && initUlogAttempts < 12U) {
                    if (Hw->Glink.ulog_opened_local && Hw->Glink.ulog_opened_remote) {
                        if (initUlogLastTick == 0U || (pollTicks - initUlogLastTick) >= 2U) {
                            initUlogLastTick = pollTicks;
                            initUlogAttempts++;
                            if (DumpAdspChargerUlog(Hw, isFirst ? "INIT" : "INIT_RETRY") > 0U) {
                                initUlogDone = TRUE;
                                ulogDumps++;
                                if (snap.UsbOnline == 0U) {
                                    SetAdspChargerUlogProps(Hw, 0xFFFFFFFFFFFFFFFFULL, 5U);
                                }
                            }
                        }
                    } else if (pollTicks == 6U) {
                        QcomAudLogFmt("[ADSP-ULOG] (INIT) still waiting for PMIC_LOGS_ADSP_APPS (loc=%d rem=%d ri=%u)\r\n",
                                      Hw->Glink.ulog_opened_local ? 1 : 0, Hw->Glink.ulog_opened_remote ? 1 : 0,
                                      Hw->Glink.ulog_riid_cnt);
                        QcomAudLogFlush();
                    }
                } else if (initUlogDone && snap.UsbOnline == 0U && ulogDumps < 8U) {
                    uint64_t elapsedMs = (nowMs >= reactorStartMs) ? (nowMs - reactorStartMs) : 0ULL;
                    if (!periodic25Done && elapsedMs >= 25000ULL) {
                        periodic25Done = TRUE;
                        DumpPm8550bChargerSpmi("PERIODIC_25");
                        if (DumpAdspChargerUlogOp(Hw, "PERIODIC_25", PMIC_ULOG_GET_REQ, 200U) > 0U) {
                            ulogDumps++;
                        }
                    } else if (!periodic55Done && elapsedMs >= 55000ULL) {
                        periodic55Done = TRUE;
                        DumpPm8550bChargerSpmi("PERIODIC_55");
                        if (DumpAdspChargerUlogOp(Hw, "PERIODIC_55", PMIC_ULOG_GET_REQ, 200U) > 0U) {
                            ulogDumps++;
                        }
                    }
                }
            }

            GlinkPollOnce(&Hw->Glink);
            ServiceIpcrtr(Hw);
            if (rxCount == 0 && waitMs > 0U) {
                break;
            }
            if (InterlockedCompareExchange(&Hw->BattmgrTerminate, 0, 0)) break;
        }

        if (InterlockedCompareExchange(&Hw->BattmgrTerminate, 0, 0)) break;

        /* 5b. Pause/resume QSH 10 Hz accel on screen-off/Modern Standby and ALS on
         *     screen-off/Modern Standby OR Windows auto-brightness disabled. */
        {
            LONG dispOffNowQsh = InterlockedCompareExchange(&Hw->DisplayOff, 0, 0);
            LONG lpeNowQsh     = InterlockedCompareExchange(&Hw->LowPowerEpoch, 0, 0);
            LONG alsHostOff    = InterlockedCompareExchange(&Hw->AlsHostDisabled, 0, 0);
            uint8_t wantAccPause = (dispOffNowQsh != 0 || lpeNowQsh != 0) ? 1U : 0U;
            uint8_t wantAlsPause = (wantAccPause || alsHostOff != 0) ? 1U : 0U;
            uint8_t cfg[96];

            if (wantAccPause && Hw->AccEnabled && Hw->AccSuidValid) {
                size_t clen = qsh_pb_encode_client_disable(cfg, sizeof(cfg), Hw->AccSuid);
                if (clen > 0U) QaudAlsSendPb(Hw, cfg, (uint16_t)clen);
                Hw->AccEnabled = 0U;
            } else if (!wantAccPause && !Hw->AccEnabled && Hw->AccSuidValid) {
                size_t clen = qsh_pb_encode_std_sensor_cfg(cfg, sizeof(cfg), Hw->AccSuid, 10.0f);
                if (clen > 0U) { QaudAlsSendPb(Hw, cfg, (uint16_t)clen); Hw->AccEnabled = 1U; }
            }

            if (wantAlsPause && Hw->AlsEnabled && Hw->AlsSuidValid) {
                size_t clen = qsh_pb_encode_client_disable(cfg, sizeof(cfg), Hw->AlsSuid);
                if (clen > 0U) QaudAlsSendPb(Hw, cfg, (uint16_t)clen);
                Hw->AlsEnabled = 0U;
                QcomAudLogFmt("[ALS] disabled (dispOff=%ld lpe=%ld hostOff=%ld)\r\n",
                              dispOffNowQsh, lpeNowQsh, alsHostOff);
                QcomAudLogFlush();
            } else if (!wantAlsPause && !Hw->AlsEnabled && Hw->AlsSuidValid) {
                size_t clen = qsh_pb_encode_on_change_enable(cfg, sizeof(cfg), Hw->AlsSuid);
                if (clen > 0U) {
                    QaudAlsSendPb(Hw, cfg, (uint16_t)clen);
                    Hw->AlsEnabled = 1U;
                    QcomAudLogFmt("[ALS] enabled (dispOff=%ld lpe=%ld hostOff=%ld)\r\n",
                                  dispOffNowQsh, lpeNowQsh, alsHostOff);
                    QcomAudLogFlush();
                }
            }
            Hw->QshPaused = wantAccPause;
        }

        /* 6. Cap SMEM GLink poll sleep using verified IPCC hardware IRQ if active,
         *    else adaptive fallback (500ms screen-on / 2000ms screen-off). */
        int hasInflight = (cli.bm_inflight || cli.ucsi_inflight_op || cli.pan_inflight) ? 1 : 0;
        int smBusy      = (cli.ucsi_step != UCSI_STEP_READY || cli.auth_state != AUTH_ST_IDLE) ? 1 : 0;
        int dispOffNow  = (InterlockedCompareExchange(&Hw->DisplayOff, 0, 0) != 0 ||
                           InterlockedCompareExchange(&Hw->LowPowerEpoch, 0, 0) != 0) ? 1 : 0;
        int ipccActive  = (Hw->IpccIrqObj != NULL &&
                           InterlockedCompareExchange(&Hw->IpccIrqCount, 0, 0) > 0) ? 1 : 0;
        uint32_t maxPollMs = bm_compute_idle_poll_cap_ms(hasInflight, smBusy, dispOffNow, ipccActive);
        if (waitMs > maxPollMs) waitMs = maxPollMs;
        if (waitMs < 1U) waitMs = 1U;

        LARGE_INTEGER waitTo;
        waitTo.QuadPart = -(LONGLONG)waitMs * 10000LL;
        PVOID waitObjs[3];
        waitObjs[0] = &Hw->BattmgrStopEvent;
        waitObjs[1] = &Hw->BattmgrWakeEvent;
        waitObjs[2] = &Hw->PmicRxEvent;
        (void)KeWaitForMultipleObjects(3U, waitObjs, WaitAny, Executive, KernelMode, FALSE, &waitTo, NULL);
    }

    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* ============================================================================
 * LPASS VA_MACRO + TX_MACRO Read-Only Whitelisted Capture Probe (Mode=1)
 * ========================================================================== */
static BOOLEAN ProbeWhitelistedReg32(const volatile uint8_t *base, uint32_t basePa, uint32_t off, uint32_t *outVal) {
    uint32_t pa = basePa + off;
    if (!base || !qcomaud_lpass_probe_read_allowed(pa, 4U)) {
        if (outVal) *outVal = 0xFFFFFFFFU;
        return FALSE;
    }
    *outVal = Rd32(base, off);
    return TRUE;
}

static VOID ProbeLpassVaTxMacrosLocked(QCOM_AUD_HW *Hw) {
    (void)Hw;
    volatile uint8_t *txMacro = MapIo(QCOMAUD_TX_MACRO_PA, QCOMAUD_TX_MACRO_SIZE);
    volatile uint8_t *vaMacro = MapIo(QCOMAUD_VA_MACRO_PA, QCOMAUD_VA_MACRO_SIZE);
    if (!txMacro || !vaMacro) {
        QcomAudLogFmt("[LPASS-PROBE] MapIo failed tx=%p va=%p\r\n", txMacro, vaMacro);
        UnmapIo(&vaMacro, QCOMAUD_VA_MACRO_SIZE);
        UnmapIo(&txMacro, QCOMAUD_TX_MACRO_SIZE);
        return;
    }

    uint32_t vaCoreId = 0U, vaDmicCtl[4] = { 0U, 0U, 0U, 0U };
    (void)ProbeWhitelistedReg32(vaMacro, QCOMAUD_VA_MACRO_PA, 0x0080U, &vaCoreId);
    for (uint32_t p = 0U; p < QCOMAUD_VA_DMIC_CTL_COUNT; p++) {
        uint32_t ctlOff = qcomaud_va_dmic_ctl_off(p * 2U);
        (void)ProbeWhitelistedReg32(vaMacro, QCOMAUD_VA_MACRO_PA, ctlOff, &vaDmicCtl[p]);
    }
    QcomAudLogFmt("[LPASS-PROBE] VA_MACRO(0x%08x) TOP_CSR CORE_ID(+0x80)=0x%08x DMIC0..3_CTL(+0x84..+0x90)=0x%08x 0x%08x 0x%08x 0x%08x\r\n",
                 QCOMAUD_VA_MACRO_PA, vaCoreId, vaDmicCtl[0], vaDmicCtl[1], vaDmicCtl[2], vaDmicCtl[3]);
    for (uint32_t off = 0x0080U; off <= 0x0098U; off += 4U) {
        uint32_t v = 0U;
        if (ProbeWhitelistedReg32(vaMacro, QCOMAUD_VA_MACRO_PA, off, &v)) {
            QcomAudLogFmt("[LPASS-PROBE] VA_MACRO TOP_CSR +0x%03x (pa=0x%08x) = 0x%08x\r\n",
                         off, QCOMAUD_VA_MACRO_PA + off, v);
        }
    }
    for (uint32_t off = 0x0100U; off <= 0x0120U; off += 4U) {
        uint32_t v = 0U;
        if (ProbeWhitelistedReg32(vaMacro, QCOMAUD_VA_MACRO_PA, off, &v)) {
            QcomAudLogFmt("[LPASS-PROBE] VA_MACRO INP_MUX +0x%03x (pa=0x%08x) = 0x%08x\r\n",
                         off, QCOMAUD_VA_MACRO_PA + off, v);
        }
    }
    for (uint32_t n = 0U; n < QCOMAUD_VA_MACRO_NUM_DEC; n++) {
        uint32_t decPa = qcomaud_dec_block_pa(1, n);
        uint32_t decOff = decPa - QCOMAUD_VA_MACRO_PA;
        uint32_t d0 = 0U, d1 = 0U, d2 = 0U, d3 = 0U;
        (void)ProbeWhitelistedReg32(vaMacro, QCOMAUD_VA_MACRO_PA, decOff + 0x00U, &d0);
        (void)ProbeWhitelistedReg32(vaMacro, QCOMAUD_VA_MACRO_PA, decOff + 0x04U, &d1);
        (void)ProbeWhitelistedReg32(vaMacro, QCOMAUD_VA_MACRO_PA, decOff + 0x08U, &d2);
        (void)ProbeWhitelistedReg32(vaMacro, QCOMAUD_VA_MACRO_PA, decOff + 0x0CU, &d3);
        QcomAudLogFmt("[LPASS-PROBE] VA_MACRO CDC_TX%u (+0x%03x pa=0x%08x): [0..3]=0x%08x 0x%08x 0x%08x 0x%08x\r\n",
                     n, decOff, decPa, d0, d1, d2, d3);
    }

    for (uint32_t off = 0x0080U; off <= 0x0098U; off += 4U) {
        uint32_t v = 0U;
        if (ProbeWhitelistedReg32(txMacro, QCOMAUD_TX_MACRO_PA, off, &v)) {
            QcomAudLogFmt("[LPASS-PROBE] TX_MACRO TOP_CSR +0x%03x (pa=0x%08x) = 0x%08x\r\n",
                         off, QCOMAUD_TX_MACRO_PA + off, v);
        }
    }
    for (uint32_t off = 0x0100U; off <= 0x0120U; off += 4U) {
        uint32_t v = 0U;
        if (ProbeWhitelistedReg32(txMacro, QCOMAUD_TX_MACRO_PA, off, &v)) {
            QcomAudLogFmt("[LPASS-PROBE] TX_MACRO INP_MUX +0x%03x (pa=0x%08x) = 0x%08x\r\n",
                         off, QCOMAUD_TX_MACRO_PA + off, v);
        }
    }
    for (uint32_t n = 0U; n < QCOMAUD_TX_MACRO_NUM_DEC; n++) {
        uint32_t decPa = qcomaud_dec_block_pa(0, n);
        uint32_t decOff = decPa - QCOMAUD_TX_MACRO_PA;
        uint32_t d0 = 0U, d1 = 0U, d2 = 0U, d3 = 0U;
        (void)ProbeWhitelistedReg32(txMacro, QCOMAUD_TX_MACRO_PA, decOff + 0x00U, &d0);
        (void)ProbeWhitelistedReg32(txMacro, QCOMAUD_TX_MACRO_PA, decOff + 0x04U, &d1);
        (void)ProbeWhitelistedReg32(txMacro, QCOMAUD_TX_MACRO_PA, decOff + 0x08U, &d2);
        (void)ProbeWhitelistedReg32(txMacro, QCOMAUD_TX_MACRO_PA, decOff + 0x0CU, &d3);
        QcomAudLogFmt("[LPASS-PROBE] TX_MACRO CDC_TX%u (+0x%03x pa=0x%08x): [0..3]=0x%08x 0x%08x 0x%08x 0x%08x\r\n",
                     n, decOff, decPa, d0, d1, d2, d3);
    }

    uint32_t dmicDivSel = 0U, dmicCtlWord = 0U;
    int divRc = qcomaud_dmic_clk_div_sel(9600000U, 2400000U, &dmicDivSel);
    int ctlRc = (divRc == 0) ? qcomaud_va_dmic_ctl_value(vaDmicCtl[0], dmicDivSel, 1, &dmicCtlWord) : -1;
    QcomAudLogFmt("[LPASS-PROBE] VA DMIC calc(mclk=9600000, dmic=2400000, pair=0): div_sel=%u factor=%u ctl_word=0x%08x (rc=%d/%d) | AR capture IDs: CODEC_DMA_SOURCE=0x%08x PCM_CNV=0x%08x RD_SHARED_MEM_EP=0x%08x ch_mask(2)=0x%x\r\n",
                 dmicDivSel, qcomaud_dmic_div_factor(dmicDivSel), dmicCtlWord, divRc, ctlRc,
                 QCOMAUD_AR_MODULE_ID_CODEC_DMA_SOURCE,
                 MODULE_ID_PCM_CNV,
                 QCOMAUD_AR_MODULE_ID_RD_SHARED_MEM_EP,
                 qcomaud_codec_dma_ch_mask(2U));

    UnmapIo(&vaMacro, QCOMAUD_VA_MACRO_SIZE);
    UnmapIo(&txMacro, QCOMAUD_TX_MACRO_SIZE);
    QcomAudLogFlush();
}

static VOID QcomAudCapPumpThreadProc(PVOID Context);
static VOID QcomAudDpPumpThreadProc(PVOID Context);

/* ============================================================================
 * Public Hardware Engine API
 * ========================================================================== */
static KDEFERRED_ROUTINE QcomAudIpccDpc;
static VOID QcomAudIpccDpc(PKDPC Dpc, PVOID DeferredContext, PVOID SystemArgument1, PVOID SystemArgument2) {
    UNREFERENCED_PARAMETER(Dpc);
    UNREFERENCED_PARAMETER(SystemArgument1);
    UNREFERENCED_PARAMETER(SystemArgument2);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)DeferredContext;
    if (!Hw) return;
    KeSetEvent(&Hw->PmicRxEvent, IO_NO_INCREMENT, FALSE);
    if (InterlockedCompareExchange(&Hw->CapStreamActive, 0, 0) != 0) {
        KeSetEvent(&Hw->CapPumpTickEvent, IO_SOUND_INCREMENT, FALSE);
    }
    if (InterlockedCompareExchange(&Hw->StreamActive, 0, 0) != 0) {
        KeSetEvent(&Hw->PumpTickEvent, IO_NO_INCREMENT, FALSE);
    }
    if (InterlockedCompareExchange(&Hw->DpPumpRunning, 0, 0) != 0) {
        KeSetEvent(&Hw->DpPumpTickEvent, IO_NO_INCREMENT, FALSE);
    }
}

static KSERVICE_ROUTINE QcomAudIpccIsr;
static BOOLEAN QcomAudIpccIsr(PKINTERRUPT Interrupt, PVOID ServiceContext) {
    UNREFERENCED_PARAMETER(Interrupt);
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ServiceContext;
    if (!Hw || !Hw->IpccIrqVa) return FALSE;

    BOOLEAN claimed = FALSE;
    BOOLEAN lpassHit = FALSE;
    for (ULONG n = 0U; n < 32U; n++) {
        uint32_t id = Rd32(Hw->IpccIrqVa, IPCC_RECV_ID_OFF);
        if (id == IPCC_RECV_NONE) break;
        Wr32(Hw->IpccIrqVa, IPCC_RECV_CLEAR_OFF, id);
        claimed = TRUE;
        if (id == IPCC_MAKE_ID(IPCC_CLIENT_LPASS, IPCC_SIGNAL_GLINK) ||
            id == IPCC_MAKE_ID(IPCC_CLIENT_LPASS, IPCC_SIGNAL_SMP2P)) {
            lpassHit = TRUE;
        }
    }
    if (lpassHit) {
        InterlockedIncrement(&Hw->IpccIrqCount);
        KeInsertQueueDpc(&Hw->IpccDpc, NULL, NULL);
    }
    return claimed;
}

NTSTATUS QcomAudHwAttachIpccIrq(QCOM_AUD_HW *Hw, PCM_PARTIAL_RESOURCE_DESCRIPTOR IrqDesc) {
    if (!Hw) return STATUS_INVALID_PARAMETER;
    if (Hw->IpccIrqObj) return STATUS_SUCCESS;
    if (!IrqDesc || IrqDesc->Type != CmResourceTypeInterrupt) {
        QcomAudLogFmt("[IPCC] no ACPI interrupt resource on AUD0 -> adaptive poll fallback\r\n");
        QcomAudLogFlush();
        return STATUS_SUCCESS;
    }

    Hw->IpccIrqVa = MapIo(PA_IPCC_BASE, SZ_IPCC);
    if (!Hw->IpccIrqVa) {
        QcomAudLogFmt("[IPCC] MapIo(0x%llx) failed -> adaptive poll fallback\r\n", PA_IPCC_BASE);
        QcomAudLogFlush();
        return STATUS_SUCCESS;
    }

    /* Drain any stale latched IPCC RX IDs before connecting & enabling LPASS GLink+SMP2P */
    for (ULONG n = 0U; n < 32U; n++) {
        uint32_t id = Rd32(Hw->IpccIrqVa, IPCC_RECV_ID_OFF);
        if (id == IPCC_RECV_NONE) break;
        Wr32(Hw->IpccIrqVa, IPCC_RECV_CLEAR_OFF, id);
    }

    KeInitializeDpc(&Hw->IpccDpc, QcomAudIpccDpc, Hw);
    KINTERRUPT_MODE mode = (IrqDesc->Flags & CM_RESOURCE_INTERRUPT_LATCHED) ? Latched : LevelSensitive;
    BOOLEAN share = (IrqDesc->ShareDisposition == CmResourceShareShared) ? TRUE : FALSE;
    NTSTATUS st = IoConnectInterrupt(
        &Hw->IpccIrqObj,
        QcomAudIpccIsr,
        Hw,
        NULL,
        IrqDesc->u.Interrupt.Vector,
        (KIRQL)IrqDesc->u.Interrupt.Level,
        (KIRQL)IrqDesc->u.Interrupt.Level,
        mode,
        share,
        IrqDesc->u.Interrupt.Affinity,
        FALSE);
    if (NT_SUCCESS(st) && Hw->IpccIrqObj) {
        Wr32(Hw->IpccIrqVa, IPCC_RECV_ENABLE_OFF, IPCC_MAKE_ID(IPCC_CLIENT_LPASS, IPCC_SIGNAL_GLINK));
        Wr32(Hw->IpccIrqVa, IPCC_RECV_ENABLE_OFF, IPCC_MAKE_ID(IPCC_CLIENT_LPASS, IPCC_SIGNAL_SMP2P));
        QcomAudLogFmt("[IPCC] LPASS GLink+SMP2P IRQ connected vec=0x%x lvl=%u mode=%u share=%u\r\n",
                      IrqDesc->u.Interrupt.Vector, (ULONG)IrqDesc->u.Interrupt.Level,
                      (ULONG)mode, (ULONG)share);
    } else {
        Hw->IpccIrqObj = NULL;
        UnmapIo(&Hw->IpccIrqVa, SZ_IPCC);
        QcomAudLogFmt("[IPCC] IoConnectInterrupt failed st=0x%08x -> adaptive poll fallback\r\n", st);
    }
    QcomAudLogFlush();
    return STATUS_SUCCESS;
}

NTSTATUS QcomAudHwCreate(QCOM_AUD_HW **OutHw) {
    if (!g_logLockInit) {
        KeInitializeSpinLock(&g_logLock);
        g_logLockInit = TRUE;
    }
    QcomAudLogFmt("=== QcomAudio.sys v2.4.2.0 starting (Power-Opt IPCC LPASS IRQ + Adaptive Pump + WinShengUsbEvent + FastPenHall500ms + PenTelemetry + Linux-1:1 CS35L43 + Full-Duplex Refcounted SMMU/LPASS_CORE + DP Alt-Mode PAN IPC + WCD9380 Mic + SMMU FastRPC + QSH ALS+Accel + SC8581 KBD 0xe4 + AudioReach + UCSI 6.5.4 + Battmgr v2 + MiPPS 120W) ===\r\n");
    QcomAudLogFlush();

    QCOM_AUD_HW *hw = (QCOM_AUD_HW *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(QCOM_AUD_HW), QCOM_AUDIO_TAG);
    if (!hw) return STATUS_INSUFFICIENT_RESOURCES;

    KeInitializeMutex(&hw->CtrlLock, 0U);
    KeInitializeMutex(&hw->I2cLock, 0U);
    KeInitializeMutex(&hw->GlinkLock, 0U);
    KeInitializeSpinLock(&hw->EventLock);
    KeInitializeSpinLock(&hw->PosLock);
    KeInitializeSpinLock(&hw->EqLock);
    KeInitializeSpinLock(&hw->BattSnapLock);
    KeInitializeEvent(&hw->PumpWakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&hw->PumpTickEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&hw->PumpStopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&hw->PumpIdleEvent, NotificationEvent, TRUE);
    KeInitializeEvent(&hw->PmicRxEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&hw->BattmgrWakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&hw->BattmgrStopEvent, NotificationEvent, FALSE);
    KeInitializeSpinLock(&hw->CapEventLock);
    KeInitializeSpinLock(&hw->CapPosLock);
    KeInitializeEvent(&hw->CapPumpWakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&hw->CapPumpTickEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&hw->CapPumpStopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&hw->CapPumpIdleEvent, NotificationEvent, TRUE);
    hw->CapVolFixedDb[0] = QCOMAUD_MIC_VOL_DEFAULT_DB_FIXED;
    hw->CapVolFixedDb[1] = QCOMAUD_MIC_VOL_DEFAULT_DB_FIXED;
    hw->CapMuted[0]      = FALSE;
    hw->CapMuted[1]      = FALSE;

    KeInitializeMutex(&hw->DpJackLock, 0U);
    KeInitializeSpinLock(&hw->DpEventLock);
    KeInitializeSpinLock(&hw->DpPosLock);
    KeInitializeEvent(&hw->DpPumpWakeEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&hw->DpPumpTickEvent, SynchronizationEvent, FALSE);
    KeInitializeEvent(&hw->DpPumpStopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&hw->DpPumpIdleEvent, NotificationEvent, TRUE);
    KeInitializeEvent(&hw->DpStreamQuiescedEvent, NotificationEvent, TRUE);
    hw->DpVolFixedDb[0]  = 0; /* 0.0 dB unity digital output */
    hw->DpVolFixedDb[1]  = 0;
    hw->DpMuted[0]       = 0;
    hw->DpMuted[1]       = 0;
    hw->DpJackConnected  = 0;
    hw->DpIdleHoldSec    = QcomAudReadRegDword(L"DpAudioIdleHoldSec", QCOMAUD_DP_IDLE_HOLD_INFINITE);
    if (!QcomAudLoadEqBlobFromReg(&hw->EqCfg)) {
        qcomaud_spk_eq_init_pixelos_default(&hw->EqCfg);
        ULONG regMode = QcomAudReadRegDword(L"SpeakerEqMode", hw->EqCfg.mode);
        hw->EqCfg.mode = (regMode != 0U) ? QCOMAUD_SPK_EQ_MODE_ACTIVE : QCOMAUD_SPK_EQ_MODE_BYPASS;
        hw->EqCfg.tweeter_trim_db = 0U;
    }
    hw->SpeakerEqMode     = hw->EqCfg.mode;
    hw->TweeterGainTrimDb = hw->EqCfg.tweeter_trim_db;
    qcomaud_spk_eq_reset(&hw->SpkEq);
    hw->DpPumpTimer = ExAllocateTimer(QcomAudPumpTimerCb, &hw->DpPumpTickEvent, EX_TIMER_HIGH_RESOLUTION);
    if (hw->DpPumpTimer) {
        hw->DpPumpHighResTimer = TRUE;
    } else {
        hw->DpPumpTimer = ExAllocateTimer(QcomAudPumpTimerCb, &hw->DpPumpTickEvent, 0U);
        hw->DpPumpHighResTimer = FALSE;
    }
    {
        LONGLONG q = KeQueryPerformanceCounter(NULL).QuadPart;
        ULONGLONG it = KeQueryInterruptTime();
        uint8_t seedIn[24];
        RtlCopyMemory(seedIn + 0,  &q, 8U);
        RtlCopyMemory(seedIn + 8,  &it, 8U);
        RtlCopyMemory(seedIn + 16, &hw, 8U);
        bm_sha256(seedIn, sizeof(seedIn), hw->DrbgState);
    }
    hw->PumpTimer = ExAllocateTimer(QcomAudPumpTimerCb, &hw->PumpTickEvent, EX_TIMER_HIGH_RESOLUTION);
    if (hw->PumpTimer) {
        hw->PumpHighResTimer = TRUE;
    } else {
        hw->PumpTimer = ExAllocateTimer(QcomAudPumpTimerCb, &hw->PumpTickEvent, 0U);
        hw->PumpHighResTimer = FALSE;
    }
    (void)KeQueryPerformanceCounter(&hw->QpcFreq);
    if (hw->QpcFreq.QuadPart <= 0) hw->QpcFreq.QuadPart = 19200000LL;
    QcomAudLogFmt("[HW] PumpTimer=%p hires=%d qpcFreq=%lld\r\n",
                 hw->PumpTimer, hw->PumpHighResTimer ? 1 : 0, hw->QpcFreq.QuadPart);

    hw->VolFixedDb[0] = QCOMAUD_VOL_DEFAULT_DB_FIXED;
    hw->VolFixedDb[1] = QCOMAUD_VOL_DEFAULT_DB_FIXED;
    hw->Muted[0]      = FALSE;
    hw->Muted[1]      = FALSE;
    hw->CaptureProbeMode = QcomAudReadRegDword(L"CaptureProbeMode", 0U);
    hw->InspectSpkProtFw = QcomAudReadRegDword(L"InspectSpkProtFw", 0U);
    hw->UcsiStartDelayMs = QcomAudReadRegDword(L"UcsiStartDelayMs", 1500U);
    hw->FgInitDelayMs    = QcomAudReadRegDword(L"FgInitDelayMs", 2500U);
    hw->ChargeLimitPct   = QcomAudReadRegDword(L"ChargeLimitPct", 0U);
    /* Control Center opts in per request. Keep an explicit device-wide opt-out. */
    hw->ExperimentalChargeBypass = QcomAudReadRegDword(L"ExperimentalChargeBypass", 1U) == 1U;
    QcomAudLogFmt("[HW] Params: CaptureProbeMode=%u InspectSpkProtFw=%u UcsiStartDelayMs=%u FgInitDelayMs=%u ChargeLimitPct=%u\r\n",
                 hw->CaptureProbeMode, hw->InspectSpkProtFw,
                 hw->UcsiStartDelayMs, hw->FgInitDelayMs, hw->ChargeLimitPct);

    hw->Gcc     = MapIo(PA_GCC_BASE, SZ_GCC);
    hw->Tlmm    = MapIo(PA_TLMM_BASE, SZ_TLMM);
    hw->Se6     = MapIo(PA_I2C_HUB_SE6_BASE, SZ_SE);
    hw->SeTop   = MapIo(PA_I2C_AMP_TOP_BASE, SZ_SE);
    hw->LpiTlmm = MapIo(QMIC_PA_LPI_TLMM, QMIC_SZ_LPI_TLMM);
    hw->LpiSlew = MapIo(QMIC_PA_LPI_SLEW, QMIC_SZ_LPI_SLEW);
    hw->VaMacro = MapIo(QMIC_PA_VA_MACRO, QMIC_SZ_VA_MACRO);
    hw->TxMacro = MapIo(QMIC_PA_TX_MACRO, QMIC_SZ_TX_MACRO);
    hw->SwrTx   = MapIo(QMIC_PA_SWR_TX,   QMIC_SZ_SWR_TX);
    if (!hw->Gcc || !hw->Tlmm || !hw->Se6 || !hw->SeTop) {
        QcomAudLogFmt("[HW] FATAL: failed to map GCC/TLMM/SE\r\n");
        QcomAudLogFlush();
        QcomAudHwDestroy(hw);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    hw->StageSize = QCOMAUD_STAGE_BYTES;
    hw->StageVa   = (uint8_t *)AllocContig36(hw->StageSize, &hw->StagePa);
    if (!hw->StageVa || hw->StagePa == 0ULL || (hw->StagePa + hw->StageSize) > 0x100000000ULL) {
        QcomAudLogFmt("[HW] FATAL: failed to alloc %uB ADSP staging ring (va=%p pa=0x%llx)\r\n",
                      hw->StageSize, hw->StageVa, hw->StagePa);
        QcomAudLogFlush();
        QcomAudHwDestroy(hw);
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    hw->StageDmaAddr = hw->StagePa | AUDIO_SMMU_SID_BITS;
    hw->StageSlotIdx = 0U;
    QcomAudLogFmt("[HW] StageRing va=%p pa=0x%llx sz=%u\r\n", hw->StageVa, hw->StagePa, hw->StageSize);

    hw->CapStageSize = QCOMAUD_CAP_STAGE_BYTES;
    hw->CapStageVa   = (uint8_t *)AllocContig36(hw->CapStageSize, &hw->CapStagePa);
    if (hw->CapStageVa && hw->CapStagePa != 0ULL && (hw->CapStagePa + hw->CapStageSize) <= 0x100000000ULL) {
        hw->CapStageDmaAddr = hw->CapStagePa | AUDIO_SMMU_SID_BITS;
        QcomAudLogFmt("[MIC] CapStageRing va=%p pa=0x%llx sz=%u mmio=(%p/%p/%p/%p/%p)\r\n",
                      hw->CapStageVa, hw->CapStagePa, hw->CapStageSize,
                      hw->LpiTlmm, hw->LpiSlew, hw->VaMacro, hw->TxMacro, hw->SwrTx);
    } else {
        QcomAudLogFmt("[MIC] WARN: CapStageRing <4GB alloc failed -> mic capture disabled\r\n");
    }

    hw->DpStageSize = QCOMAUD_STAGE_BYTES;
    hw->DpStageVa   = (uint8_t *)AllocContig36(hw->DpStageSize, &hw->DpStagePa);
    if (hw->DpStageVa && hw->DpStagePa != 0ULL && (hw->DpStagePa + hw->DpStageSize) <= 0x100000000ULL) {
        hw->DpStageDmaAddr = hw->DpStagePa | AUDIO_SMMU_SID_BITS;
        hw->DpStageSlotIdx = 0U;
        QcomAudLogFmt("[DP-AUD] DpStageRing va=%p pa=0x%llx sz=%u\r\n",
                      hw->DpStageVa, hw->DpStagePa, hw->DpStageSize);
    } else {
        QcomAudLogFmt("[DP-AUD] WARN: DpStageRing <4GB alloc failed -> DP0 audio disabled\r\n");
    }

    /* sheng: shared 6x CS35L43 hardware reset pulse on GPIO 90 (NEVER touch GPIO 128 backlight!) */
    Wr32(hw->Tlmm, 90U * 0x1000U + 4U, 0U); Wr32(hw->Tlmm, 90U * 0x1000U, 0x0200U);
    SleepMs(3U);
    Wr32(hw->Tlmm, 90U * 0x1000U + 4U, 2U);
    SleepMs(3U);
    EnableHubSe6AndPins(hw->Gcc, hw->Tlmm);

    uint32_t d40 = 0, d41 = 0;
    uint32_t e40 = CsReadReg32(hw->Se6,   0x40U, CS35L43_DEVID, &d40);
    uint32_t e41 = CsReadReg32(hw->SeTop, 0x40U, CS35L43_DEVID, &d41);
    QcomAudLogFmt("[HW] sheng CS35L43 probe bot@0x40=(err=0x%x id=0x%08x) top@0x40=(err=0x%x id=0x%08x)\r\n",
                 e40, d40, e41, d41);

    /* Create real-time pump worker thread */
    HANDLE hThread = NULL;
    NTSTATUS st = PsCreateSystemThread(&hThread, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                                       QcomAudPumpThreadProc, hw);
    if (!NT_SUCCESS(st)) {
        QcomAudLogFmt("[HW] PsCreateSystemThread failed st=0x%08x\r\n", st);
        QcomAudLogFlush();
        QcomAudHwDestroy(hw);
        return st;
    }
    st = ObReferenceObjectByHandle(hThread, THREAD_ALL_ACCESS, *PsThreadType, KernelMode,
                                   (PVOID *)&hw->PumpThreadObj, NULL);
    ZwClose(hThread);
    if (!NT_SUCCESS(st)) {
        InterlockedExchange(&hw->PumpTerminate, 1);
        KeSetEvent(&hw->PumpWakeEvent, IO_NO_INCREMENT, FALSE);
        QcomAudHwDestroy(hw);
        return st;
    }

    /* Register shared \\Callback\\WinShengBattmgr publisher + \\Callback\\WinShengBattmgrReq resync subscriber */
    {
        UNICODE_STRING uPub, uReq, uKbdPub, uKbdReq;
        OBJECT_ATTRIBUTES oaPub, oaReq, oaKbdPub, oaKbdReq;
        RtlInitUnicodeString(&uPub, WINSHENG_BATTMGR_CB_NAME);
        InitializeObjectAttributes(&oaPub, &uPub, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&hw->BattmgrPubCb, &oaPub, TRUE, TRUE);

        RtlInitUnicodeString(&uReq, WINSHENG_BATTMGR_REQ_CB_NAME);
        InitializeObjectAttributes(&oaReq, &uReq, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&hw->BattmgrReqCb, &oaReq, TRUE, TRUE)) && hw->BattmgrReqCb) {
            hw->BattmgrReqReg = ExRegisterCallback(hw->BattmgrReqCb, QcomAudBattmgrReqCb, hw);
        }

        /* Subscribe to NanosicKeyboard attach/detach notifications -> XM_BATT_KEYBOARD_PLUGIN (0xe4) */
        hw->KbdAttached = -1L;
        hw->KbdStateGen = 0L;
        RtlInitUnicodeString(&uKbdPub, L"\\Callback\\WinShengKbdPlugin");
        InitializeObjectAttributes(&oaKbdPub, &uKbdPub, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&hw->KbdPluginCb, &oaKbdPub, TRUE, TRUE)) && hw->KbdPluginCb) {
            hw->KbdPluginReg = ExRegisterCallback(hw->KbdPluginCb, QcomAudKbdPluginCb, hw);
        }
        RtlInitUnicodeString(&uKbdReq, L"\\Callback\\WinShengKbdReq");
        InitializeObjectAttributes(&oaKbdReq, &uKbdReq, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&hw->KbdReqCb, &oaKbdReq, TRUE, TRUE);

        /* Shared ADSP QSH ALS lux publisher & enable/disable control -> QcomSensors */
        UNICODE_STRING uAlsPub, uAlsReq, uAlsCtl;
        OBJECT_ATTRIBUTES oaAlsPub, oaAlsReq, oaAlsCtl;
        RtlInitUnicodeString(&uAlsPub, L"\\Callback\\WinShengAlsLux");
        InitializeObjectAttributes(&oaAlsPub, &uAlsPub, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&hw->AlsPubCb, &oaAlsPub, TRUE, TRUE);
        RtlInitUnicodeString(&uAlsReq, L"\\Callback\\WinShengAlsReq");
        InitializeObjectAttributes(&oaAlsReq, &uAlsReq, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&hw->AlsReqCb, &oaAlsReq, TRUE, TRUE)) && hw->AlsReqCb) {
            hw->AlsReqReg = ExRegisterCallback(hw->AlsReqCb, QcomAudAlsReqCb, hw);
        }
        RtlInitUnicodeString(&uAlsCtl, L"\\Callback\\WinShengAlsCtl");
        InitializeObjectAttributes(&oaAlsCtl, &uAlsCtl, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&hw->AlsCtlCb, &oaAlsCtl, TRUE, TRUE)) && hw->AlsCtlCb) {
            hw->AlsCtlReg = ExRegisterCallback(hw->AlsCtlCb, QcomAudAlsCtlCb, hw);
        }

        /* Shared ADSP QSH 3D Accelerometer publisher -> QcomSensors (\\Callback\\WinShengAccel) */
        UNICODE_STRING uAccPub, uAccReq;
        OBJECT_ATTRIBUTES oaAccPub, oaAccReq;
        RtlInitUnicodeString(&uAccPub, L"\\Callback\\WinShengAccel");
        InitializeObjectAttributes(&oaAccPub, &uAccPub, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&hw->AccPubCb, &oaAccPub, TRUE, TRUE);
        RtlInitUnicodeString(&uAccReq, L"\\Callback\\WinShengAccelReq");
        InitializeObjectAttributes(&oaAccReq, &uAccReq, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&hw->AccReqCb, &oaAccReq, TRUE, TRUE)) && hw->AccReqCb) {
            hw->AccReqReg = ExRegisterCallback(hw->AccReqCb, QcomAudAccReqCb, hw);
        }

        /* Shared ADSP PMIC GLink DP Alt-Mode publisher -> Adreno740-KMD (\\Callback\\WinShengDpAltMode) */
        UNICODE_STRING uDpAltPub, uDpAltReq;
        OBJECT_ATTRIBUTES oaDpAltPub, oaDpAltReq;
        RtlInitUnicodeString(&uDpAltPub, L"\\Callback\\WinShengDpAltMode");
        InitializeObjectAttributes(&oaDpAltPub, &uDpAltPub, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&hw->DpAltPubCb, &oaDpAltPub, TRUE, TRUE);
        RtlInitUnicodeString(&uDpAltReq, L"\\Callback\\WinShengDpAltModeReq");
        InitializeObjectAttributes(&oaDpAltReq, &uDpAltReq, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&hw->DpAltReqCb, &oaDpAltReq, TRUE, TRUE)) && hw->DpAltReqCb) {
            hw->DpAltReqReg = ExRegisterCallback(hw->DpAltReqCb, QcomAudDpAltReqCb, hw);
        }

        /* Shared USB Type-C event wakeup publisher -> QcomUsb (\\Callback\\WinShengUsbEvent) */
        UNICODE_STRING uUsbEv;
        OBJECT_ATTRIBUTES oaUsbEv;
        RtlInitUnicodeString(&uUsbEv, L"\\Callback\\WinShengUsbEvent");
        InitializeObjectAttributes(&oaUsbEv, &uUsbEv, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
        (void)ExCreateCallback(&hw->UsbEventPubCb, &oaUsbEv, TRUE, TRUE);

        (void)PoRegisterPowerSettingCallback(NULL, &kQcomAudGuidConsoleDisplayState,
                                             QcomAudDispPowerCb, hw, &hw->DispPowerReg);
        (void)PoRegisterPowerSettingCallback(NULL, &kQcomAudGuidLowPowerEpoch,
                                             QcomAudLpePowerCb, hw, &hw->LpePowerReg);
    }

    /* Launch background ADSP + PMIC_RTR_ADSP_APPS Battmgr + MiPPS worker thread (boots ADSP 3s post-PnP) */
    {
        HANDLE hBm = NULL;
        NTSTATUS bst = PsCreateSystemThread(&hBm, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                                            QcomAudBattmgrThreadProc, hw);
        if (NT_SUCCESS(bst)) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(hBm, THREAD_ALL_ACCESS, *PsThreadType, KernelMode,
                                                      (PVOID *)&hw->BattmgrThreadObj, NULL))) {
                hw->BattmgrThreadObj = NULL;
            }
            ZwClose(hBm);
        } else {
            QcomAudLogFmt("[HW] BattmgrThread create failed st=0x%08x\r\n", bst);
        }
    }

    /* Launch microphone capture pump worker thread */
    {
        HANDLE hCap = NULL;
        NTSTATUS cst = PsCreateSystemThread(&hCap, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                                            QcomAudCapPumpThreadProc, hw);
        if (NT_SUCCESS(cst)) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(hCap, THREAD_ALL_ACCESS, *PsThreadType, KernelMode,
                                                      (PVOID *)&hw->CapPumpThreadObj, NULL))) {
                hw->CapPumpThreadObj = NULL;
            }
            ZwClose(hCap);
        }
    }

    /* Launch DisplayPort Audio (SM8550 DP0) real-time playback pump worker thread */
    {
        HANDLE hDp = NULL;
        NTSTATUS dst = PsCreateSystemThread(&hDp, THREAD_ALL_ACCESS, NULL, NULL, NULL,
                                            QcomAudDpPumpThreadProc, hw);
        if (NT_SUCCESS(dst)) {
            if (!NT_SUCCESS(ObReferenceObjectByHandle(hDp, THREAD_ALL_ACCESS, *PsThreadType, KernelMode,
                                                      (PVOID *)&hw->DpPumpThreadObj, NULL))) {
                hw->DpPumpThreadObj = NULL;
            }
            ZwClose(hDp);
        }
    }

    QcomAudLogFmt("[HW] QcomAudHwCreate ready (ADSP+Battmgr+MiPPS+Mic bg-boot in 3s)\r\n");
    QcomAudLogFlush();
    *OutHw = hw;
    return STATUS_SUCCESS;
}

VOID QcomAudHwDestroy(QCOM_AUD_HW *Hw) {
    if (!Hw) return;
    QcomAudLogFmt("[HW] QcomAudHwDestroy begin\r\n");

    QcomAudHwSetDpJackCallback(Hw, NULL, NULL);
    InterlockedExchange(&Hw->DpForceTeardown, 1L);
    QcomAudHwStopStream(Hw, TRUE);
    QcomAudHwDpStopStream(Hw, TRUE);
    QcomAudHwCapStopStream(Hw, TRUE);

    if (Hw->IpccIrqVa) {
        Wr32(Hw->IpccIrqVa, IPCC_RECV_DISABLE_OFF, IPCC_MAKE_ID(IPCC_CLIENT_LPASS, IPCC_SIGNAL_GLINK));
        Wr32(Hw->IpccIrqVa, IPCC_RECV_DISABLE_OFF, IPCC_MAKE_ID(IPCC_CLIENT_LPASS, IPCC_SIGNAL_SMP2P));
    }
    if (Hw->IpccIrqObj) {
        IoDisconnectInterrupt(Hw->IpccIrqObj);
        Hw->IpccIrqObj = NULL;
        KeFlushQueuedDpcs();
    }
    UnmapIo(&Hw->IpccIrqVa, SZ_IPCC);

    if (Hw->LpePowerReg) {
        (void)PoUnregisterPowerSettingCallback(Hw->LpePowerReg);
        Hw->LpePowerReg = NULL;
    }
    if (Hw->DispPowerReg) {
        (void)PoUnregisterPowerSettingCallback(Hw->DispPowerReg);
        Hw->DispPowerReg = NULL;
    }
    if (Hw->BattmgrReqReg) {
        ExUnregisterCallback(Hw->BattmgrReqReg);
        Hw->BattmgrReqReg = NULL;
    }
    if (Hw->KbdPluginReg) {
        ExUnregisterCallback(Hw->KbdPluginReg);
        Hw->KbdPluginReg = NULL;
    }
    if (Hw->AlsReqReg) {
        ExUnregisterCallback(Hw->AlsReqReg);
        Hw->AlsReqReg = NULL;
    }
    if (Hw->AlsCtlReg) {
        ExUnregisterCallback(Hw->AlsCtlReg);
        Hw->AlsCtlReg = NULL;
    }
    if (Hw->AccReqReg) {
        ExUnregisterCallback(Hw->AccReqReg);
        Hw->AccReqReg = NULL;
    }
    if (Hw->DpAltReqReg) {
        ExUnregisterCallback(Hw->DpAltReqReg);
        Hw->DpAltReqReg = NULL;
    }
    if (Hw->BattmgrThreadObj) {
        InterlockedExchange(&Hw->BattmgrTerminate, 1);
        KeSetEvent(&Hw->BattmgrStopEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&Hw->PmicRxEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(Hw->BattmgrThreadObj, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(Hw->BattmgrThreadObj);
        Hw->BattmgrThreadObj = NULL;
    }
    qcom_tftp_shutdown(&Hw->Tftp);
    QaudFrpcCleanup(Hw);
    if (Hw->DpAltReqCb) {
        ObDereferenceObject(Hw->DpAltReqCb);
        Hw->DpAltReqCb = NULL;
    }
    if (Hw->DpAltPubCb) {
        ObDereferenceObject(Hw->DpAltPubCb);
        Hw->DpAltPubCb = NULL;
    }
    if (Hw->UsbEventPubCb) {
        ObDereferenceObject(Hw->UsbEventPubCb);
        Hw->UsbEventPubCb = NULL;
    }
    if (Hw->AlsReqCb) {
        ObDereferenceObject(Hw->AlsReqCb);
        Hw->AlsReqCb = NULL;
    }
    if (Hw->AlsCtlCb) {
        ObDereferenceObject(Hw->AlsCtlCb);
        Hw->AlsCtlCb = NULL;
    }
    if (Hw->AlsPubCb) {
        ObDereferenceObject(Hw->AlsPubCb);
        Hw->AlsPubCb = NULL;
    }
    if (Hw->AccReqCb) {
        ObDereferenceObject(Hw->AccReqCb);
        Hw->AccReqCb = NULL;
    }
    if (Hw->AccPubCb) {
        ObDereferenceObject(Hw->AccPubCb);
        Hw->AccPubCb = NULL;
    }
    if (Hw->KbdReqCb) {
        ObDereferenceObject(Hw->KbdReqCb);
        Hw->KbdReqCb = NULL;
    }
    if (Hw->KbdPluginCb) {
        ObDereferenceObject(Hw->KbdPluginCb);
        Hw->KbdPluginCb = NULL;
    }
    if (Hw->BattmgrReqCb) {
        ObDereferenceObject(Hw->BattmgrReqCb);
        Hw->BattmgrReqCb = NULL;
    }
    if (Hw->BattmgrPubCb) {
        ObDereferenceObject(Hw->BattmgrPubCb);
        Hw->BattmgrPubCb = NULL;
    }

    if (Hw->PumpThreadObj) {
        InterlockedExchange(&Hw->PumpTerminate, 1);
        KeSetEvent(&Hw->PumpStopEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&Hw->PumpWakeEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(Hw->PumpThreadObj, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(Hw->PumpThreadObj);
        Hw->PumpThreadObj = NULL;
    }
    if (Hw->PumpTimer) {
        (void)ExDeleteTimer(Hw->PumpTimer, TRUE, TRUE, NULL);
        Hw->PumpTimer = NULL;
    }

    if (Hw->CapPumpThreadObj) {
        InterlockedExchange(&Hw->CapPumpTerminate, 1);
        KeSetEvent(&Hw->CapPumpStopEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&Hw->CapPumpWakeEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(Hw->CapPumpThreadObj, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(Hw->CapPumpThreadObj);
        Hw->CapPumpThreadObj = NULL;
    }

    if (Hw->DpPumpThreadObj) {
        InterlockedExchange(&Hw->DpPumpTerminate, 1);
        KeSetEvent(&Hw->DpPumpStopEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&Hw->DpPumpWakeEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(Hw->DpPumpThreadObj, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(Hw->DpPumpThreadObj);
        Hw->DpPumpThreadObj = NULL;
    }
    if (Hw->DpPumpTimer) {
        (void)ExDeleteTimer(Hw->DpPumpTimer, TRUE, TRUE, NULL);
        Hw->DpPumpTimer = NULL;
    }

    LockMutex(&Hw->CtrlLock);
    qcom_mic_hw_shutdown(&Hw->Mic);
    if (Hw->Smmu.active || Hw->Smmu.smmu) {
        AppsSmmuUnmapAudio(&Hw->Smmu);
    }
    qaud_shared_res_init(&Hw->SmmuRes);
    qaud_shared_res_init(&Hw->LpassCoreRes);
    if (Hw->GlinkOpen) {
        GlinkClose(&Hw->Glink);
        Hw->GlinkOpen = FALSE;
    }
    if (Hw->AdspReady) {
        ULONGLONG r0 = 0, r1 = 0;
        (void)ScmCall64(0x42000206ULL, 1ULL, PAS_ID_ADSP, 0ULL, 0ULL, 0ULL, &r0, &r1);
        (void)ScmCall64(0x42000206ULL, 1ULL, PAS_ID_ADSP_DTB, 0ULL, 0ULL, 0ULL, &r0, &r1);
        volatile uint8_t *smem = MapIo(PA_SMEM_BASE, SZ_SMEM);
        if (smem) {
            uint32_t doff = 0, dsz = 0;
            if (SmemFindItem(smem, SMEM_HOST_APPS, SMEM_HOST_ADSP, SMEM_GLINK_DESC, &doff, &dsz) && dsz >= 16U) {
                volatile uint32_t *descs = (volatile uint32_t *)(smem + doff);
                descs[0] = 0U; descs[1] = 0U; descs[2] = 0U; descs[3] = 0U;
                __dmb(_ARM64_BARRIER_SY);
            }
            UnmapIo(&smem, SZ_SMEM);
        }
        Hw->AdspReady = FALSE;
    }
    UnlockMutex(&Hw->CtrlLock);

    if (Hw->StageVa) {
        MmFreeContiguousMemorySpecifyCache(Hw->StageVa, Hw->StageSize, MmNonCached);
        Hw->StageVa      = NULL;
        Hw->StagePa      = 0ULL;
        Hw->StageDmaAddr = 0ULL;
    }

    if (Hw->CapStageVa) {
        MmFreeContiguousMemorySpecifyCache(Hw->CapStageVa, Hw->CapStageSize, MmNonCached);
        Hw->CapStageVa      = NULL;
        Hw->CapStagePa      = 0ULL;
        Hw->CapStageDmaAddr = 0ULL;
    }

    if (Hw->DpStageVa) {
        MmFreeContiguousMemorySpecifyCache(Hw->DpStageVa, Hw->DpStageSize, MmNonCached);
        Hw->DpStageVa      = NULL;
        Hw->DpStagePa      = 0ULL;
        Hw->DpStageDmaAddr = 0ULL;
    }

    UnmapIo(&Hw->SwrTx,   QMIC_SZ_SWR_TX);
    UnmapIo(&Hw->TxMacro, QMIC_SZ_TX_MACRO);
    UnmapIo(&Hw->VaMacro, QMIC_SZ_VA_MACRO);
    UnmapIo(&Hw->LpiSlew, QMIC_SZ_LPI_SLEW);
    UnmapIo(&Hw->LpiTlmm, QMIC_SZ_LPI_TLMM);
    UnmapIo(&Hw->SeTop, SZ_SE);
    UnmapIo(&Hw->Se6, SZ_SE);
    UnmapIo(&Hw->Tlmm, SZ_TLMM);
    UnmapIo(&Hw->Gcc, SZ_GCC);

    QcomAudLogFmt("[HW] QcomAudHwDestroy done\r\n");
    QcomAudLogFlush();
    ExFreePoolWithTag(Hw, QCOM_AUDIO_TAG);
}

NTSTATUS QcomAudHwAttachRing(
    QCOM_AUD_HW *Hw,
    PVOID       RingVa,
    ULONGLONG   RingPa,
    ULONG       RingSize,
    ULONG       AllocSize,
    ULONG       NotificationCount,
    ULONG      *OutFifoBytes
) {
    if (!Hw || !RingVa || RingSize < QCOMAUD_5MS_BYTES || AllocSize < RingSize) {
        return STATUS_INVALID_PARAMETER;
    }
    LockMutex(&Hw->CtrlLock);
    Hw->RingVa      = (uint8_t *)RingVa;
    Hw->RingPa      = RingPa;
    Hw->DspDmaAddr  = RingPa | AUDIO_SMMU_SID_BITS;
    Hw->RingSize    = RingSize;
    Hw->AllocSize   = AllocSize;
    Hw->NotifyCount = (NotificationCount >= 1U) ? NotificationCount : 2U;
    Hw->PeriodBytes = RingSize / Hw->NotifyCount;
    if (Hw->PeriodBytes < QCOMAUD_5MS_BYTES) Hw->PeriodBytes = QCOMAUD_5MS_BYTES;

    /* Prefer 2ms (384B = 2x 1ms AudioReach LOW_LATENCY frames, 64B cacheline-aligned) with 4 in-flight
     * inside the dedicated 8KB ADSP staging ring (8ms ADSP queue -> 6ms underrun cushion vs 0.5ms high-res timer,
     * while decoupling ADSP DMA from RingVa so AudioDG gets the full 10-12ms period write headroom). */
    if ((RingSize % QCOMAUD_2MS_BYTES) == 0U &&
        (Hw->PeriodBytes % QCOMAUD_2MS_BYTES) == 0U &&
        RingSize >= 4U * QCOMAUD_2MS_BYTES) {
        Hw->ChunkBytes  = QCOMAUD_2MS_BYTES;
        Hw->MaxInFlight = 4U;
    } else if (RingSize >= 4U * QCOMAUD_10MS_BYTES &&
               (RingSize % QCOMAUD_10MS_BYTES) == 0U &&
               (Hw->PeriodBytes % QCOMAUD_10MS_BYTES) == 0U) {
        Hw->ChunkBytes  = QCOMAUD_10MS_BYTES;
        Hw->MaxInFlight = 2U;
    } else {
        Hw->ChunkBytes  = QCOMAUD_5MS_BYTES;
        Hw->MaxInFlight = 2U;
    }
    /* Hardware DMA burst FIFO latency must stay strictly < minimum period (192B = 1ms) for AUDIOKSE SetBuffer */
    Hw->FifoBytes = QCOMAUD_HW_FIFO_BYTES;
    if (OutFifoBytes) *OutFifoBytes = Hw->FifoBytes;

    {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->PosLock, &irql);
        Hw->CompletedBytes   = 0;
        Hw->LastReportedPlay = 0;
        Hw->LastDoneQpc      = KeQueryPerformanceCounter(NULL).QuadPart;
        KeReleaseSpinLock(&Hw->PosLock, irql);
    }
    Hw->NextSubmitOff = 0U;
    Hw->StageSlotIdx  = 0U;

#if QCOMAUD_VERBOSE_LOG
    QcomAudLogFmt("[HW] AttachRing va=%p pa=0x%llx sz=%u alloc=%u n=%u period=%u chunk=%u inflight=%u fifo=%u\r\n",
                 RingVa, RingPa, RingSize, AllocSize, Hw->NotifyCount, Hw->PeriodBytes, Hw->ChunkBytes, Hw->MaxInFlight, Hw->FifoBytes);
    QcomAudLogFlush();
#endif
    UnlockMutex(&Hw->CtrlLock);
    return STATUS_SUCCESS;
}

VOID QcomAudHwDetachRing(QCOM_AUD_HW *Hw) {
    if (!Hw) return;
    QcomAudHwStopStream(Hw, TRUE);
    LockMutex(&Hw->CtrlLock);
    Hw->RingVa   = NULL;
    Hw->RingPa   = 0ULL;
    Hw->RingSize = 0U;
    UnlockMutex(&Hw->CtrlLock);
}

static int QaudSmmuEnableCb(void *ctx) {
    QCOM_AUD_HW *hw = (QCOM_AUD_HW *)ctx;
    return AppsSmmuMapAudio(&hw->Smmu) ? 1 : 0;
}

static int QaudSmmuDisableCb(void *ctx) {
    QCOM_AUD_HW *hw = (QCOM_AUD_HW *)ctx;
    if (hw->Smmu.active || hw->Smmu.smmu) {
        AppsSmmuUnmapAudio(&hw->Smmu);
    }
    return 1;
}

static int QaudLpassCoreEnableCb(void *ctx) {
    QCOM_AUD_HW *hw = (QCOM_AUD_HW *)ctx;
    return PrmHwCoreReq(&hw->Glink, PARAM_ID_RSC_LPASS_CORE, 1U, TRUE) ? 1 : 0;
}

static int QaudLpassCoreDisableCb(void *ctx) {
    QCOM_AUD_HW *hw = (QCOM_AUD_HW *)ctx;
    (void)PrmHwCoreReq(&hw->Glink, PARAM_ID_RSC_LPASS_CORE, 1U, FALSE);
    return 1;
}

NTSTATUS QcomAudHwStartStream(QCOM_AUD_HW *Hw) {
    if (!Hw) return STATUS_INVALID_PARAMETER;
    LockMutex(&Hw->CtrlLock);
    if (InterlockedCompareExchange(&Hw->StreamActive, 0, 0)) {
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_SUCCESS;
    }
    if (!Hw->RingVa || Hw->RingSize == 0U || !Hw->StageVa || Hw->StageSize == 0U) {
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_INVALID_DEVICE_STATE;
    }

    if (!EnsureAdspReadyLocked(Hw)) {
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_DEVICE_NOT_READY;
    }

    /* 1. PRM Clocks: refcounted LPASS_CORE + playback-owned PRI_MI2S_IBIT (1.536 MHz).
     *    NEVER tear down GLink/ADSP if microphone capture is currently active! */
    BOOLEAN lpassOk = (qaud_shared_res_acquire(&Hw->LpassCoreRes, QAUD_RES_CLIENT_PLAYBACK,
                                               QaudLpassCoreEnableCb, Hw) != 0);
    BOOLEAN prmOk = lpassOk && PrmAudioClkReq(&Hw->Glink, CLOCK_ID_PRI_MI2S_IBIT, 1536000U, TRUE);
    if (!prmOk) {
        if (lpassOk) {
            qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_PLAYBACK,
                                    QaudLpassCoreDisableCb, Hw);
            lpassOk = FALSE;
        }
        BOOLEAN otherBusy = (InterlockedCompareExchange(&Hw->CapStreamActive, 0, 0) != 0) ||
                            Hw->CapGraphOpen ||
                            (InterlockedCompareExchange(&Hw->DpStreamActive, 0, 0) != 0) ||
                            Hw->DpGraphOpen ||
                            (qaud_shared_res_client_holds(&Hw->LpassCoreRes, QAUD_RES_CLIENT_CAPTURE) != 0) ||
                            (qaud_shared_res_client_holds(&Hw->LpassCoreRes, QAUD_RES_CLIENT_DP_PLAYBACK) != 0);
        if (!otherBusy) {
            QcomAudLogFmt("[HW] PRM clock enable failed -> attempting clean ADSP recovery\r\n");
            QcomAudLogFlush();
            GlinkCloseFast(&Hw->Glink);
            Hw->GlinkOpen = FALSE;
            Hw->AdspReady = FALSE;
            if (EnsureAdspReadyLocked(Hw)) {
                lpassOk = (qaud_shared_res_acquire(&Hw->LpassCoreRes, QAUD_RES_CLIENT_PLAYBACK,
                                                   QaudLpassCoreEnableCb, Hw) != 0);
                prmOk = lpassOk && PrmAudioClkReq(&Hw->Glink, CLOCK_ID_PRI_MI2S_IBIT, 1536000U, TRUE);
                if (!prmOk && lpassOk) {
                    qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_PLAYBACK,
                                            QaudLpassCoreDisableCb, Hw);
                }
            }
        } else {
            QcomAudLogFmt("[HW] PRM clock enable failed while mic capture active -> skipping ADSP reset\r\n");
            QcomAudLogFlush();
        }
    }
    if (!prmOk) {
        QcomAudLogFmt("[HW] PRM clock enable failed after ADSP recovery\r\n");
        QcomAudLogFlush();
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_UNSUCCESSFUL;
    }
    Hw->ClocksOn = TRUE;

    Hw->CaptureProbeMode = QcomAudReadRegDword(L"CaptureProbeMode", Hw->CaptureProbeMode);
    if (Hw->CaptureProbeMode == 1U) {
        ProbeLpassVaTxMacrosLocked(Hw);
    }

    /* 2. sheng APPS TLMM GPIO121..124 -> FUNC_SEL=1 (sec_mi2s sck/ws/data0/data1, 8mA), NEVER touch GPIO128 backlight! */
    for (uint32_t g = 121U; g <= 124U; g++) {
        uint32_t v = Rd32(Hw->Tlmm, g * 0x1000U);
        Wr32(Hw->Tlmm, g * 0x1000U, (v & ~0x13FFU) | (1U << 2) | (3U << 6));
    }
    KeStallExecutionProcessor(100U);

    /* 3. Refcounted APPS-SMMU Identity Bypass for ADSP SIDs 0x1001/0x1061 (shared with mic capture) */
    if (!qaud_shared_res_acquire(&Hw->SmmuRes, QAUD_RES_CLIENT_PLAYBACK, QaudSmmuEnableCb, Hw)) {
        QcomAudLogFmt("[HW] AppsSmmuMapAudio failed\r\n");
        (void)PrmAudioClkReq(&Hw->Glink, CLOCK_ID_PRI_MI2S_IBIT, 0U, FALSE);
        qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_PLAYBACK, QaudLpassCoreDisableCb, Hw);
        Hw->ClocksOn = FALSE;
        QcomAudLogFlush();
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_UNSUCCESSFUL;
    }

    /* 4. AudioReach Graph Open + SHMEM Map (dedicated 8KB staging ring) + Prepare + Start */
    Hw->MemHandle = 0U;
    if (!ArOpenAndStartGraph(&Hw->Glink, Hw->StageDmaAddr, Hw->StageSize, &Hw->MemHandle)) {
        QcomAudLogFmt("[HW] ArOpenAndStartGraph failed\r\n");
        qaud_shared_res_release(&Hw->SmmuRes, QAUD_RES_CLIENT_PLAYBACK, QaudSmmuDisableCb, Hw);
        (void)PrmAudioClkReq(&Hw->Glink, CLOCK_ID_PRI_MI2S_IBIT, 0U, FALSE);
        qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_PLAYBACK, QaudLpassCoreDisableCb, Hw);
        Hw->ClocksOn = FALSE;
        QcomAudLogFlush();
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_UNSUCCESSFUL;
    }
    Hw->GraphOpen = TRUE;

    /* 5. Power up & unmute 6x CS35L43 smart speaker amps */
    if (!CsPowerUpPair(Hw)) {
        QcomAudLogFmt("[HW] CsPowerUpPair failed (continuing DMA stream)\r\n");
    }

    /* 6. Resync ring cursor to CompletedBytes & flush log BEFORE waking pump so SetState(RUN) returns immediately */
    LONGLONG startBytes = 0;
    {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->PosLock, &irql);
        startBytes = (Hw->CompletedBytes > 0) ? Hw->CompletedBytes : 0;
        Hw->LastReportedPlay = startBytes;
        KeReleaseSpinLock(&Hw->PosLock, irql);
    }
    if (Hw->RingSize > 0U) {
        uint32_t alignedOff = (uint32_t)((ULONGLONG)startBytes % (ULONGLONG)Hw->RingSize);
        if (Hw->ChunkBytes > 0U) {
            alignedOff = (alignedOff / Hw->ChunkBytes) * Hw->ChunkBytes;
        }
        Hw->NextSubmitOff = alignedOff;
    } else {
        Hw->NextSubmitOff = 0U;
    }
    Hw->StageSlotIdx = 0U;
    GlinkLockAcquire(&Hw->Glink);
    Hw->Glink.wr_done_cnt     = 0U;
    Hw->Glink.wr_done_err_cnt = 0U;
    GlinkLockRelease(&Hw->Glink);

#if QCOMAUD_VERBOSE_LOG
    QcomAudLogFmt("[HW] Stream STARTED (handle=0x%08x stageDma=0x%llx nextOff=%u bytes=%lld)\r\n",
                  Hw->MemHandle, Hw->StageDmaAddr, Hw->NextSubmitOff, startBytes);
    QcomAudLogFlush();
#endif

    /* 7. Launch real-time pump loop (zero blocking I/O after StreamActive=1!) */
    qcomaud_spk_eq_reset(&Hw->SpkEq);
    KeClearEvent(&Hw->PumpStopEvent);
    InterlockedExchange(&Hw->StreamStopReq, 0);
    {
        KIRQL irql;
        LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
        KeAcquireSpinLock(&Hw->PosLock, &irql);
        Hw->LastDoneQpc = nowQpc;
        KeReleaseSpinLock(&Hw->PosLock, irql);
    }
    InterlockedExchange(&Hw->StreamActive, 1);
    KeSetEvent(&Hw->PumpWakeEvent, IO_SOUND_INCREMENT, FALSE);

    UnlockMutex(&Hw->CtrlLock);
    return STATUS_SUCCESS;
}

VOID QcomAudHwStopStream(QCOM_AUD_HW *Hw, BOOLEAN ResetPosition) {
    if (!Hw) return;
    LockMutex(&Hw->CtrlLock);

    if (InterlockedCompareExchange(&Hw->StreamActive, 0, 0)) {
        InterlockedExchange(&Hw->StreamStopReq, 1);
        KeSetEvent(&Hw->PumpStopEvent, IO_SOUND_INCREMENT, FALSE);
        LARGE_INTEGER timeout; timeout.QuadPart = -500LL * 10000LL;
        KeWaitForSingleObject(&Hw->PumpIdleEvent, Executive, KernelMode, FALSE, &timeout);
        InterlockedExchange(&Hw->StreamActive, 0);

        uint32_t e1TopOr = 0U, e2TopOr = 0U, e1BotOr = 0U, e2BotOr = 0U;
        if (Hw->AmpsPowered) {
            LockMutex(&Hw->I2cLock);
            for (uint8_t a = 0x40U; a <= 0x42U; a++) {
                uint32_t v1 = 0U, v2 = 0U;
                if (Hw->SeTop) {
                    if (CsReadReg32(Hw->SeTop, a, CS35L43_IRQ1_EINT_1, &v1) == 0U) e1TopOr |= v1;
                    if (CsReadReg32(Hw->SeTop, a, CS35L43_IRQ1_EINT_2, &v2) == 0U) e2TopOr |= v2;
                }
                v1 = 0U; v2 = 0U;
                if (Hw->Se6) {
                    if (CsReadReg32(Hw->Se6, a, CS35L43_IRQ1_EINT_1, &v1) == 0U) e1BotOr |= v1;
                    if (CsReadReg32(Hw->Se6, a, CS35L43_IRQ1_EINT_2, &v2) == 0U) e2BotOr |= v2;
                }
            }
            UnlockMutex(&Hw->I2cLock);
        }

        LONGLONG totalBytes = 0;
        {
            KIRQL irql;
            KeAcquireSpinLock(&Hw->PosLock, &irql);
            totalBytes = Hw->CompletedBytes;
            KeReleaseSpinLock(&Hw->PosLock, irql);
        }
        if (Hw->Glink.wr_done_err_cnt > 0U || Hw->PumpUnderruns > 0U || QCOMAUD_VERBOSE_LOG) {
            QcomAudLogFmt("[HW] Stream stopped (done_ok=%u done_err=%u underruns=%u max_gap_us=%u hires=%d bytes=%lld e12Top=0x%x/0x%x e12Bot=0x%x/0x%x)\r\n",
                         Hw->Glink.wr_done_cnt, Hw->Glink.wr_done_err_cnt,
                         Hw->PumpUnderruns, Hw->PumpMaxPollGapUs, Hw->PumpHighResTimer ? 1 : 0,
                         totalBytes, e1TopOr, e2TopOr, e1BotOr, e2BotOr);
            QcomAudLogFlush();
        }
    }

    CsPowerDownPair(Hw);

    if (Hw->GraphOpen) {
        ArStopAndCloseGraph(&Hw->Glink, Hw->MemHandle);
        Hw->MemHandle = 0U;
        Hw->GraphOpen = FALSE;
        for (int i = 0; i < 10; i++) { GlinkPollOnce(&Hw->Glink); SleepMs(2U); }
    }

    qaud_shared_res_release(&Hw->SmmuRes, QAUD_RES_CLIENT_PLAYBACK, QaudSmmuDisableCb, Hw);

    if (Hw->ClocksOn) {
        (void)PrmAudioClkReq(&Hw->Glink, CLOCK_ID_PRI_MI2S_IBIT, 0U, FALSE);
        qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_PLAYBACK, QaudLpassCoreDisableCb, Hw);
        Hw->ClocksOn = FALSE;
    }

    if (ResetPosition) {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->PosLock, &irql);
        Hw->CompletedBytes   = 0;
        Hw->LastReportedPlay = 0;
        Hw->LastDoneQpc      = KeQueryPerformanceCounter(NULL).QuadPart;
        KeReleaseSpinLock(&Hw->PosLock, irql);
        Hw->NextSubmitOff = 0U;
        Hw->StageSlotIdx  = 0U;
    } else {
        /* Resync NextSubmitOff & LastReportedPlay to CompletedBytes on Pause so Resume never skews the ring */
        KIRQL irql;
        LONGLONG curBytes = 0;
        KeAcquireSpinLock(&Hw->PosLock, &irql);
        curBytes = (Hw->CompletedBytes > 0) ? Hw->CompletedBytes : 0;
        Hw->LastReportedPlay = curBytes;
        Hw->LastDoneQpc      = KeQueryPerformanceCounter(NULL).QuadPart;
        KeReleaseSpinLock(&Hw->PosLock, irql);
        if (Hw->RingSize > 0U) {
            uint32_t alignedOff = (uint32_t)((ULONGLONG)curBytes % (ULONGLONG)Hw->RingSize);
            if (Hw->ChunkBytes > 0U) {
                alignedOff = (alignedOff / Hw->ChunkBytes) * Hw->ChunkBytes;
            }
            Hw->NextSubmitOff = alignedOff;
        } else {
            Hw->NextSubmitOff = 0U;
        }
        Hw->StageSlotIdx = 0U;
    }

    QcomAudLogFlush();
    UnlockMutex(&Hw->CtrlLock);
}

VOID QcomAudHwGetPosition(QCOM_AUD_HW *Hw, ULONGLONG *OutPlayOffset, ULONGLONG *OutWriteOffset) {
    if (!Hw || !OutPlayOffset || !OutWriteOffset) return;

    BOOLEAN active = (InterlockedCompareExchange(&Hw->StreamActive, 0, 0) != 0);
    LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->PosLock, &irql);

    ULONGLONG basePlay  = (ULONGLONG)((Hw->CompletedBytes > 0) ? Hw->CompletedBytes : 0);
    LONGLONG  baseQpc   = Hw->LastDoneQpc;
    ULONG     ringSize  = Hw->RingSize;
    ULONG     chunkBytes = Hw->ChunkBytes;
    ULONG     fifoBytes = Hw->FifoBytes;

    ULONGLONG playPos = basePlay;
    if (active) {
        ULONGLONG subBytes = 0ULL;
        if (nowQpc > baseQpc && Hw->QpcFreq.QuadPart > 0) {
            ULONGLONG dt = (ULONGLONG)(nowQpc - baseQpc);
            subBytes = (dt * (ULONGLONG)QCOMAUD_AVG_BYTES_PER_SEC) / (ULONGLONG)Hw->QpcFreq.QuadPart;
            ULONGLONG cap = (chunkBytes > QCOMAUD_BLOCK_ALIGN) ? (ULONGLONG)(chunkBytes - QCOMAUD_BLOCK_ALIGN) : 0ULL;
            if (subBytes > cap) subBytes = cap;
            subBytes &= ~((ULONGLONG)(QCOMAUD_BLOCK_ALIGN - 1U));
        }
        playPos = basePlay + subBytes;
        if ((LONGLONG)playPos < Hw->LastReportedPlay) {
            playPos = (ULONGLONG)Hw->LastReportedPlay;
        } else {
            Hw->LastReportedPlay = (LONGLONG)playPos;
        }
    }
    KeReleaseSpinLock(&Hw->PosLock, irql);

    /* IMiniportWaveRTStream::GetPosition returns cyclic buffer-relative offsets [0, RingSize) */
    if (ringSize > 0U) {
        ULONGLONG playOff = playPos % (ULONGLONG)ringSize;
        playOff &= ~((ULONGLONG)(QCOMAUD_BLOCK_ALIGN - 1U));
        ULONGLONG writeOff = active ? ((playOff + (ULONGLONG)fifoBytes) % (ULONGLONG)ringSize) : playOff;
        writeOff &= ~((ULONGLONG)(QCOMAUD_BLOCK_ALIGN - 1U));
        *OutPlayOffset  = playOff;
        *OutWriteOffset = writeOff;
    } else {
        *OutPlayOffset  = playPos;
        *OutWriteOffset = active ? (playPos + (ULONGLONG)fifoBytes) : playPos;
    }
}

NTSTATUS QcomAudHwRegisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event) {
    if (!Hw || !Event) return STATUS_INVALID_PARAMETER;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->EventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->NotifyEvents[i] == Event) {
            KeReleaseSpinLock(&Hw->EventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->NotifyEvents[i] == NULL) {
            Hw->NotifyEvents[i] = Event;
            KeReleaseSpinLock(&Hw->EventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    KeReleaseSpinLock(&Hw->EventLock, irql);
    return STATUS_INSUFFICIENT_RESOURCES;
}

NTSTATUS QcomAudHwUnregisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event) {
    if (!Hw || !Event) return STATUS_INVALID_PARAMETER;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->EventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->NotifyEvents[i] == Event) {
            Hw->NotifyEvents[i] = NULL;
            KeReleaseSpinLock(&Hw->EventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    KeReleaseSpinLock(&Hw->EventLock, irql);
    return STATUS_NOT_FOUND;
}

LONG QcomAudHwGetVolume(QCOM_AUD_HW *Hw, LONG Channel) {
    if (!Hw) return QCOMAUD_VOL_DEFAULT_DB_FIXED;
    int idx = (Channel == 1) ? 1 : 0;
    return Hw->VolFixedDb[idx];
}

VOID QcomAudHwSetVolume(QCOM_AUD_HW *Hw, LONG Channel, LONG LevelFixedDb) {
    if (!Hw) return;
    if (LevelFixedDb > QCOMAUD_VOL_MAX_DB_FIXED) LevelFixedDb = QCOMAUD_VOL_MAX_DB_FIXED;
    if (LevelFixedDb < QCOMAUD_VOL_MIN_DB_FIXED) LevelFixedDb = QCOMAUD_VOL_MIN_DB_FIXED;

    LockMutex(&Hw->I2cLock);
    if (Channel < 0) {
        Hw->VolFixedDb[0] = LevelFixedDb;
        Hw->VolFixedDb[1] = LevelFixedDb;
        CsApplyChannelVolumeLocked(Hw, 0);
        CsApplyChannelVolumeLocked(Hw, 1);
    } else if (Channel == 0 || Channel == 1) {
        Hw->VolFixedDb[Channel] = LevelFixedDb;
        CsApplyChannelVolumeLocked(Hw, Channel);
    }
    uint32_t rL = ComputeCsAmpCtrl(Hw->VolFixedDb[0], Hw->Muted[0]);
    uint32_t rR = ComputeCsAmpCtrl(Hw->VolFixedDb[1], Hw->Muted[1]);
    LONG vL = Hw->VolFixedDb[0], vR = Hw->VolFixedDb[1];
    BOOLEAN mL = Hw->Muted[0], mR = Hw->Muted[1];
    UnlockMutex(&Hw->I2cLock);

#if QCOMAUD_VERBOSE_LOG
    if (InterlockedIncrement(&Hw->VolLogCount) <= 80L) {
        ULONG aL = (vL < 0) ? (ULONG)(-vL) : (ULONG)vL;
        ULONG aR = (vR < 0) ? (ULONG)(-vR) : (ULONG)vR;
        QcomAudLogFmt("[VOL] ch=%ld L=%s%u.%02u(m=%d reg=0x%04x) R=%s%u.%02u(m=%d reg=0x%04x)\r\n",
                      Channel,
                      (vL < 0) ? "-" : "", aL >> 16, ((aL & 0xFFFFU) * 100U) >> 16, mL ? 1 : 0, rL,
                      (vR < 0) ? "-" : "", aR >> 16, ((aR & 0xFFFFU) * 100U) >> 16, mR ? 1 : 0, rR);
        QcomAudLogFlush();
    }
#else
    UNREFERENCED_PARAMETER(rL); UNREFERENCED_PARAMETER(rR);
    UNREFERENCED_PARAMETER(vL); UNREFERENCED_PARAMETER(vR);
    UNREFERENCED_PARAMETER(mL); UNREFERENCED_PARAMETER(mR);
#endif
}

BOOLEAN QcomAudHwGetMute(QCOM_AUD_HW *Hw, LONG Channel) {
    if (!Hw) return FALSE;
    int idx = (Channel == 1) ? 1 : 0;
    return Hw->Muted[idx];
}

VOID QcomAudHwSetMute(QCOM_AUD_HW *Hw, LONG Channel, BOOLEAN Muted) {
    if (!Hw) return;
    LockMutex(&Hw->I2cLock);
    if (Channel < 0) {
        Hw->Muted[0] = Muted;
        Hw->Muted[1] = Muted;
        CsApplyChannelVolumeLocked(Hw, 0);
        CsApplyChannelVolumeLocked(Hw, 1);
    } else if (Channel == 0 || Channel == 1) {
        Hw->Muted[Channel] = Muted;
        CsApplyChannelVolumeLocked(Hw, Channel);
    }
    uint32_t rL = ComputeCsAmpCtrl(Hw->VolFixedDb[0], Hw->Muted[0]);
    uint32_t rR = ComputeCsAmpCtrl(Hw->VolFixedDb[1], Hw->Muted[1]);
    BOOLEAN mL = Hw->Muted[0], mR = Hw->Muted[1];
    UnlockMutex(&Hw->I2cLock);

#if QCOMAUD_VERBOSE_LOG
    if (InterlockedIncrement(&Hw->VolLogCount) <= 80L) {
        QcomAudLogFmt("[MUTE] ch=%ld L=%d(reg=0x%04x) R=%d(reg=0x%04x)\r\n",
                      Channel, mL ? 1 : 0, rL, mR ? 1 : 0, rR);
        QcomAudLogFlush();
    }
#else
    UNREFERENCED_PARAMETER(rL); UNREFERENCED_PARAMETER(rR);
    UNREFERENCED_PARAMETER(mL); UNREFERENCED_PARAMETER(mR);
#endif
}

/* ============================================================================
 * Linux-Mainline 1:1 Microphone Capture Engine
 *   WCD9380 (AMIC1/5 -> ADC1/4) -> SoundWire TX (0x6d30000) ->
 *   LPASS TX Macro (0x6ae0000 DEC0/DEC1) -> AudioReach TX_CODEC_DMA_TX_3 ->
 *   CODEC_DMA_SOURCE (0x07001024) -> PCM_CNV (0x07001003) -> RD_SHARED_MEM_EP (0x07001001)
 * ========================================================================== */
static volatile uint8_t *MicRegionBase(QCOM_AUD_HW *Hw, int region) {
    switch (region) {
    case QMIC_REG_TLMM:     return Hw->Tlmm;
    case QMIC_REG_LPI_TLMM: return Hw->LpiTlmm;
    case QMIC_REG_LPI_SLEW: return Hw->LpiSlew;
    case QMIC_REG_VA_MACRO: return Hw->VaMacro;
    case QMIC_REG_TX_MACRO: return Hw->TxMacro;
    case QMIC_REG_SWR_TX:   return Hw->SwrTx;
    default:                return NULL;
    }
}

static uint32_t MicIoRd32(void *ctx, int region, uint32_t off) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    volatile uint8_t *b = MicRegionBase(Hw, region);
    return b ? Rd32(b, off) : 0U;
}

static void MicIoWr32(void *ctx, int region, uint32_t off, uint32_t val) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    volatile uint8_t *b = MicRegionBase(Hw, region);
    if (b) Wr32(b, off, val);
}

static void MicIoDelayUs(void *ctx, uint32_t us) {
    UNREFERENCED_PARAMETER(ctx);
    KeStallExecutionProcessor(us);
}

static void MicIoDelayMs(void *ctx, uint32_t ms) {
    UNREFERENCED_PARAMETER(ctx);
    SleepMs(ms);
}

static int MicIoPrmClk(void *ctx, uint32_t clkId, uint32_t freqHz, int enable) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)ctx;
    if (!Hw || !Hw->Glink.active) return -1;
    BOOLEAN en = enable ? TRUE : FALSE;
    BOOLEAN ok = FALSE;
    if (clkId == QMIC_PRM_CLK_MACRO) {
        /* Linux q6prm-clocks.c: LPASS_HW_MACRO_VOTE -> PARAM_ID_RSC_HW_CORE (0x08001032), Q6PRM_HW_CORE_ID_LPASS=1 */
        ok = PrmHwCoreReq(&Hw->Glink, PARAM_ID_RSC_HW_CORE, 1U, en);
    } else if (clkId == QMIC_PRM_CLK_DCODEC) {
        /* Linux q6prm-clocks.c: LPASS_HW_DCODEC_VOTE -> PARAM_ID_RSC_HW_CORE (0x08001032), Q6PRM_HW_CORE_ID_DCODEC=2 */
        ok = PrmHwCoreReq(&Hw->Glink, PARAM_ID_RSC_HW_CORE, 2U, en);
    } else {
        /* Linux q6prm.h: Q6PRM_LPASS_CLK_ID_TX_CORE_MCLK (0x30C) @ 19.2 MHz via PARAM_ID_RSC_AUDIO_HW_CLK */
        ok = PrmAudioClkReq(&Hw->Glink, clkId, freqHz, en);
    }
    QcomAudLogFmt("[MIC] PRM clk=0x%x freq=%u en=%d -> %s\r\n", clkId, freqHz, enable, ok ? "OK" : "FAIL");
    QcomAudLogFlush();
    return ok ? 0 : -1;
}

static void MicIoLog(void *ctx, const char *msg) {
    UNREFERENCED_PARAMETER(ctx);
    if (msg) {
        QcomAudLogFmt("[MIC] %s\r\n", msg);
        QcomAudLogFlush();
    }
}

static VOID MicEnsureCtxInitLocked(QCOM_AUD_HW *Hw) {
    if (Hw->Mic.io.rd32) return;
    QCOM_MIC_IO io;
    io.ctx      = Hw;
    io.rd32     = MicIoRd32;
    io.wr32     = MicIoWr32;
    io.delay_us = MicIoDelayUs;
    io.delay_ms = MicIoDelayMs;
    io.prm_clk  = MicIoPrmClk;
    io.log_fn   = MicIoLog;
    qcom_mic_init_ctx(&Hw->Mic, &io);
}

static BOOLEAN TryCapGraphOpen(GLINK_CTX *g) {
    uint8_t *buf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 1024U, QCOM_AUDIO_TAG);
    if (!buf) return FALSE;
    uint32_t o = 16U;

    /* 1. SubGraph config: SG_CAP_STREAM_ID (TX=1) & SG_CAP_DEV_ID (TX=1) */
    uint32_t sgStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_SUB_GRAPH_CONFIG);
    uint32_t sgPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    uint32_t sgs[2] = { SG_CAP_STREAM_ID, SG_CAP_DEV_ID };
    for (int i = 0; i < 2; i++) {
        o = PutU32(buf, o, sgs[i]); o = PutU32(buf, o, 3U);
        o = PutProp(buf, o, APM_SG_PROP_PERF_MODE,   2U /* LOW_LATENCY */);
        o = PutProp(buf, o, APM_SG_PROP_DIRECTION,   1U /* TX */);
        o = PutProp(buf, o, APM_SG_PROP_SCENARIO_ID, 2U /* RECORD */);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, sgPsizeOff, o - sgStart - 16U);

    /* 2. Container config: CONT_CAP_STREAM_ID (GC, pos=1) & CONT_CAP_DEV_ID (GC, pos=4) */
    uint32_t cStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_CONTAINER_CONFIG);
    uint32_t cPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    for (int i = 0; i < 2; i++) {
        o = PutU32(buf, o, (i == 0) ? CONT_CAP_STREAM_ID : CONT_CAP_DEV_ID);
        o = PutU32(buf, o, 4U);
        o = PutU32(buf, o, APM_CONT_PROP_CAP_LIST); o = PutU32(buf, o, 8U);
        o = PutU32(buf, o, 1U); o = PutU32(buf, o, APM_CONTAINER_TYPE_ID_GC);
        o = PutProp(buf, o, APM_CONT_PROP_GRAPH_POS,   (i == 0) ? 1U : 4U);
        o = PutProp(buf, o, APM_CONT_PROP_STACK_SIZE,  8192U);
        o = PutProp(buf, o, APM_CONT_PROP_PROC_DOMAIN, 2U /* ADSP */);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, cPsizeOff, o - cStart - 16U);

    /* 3. Module list: DEV=[CODEC_DMA_SOURCE], STREAM=[PCM_CNV, RD_SHARED_MEM_EP] */
    uint32_t mlStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_LIST);
    uint32_t mlPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, SG_CAP_DEV_ID);    o = PutU32(buf, o, CONT_CAP_DEV_ID);    o = PutU32(buf, o, 1U);
    o = PutU32(buf, o, AR_MODULE_ID_CODEC_DMA_SOURCE); o = PutU32(buf, o, MIID_CAP_DMA_SRC);
    o = PutU32(buf, o, SG_CAP_STREAM_ID); o = PutU32(buf, o, CONT_CAP_STREAM_ID); o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, MODULE_ID_PCM_CNV);             o = PutU32(buf, o, MIID_CAP_PCM_CNV);
    o = PutU32(buf, o, AR_MODULE_ID_RD_SHARED_MEM_EP); o = PutU32(buf, o, MIID_CAP_RD_SHMEM);
    o = (o + 7U) & ~7U;
    PutU32(buf, mlPsizeOff, o - mlStart - 16U);

    /* 4. Module port properties */
    uint32_t mpStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_PROP);
    uint32_t mpPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 3U);
    static const uint32_t miids[3] = { MIID_CAP_DMA_SRC, MIID_CAP_PCM_CNV, MIID_CAP_RD_SHMEM };
    static const uint32_t maxIp[3] = { 0U, 1U, 1U };
    static const uint32_t maxOp[3] = { 1U, 1U, 0U };
    for (int i = 0; i < 3; i++) {
        o = PutU32(buf, o, miids[i]); o = PutU32(buf, o, 1U);
        o = PutU32(buf, o, APM_MOD_PROP_PORT_INFO); o = PutU32(buf, o, 8U);
        o = PutU32(buf, o, maxIp[i]); o = PutU32(buf, o, maxOp[i]);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, mpPsizeOff, o - mpStart - 16U);

    /* 5. Module connections: CODEC_DMA_SOURCE(out 1) -> PCM_CNV(in 2), PCM_CNV(out 1) -> RD_SHMEM(in 2) */
    uint32_t mcStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_CONN);
    uint32_t mcPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, MIID_CAP_DMA_SRC); o = PutU32(buf, o, 1U); o = PutU32(buf, o, MIID_CAP_PCM_CNV);  o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, MIID_CAP_PCM_CNV); o = PutU32(buf, o, 1U); o = PutU32(buf, o, MIID_CAP_RD_SHMEM); o = PutU32(buf, o, 2U);
    o = (o + 7U) & ~7U;
    PutU32(buf, mcPsizeOff, o - mcStart - 16U);

    PutU32(buf, 12U, o - 16U);
    BOOLEAN ok = GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x30U,
                             APM_CMD_GRAPH_OPEN, buf, o, 0U);
    ExFreePoolWithTag(buf, QCOM_AUDIO_TAG);
    return ok;
}

static BOOLEAN ArOpenAndStartCaptureGraph(GLINK_CTX *g, uint64_t dspDmaAddr, uint32_t allocSz, uint32_t *outMemHandle) {
    if (!TryCapGraphOpen(g)) {
        QcomAudLogFmt("[MIC] AR CAPTURE GRAPH_OPEN failed\r\n");
        return FALSE;
    }

    uint8_t mp[20]; RtlZeroMemory(mp, sizeof(mp));
    uint16_t pool = 3U, nreg = 1U; uint32_t propf = 0U;
    uint32_t paLo = (uint32_t)(dspDmaAddr & 0xFFFFFFFFULL), paHi = (uint32_t)(dspDmaAddr >> 32);
    RtlCopyMemory(mp + 0, &pool, 2); RtlCopyMemory(mp + 2, &nreg, 2); RtlCopyMemory(mp + 4, &propf, 4);
    RtlCopyMemory(mp + 8, &paLo, 4); RtlCopyMemory(mp + 12, &paHi, 4); RtlCopyMemory(mp + 16, &allocSz, 4);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x31U,
                     APM_CMD_SHARED_MEM_MAP_REGIONS, mp, sizeof(mp), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS) ||
        g->rsp_pay_len < 4U) {
        QcomAudLogFmt("[MIC] AR CAPTURE SHARED_MEM_MAP failed\r\n");
        return FALSE;
    }
    *outMemHandle = Le32(g->rsp_pay);

    /* Configure CODEC_DMA_SOURCE: HW_EP_MF_CFG + HW_EP_FS_FACTOR + CODEC_DMA_INTF_CFG + POWER_MODE */
    uint8_t cfg[160]; RtlZeroMemory(cfg, sizeof(cfg));
    uint32_t k = 16U;
    k = PutU32(cfg, k, MIID_CAP_DMA_SRC); k = PutU32(cfg, k, PARAM_ID_HW_EP_MF_CFG);
    k = PutU32(cfg, k, 16U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, QCOMAUD_SAMPLE_RATE);
    k = PutU16(cfg, k, 16U); k = PutU16(cfg, k, 2U);
    k = PutU32(cfg, k, 1U /* DATA_FORMAT_FIXED_POINT */); k += 4U;

    k = PutU32(cfg, k, MIID_CAP_DMA_SRC); k = PutU32(cfg, k, PARAM_ID_HW_EP_FS_FACTOR);
    k = PutU32(cfg, k, 8U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, 1U); k += 4U;

    k = PutU32(cfg, k, MIID_CAP_DMA_SRC); k = PutU32(cfg, k, AR_PARAM_ID_CODEC_DMA_INTF_CFG);
    k = PutU32(cfg, k, 16U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, AR_LPAIF_INTF_TYPE_RXTX); /* 1 = RXTX */
    k = PutU32(cfg, k, AR_CODEC_DMA_TX_3_INDEX); /* 4 = TX_CODEC_DMA_TX_3 */
    k = PutU32(cfg, k, 0x03U);                   /* DEC0 + DEC1 */
    k += 4U;

    k = PutU32(cfg, k, MIID_CAP_DMA_SRC); k = PutU32(cfg, k, AR_PARAM_ID_HW_EP_POWER_MODE_CFG);
    k = PutU32(cfg, k, 8U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, 0U); k += 4U;
    PutU32(cfg, 12U, k - 16U);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, CLIENT_GPR_PORT, 0x32U, APM_CMD_SET_CFG, cfg, k, 0U)) {
        QcomAudLogFmt("[MIC] AR CODEC_DMA_SOURCE SET_CFG failed\r\n");
        return FALSE;
    }

    /* Configure PCM_CNV output format (48kHz 16-bit 2ch interleaved) & RD_SH_MEM_EP cfg */
    uint8_t pfmt[96]; RtlZeroMemory(pfmt, sizeof(pfmt));
    k = 16U;
    k = PutU32(pfmt, k, MIID_CAP_PCM_CNV); k = PutU32(pfmt, k, PARAM_ID_PCM_OUTPUT_FORMAT_CFG);
    k = PutU32(pfmt, k, 32U); k = PutU32(pfmt, k, 0U);
    k = PutU32(pfmt, k, 1U); k = PutU32(pfmt, k, MEDIA_FMT_ID_PCM); k = PutU32(pfmt, k, 20U);
    k = PutU16(pfmt, k, 16U); k = PutU16(pfmt, k, 1U); k = PutU16(pfmt, k, 16U); k = PutU16(pfmt, k, 15U);
    k = PutU16(pfmt, k, 1U);  k = PutU16(pfmt, k, 1U /* PCM_INTERLEAVED */); k = PutU16(pfmt, k, 0U); k = PutU16(pfmt, k, 2U);
    pfmt[k++] = 1U; pfmt[k++] = 2U; k += 2U;

    k = PutU32(pfmt, k, MIID_CAP_RD_SHMEM); k = PutU32(pfmt, k, AR_PARAM_ID_RD_SH_MEM_CFG);
    k = PutU32(pfmt, k, 8U); k = PutU32(pfmt, k, 0U);
    k = PutU32(pfmt, k, 480U /* num_frames_per_buffer = 10ms @ 48kHz */);
    k = PutU32(pfmt, k, 0U /* metadata_control_flags */);
    PutU32(pfmt, 12U, k - 16U);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, CLIENT_GPR_PORT, 0x33U, APM_CMD_SET_CFG, pfmt, k, 0U)) {
        QcomAudLogFmt("[MIC] AR PCM_CNV/RD_SHMEM SET_CFG failed\r\n");
        return FALSE;
    }

    uint8_t gm2[48]; RtlZeroMemory(gm2, sizeof(gm2));
    PutU32(gm2, 12U, 32U);
    PutU32(gm2, 16U, APM_MODULE_INSTANCE_ID); PutU32(gm2, 20U, APM_PARAM_ID_SUB_GRAPH_LIST); PutU32(gm2, 24U, 16U);
    PutU32(gm2, 32U, 2U); PutU32(gm2, 36U, SG_CAP_STREAM_ID); PutU32(gm2, 40U, SG_CAP_DEV_ID);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x34U, APM_CMD_GRAPH_PREPARE, gm2, 48U, 0U) ||
        !GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x35U, APM_CMD_GRAPH_START, gm2, 48U, 0U)) {
        QcomAudLogFmt("[MIC] AR CAPTURE PREPARE/START failed\r\n");
        return FALSE;
    }
    return TRUE;
}

static VOID ArStopAndCloseCaptureGraph(GLINK_CTX *g, uint32_t memHandle) {
    uint8_t gm2[48]; RtlZeroMemory(gm2, sizeof(gm2));
    PutU32(gm2, 12U, 32U);
    PutU32(gm2, 16U, APM_MODULE_INSTANCE_ID); PutU32(gm2, 20U, APM_PARAM_ID_SUB_GRAPH_LIST); PutU32(gm2, 24U, 16U);
    PutU32(gm2, 32U, 2U); PutU32(gm2, 36U, SG_CAP_STREAM_ID); PutU32(gm2, 40U, SG_CAP_DEV_ID);
    (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x3EU, APM_CMD_GRAPH_STOP, gm2, 48U, 0U);
    (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x3FU, APM_CMD_GRAPH_CLOSE, gm2, 48U, 0U);
    if (memHandle != 0U) {
        (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x40U,
                          APM_CMD_SHARED_MEM_UNMAP_REGIONS, &memHandle, 4U, 0U);
    }
}

static BOOLEAN ArSubmitCapBuffer(QCOM_AUD_HW *Hw, uint32_t stageOff, uint32_t sz, uint32_t tok) {
    uint64_t bpa = Hw->CapStageDmaAddr + (uint64_t)stageOff;
    uint8_t db[32]; RtlZeroMemory(db, sizeof(db));
    uint32_t blo = (uint32_t)bpa, bhi = (uint32_t)(bpa >> 32);
    RtlCopyMemory(db + 0,  &blo, 4);
    RtlCopyMemory(db + 4,  &bhi, 4);
    RtlCopyMemory(db + 8,  &Hw->CapMemHandle, 4);
    RtlCopyMemory(db + 12, &sz, 4);

    uint8_t gp[56];
    uint32_t hdr0 = (6U << 4) | (56U << 8);
    uint32_t sp = CLIENT_GPR_PORT, dp = MIID_CAP_RD_SHMEM;
    uint32_t op = AR_DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2;
    RtlCopyMemory(gp + 0,  &hdr0, 4);
    gp[4] = GPR_DOMAIN_ADSP; gp[5] = GPR_DOMAIN_APPS; gp[6] = 0; gp[7] = 0;
    RtlCopyMemory(gp + 8,  &sp, 4);
    RtlCopyMemory(gp + 12, &dp, 4);
    RtlCopyMemory(gp + 16, &tok, 4);
    RtlCopyMemory(gp + 20, &op, 4);
    RtlCopyMemory(gp + 24, db, 32U);
    return GlinkSendData(&Hw->Glink, gp, sizeof(gp));
}

static VOID SignalCapNotifyEvents(QCOM_AUD_HW *Hw) {
    KIRQL irql;
    KeAcquireSpinLock(&Hw->CapEventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->CapNotifyEvents[i]) {
            KeSetEvent(Hw->CapNotifyEvents[i], IO_NO_INCREMENT, FALSE);
        }
    }
    KeReleaseSpinLock(&Hw->CapEventLock, irql);
}

/* WaveRT exposes offsets in the cyclic buffer. Keep the absolute count for
 * period accounting, including a partial first DSP completion and resume. */
static uint32_t CapRingOffset(uint64_t total, uint32_t ringBytes) {
    return ringBytes ? (uint32_t)(total % ringBytes) : 0U;
}

static int CapValidPcm(uint32_t off, uint32_t bytes, uint32_t slotBytes) {
    return bytes && off < slotBytes && bytes <= slotBytes - off &&
           (off % QCOMAUD_BLOCK_ALIGN) == 0U && (bytes % QCOMAUD_BLOCK_ALIGN) == 0U;
}

static VOID QcomAudCapPumpThreadProc(PVOID Context) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)Context;
    KeSetPriorityThread(KeGetCurrentThread(), HIGH_PRIORITY);

    while (!InterlockedCompareExchange(&Hw->CapPumpTerminate, 0, 0)) {
        (void)KeWaitForSingleObject(&Hw->CapPumpWakeEvent, Executive, KernelMode, FALSE, NULL);
        if (InterlockedCompareExchange(&Hw->CapPumpTerminate, 0, 0)) break;
        if (!InterlockedCompareExchange(&Hw->CapStreamActive, 0, 0)) continue;

        if (InterlockedCompareExchange(&Hw->CapStreamStopReq, 0, 0)) {
            KeSetEvent(&Hw->CapPumpIdleEvent, IO_NO_INCREMENT, FALSE);
            continue;
        }
        PVOID waits[2] = { &Hw->CapPumpStopEvent, &Hw->CapPumpTickEvent };
        C_ASSERT(4U * QCOMAUD_10MS_BYTES <= QCOMAUD_CAP_STAGE_BYTES);
        uint32_t slotSz = QCOMAUD_10MS_BYTES; /* 1920 bytes = 10ms @ 48kHz 16-bit stereo */
        uint32_t nSlots = 4U;
        uint32_t tokBase = 0x7000U;
        uint32_t doneOk = 0U, nonZero = 0U;
        int32_t  peakAbs = 0;
        uint32_t invalid = 0U, shortDone = 0U;
        const uint32_t period = Hw->CapPeriodBytes ? Hw->CapPeriodBytes : slotSz;

        /* Pre-queue 4 read buffers into ADSP RD_SHARED_MEM_EP */
        for (uint32_t s = 0; s < nSlots; s++) {
            if (InterlockedCompareExchange(&Hw->CapStreamStopReq, 0, 0)) break;
            uint32_t off = s * slotSz;
            RtlZeroMemory(Hw->CapStageVa + off, slotSz);
            QcomCleanCacheRange(Hw->CapStageVa + off, slotSz);
            (void)ArSubmitCapBuffer(Hw, off, slotSz, tokBase + s);
        }

        while (InterlockedCompareExchange(&Hw->CapStreamActive, 0, 0) &&
               !InterlockedCompareExchange(&Hw->CapStreamStopReq, 0, 0) &&
               !InterlockedCompareExchange(&Hw->CapPumpTerminate, 0, 0)) {
            GlinkPollOnce(&Hw->Glink);
            BOOLEAN gotAny = FALSE;
            uint32_t addrLo = 0U, dataSz = 0U, dataOff = 0U, rtok = 0U;
            while (!InterlockedCompareExchange(&Hw->CapStreamStopReq, 0, 0) &&
                   GlinkPopCapDone(&Hw->Glink, &addrLo, &dataSz, &dataOff, &rtok)) {
                gotAny = TRUE;
                /* The returned address identifies the queued slot. Never alias an
                 * unknown token to slot zero or replay old PCM on empty DONE. */
                uint32_t stageOff = addrLo - (uint32_t)Hw->CapStageDmaAddr;
                if (stageOff >= nSlots * slotSz || stageOff % slotSz != 0U) {
                    invalid++;
                    continue;
                }
                uint32_t slotIdx = stageOff / slotSz;
                if (!CapValidPcm(dataOff, dataSz, slotSz)) {
                    invalid++;
                    (void)ArSubmitCapBuffer(Hw, stageOff, slotSz, tokBase + slotIdx);
                    continue;
                }
                doneOk++;
                if (dataSz < slotSz) shortDone++;

                /* AllocContig36 maps this buffer MmNonCached. Order DSP reads
                 * after the completion before publishing the WaveRT cursor. */
                KeMemoryBarrier();
                const int16_t *pcm = (const int16_t *)(Hw->CapStageVa + stageOff + dataOff);
                uint32_t nsamp = dataSz / 2U;
                for (uint32_t k = 0; k < nsamp; k++) {
                    int32_t v = (int32_t)pcm[k];
                    int32_t av = (v < 0) ? -v : v;
                    if (av > 0) nonZero++;
                    if (av > peakAbs) peakAbs = av;
                }

                /* Copy into WaveRT Capture ring buffer (wrap-safe) */
                if (Hw->CapRingVa && Hw->CapRingSize > 0U) {
                    uint64_t wpos = (uint64_t)Hw->CapWriteBytes;
                    uint32_t ringOff = CapRingOffset(wpos, Hw->CapRingSize);
                    uint32_t first = Hw->CapRingSize - ringOff;
                    if (first >= dataSz) {
                        RtlCopyMemory(Hw->CapRingVa + ringOff, Hw->CapStageVa + stageOff + dataOff, dataSz);
                    } else {
                        RtlCopyMemory(Hw->CapRingVa + ringOff, Hw->CapStageVa + stageOff + dataOff, first);
                        RtlCopyMemory(Hw->CapRingVa, Hw->CapStageVa + stageOff + dataOff + first, dataSz - first);
                    }
                    KIRQL irql;
                    KeAcquireSpinLock(&Hw->CapPosLock, &irql);
                    Hw->CapWriteBytes += (LONG64)dataSz;
                    Hw->CapLastDoneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
                    KeReleaseSpinLock(&Hw->CapPosLock, irql);

                    if (wpos / period != (wpos + dataSz) / period) {
                        SignalCapNotifyEvents(Hw);
                    }
                }

                /* Re-queue this slot immediately back to ADSP */
                (void)ArSubmitCapBuffer(Hw, stageOff, slotSz, tokBase + slotIdx);
            }
            if (!gotAny) {
                LARGE_INTEGER sl;
                /* Auto-reset tick retains an IRQ arriving between poll and wait.
                 * Keep the 2 ms fallback for systems with missing LPASS IRQs. */
                sl.QuadPart = -20000LL;
                (void)KeWaitForMultipleObjects(2U, waits, WaitAny, Executive, KernelMode, FALSE, &sl, NULL);
            }
        }

        QcomAudLogFmt("[MIC] Capture pump stopped (rd_done_ok=%u rd_err=%u bytes=%lld peak=%d nonzero=%u short=%u invalid=%u)\r\n",
                      doneOk, Hw->Glink.rd_done_err_cnt, Hw->CapWriteBytes, peakAbs, nonZero, shortDone, invalid);
        KeSetEvent(&Hw->CapPumpIdleEvent, IO_NO_INCREMENT, FALSE);
        QcomAudLogFlush();
    }
    PsTerminateSystemThread(STATUS_SUCCESS);
}

NTSTATUS QcomAudHwCapAttachRing(
    QCOM_AUD_HW *Hw,
    PVOID        RingVa,
    ULONGLONG    RingPa,
    ULONG        RingSize,
    ULONG        AllocSize,
    ULONG        NotificationCount,
    ULONG       *OutFifoBytes
) {
    if (!Hw || !RingVa || RingSize == 0U) return STATUS_INVALID_PARAMETER;
    LockMutex(&Hw->CtrlLock);
    Hw->CapRingVa      = (uint8_t *)RingVa;
    Hw->CapRingPa      = RingPa;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->CapPosLock, &irql);
    Hw->CapRingSize    = RingSize;
    Hw->CapWriteBytes  = 0LL;
    KeReleaseSpinLock(&Hw->CapPosLock, irql);
    Hw->CapAllocSize   = AllocSize;
    Hw->CapNotifyCount = (NotificationCount > 0U) ? NotificationCount : 2U;
    Hw->CapPeriodBytes = RingSize / Hw->CapNotifyCount;
    if (Hw->CapPeriodBytes < QCOMAUD_10MS_BYTES) Hw->CapPeriodBytes = QCOMAUD_10MS_BYTES;
    UnlockMutex(&Hw->CtrlLock);
    if (OutFifoBytes) *OutFifoBytes = QCOMAUD_HW_FIFO_BYTES;
#if QCOMAUD_VERBOSE_LOG
    QcomAudLogFmt("[MIC] CapAttachRing va=%p sz=%u notif=%u period=%u fifo=%u\r\n",
                  RingVa, RingSize, Hw->CapNotifyCount, Hw->CapPeriodBytes, QCOMAUD_HW_FIFO_BYTES);
    QcomAudLogFlush();
#endif
    return STATUS_SUCCESS;
}

VOID QcomAudHwCapDetachRing(QCOM_AUD_HW *Hw) {
    if (!Hw) return;
    QcomAudHwCapStopStream(Hw, TRUE);
    LockMutex(&Hw->CtrlLock);
    Hw->CapRingVa   = NULL;
    Hw->CapRingPa   = 0ULL;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->CapPosLock, &irql);
    Hw->CapRingSize = 0U;
    KeReleaseSpinLock(&Hw->CapPosLock, irql);
    UnlockMutex(&Hw->CtrlLock);
}

NTSTATUS QcomAudHwCapStartStream(QCOM_AUD_HW *Hw) {
    if (!Hw) return STATUS_INVALID_PARAMETER;
    if (!Hw->CapPumpThreadObj || !Hw->CapStageVa || !Hw->CapStageDmaAddr ||
        Hw->CapStageSize < 4U * QCOMAUD_10MS_BYTES || !Hw->CapRingVa ||
        Hw->CapRingSize < QCOMAUD_10MS_BYTES) return STATUS_DEVICE_NOT_READY;
    if (InterlockedCompareExchange(&Hw->CapStreamActive, 0, 0)) return STATUS_SUCCESS;

    LockMutex(&Hw->CtrlLock);
    if (InterlockedCompareExchange(&Hw->CapStreamActive, 0, 0)) {
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_SUCCESS;
    }
    if (!EnsureAdspReadyLocked(Hw)) {
        UnlockMutex(&Hw->CtrlLock);
        QcomAudLogFmt("[MIC] CapStart: ADSP not ready\r\n");
        QcomAudLogFlush();
        return STATUS_DEVICE_NOT_READY;
    }
    if (!qaud_shared_res_acquire(&Hw->SmmuRes, QAUD_RES_CLIENT_CAPTURE, QaudSmmuEnableCb, Hw)) {
        UnlockMutex(&Hw->CtrlLock);
        QcomAudLogFmt("[MIC] CapStart: APPS-SMMU Audio map failed\r\n");
        QcomAudLogFlush();
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    MicEnsureCtxInitLocked(Hw);
    if (!qaud_shared_res_acquire(&Hw->LpassCoreRes, QAUD_RES_CLIENT_CAPTURE, QaudLpassCoreEnableCb, Hw)) {
        qaud_shared_res_release(&Hw->SmmuRes, QAUD_RES_CLIENT_CAPTURE, QaudSmmuDisableCb, Hw);
        UnlockMutex(&Hw->CtrlLock);
        QcomAudLogFmt("[MIC] CapStart: PRM LPASS_CORE enable failed\r\n");
        QcomAudLogFlush();
        return STATUS_IO_DEVICE_ERROR;
    }
    int mrc = qcom_mic_hw_start(&Hw->Mic);
    if (mrc != 0 || QCOMAUD_VERBOSE_LOG) {
        QcomAudLogFmt("[MIC] qcom_mic_hw_start rc=%d swrm=0x%08x wcd_dev=%u efuse=0x%02x bank=%u "
                      "(link5064=0x%x link4064=0x%x comp14=0x%x cfg04=0x%x ee18=0x%x clk5060=0x%x mcp4c=0x%x slv90=0x%x int5000=0x%x)\r\n",
                      mrc, Hw->Mic.swrm_version, Hw->Mic.wcd_dev_num, Hw->Mic.wcd_efuse_id, Hw->Mic.cur_bank,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x5064U) : 0U,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x4064U) : 0U,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x0014U) : 0U,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x0004U) : 0U,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x0018U) : 0U,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x5060U) : 0U,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x104CU) : 0U,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x1090U) : 0U,
                      Hw->SwrTx ? Rd32(Hw->SwrTx, 0x5000U) : 0U);
        QcomAudLogFlush();
    }
    if (mrc != 0) {
        qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_CAPTURE, QaudLpassCoreDisableCb, Hw);
        qaud_shared_res_release(&Hw->SmmuRes, QAUD_RES_CLIENT_CAPTURE, QaudSmmuDisableCb, Hw);
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_IO_DEVICE_ERROR;
    }

    GlinkLockAcquire(&Hw->Glink);
    Hw->Glink.rd_done_head = 0U;
    Hw->Glink.rd_done_tail = 0U;
    Hw->Glink.rd_done_cnt  = 0U;
    Hw->Glink.rd_done_err_cnt = 0U;
    GlinkLockRelease(&Hw->Glink);

    if (!ArOpenAndStartCaptureGraph(&Hw->Glink, Hw->CapStageDmaAddr, Hw->CapStageSize, &Hw->CapMemHandle)) {
        qcom_mic_hw_stop(&Hw->Mic);
        qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_CAPTURE, QaudLpassCoreDisableCb, Hw);
        qaud_shared_res_release(&Hw->SmmuRes, QAUD_RES_CLIENT_CAPTURE, QaudSmmuDisableCb, Hw);
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_IO_DEVICE_ERROR;
    }
    Hw->CapGraphOpen = TRUE;

    InterlockedExchange(&Hw->CapStreamStopReq, 0);
    /* Publish busy before waking the worker so an immediate STOP waits for it. */
    KeClearEvent(&Hw->CapPumpIdleEvent);
    KeClearEvent(&Hw->CapPumpTickEvent);
    KeClearEvent(&Hw->CapPumpStopEvent);
    InterlockedExchange(&Hw->CapStreamActive, 1);
    KeSetEvent(&Hw->CapPumpWakeEvent, IO_NO_INCREMENT, FALSE);
    UnlockMutex(&Hw->CtrlLock);

#if QCOMAUD_VERBOSE_LOG
    QcomAudLogFmt("[MIC] Capture stream STARTED (TX_CODEC_DMA_TX_3 memH=0x%x)\r\n", Hw->CapMemHandle);
    QcomAudLogFlush();
#endif
    return STATUS_SUCCESS;
}

VOID QcomAudHwCapStopStream(QCOM_AUD_HW *Hw, BOOLEAN ResetPosition) {
    if (!Hw) return;
    LockMutex(&Hw->CtrlLock);
    if (InterlockedCompareExchange(&Hw->CapStreamActive, 0, 0)) {
        InterlockedExchange(&Hw->CapStreamStopReq, 1);
        /* WakeEvent belongs to START. Signalling it again here can pre-queue
         * a second batch of DSP reads while the graph is closing. */
        KeSetEvent(&Hw->CapPumpStopEvent, IO_NO_INCREMENT, FALSE);
        (void)KeWaitForSingleObject(&Hw->CapPumpIdleEvent, Executive, KernelMode, FALSE, NULL);
        InterlockedExchange(&Hw->CapStreamActive, 0);
    }
    if (Hw->CapGraphOpen) {
        ArStopAndCloseCaptureGraph(&Hw->Glink, Hw->CapMemHandle);
        Hw->CapGraphOpen = FALSE;
        Hw->CapMemHandle = 0U;
    }
    if (Hw->Mic.streaming) {
        qcom_mic_hw_stop(&Hw->Mic);
    }
    qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_CAPTURE, QaudLpassCoreDisableCb, Hw);
    qaud_shared_res_release(&Hw->SmmuRes, QAUD_RES_CLIENT_CAPTURE, QaudSmmuDisableCb, Hw);
    if (ResetPosition) {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->CapPosLock, &irql);
        Hw->CapWriteBytes = 0LL;
        KeReleaseSpinLock(&Hw->CapPosLock, irql);
    }
    UnlockMutex(&Hw->CtrlLock);
}

VOID QcomAudHwCapGetPosition(QCOM_AUD_HW *Hw, ULONGLONG *OutWriteOffset, ULONGLONG *OutReadOffset) {
    if (!Hw) {
        if (OutWriteOffset) *OutWriteOffset = 0ULL;
        if (OutReadOffset)  *OutReadOffset  = 0ULL;
        return;
    }
    KIRQL irql;
    KeAcquireSpinLock(&Hw->CapPosLock, &irql);
    ULONGLONG w = CapRingOffset((uint64_t)Hw->CapWriteBytes, Hw->CapRingSize);
    KeReleaseSpinLock(&Hw->CapPosLock, irql);
    if (OutWriteOffset) *OutWriteOffset = w;
    if (OutReadOffset)  *OutReadOffset  = w;
}

NTSTATUS QcomAudHwCapRegisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event) {
    if (!Hw || !Event) return STATUS_INVALID_PARAMETER;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->CapEventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->CapNotifyEvents[i] == Event) {
            KeReleaseSpinLock(&Hw->CapEventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (!Hw->CapNotifyEvents[i]) {
            Hw->CapNotifyEvents[i] = Event;
            KeReleaseSpinLock(&Hw->CapEventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    KeReleaseSpinLock(&Hw->CapEventLock, irql);
    return STATUS_INSUFFICIENT_RESOURCES;
}

NTSTATUS QcomAudHwCapUnregisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event) {
    if (!Hw || !Event) return STATUS_INVALID_PARAMETER;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->CapEventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->CapNotifyEvents[i] == Event) {
            Hw->CapNotifyEvents[i] = NULL;
            KeReleaseSpinLock(&Hw->CapEventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    KeReleaseSpinLock(&Hw->CapEventLock, irql);
    return STATUS_NOT_FOUND;
}

LONG QcomAudHwCapGetVolume(QCOM_AUD_HW *Hw, LONG Channel) {
    if (!Hw) return QCOMAUD_MIC_VOL_DEFAULT_DB_FIXED;
    return Hw->CapVolFixedDb[(Channel == 1) ? 1 : 0];
}

VOID QcomAudHwCapSetVolume(QCOM_AUD_HW *Hw, LONG Channel, LONG LevelFixedDb) {
    if (!Hw) return;
    if (LevelFixedDb > QCOMAUD_MIC_VOL_MAX_DB_FIXED) LevelFixedDb = QCOMAUD_MIC_VOL_MAX_DB_FIXED;
    if (LevelFixedDb < QCOMAUD_MIC_VOL_MIN_DB_FIXED) LevelFixedDb = QCOMAUD_MIC_VOL_MIN_DB_FIXED;
    int8_t db = (int8_t)(LevelFixedDb / 65536);
    LockMutex(&Hw->CtrlLock);
    if (Channel < 0) {
        Hw->CapVolFixedDb[0] = LevelFixedDb;
        Hw->CapVolFixedDb[1] = LevelFixedDb;
        qcom_mic_set_gain(&Hw->Mic, 0, db);
        qcom_mic_set_gain(&Hw->Mic, 1, db);
    } else if (Channel == 0 || Channel == 1) {
        Hw->CapVolFixedDb[Channel] = LevelFixedDb;
        qcom_mic_set_gain(&Hw->Mic, Channel, db);
    }
    UnlockMutex(&Hw->CtrlLock);
}

BOOLEAN QcomAudHwCapGetMute(QCOM_AUD_HW *Hw, LONG Channel) {
    if (!Hw) return FALSE;
    return Hw->CapMuted[(Channel == 1) ? 1 : 0];
}

VOID QcomAudHwCapSetMute(QCOM_AUD_HW *Hw, LONG Channel, BOOLEAN Muted) {
    if (!Hw) return;
    LockMutex(&Hw->CtrlLock);
    if (Channel < 0) {
        Hw->CapMuted[0] = Muted;
        Hw->CapMuted[1] = Muted;
        qcom_mic_set_mute(&Hw->Mic, 0, Muted ? 1U : 0U);
        qcom_mic_set_mute(&Hw->Mic, 1, Muted ? 1U : 0U);
    } else if (Channel == 0 || Channel == 1) {
        Hw->CapMuted[Channel] = Muted;
        qcom_mic_set_mute(&Hw->Mic, Channel, Muted ? 1U : 0U);
    }
    UnlockMutex(&Hw->CtrlLock);
}

/* ============================================================================
 * DisplayPort Audio (SM8550 DP0) AudioReach Playback Engine
 * Graph: WR_SHARED_MEM_EP (0x6031) -> PCM_DEC (0x6032) -> PCM_CNV (0x6033)
 *        -> MODULE_ID_DISPLAY_PORT_SINK (0x07001069 / 0x6034)
 * ========================================================================== */
static BOOLEAN TryDpGraphOpenCfg(GLINK_CTX *g, uint32_t streamCap, uint32_t devCap, uint32_t devDir) {
    uint8_t *buf = (uint8_t *)ExAllocatePool2(POOL_FLAG_NON_PAGED, 1024U, QCOM_AUDIO_TAG);
    if (!buf) return FALSE;
    uint32_t o = 16U;

    uint32_t sgStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_SUB_GRAPH_CONFIG);
    uint32_t sgPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    uint32_t sgs[2]  = { SG_DP_STREAM_ID, SG_DP_DEV_ID };
    uint32_t dirs[2] = { 2U, devDir };
    for (int i = 0; i < 2; i++) {
        o = PutU32(buf, o, sgs[i]); o = PutU32(buf, o, 3U);
        o = PutProp(buf, o, APM_SG_PROP_PERF_MODE,   2U);
        o = PutProp(buf, o, APM_SG_PROP_DIRECTION,   dirs[i]);
        o = PutProp(buf, o, APM_SG_PROP_SCENARIO_ID, 1U);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, sgPsizeOff, o - sgStart - 16U);

    uint32_t cStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_CONTAINER_CONFIG);
    uint32_t cPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    uint32_t caps[2] = { streamCap, devCap };
    for (int i = 0; i < 2; i++) {
        o = PutU32(buf, o, (i == 0) ? CONT_DP_STREAM_ID : CONT_DP_DEV_ID);
        o = PutU32(buf, o, 4U);
        o = PutU32(buf, o, APM_CONT_PROP_CAP_LIST); o = PutU32(buf, o, 8U);
        o = PutU32(buf, o, 1U); o = PutU32(buf, o, caps[i]);
        o = PutProp(buf, o, APM_CONT_PROP_GRAPH_POS,   (i == 0) ? 1U : 4U);
        o = PutProp(buf, o, APM_CONT_PROP_STACK_SIZE,  8192U);
        o = PutProp(buf, o, APM_CONT_PROP_PROC_DOMAIN, 2U);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, cPsizeOff, o - cStart - 16U);

    uint32_t mlStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_LIST);
    uint32_t mlPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, SG_DP_STREAM_ID); o = PutU32(buf, o, CONT_DP_STREAM_ID); o = PutU32(buf, o, 3U);
    o = PutU32(buf, o, MODULE_ID_WR_SHARED_MEM_EP); o = PutU32(buf, o, MIID_DP_WR_SHMEM);
    o = PutU32(buf, o, MODULE_ID_PCM_DEC);          o = PutU32(buf, o, MIID_DP_PCM_DEC);
    o = PutU32(buf, o, MODULE_ID_PCM_CNV);          o = PutU32(buf, o, MIID_DP_PCM_CNV);
    o = PutU32(buf, o, SG_DP_DEV_ID);    o = PutU32(buf, o, CONT_DP_DEV_ID);    o = PutU32(buf, o, 1U);
    o = PutU32(buf, o, MODULE_ID_DISPLAY_PORT_SINK); o = PutU32(buf, o, MIID_DP_SINK);
    o = (o + 7U) & ~7U;
    PutU32(buf, mlPsizeOff, o - mlStart - 16U);

    uint32_t mpStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_PROP);
    uint32_t mpPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 4U);
    static const uint32_t miids[4] = { MIID_DP_WR_SHMEM, MIID_DP_PCM_DEC, MIID_DP_PCM_CNV, MIID_DP_SINK };
    static const uint32_t maxIp[4] = { 0U, 1U, 1U, 1U };
    static const uint32_t maxOp[4] = { 1U, 1U, 1U, 0U };
    for (int i = 0; i < 4; i++) {
        o = PutU32(buf, o, miids[i]); o = PutU32(buf, o, 1U);
        o = PutU32(buf, o, APM_MOD_PROP_PORT_INFO); o = PutU32(buf, o, 8U);
        o = PutU32(buf, o, maxIp[i]); o = PutU32(buf, o, maxOp[i]);
    }
    o = (o + 7U) & ~7U;
    PutU32(buf, mpPsizeOff, o - mpStart - 16U);

    uint32_t mcStart = o;
    o = PutU32(buf, o, APM_MODULE_INSTANCE_ID);
    o = PutU32(buf, o, APM_PARAM_ID_MODULE_CONN);
    uint32_t mcPsizeOff = o; o += 4U;
    o = PutU32(buf, o, 0U);
    o = PutU32(buf, o, 3U);
    o = PutU32(buf, o, MIID_DP_WR_SHMEM); o = PutU32(buf, o, 1U); o = PutU32(buf, o, MIID_DP_PCM_DEC); o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, MIID_DP_PCM_DEC);  o = PutU32(buf, o, 1U); o = PutU32(buf, o, MIID_DP_PCM_CNV); o = PutU32(buf, o, 2U);
    o = PutU32(buf, o, MIID_DP_PCM_CNV);  o = PutU32(buf, o, 1U); o = PutU32(buf, o, MIID_DP_SINK);    o = PutU32(buf, o, 2U);
    o = (o + 7U) & ~7U;
    PutU32(buf, mcPsizeOff, o - mcStart - 16U);

    PutU32(buf, 12U, o - 16U);
    BOOLEAN ok = GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x50U,
                             APM_CMD_GRAPH_OPEN, buf, o, 0U);
    ExFreePoolWithTag(buf, QCOM_AUDIO_TAG);
    return ok;
}

static VOID ArStopAndCloseDpGraph(GLINK_CTX *g, uint32_t memHandle) {
    uint8_t gm2[48]; RtlZeroMemory(gm2, sizeof(gm2));
    PutU32(gm2, 12U, 32U);
    PutU32(gm2, 16U, APM_MODULE_INSTANCE_ID); PutU32(gm2, 20U, APM_PARAM_ID_SUB_GRAPH_LIST); PutU32(gm2, 24U, 16U);
    PutU32(gm2, 32U, 2U); PutU32(gm2, 36U, SG_DP_STREAM_ID); PutU32(gm2, 40U, SG_DP_DEV_ID);
    (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x5EU, APM_CMD_GRAPH_STOP, gm2, 48U, 0U);
    (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x5FU, APM_CMD_GRAPH_CLOSE, gm2, 48U, 0U);
    if (memHandle != 0U) {
        (void)GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x60U,
                          APM_CMD_SHARED_MEM_UNMAP_REGIONS, &memHandle, 4U, 0U);
    }
}

static BOOLEAN ArOpenAndStartDpGraph(GLINK_CTX *g, uint64_t dspDmaAddr, uint32_t allocSz, uint32_t *outMemHandle) {
    if (!TryDpGraphOpenCfg(g, APM_CONTAINER_TYPE_ID_GC, APM_CONTAINER_TYPE_ID_GC, 2U)) {
        if (!TryDpGraphOpenCfg(g, APM_CONTAINER_TYPE_ID_GC, APM_CONTAINER_TYPE_ID_SC, 2U)) {
            QcomAudLogFmt("[DP-AR] GRAPH_OPEN failed\r\n");
            return FALSE;
        }
    }

    uint8_t mp[20]; RtlZeroMemory(mp, sizeof(mp));
    uint16_t pool = 3U, nreg = 1U; uint32_t propf = 0U;
    uint32_t paLo = (uint32_t)(dspDmaAddr & 0xFFFFFFFFULL), paHi = (uint32_t)(dspDmaAddr >> 32);
    RtlCopyMemory(mp + 0, &pool, 2); RtlCopyMemory(mp + 2, &nreg, 2); RtlCopyMemory(mp + 4, &propf, 4);
    RtlCopyMemory(mp + 8, &paLo, 4); RtlCopyMemory(mp + 12, &paHi, 4); RtlCopyMemory(mp + 16, &allocSz, 4);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x51U,
                     APM_CMD_SHARED_MEM_MAP_REGIONS, mp, sizeof(mp), APM_CMD_RSP_SHARED_MEM_MAP_REGIONS) ||
        g->rsp_pay_len < 4U) {
        QcomAudLogFmt("[DP-AR] SHARED_MEM_MAP failed\r\n");
        ArStopAndCloseDpGraph(g, 0U);
        return FALSE;
    }
    uint32_t memH = Le32(g->rsp_pay);
    *outMemHandle = memH;

    /* 1:1 Linux audioreach_display_port_set_media_format():
     *   PARAM_ID_HW_EP_MF_CFG (0x08001017) + PARAM_ID_HW_EP_FS_FACTOR (0x08001018)
     *   + PARAM_ID_DISPLAY_PORT_INTF_CFG (0x08001154: ch_alloc=0 FL/FR, mst_idx=0, dptx_idx=0) */
    uint8_t cfg[120]; RtlZeroMemory(cfg, sizeof(cfg));
    uint32_t k = 16U;
    k = PutU32(cfg, k, MIID_DP_SINK); k = PutU32(cfg, k, PARAM_ID_HW_EP_MF_CFG);
    k = PutU32(cfg, k, 16U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, QCOMAUD_SAMPLE_RATE);
    k = PutU16(cfg, k, 16U); k = PutU16(cfg, k, 2U);
    k = PutU32(cfg, k, 1U); k += 4U; /* DATA_FORMAT_FIXED_POINT = 1 */
    k = PutU32(cfg, k, MIID_DP_SINK); k = PutU32(cfg, k, PARAM_ID_HW_EP_FS_FACTOR);
    k = PutU32(cfg, k, 8U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, 1U); k += 4U;
    k = PutU32(cfg, k, MIID_DP_SINK); k = PutU32(cfg, k, PARAM_ID_DISPLAY_PORT_INTF_CFG);
    k = PutU32(cfg, k, 16U); k = PutU32(cfg, k, 0U);
    k = PutU32(cfg, k, 0U); /* channel_allocation = 0 (CEA-861 FL/FR stereo) */
    k = PutU32(cfg, k, 0U); /* mst_idx = 0 (SST stream 0) */
    k = PutU32(cfg, k, 0U); /* dptx_idx = 0 (SM8550 DP0) */
    k += 4U;
    PutU32(cfg, 12U, k - 16U);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, CLIENT_DP_GPR_PORT, 0x52U, APM_CMD_SET_CFG, cfg, k, 0U)) {
        QcomAudLogFmt("[DP-AR] DP_SINK SET_CFG failed\r\n");
        ArStopAndCloseDpGraph(g, memH);
        *outMemHandle = 0U;
        return FALSE;
    }

    uint8_t pfmt[112]; RtlZeroMemory(pfmt, sizeof(pfmt));
    k = 16U;
    static const uint32_t fmtMiids[2] = { MIID_DP_PCM_DEC, MIID_DP_PCM_CNV };
    static const uint16_t fmtIntlv[2] = { 1U, 3U };
    for (int i = 0; i < 2; i++) {
        k = PutU32(pfmt, k, fmtMiids[i]); k = PutU32(pfmt, k, PARAM_ID_PCM_OUTPUT_FORMAT_CFG);
        k = PutU32(pfmt, k, 32U); k = PutU32(pfmt, k, 0U);
        k = PutU32(pfmt, k, 1U); k = PutU32(pfmt, k, MEDIA_FMT_ID_PCM); k = PutU32(pfmt, k, 20U);
        k = PutU16(pfmt, k, 16U); k = PutU16(pfmt, k, 1U); k = PutU16(pfmt, k, 16U); k = PutU16(pfmt, k, 15U);
        k = PutU16(pfmt, k, 1U);  k = PutU16(pfmt, k, fmtIntlv[i]); k = PutU16(pfmt, k, 0U); k = PutU16(pfmt, k, 2U);
        pfmt[k++] = 1U; pfmt[k++] = 2U; k += 2U;
    }
    PutU32(pfmt, 12U, k - 16U);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, CLIENT_DP_GPR_PORT, 0x53U, APM_CMD_SET_CFG, pfmt, k, 0U)) {
        QcomAudLogFmt("[DP-AR] PCM_DEC/CNV SET_CFG failed\r\n");
        ArStopAndCloseDpGraph(g, memH);
        *outMemHandle = 0U;
        return FALSE;
    }

    uint8_t mf[64]; RtlZeroMemory(mf, sizeof(mf));
    k = 16U;
    k = PutU32(mf, k, MIID_DP_WR_SHMEM); k = PutU32(mf, k, PARAM_ID_MEDIA_FORMAT);
    k = PutU32(mf, k, 32U); k = PutU32(mf, k, 0U);
    k = PutU32(mf, k, 1U); k = PutU32(mf, k, MEDIA_FMT_ID_PCM); k = PutU32(mf, k, 20U);
    k = PutU32(mf, k, QCOMAUD_SAMPLE_RATE);
    k = PutU16(mf, k, 16U); k = PutU16(mf, k, 1U); k = PutU16(mf, k, 16U);
    k = PutU16(mf, k, 15U); k = PutU16(mf, k, 1U); k = PutU16(mf, k, 2U);
    mf[k++] = 1U; mf[k++] = 2U;
    k = (k + 7U) & ~7U;
    PutU32(mf, 12U, k - 16U);
    if (!GprSendSync(g, MIID_DP_WR_SHMEM, CLIENT_DP_GPR_PORT, 0x54U, APM_CMD_SET_CFG, mf, k, 0U)) {
        QcomAudLogFmt("[DP-AR] WR_SHMEM MEDIA_FMT failed\r\n");
        ArStopAndCloseDpGraph(g, memH);
        *outMemHandle = 0U;
        return FALSE;
    }

    uint8_t gm2[48]; RtlZeroMemory(gm2, sizeof(gm2));
    PutU32(gm2, 12U, 32U);
    PutU32(gm2, 16U, APM_MODULE_INSTANCE_ID); PutU32(gm2, 20U, APM_PARAM_ID_SUB_GRAPH_LIST); PutU32(gm2, 24U, 16U);
    PutU32(gm2, 32U, 2U); PutU32(gm2, 36U, SG_DP_STREAM_ID); PutU32(gm2, 40U, SG_DP_DEV_ID);
    if (!GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x55U, APM_CMD_GRAPH_PREPARE, gm2, 48U, 0U) ||
        !GprSendSync(g, APM_MODULE_INSTANCE_ID, APM_MODULE_INSTANCE_ID, 0x56U, APM_CMD_GRAPH_START, gm2, 48U, 0U)) {
        QcomAudLogFmt("[DP-AR] GRAPH_PREPARE/START failed\r\n");
        ArStopAndCloseDpGraph(g, memH);
        *outMemHandle = 0U;
        return FALSE;
    }
    return TRUE;
}

static VOID SignalDpNotificationEvents(QCOM_AUD_HW *Hw) {
    KIRQL irql;
    KeAcquireSpinLock(&Hw->DpEventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->DpNotifyEvents[i]) {
            KeSetEvent(Hw->DpNotifyEvents[i], IO_SOUND_INCREMENT, FALSE);
        }
    }
    KeReleaseSpinLock(&Hw->DpEventLock, irql);
}

static BOOLEAN SubmitDpStageChunk(QCOM_AUD_HW *Hw, BOOLEAN Silence, uint32_t sz) {
    if (!Hw->DpStageVa || sz == 0U || sz > QCOMAUD_DP_STAGE_SLOT_STRIDE ||
        (QCOMAUD_DP_STAGE_SLOTS * QCOMAUD_DP_STAGE_SLOT_STRIDE) > Hw->DpStageSize) {
        return FALSE;
    }
    uint32_t slot     = Hw->DpStageSlotIdx % QCOMAUD_DP_STAGE_SLOTS;
    uint32_t stageOff = slot * QCOMAUD_DP_STAGE_SLOT_STRIDE;
    uint8_t *dst      = Hw->DpStageVa + stageOff;
    uint32_t ringOff  = Hw->DpNextSubmitOff;

    if (Silence) {
        RtlZeroMemory(dst, sz);
    } else {
        if (!Hw->DpRingVa || Hw->DpRingSize == 0U) {
            return FALSE;
        }
        if (ringOff + sz > Hw->DpRingSize) {
            ringOff = 0U;
        }
        LONG volL  = InterlockedCompareExchange(&Hw->DpVolFixedDb[0], 0L, 0L);
        LONG volR  = InterlockedCompareExchange(&Hw->DpVolFixedDb[1], 0L, 0L);
        LONG muteL = InterlockedCompareExchange(&Hw->DpMuted[0], 0L, 0L);
        LONG muteR = InterlockedCompareExchange(&Hw->DpMuted[1], 0L, 0L);
        uint16_t gL = qcomaud_dp_vol_q16_to_q15((int32_t)volL, muteL != 0L ? 1 : 0);
        uint16_t gR = qcomaud_dp_vol_q16_to_q15((int32_t)volR, muteR != 0L ? 1 : 0);
        if (gL == QCOMAUD_DP_GAIN_UNITY_Q15 && gR == QCOMAUD_DP_GAIN_UNITY_Q15) {
            RtlCopyMemory(dst, Hw->DpRingVa + ringOff, sz);
        } else if (gL == 0U && gR == 0U) {
            RtlZeroMemory(dst, sz);
        } else {
            qcomaud_dp_scale_stereo_pcm16(dst, Hw->DpRingVa + ringOff, sz, gL, gR);
        }
    }
    QcomCleanCacheRange(dst, sz);

    uint64_t bpa = Hw->DpStageDmaAddr + (uint64_t)stageOff;
    uint8_t db[44]; RtlZeroMemory(db, sizeof(db));
    uint32_t blo = (uint32_t)bpa, bhi = (uint32_t)(bpa >> 32);
    RtlCopyMemory(db + 0,  &blo, 4);
    RtlCopyMemory(db + 4,  &bhi, 4);
    RtlCopyMemory(db + 8,  &Hw->DpMemHandle, 4);
    RtlCopyMemory(db + 12, &sz, 4);

    uint8_t gp[68];
    uint32_t hdr0 = (6U << 4) | (68U << 8);
    uint32_t sp = CLIENT_DP_GPR_PORT, dp = MIID_DP_WR_SHMEM;
    uint32_t tok = Hw->DpSubmitToken++;
    uint32_t op = DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2;
    RtlCopyMemory(gp + 0,  &hdr0, 4);
    gp[4] = GPR_DOMAIN_ADSP; gp[5] = GPR_DOMAIN_APPS; gp[6] = 0; gp[7] = 0;
    RtlCopyMemory(gp + 8,  &sp, 4);
    RtlCopyMemory(gp + 12, &dp, 4);
    RtlCopyMemory(gp + 16, &tok, 4);
    RtlCopyMemory(gp + 20, &op, 4);
    RtlCopyMemory(gp + 24, db, 44);

    if (!GlinkSendData(&Hw->Glink, gp, 68U)) {
        return FALSE;
    }
    Hw->DpStageSlotIdx = (slot + 1U) % QCOMAUD_DP_STAGE_SLOTS;
    if (!Silence) {
        Hw->DpNextSubmitOff = (ringOff + sz) % Hw->DpRingSize;
    }
    return TRUE;
}

static VOID QcomAudDpPumpThreadProc(PVOID Context) {
    QCOM_AUD_HW *Hw = (QCOM_AUD_HW *)Context;
    KeSetPriorityThread(KeGetCurrentThread(), LOW_REALTIME_PRIORITY + 4);

    EXT_SET_PARAMETERS timerParams;
    ExInitializeSetTimerParameters(&timerParams);
    PVOID waitObjs[2];
    waitObjs[0] = &Hw->DpPumpTickEvent;
    waitObjs[1] = &Hw->DpPumpStopEvent;

    while (!InterlockedCompareExchange(&Hw->DpPumpTerminate, 0, 0)) {
        InterlockedExchange(&Hw->DpPumpRunning, 0L);
        KeSetEvent(&Hw->DpStreamQuiescedEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&Hw->DpPumpIdleEvent, IO_NO_INCREMENT, FALSE);
        KeWaitForSingleObject(&Hw->DpPumpWakeEvent, Executive, KernelMode, FALSE, NULL);
        if (InterlockedCompareExchange(&Hw->DpPumpTerminate, 0, 0)) break;
        if (!InterlockedCompareExchange(&Hw->DpPumpRunning, 0, 0)) continue;

        KeClearEvent(&Hw->DpPumpIdleEvent);

        uint32_t inFlight = 0U;
        uint32_t lastDoneSeen = GlinkGetDpWrDoneTotal(&Hw->Glink);
        Hw->DpPumpUnderruns = 0U;
        Hw->DpPumpMaxPollGapUs = 0U;

        LONGLONG startQpc = KeQueryPerformanceCounter(NULL).QuadPart;
        LONGLONG prevPollQpc = startQpc;
        {
            KIRQL irql;
            KeAcquireSpinLock(&Hw->DpPosLock, &irql);
            Hw->DpLastDoneQpc = startQpc;
            KeReleaseSpinLock(&Hw->DpPosLock, irql);
        }

        uint32_t primeSz = (Hw->DpChunkBytes > 0U && Hw->DpChunkBytes <= QCOMAUD_DP_STAGE_SLOT_STRIDE)
                         ? Hw->DpChunkBytes : QCOMAUD_2MS_BYTES;
        uint32_t primeMax = (Hw->DpMaxInFlight > 0U && Hw->DpMaxInFlight <= QCOMAUD_DP_STAGE_SLOTS)
                          ? Hw->DpMaxInFlight : 4U;
        while (inFlight < primeMax && !InterlockedCompareExchange(&Hw->DpStreamStopReq, 0, 0)) {
            if (SubmitDpStageChunk(Hw, TRUE, primeSz)) {
                inFlight++;
            } else {
                break;
            }
        }

        BOOLEAN keepaliveExpired = FALSE;
        while (!InterlockedCompareExchange(&Hw->DpStreamStopReq, 0, 0) &&
               !InterlockedCompareExchange(&Hw->DpPumpTerminate, 0, 0)) {
            LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
            if (nowQpc > prevPollQpc && Hw->QpcFreq.QuadPart > 0) {
                ULONGLONG gapUs = ((ULONGLONG)(nowQpc - prevPollQpc) * 1000000ULL) / (ULONGLONG)Hw->QpcFreq.QuadPart;
                if (gapUs > (ULONGLONG)Hw->DpPumpMaxPollGapUs) {
                    Hw->DpPumpMaxPollGapUs = (gapUs > 0xFFFFFFFFULL) ? 0xFFFFFFFFU : (ULONG)gapUs;
                }
            }
            prevPollQpc = nowQpc;

            GlinkPollOnce(&Hw->Glink);
            uint32_t curDone = GlinkGetDpWrDoneTotal(&Hw->Glink);
            if (curDone != lastDoneSeen) {
                uint32_t delta = curDone - lastDoneSeen;
                lastDoneSeen = curDone;
                if (delta < inFlight) {
                    inFlight -= delta;
                } else {
                    if (inFlight > 0U) Hw->DpPumpUnderruns++;
                    inFlight = 0U;
                }
            }

            BOOLEAN activeNow = (InterlockedCompareExchange(&Hw->DpStreamActive, 0, 0) != 0);
            uint32_t waitChunkBytes = Hw->DpChunkBytes;
            uint32_t waitMaxInFlight = Hw->DpMaxInFlight;

            if (activeNow) {
                uint32_t submittedNow = 0U;
                while (inFlight < Hw->DpMaxInFlight &&
                       InterlockedCompareExchange(&Hw->DpStreamActive, 0, 0) != 0 &&
                       !InterlockedCompareExchange(&Hw->DpStreamStopReq, 0, 0)) {
                    if (SubmitDpStageChunk(Hw, FALSE, Hw->DpChunkBytes)) {
                        inFlight++;
                        submittedNow++;
                    } else {
                        break;
                    }
                }

                if (submittedNow > 0U) {
                    LONGLONG prevBytes = 0;
                    LONGLONG newBytes  = 0;
                    {
                        KIRQL irql;
                        LONGLONG doneQpc = KeQueryPerformanceCounter(NULL).QuadPart;
                        KeAcquireSpinLock(&Hw->DpPosLock, &irql);
                        prevBytes = Hw->DpCompletedBytes;
                        newBytes  = prevBytes + (LONGLONG)submittedNow * (LONGLONG)Hw->DpChunkBytes;
                        Hw->DpCompletedBytes = newBytes;
                        Hw->DpLastDoneQpc    = doneQpc;
                        KeReleaseSpinLock(&Hw->DpPosLock, irql);
                    }

                    if (Hw->DpPeriodBytes > 0U &&
                        ((ULONGLONG)prevBytes / Hw->DpPeriodBytes) != ((ULONGLONG)newBytes / Hw->DpPeriodBytes)) {
                        SignalDpNotificationEvents(Hw);
                    }
                }
            } else {
                /* Stream is stopped: confirm DpRingVa is quiesced, then either feed 5ms silent
                 * keepalive chunks to prevent LG/DP monitor DAC sleep or request graph teardown. */
                KeSetEvent(&Hw->DpStreamQuiescedEvent, IO_NO_INCREMENT, FALSE);

                LONGLONG idleSince = InterlockedCompareExchange64(&Hw->DpIdleSinceQpc, 0LL, 0LL);
                uint64_t idleMs = 0ULL;
                if (idleSince > 0LL && nowQpc > idleSince && Hw->QpcFreq.QuadPart > 0) {
                    idleMs = ((uint64_t)(nowQpc - idleSince) * 1000ULL) / (uint64_t)Hw->QpcFreq.QuadPart;
                }
                int hold = qcomaud_dp_keepalive_should_hold(
                    InterlockedCompareExchange(&Hw->DpJackConnected, 0L, 0L) != 0L ? 1 : 0,
                    InterlockedCompareExchange(&Hw->DisplayOff, 0L, 0L) != 0L ? 1 : 0,
                    InterlockedCompareExchange(&Hw->DpForceTeardown, 0L, 0L) != 0L ? 1 : 0,
                    Hw->DpIdleHoldSec,
                    idleMs
                );
                if (!hold) {
                    keepaliveExpired = TRUE;
                    break;
                }

                waitChunkBytes  = QCOMAUD_5MS_BYTES;
                waitMaxInFlight = 2U;
                while (inFlight < waitMaxInFlight &&
                       InterlockedCompareExchange(&Hw->DpStreamActive, 0, 0) == 0 &&
                       !InterlockedCompareExchange(&Hw->DpStreamStopReq, 0, 0)) {
                    if (SubmitDpStageChunk(Hw, TRUE, waitChunkBytes)) {
                        inFlight++;
                    } else {
                        break;
                    }
                }
            }

            if (InterlockedCompareExchange(&Hw->DpStreamStopReq, 0, 0) ||
                InterlockedCompareExchange(&Hw->DpPumpTerminate, 0, 0)) {
                break;
            }

            if (Hw->DpPumpTimer) {
                int ipccActive = (Hw->IpccIrqObj != NULL &&
                                  InterlockedCompareExchange(&Hw->IpccIrqCount, 0, 0) > 0) ? 1 : 0;
                LONGLONG wait100ns = bm_compute_pump_wait_100ns(
                    waitChunkBytes, QCOMAUD_1MS_BYTES, inFlight, waitMaxInFlight, ipccActive);
                KeClearEvent(&Hw->DpPumpTickEvent);
                (void)ExSetTimer(Hw->DpPumpTimer, -wait100ns, 0LL, &timerParams);
                (void)KeWaitForMultipleObjects(2U, waitObjs, WaitAny, Executive, KernelMode, FALSE, NULL, NULL);
            } else {
                SleepMs(1U);
            }
        }

        if (Hw->DpPumpTimer) {
            (void)ExCancelTimer(Hw->DpPumpTimer, NULL);
        }
        if (Hw->Glink.dp_wr_done_err_cnt > 0U || Hw->DpPumpUnderruns > 0U || QCOMAUD_VERBOSE_LOG) {
            QcomAudLogFmt("[DP-PUMP] stop chunk=%u inflightMax=%u underruns=%u maxGapUs=%u done_ok=%u done_err=%u keepaliveExp=%d\r\n",
                          Hw->DpChunkBytes, Hw->DpMaxInFlight, Hw->DpPumpUnderruns, Hw->DpPumpMaxPollGapUs,
                          Hw->Glink.dp_wr_done_cnt, Hw->Glink.dp_wr_done_err_cnt, keepaliveExpired ? 1 : 0);
            QcomAudLogFlush();
        }
        InterlockedExchange(&Hw->DpPumpRunning, 0L);
        KeSetEvent(&Hw->DpStreamQuiescedEvent, IO_NO_INCREMENT, FALSE);
        KeSetEvent(&Hw->DpPumpIdleEvent, IO_NO_INCREMENT, FALSE);
        if (keepaliveExpired) {
            InterlockedExchange(&Hw->DpTeardownPending, 1L);
            KeSetEvent(&Hw->BattmgrWakeEvent, IO_NO_INCREMENT, FALSE);
        }
    }

    PsTerminateSystemThread(STATUS_SUCCESS);
}

static VOID DpTeardownGraphLocked(QCOM_AUD_HW *Hw) {
    InterlockedExchange(&Hw->DpStreamActive, 0L);
    if (InterlockedCompareExchange(&Hw->DpPumpRunning, 0L, 0L) != 0L) {
        InterlockedExchange(&Hw->DpStreamStopReq, 1L);
        KeSetEvent(&Hw->DpPumpStopEvent, IO_SOUND_INCREMENT, FALSE);
        if (Hw->DpPumpThreadObj) {
            LARGE_INTEGER timeout; timeout.QuadPart = -500LL * 10000LL;
            KeWaitForSingleObject(&Hw->DpPumpIdleEvent, Executive, KernelMode, FALSE, &timeout);
        }
        InterlockedExchange(&Hw->DpPumpRunning, 0L);
    }
    if (Hw->DpGraphOpen) {
        ArStopAndCloseDpGraph(&Hw->Glink, Hw->DpMemHandle);
        Hw->DpMemHandle = 0U;
        Hw->DpGraphOpen = FALSE;
        for (int i = 0; i < 10; i++) { GlinkPollOnce(&Hw->Glink); SleepMs(2U); }
    }
    qaud_shared_res_release(&Hw->SmmuRes, QAUD_RES_CLIENT_DP_PLAYBACK, QaudSmmuDisableCb, Hw);
    qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_DP_PLAYBACK, QaudLpassCoreDisableCb, Hw);
    InterlockedExchange(&Hw->DpTeardownPending, 0L);
}

static VOID QcomAudHwDpTeardownIfIdle(QCOM_AUD_HW *Hw) {
    if (!Hw) return;
    LockMutex(&Hw->CtrlLock);
    if (InterlockedCompareExchange(&Hw->DpStreamActive, 0L, 0L) == 0L) {
        if (Hw->DpGraphOpen || InterlockedCompareExchange(&Hw->DpPumpRunning, 0L, 0L) != 0L) {
            QcomAudLogFmt("[DP-AUD] Keepalive idle teardown (jack=%ld dispOff=%ld)\r\n",
                          InterlockedCompareExchange(&Hw->DpJackConnected, 0L, 0L),
                          InterlockedCompareExchange(&Hw->DisplayOff, 0L, 0L));
            QcomAudLogFlush();
            DpTeardownGraphLocked(Hw);
        } else {
            InterlockedExchange(&Hw->DpTeardownPending, 0L);
        }
    }
    UnlockMutex(&Hw->CtrlLock);
}

VOID QcomAudHwSetDpJackCallback(QCOM_AUD_HW *Hw, QCOMAUD_DP_JACK_CB Cb, PVOID Context) {
    if (!Hw) return;
    LockMutex(&Hw->DpJackLock);
    Hw->DpJackCb  = Cb;
    Hw->DpJackCtx = Context;
    UnlockMutex(&Hw->DpJackLock);
}

BOOLEAN QcomAudHwDpIsConnected(QCOM_AUD_HW *Hw) {
    if (!Hw) return FALSE;
    return (InterlockedCompareExchange(&Hw->DpJackConnected, 0L, 0L) != 0L) ? TRUE : FALSE;
}

NTSTATUS QcomAudHwDpAttachRing(
    QCOM_AUD_HW *Hw,
    PVOID        RingVa,
    ULONGLONG    RingPa,
    ULONG        RingSize,
    ULONG        AllocSize,
    ULONG        NotificationCount,
    ULONG       *OutFifoBytes
) {
    if (!Hw || !RingVa || RingSize < QCOMAUD_5MS_BYTES || AllocSize < RingSize) {
        return STATUS_INVALID_PARAMETER;
    }
    LockMutex(&Hw->CtrlLock);
    Hw->DpRingVa      = (uint8_t *)RingVa;
    Hw->DpRingPa      = RingPa;
    Hw->DpRingSize    = RingSize;
    Hw->DpAllocSize   = AllocSize;
    Hw->DpNotifyCount = (NotificationCount >= 1U) ? NotificationCount : 2U;
    Hw->DpPeriodBytes = RingSize / Hw->DpNotifyCount;
    if (Hw->DpPeriodBytes < QCOMAUD_5MS_BYTES) Hw->DpPeriodBytes = QCOMAUD_5MS_BYTES;

    if ((RingSize % QCOMAUD_2MS_BYTES) == 0U &&
        (Hw->DpPeriodBytes % QCOMAUD_2MS_BYTES) == 0U &&
        RingSize >= 4U * QCOMAUD_2MS_BYTES) {
        Hw->DpChunkBytes  = QCOMAUD_2MS_BYTES;
        Hw->DpMaxInFlight = 4U;
    } else if (RingSize >= 4U * QCOMAUD_10MS_BYTES &&
               (RingSize % QCOMAUD_10MS_BYTES) == 0U &&
               (Hw->DpPeriodBytes % QCOMAUD_10MS_BYTES) == 0U) {
        Hw->DpChunkBytes  = QCOMAUD_10MS_BYTES;
        Hw->DpMaxInFlight = 2U;
    } else {
        Hw->DpChunkBytes  = QCOMAUD_5MS_BYTES;
        Hw->DpMaxInFlight = 2U;
    }
    Hw->DpFifoBytes = QCOMAUD_HW_FIFO_BYTES;
    if (OutFifoBytes) *OutFifoBytes = Hw->DpFifoBytes;

    {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->DpPosLock, &irql);
        Hw->DpCompletedBytes   = 0;
        Hw->DpLastReportedPlay = 0;
        Hw->DpLastDoneQpc      = KeQueryPerformanceCounter(NULL).QuadPart;
        KeReleaseSpinLock(&Hw->DpPosLock, irql);
    }
    Hw->DpNextSubmitOff = 0U;
    Hw->DpStageSlotIdx  = 0U;

#if QCOMAUD_VERBOSE_LOG
    QcomAudLogFmt("[DP-AUD] AttachRing va=%p sz=%u n=%u period=%u chunk=%u inflight=%u\r\n",
                  RingVa, RingSize, Hw->DpNotifyCount, Hw->DpPeriodBytes, Hw->DpChunkBytes, Hw->DpMaxInFlight);
    QcomAudLogFlush();
#endif
    UnlockMutex(&Hw->CtrlLock);
    return STATUS_SUCCESS;
}

VOID QcomAudHwDpDetachRing(QCOM_AUD_HW *Hw) {
    if (!Hw) return;
    QcomAudHwDpStopStream(Hw, TRUE);
    LockMutex(&Hw->CtrlLock);
    Hw->DpRingVa   = NULL;
    Hw->DpRingPa   = 0ULL;
    Hw->DpRingSize = 0U;
    UnlockMutex(&Hw->CtrlLock);
}

NTSTATUS QcomAudHwDpStartStream(QCOM_AUD_HW *Hw) {
    if (!Hw) return STATUS_INVALID_PARAMETER;
    LockMutex(&Hw->CtrlLock);
    if (InterlockedCompareExchange(&Hw->DpStreamActive, 0, 0)) {
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_SUCCESS;
    }
    if (!Hw->DpRingVa || Hw->DpRingSize == 0U || !Hw->DpStageVa || Hw->DpStageSize == 0U) {
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_INVALID_DEVICE_STATE;
    }
    if (!EnsureAdspReadyLocked(Hw)) {
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_DEVICE_NOT_READY;
    }

    /* Fast-resume path: if silent keepalive already has the ADSP DP0 graph & pump live,
     * simply switch from silent chunks back to WaveRT RingVa in <0.1ms (zero monitor re-lock)! */
    if (Hw->DpGraphOpen &&
        InterlockedCompareExchange(&Hw->DpPumpRunning, 0L, 0L) != 0L &&
        InterlockedCompareExchange(&Hw->DpTeardownPending, 0L, 0L) == 0L) {
        LONGLONG startBytes = 0;
        LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
        {
            KIRQL irql;
            KeAcquireSpinLock(&Hw->DpPosLock, &irql);
            startBytes = (Hw->DpCompletedBytes > 0) ? Hw->DpCompletedBytes : 0;
            Hw->DpLastReportedPlay = startBytes;
            Hw->DpLastDoneQpc      = nowQpc;
            KeReleaseSpinLock(&Hw->DpPosLock, irql);
        }
        if (Hw->DpRingSize > 0U) {
            uint32_t alignedOff = (uint32_t)((ULONGLONG)startBytes % (ULONGLONG)Hw->DpRingSize);
            if (Hw->DpChunkBytes > 0U) {
                alignedOff = (alignedOff / Hw->DpChunkBytes) * Hw->DpChunkBytes;
            }
            Hw->DpNextSubmitOff = alignedOff;
        } else {
            Hw->DpNextSubmitOff = 0U;
        }
        KeClearEvent(&Hw->DpStreamQuiescedEvent);
        InterlockedExchange(&Hw->DpStreamActive, 1L);
        KeSetEvent(&Hw->DpPumpTickEvent, IO_SOUND_INCREMENT, FALSE);
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_SUCCESS;
    }

    /* Clean up any stale graph if pump already exited on keepalive expiration */
    if (Hw->DpGraphOpen || InterlockedCompareExchange(&Hw->DpPumpRunning, 0L, 0L) != 0L) {
        DpTeardownGraphLocked(Hw);
    }

    if (!qaud_shared_res_acquire(&Hw->LpassCoreRes, QAUD_RES_CLIENT_DP_PLAYBACK, QaudLpassCoreEnableCb, Hw)) {
        QcomAudLogFmt("[DP-AUD] PRM LPASS_CORE acquire failed\r\n");
        QcomAudLogFlush();
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_UNSUCCESSFUL;
    }
    if (!qaud_shared_res_acquire(&Hw->SmmuRes, QAUD_RES_CLIENT_DP_PLAYBACK, QaudSmmuEnableCb, Hw)) {
        QcomAudLogFmt("[DP-AUD] APPS-SMMU acquire failed\r\n");
        qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_DP_PLAYBACK, QaudLpassCoreDisableCb, Hw);
        QcomAudLogFlush();
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_UNSUCCESSFUL;
    }

    Hw->DpMemHandle = 0U;
    if (!ArOpenAndStartDpGraph(&Hw->Glink, Hw->DpStageDmaAddr, Hw->DpStageSize, &Hw->DpMemHandle)) {
        QcomAudLogFmt("[DP-AUD] ArOpenAndStartDpGraph failed\r\n");
        qaud_shared_res_release(&Hw->SmmuRes, QAUD_RES_CLIENT_DP_PLAYBACK, QaudSmmuDisableCb, Hw);
        qaud_shared_res_release(&Hw->LpassCoreRes, QAUD_RES_CLIENT_DP_PLAYBACK, QaudLpassCoreDisableCb, Hw);
        QcomAudLogFlush();
        UnlockMutex(&Hw->CtrlLock);
        return STATUS_UNSUCCESSFUL;
    }
    Hw->DpGraphOpen = TRUE;

    LONGLONG startBytes = 0;
    {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->DpPosLock, &irql);
        startBytes = (Hw->DpCompletedBytes > 0) ? Hw->DpCompletedBytes : 0;
        Hw->DpLastReportedPlay = startBytes;
        KeReleaseSpinLock(&Hw->DpPosLock, irql);
    }
    if (Hw->DpRingSize > 0U) {
        uint32_t alignedOff = (uint32_t)((ULONGLONG)startBytes % (ULONGLONG)Hw->DpRingSize);
        if (Hw->DpChunkBytes > 0U) {
            alignedOff = (alignedOff / Hw->DpChunkBytes) * Hw->DpChunkBytes;
        }
        Hw->DpNextSubmitOff = alignedOff;
    } else {
        Hw->DpNextSubmitOff = 0U;
    }
    Hw->DpStageSlotIdx = 0U;
    GlinkLockAcquire(&Hw->Glink);
    Hw->Glink.dp_wr_done_cnt     = 0U;
    Hw->Glink.dp_wr_done_err_cnt = 0U;
    GlinkLockRelease(&Hw->Glink);

#if QCOMAUD_VERBOSE_LOG
    QcomAudLogFmt("[DP-AUD] Stream STARTED (handle=0x%08x stageDma=0x%llx nextOff=%u bytes=%lld)\r\n",
                  Hw->DpMemHandle, Hw->DpStageDmaAddr, Hw->DpNextSubmitOff, startBytes);
    QcomAudLogFlush();
#endif

    KeClearEvent(&Hw->DpPumpStopEvent);
    KeClearEvent(&Hw->DpStreamQuiescedEvent);
    InterlockedExchange(&Hw->DpStreamStopReq, 0L);
    InterlockedExchange(&Hw->DpTeardownPending, 0L);
    {
        KIRQL irql;
        LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
        KeAcquireSpinLock(&Hw->DpPosLock, &irql);
        Hw->DpLastDoneQpc = nowQpc;
        KeReleaseSpinLock(&Hw->DpPosLock, irql);
    }
    InterlockedExchange(&Hw->DpStreamActive, 1L);
    InterlockedExchange(&Hw->DpPumpRunning, 1L);
    KeSetEvent(&Hw->DpPumpWakeEvent, IO_SOUND_INCREMENT, FALSE);

    UnlockMutex(&Hw->CtrlLock);
    return STATUS_SUCCESS;
}

VOID QcomAudHwDpStopStream(QCOM_AUD_HW *Hw, BOOLEAN ResetPosition) {
    if (!Hw) return;
    LockMutex(&Hw->CtrlLock);

    LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
    InterlockedExchange64(&Hw->DpIdleSinceQpc, nowQpc);

    if (InterlockedCompareExchange(&Hw->DpStreamActive, 0L, 0L) != 0L) {
        InterlockedExchange(&Hw->DpStreamActive, 0L);
        KeSetEvent(&Hw->DpPumpTickEvent, IO_SOUND_INCREMENT, FALSE);
        if (Hw->DpPumpThreadObj && InterlockedCompareExchange(&Hw->DpPumpRunning, 0L, 0L) != 0L) {
            LARGE_INTEGER timeout; timeout.QuadPart = -500LL * 10000LL;
            KeWaitForSingleObject(&Hw->DpStreamQuiescedEvent, Executive, KernelMode, FALSE, &timeout);
        }
    }

    int hold = qcomaud_dp_keepalive_should_hold(
        InterlockedCompareExchange(&Hw->DpJackConnected, 0L, 0L) != 0L ? 1 : 0,
        InterlockedCompareExchange(&Hw->DisplayOff, 0L, 0L) != 0L ? 1 : 0,
        InterlockedCompareExchange(&Hw->DpForceTeardown, 0L, 0L) != 0L ? 1 : 0,
        Hw->DpIdleHoldSec,
        0ULL
    );
    if (!hold) {
        DpTeardownGraphLocked(Hw);
    }

    if (ResetPosition) {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->DpPosLock, &irql);
        Hw->DpCompletedBytes   = 0;
        Hw->DpLastReportedPlay = 0;
        Hw->DpLastDoneQpc      = nowQpc;
        KeReleaseSpinLock(&Hw->DpPosLock, irql);
        Hw->DpNextSubmitOff = 0U;
    } else {
        KIRQL irql;
        LONGLONG curBytes = 0;
        KeAcquireSpinLock(&Hw->DpPosLock, &irql);
        curBytes = (Hw->DpCompletedBytes > 0) ? Hw->DpCompletedBytes : 0;
        Hw->DpLastReportedPlay = curBytes;
        Hw->DpLastDoneQpc      = nowQpc;
        KeReleaseSpinLock(&Hw->DpPosLock, irql);
        if (Hw->DpRingSize > 0U) {
            uint32_t alignedOff = (uint32_t)((ULONGLONG)curBytes % (ULONGLONG)Hw->DpRingSize);
            if (Hw->DpChunkBytes > 0U) {
                alignedOff = (alignedOff / Hw->DpChunkBytes) * Hw->DpChunkBytes;
            }
            Hw->DpNextSubmitOff = alignedOff;
        } else {
            Hw->DpNextSubmitOff = 0U;
        }
    }
    if (!Hw->DpGraphOpen) {
        Hw->DpStageSlotIdx = 0U;
    }

    QcomAudLogFlush();
    UnlockMutex(&Hw->CtrlLock);
}

VOID QcomAudHwDpGetPosition(QCOM_AUD_HW *Hw, ULONGLONG *OutPlayOffset, ULONGLONG *OutWriteOffset) {
    if (!Hw || !OutPlayOffset || !OutWriteOffset) return;

    BOOLEAN active = (InterlockedCompareExchange(&Hw->DpStreamActive, 0, 0) != 0);
    LONGLONG nowQpc = KeQueryPerformanceCounter(NULL).QuadPart;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->DpPosLock, &irql);

    ULONGLONG basePlay   = (ULONGLONG)((Hw->DpCompletedBytes > 0) ? Hw->DpCompletedBytes : 0);
    LONGLONG  baseQpc    = Hw->DpLastDoneQpc;
    ULONG     ringSize   = Hw->DpRingSize;
    ULONG     chunkBytes = Hw->DpChunkBytes;
    ULONG     fifoBytes  = Hw->DpFifoBytes;

    ULONGLONG playPos = basePlay;
    if (active) {
        ULONGLONG subBytes = 0ULL;
        if (nowQpc > baseQpc && Hw->QpcFreq.QuadPart > 0) {
            ULONGLONG dt = (ULONGLONG)(nowQpc - baseQpc);
            subBytes = (dt * (ULONGLONG)QCOMAUD_AVG_BYTES_PER_SEC) / (ULONGLONG)Hw->QpcFreq.QuadPart;
            ULONGLONG cap = (chunkBytes > QCOMAUD_BLOCK_ALIGN) ? (ULONGLONG)(chunkBytes - QCOMAUD_BLOCK_ALIGN) : 0ULL;
            if (subBytes > cap) subBytes = cap;
            subBytes &= ~((ULONGLONG)(QCOMAUD_BLOCK_ALIGN - 1U));
        }
        playPos = basePlay + subBytes;
        if ((LONGLONG)playPos < Hw->DpLastReportedPlay) {
            playPos = (ULONGLONG)Hw->DpLastReportedPlay;
        } else {
            Hw->DpLastReportedPlay = (LONGLONG)playPos;
        }
    }
    KeReleaseSpinLock(&Hw->DpPosLock, irql);

    if (ringSize > 0U) {
        ULONGLONG playOff = playPos % (ULONGLONG)ringSize;
        playOff &= ~((ULONGLONG)(QCOMAUD_BLOCK_ALIGN - 1U));
        ULONGLONG writeOff = active ? ((playOff + (ULONGLONG)fifoBytes) % (ULONGLONG)ringSize) : playOff;
        writeOff &= ~((ULONGLONG)(QCOMAUD_BLOCK_ALIGN - 1U));
        *OutPlayOffset  = playOff;
        *OutWriteOffset = writeOff;
    } else {
        *OutPlayOffset  = playPos;
        *OutWriteOffset = active ? (playPos + (ULONGLONG)fifoBytes) : playPos;
    }
}

NTSTATUS QcomAudHwDpRegisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event) {
    if (!Hw || !Event) return STATUS_INVALID_PARAMETER;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->DpEventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->DpNotifyEvents[i] == Event) {
            KeReleaseSpinLock(&Hw->DpEventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->DpNotifyEvents[i] == NULL) {
            Hw->DpNotifyEvents[i] = Event;
            KeReleaseSpinLock(&Hw->DpEventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    KeReleaseSpinLock(&Hw->DpEventLock, irql);
    return STATUS_INSUFFICIENT_RESOURCES;
}

NTSTATUS QcomAudHwDpUnregisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event) {
    if (!Hw || !Event) return STATUS_INVALID_PARAMETER;
    KIRQL irql;
    KeAcquireSpinLock(&Hw->DpEventLock, &irql);
    for (ULONG i = 0; i < QCOMAUD_MAX_NOTIFY_EVENTS; i++) {
        if (Hw->DpNotifyEvents[i] == Event) {
            Hw->DpNotifyEvents[i] = NULL;
            KeReleaseSpinLock(&Hw->DpEventLock, irql);
            return STATUS_SUCCESS;
        }
    }
    KeReleaseSpinLock(&Hw->DpEventLock, irql);
    return STATUS_NOT_FOUND;
}

LONG QcomAudHwDpGetVolume(QCOM_AUD_HW *Hw, LONG Channel) {
    if (!Hw) return 0;
    int idx = (Channel == 1) ? 1 : 0;
    return InterlockedCompareExchange(&Hw->DpVolFixedDb[idx], 0L, 0L);
}

VOID QcomAudHwDpSetVolume(QCOM_AUD_HW *Hw, LONG Channel, LONG LevelFixedDb) {
    if (!Hw) return;
    if (LevelFixedDb > QCOMAUD_DP_VOL_MAX_DB_Q16) LevelFixedDb = QCOMAUD_DP_VOL_MAX_DB_Q16;
    if (LevelFixedDb < QCOMAUD_DP_VOL_MIN_DB_Q16) LevelFixedDb = QCOMAUD_DP_VOL_MIN_DB_Q16;
    if (Channel < 0) {
        InterlockedExchange(&Hw->DpVolFixedDb[0], LevelFixedDb);
        InterlockedExchange(&Hw->DpVolFixedDb[1], LevelFixedDb);
    } else if (Channel == 0 || Channel == 1) {
        InterlockedExchange(&Hw->DpVolFixedDb[Channel], LevelFixedDb);
    }
}

BOOLEAN QcomAudHwDpGetMute(QCOM_AUD_HW *Hw, LONG Channel) {
    if (!Hw) return FALSE;
    int idx = (Channel == 1) ? 1 : 0;
    return (InterlockedCompareExchange(&Hw->DpMuted[idx], 0L, 0L) != 0L) ? TRUE : FALSE;
}

VOID QcomAudHwDpSetMute(QCOM_AUD_HW *Hw, LONG Channel, BOOLEAN Muted) {
    if (!Hw) return;
    LONG m = Muted ? 1L : 0L;
    if (Channel < 0) {
        InterlockedExchange(&Hw->DpMuted[0], m);
        InterlockedExchange(&Hw->DpMuted[1], m);
    } else if (Channel == 0 || Channel == 1) {
        InterlockedExchange(&Hw->DpMuted[Channel], m);
    }
}

/* ============================================================================
 * Live 10-Band Speaker Parametric EQ & CS35L43 Tweeter Hardware Balance API
 * ========================================================================== */
NTSTATUS QcomAudHwGetSpeakerEq(QCOM_AUD_HW *Hw, QCOMAUD_SPK_EQ_BLOB *OutBlob) {
    if (!Hw || !OutBlob) {
        return STATUS_INVALID_PARAMETER;
    }
    KIRQL irql;
    KeAcquireSpinLock(&Hw->EqLock, &irql);
    *OutBlob = Hw->EqCfg;
    KeReleaseSpinLock(&Hw->EqLock, irql);
    OutBlob->flags &= ~QCOMAUD_SPK_EQ_FLAG_PERSIST;
    return STATUS_SUCCESS;
}

NTSTATUS QcomAudHwSetSpeakerEq(QCOM_AUD_HW *Hw, const QCOMAUD_SPK_EQ_BLOB *InBlob) {
    if (!Hw || !InBlob) {
        return STATUS_INVALID_PARAMETER;
    }
    if (!qcomaud_spk_eq_validate_blob(InBlob)) {
        return STATUS_INVALID_PARAMETER;
    }

    BOOLEAN persist = ((InBlob->flags & QCOMAUD_SPK_EQ_FLAG_PERSIST) != 0U) ? TRUE : FALSE;
    QCOMAUD_SPK_EQ_BLOB clean = *InBlob;
    (void)QcomAudSanitizeEqBlob(&clean);
    if (clean.preset_id != QCOMAUD_EQ_PRESET_PIXELOS && clean.preset_id != QCOMAUD_EQ_PRESET_CUSTOM) {
        clean.preset_id = QCOMAUD_EQ_PRESET_CUSTOM;
    }

    ULONG prevMode = 0U, prevTrim = 0U;
    {
        KIRQL irql;
        KeAcquireSpinLock(&Hw->EqLock, &irql);
        prevMode = Hw->EqCfg.mode;
        prevTrim = Hw->EqCfg.tweeter_trim_db;
        Hw->EqCfg = clean;
        Hw->SpeakerEqMode = clean.mode;
        Hw->TweeterGainTrimDb = clean.tweeter_trim_db;
        KeReleaseSpinLock(&Hw->EqLock, irql);
    }

    if (prevMode != clean.mode || prevTrim != clean.tweeter_trim_db) {
        LockMutex(&Hw->I2cLock);
        CsApplyTweeterGainLocked(Hw, clean.mode, clean.tweeter_trim_db);
        UnlockMutex(&Hw->I2cLock);
    }

    if (persist) {
        QcomAudSaveEqBlobToReg(&clean);
    }
    return STATUS_SUCCESS;
}

NTSTATUS QcomAudHwResetSpeakerEq(QCOM_AUD_HW *Hw, QCOMAUD_SPK_EQ_BLOB *OutBlob) {
    if (!Hw) {
        return STATUS_INVALID_PARAMETER;
    }
    QCOMAUD_SPK_EQ_BLOB def;
    qcomaud_spk_eq_init_pixelos_default(&def);
    def.flags |= QCOMAUD_SPK_EQ_FLAG_PERSIST;
    NTSTATUS st = QcomAudHwSetSpeakerEq(Hw, &def);
    if (NT_SUCCESS(st) && OutBlob) {
        (void)QcomAudHwGetSpeakerEq(Hw, OutBlob);
    }
    return st;
}
