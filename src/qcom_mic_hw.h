/*
 * qcom_mic_hw.h - Linux-mainline 1:1 SM8550 Xiaomi Pad 6S Pro (sheng) Microphone Stack
 *
 * Implements:
 *   1. LPASS LPI TLMM pinctrl (0x06E80000 + slew 0x07250000) for swr_tx_clk/data (GPIO 0,1,2,14)
 *   2. WCD9380 reset GPIO (TLMM GPIO 108 active-low)
 *   3. LPASS VA Macro (0x06D44000) fsgen + LPASS TX Macro (0x06AE0000) MCLK/SWR/Decimator 0&1
 *   4. SM8550 SoundWire TX Master v2.0.0 (0x06D30000): init, auto-enum, SCP FIFO R/W, DIN Port 2, bank switch
 *   5. WCD9380 Codec over SoundWire TX: io_init, MICBIAS1/4=2.75V, Top Stereo Mic3 (ADC4/AMIC5 + ADC1/AMIC1)
 *
 * Freestanding C11 with injected IO callbacks so both kernel driver and host ASan/UBSan tests share 100% of logic.
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* SM8550 Physical Addresses (verified against sheng.dts) */
#define QMIC_PA_TLMM            0x0F100000ULL
#define QMIC_PA_TX_MACRO        0x06AE0000ULL
#define QMIC_SZ_TX_MACRO        0x1000U
#define QMIC_PA_SWR_TX          0x06D30000ULL
#define QMIC_SZ_SWR_TX          0x10000U
#define QMIC_PA_VA_MACRO        0x06D44000ULL
#define QMIC_SZ_VA_MACRO        0x1000U
#define QMIC_PA_LPI_TLMM        0x06E80000ULL
#define QMIC_SZ_LPI_TLMM        0x20000U
#define QMIC_PA_LPI_SLEW        0x07250000ULL
#define QMIC_SZ_LPI_SLEW        0x10000U

/* sheng.dts WCD9380 reset-gpios = <tlmm 0x6c GPIO_ACTIVE_LOW> */
#define QMIC_WCD9380_RST_GPIO   108U

/* Q6PRM wire protocol IDs (sound/soc/qcom/qdsp6/q6prm.h + q6prm-clocks.c):
 *   DT 0x66 (LPASS_HW_MACRO_VOTE)       -> PARAM_ID_RSC_HW_CORE (0x08001032), hw_core_id=1 (LPASS)
 *   DT 0x67 (LPASS_HW_DCODEC_VOTE)      -> PARAM_ID_RSC_HW_CORE (0x08001032), hw_core_id=2 (DCODEC)
 *   DT 0x39 (LPASS_CLK_ID_TX_CORE_MCLK) -> PARAM_ID_RSC_AUDIO_HW_CLK (0x0800102C), clk_id=0x30C @ 19.2MHz
 */
#define QMIC_PRM_CLK_TX_MCLK    0x30CU
#define QMIC_PRM_CLK_MACRO      0x66U
#define QMIC_PRM_CLK_DCODEC     0x67U
#define QMIC_MCLK_FREQ_HZ       19200000U

/* SoundWire v2.0.0 Master Register Map (drivers/soundwire/qcom.c) */
#define SWRM_COMP_HW_VERSION                0x0000U
#define SWRM_COMP_CFG_ADDR                  0x0004U
#define SWRM_LINK_MANAGER_EE                0x0018U
#define SWRM_COMP_PARAMS                    0x0100U
#define SWRM_CMD_FIFO_CMD                   0x0308U
#define SWRM_CMD_FIFO_CFG_ADDR              0x0314U
#define SWRM_ENUMERATOR_CFG_ADDR            0x0500U
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_1(m)   (0x0530U + 0x08U * (m))
#define SWRM_ENUMERATOR_SLAVE_DEV_ID_2(m)   (0x0534U + 0x08U * (m))
#define SWRM_MCP_FRAME_CTRL_BANK_ADDR(b)    (0x101CU + 0x40U * (b))
#define SWRM_MCP_CFG_ADDR                   0x1048U
#define SWRM_MCP_STATUS                     0x104CU
#define SWRM_MCP_SLV_STATUS                 0x1090U
#define SWRM_DPn_PORT_CTRL_BANK(n, b)       (0x1124U + 0x100U * ((n) - 1U) + 0x40U * (b))
#define SWRM_DPn_PORT_CTRL_2_BANK(n, b)     (0x1128U + 0x100U * ((n) - 1U) + 0x40U * (b))
#define SWRM_DPn_BLOCK_CTRL_1(n)            (0x112CU + 0x100U * ((n) - 1U))
#define SWRM_DPn_BLOCK_CTRL2_BANK(n, b)     (0x1130U + 0x100U * ((n) - 1U) + 0x40U * (b))
#define SWRM_DPn_PORT_HCTRL_BANK(n, b)      (0x1134U + 0x100U * ((n) - 1U) + 0x40U * (b))
#define SWRM_DPn_BLOCK_CTRL3_BANK(n, b)     (0x1138U + 0x100U * ((n) - 1U) + 0x40U * (b))
#define SWRM_DPn_SAMPLECTRL2_BANK(n, b)     (0x113CU + 0x100U * ((n) - 1U) + 0x40U * (b))
#define SWRM_V2_0_INTERRUPT_STATUS          0x5000U
#define SWRM_V2_0_INTERRUPT_CPU_EN          0x5004U
#define SWRM_V2_0_INTERRUPT_CLEAR           0x5008U
#define SWRM_V2_0_CMD_FIFO_WR_CMD           0x5020U
#define SWRM_V2_0_CMD_FIFO_RD_CMD           0x5024U
#define SWRM_V2_0_CMD_FIFO_RD_FIFO_ADDR     0x5040U
#define SWRM_V2_0_CMD_FIFO_STATUS           0x5050U
#define SWRM_V2_0_CLK_CTRL                  0x5060U
#define SWRM_V2_0_LINK_STATUS               0x5064U

#define SWRM_EE_CPU1                        1U
#define SWRM_BROADCAST_DEV_NUM              0x0FU
#define SWRM_BROADCAST_CMD_ID               0x0FU
#define SWRM_FRAME_50X16                    ((1U << 3) | 7U) /* sdw_rows[1]=50, sdw_cols[7]=16 -> 0x0F */

/* Standard MIPI SoundWire 1.2 Slave Registers */
#define SDW_SCP_CTRL                        0x0044U
#define SDW_SCP_ADDRPAGE1                   0x0048U
#define SDW_SCP_ADDRPAGE2                   0x0049U
#define SDW_SCP_FRAMECTRL_B0                0x0060U
#define SDW_SCP_FRAMECTRL_B1                0x0070U
#define SDW_DPN_PORTCTRL(n)                 (0x0002U + 0x0100U * (n))
#define SDW_DPN_BLOCKCTRL1(n)               (0x0003U + 0x0100U * (n))
#define SDW_DPN_PREPARESTATUS(n)            (0x0004U + 0x0100U * (n))
#define SDW_DPN_PREPARECTRL(n)              (0x0005U + 0x0100U * (n))
#define SDW_DPN_CHANNELEN(n, b)             (((b) ? 0x0030U : 0x0020U) + 0x0100U * (n))
#define SDW_DPN_SAMPLECTRL1(n, b)           (((b) ? 0x0032U : 0x0022U) + 0x0100U * (n))
#define SDW_DPN_SAMPLECTRL2(n, b)           (((b) ? 0x0033U : 0x0023U) + 0x0100U * (n))
#define SDW_DPN_OFFSETCTRL1(n, b)           (((b) ? 0x0034U : 0x0024U) + 0x0100U * (n))
#define SDW_DPN_OFFSETCTRL2(n, b)           (((b) ? 0x0035U : 0x0025U) + 0x0100U * (n))
#define SDW_DPN_HCTRL(n, b)                 (((b) ? 0x0036U : 0x0026U) + 0x0100U * (n))
#define SDW_DPN_LANECTRL(n, b)              (((b) ? 0x0038U : 0x0028U) + 0x0100U * (n))

/* WCD9380 Register Map (sound/soc/codecs/wcd938x.h) */
#define WCD938X_ANA_BIAS                        0x3001U
#define WCD938X_ANA_TX_CH1                      0x300EU
#define WCD938X_ANA_TX_CH2                      0x300FU
#define WCD938X_ANA_TX_CH3                      0x3010U
#define WCD938X_ANA_TX_CH4                      0x3011U
#define WCD938X_ANA_MICB1                       0x3022U
#define WCD938X_ANA_MICB2                       0x3023U
#define WCD938X_ANA_MICB3                       0x3025U
#define WCD938X_ANA_MICB4                       0x3026U
#define WCD938X_BIAS_VBG_FINE_ADJ               0x3029U
#define WCD938X_HPH_REFBUFF_UHQA_CTL            0x30DDU
#define WCD938X_SLEEP_CTL                       0x3103U
#define WCD938X_TX_NEW_AMIC_MUX_CFG             0x3127U
#define WCD938X_LDORXTX_CONFIG                  0x312AU
#define WCD938X_HPH_NEW_INT_RDAC_GAIN_CTL       0x3132U
#define WCD938X_HPH_NEW_INT_RDAC_HD2_CTL_L_NEW  0x3140U
#define WCD938X_HPH_NEW_INT_RDAC_HD2_CTL_R_NEW  0x3141U
#define WCD938X_TX_COM_NEW_INT_TXFE_ICTRL_STG2MAIN_ULP 0x31DFU
#define WCD938X_TX_COM_NEW_INT_TXFE_ICTRL_STG2CASC_ULP 0x31E1U
#define WCD938X_DIGITAL_SWR_TX_CLK_RATE         0x3405U
#define WCD938X_DIGITAL_CDC_ANA_CLK_CTL         0x3408U
#define WCD938X_DIGITAL_CDC_DIG_CLK_CTL         0x3409U
#define WCD938X_DIGITAL_CDC_TX_ANA_MODE_0_1     0x3410U
#define WCD938X_DIGITAL_CDC_TX_ANA_MODE_2_3     0x3411U
#define WCD938X_DIGITAL_CDC_ANA_TX_CLK_CTL      0x3417U
#define WCD938X_DIGITAL_CDC_REQ_CTL             0x3457U
#define WCD938X_DIGITAL_CDC_DMIC_CTL            0x345BU
#define WCD938X_DIGITAL_EFUSE_REG_0             0x34B0U
#define WCD938X_DIGITAL_TX_REQ_FB_CTL_0         0x34D0U
#define WCD938X_DIGITAL_TX_REQ_FB_CTL_1         0x34D1U
#define WCD938X_DIGITAL_TX_REQ_FB_CTL_2         0x34D2U
#define WCD938X_DIGITAL_TX_REQ_FB_CTL_3         0x34D3U
#define WCD938X_DIGITAL_TX_REQ_FB_CTL_4         0x34D4U
#define WCD938X_MICB1_TEST_CTL_1                0x306BU
#define WCD938X_MICB2_TEST_CTL_1                0x306EU
#define WCD938X_MICB3_TEST_CTL_1                0x3071U
#define WCD938X_MICB4_TEST_CTL_1                0x3074U
#define WCD938X_MICB1_TEST_CTL_2                0x306CU
#define WCD938X_MICB2_TEST_CTL_2                0x306FU
#define WCD938X_MICB3_TEST_CTL_2                0x3072U
#define WCD938X_MICB4_TEST_CTL_2                0x3075U
#define WCD938X_TX_3_4_TEST_BLK_EN2             0x308FU
#define WCD938X_HPH_SURGE_HPHLR_SURGE_EN        0x30E2U


/* LPASS VA Macro (0x06D44000) & TX Macro (0x06AE0000) Registers */
#define CDC_VA_CLK_RST_CTRL_MCLK_CONTROL        0x0000U
#define CDC_VA_CLK_RST_CTRL_FS_CNT_CONTROL      0x0004U
#define CDC_VA_CLK_RST_CTRL_SWR_CONTROL         0x0008U
#define CDC_VA_TOP_CSR_TOP_CFG0                 0x0080U
#define CDC_VA_TOP_CSR_SWR_MIC_CTL0             0x00D0U
#define CDC_VA_TOP_CSR_SWR_MIC_CTL1             0x00D4U
#define CDC_VA_TOP_CSR_SWR_MIC_CTL2             0x00D8U

#define CDC_TX_CLK_RST_CTRL_MCLK_CONTROL        0x0000U
#define CDC_TX_CLK_RST_CTRL_FS_CNT_CONTROL      0x0004U
#define CDC_TX_CLK_RST_CTRL_SWR_CONTROL         0x0008U
#define CDC_TX_TOP_CSR_FREQ_MCLK                0x0090U
#define CDC_TX_INP_MUX_ADC_MUXn_CFG0(n)         (0x0100U + 0x08U * (n))
#define CDC_TX_INP_MUX_ADC_MUXn_CFG1(n)         (0x0104U + 0x08U * (n))
#define CDC_TXn_TX_PATH_CTL(n)                  (0x0400U + 0x80U * (n))
#define CDC_TXn_TX_PATH_CFG0(n)                 (0x0404U + 0x80U * (n))
#define CDC_TXn_TX_VOL_CTL(n)                   (0x040CU + 0x80U * (n))
#define CDC_TXn_TX_PATH_SEC2(n)                 (0x0418U + 0x80U * (n))

/* LPASS LPI TLMM Registers (pinctrl-lpass-lpi.h) */
#define LPI_TLMM_REG_OFFSET                     0x1000U
#define LPI_GPIO_CFG_REG                        0x0000U
#define LPI_SLEW_RATE_CTL_REG                   0xA000U

/* AudioReach Capture Module & Command IDs (sound/soc/qcom/qdsp6/audioreach.h) */
#define AR_MODULE_ID_RD_SHARED_MEM_EP           0x07001001U
#define AR_MODULE_ID_PCM_ENC                    0x07001004U
#define AR_MODULE_ID_CODEC_DMA_SOURCE           0x07001024U
#define AR_PARAM_ID_RD_SH_MEM_CFG               0x08001007U
#define AR_PARAM_ID_CODEC_DMA_INTF_CFG          0x08001063U
#define AR_PARAM_ID_HW_EP_POWER_MODE_CFG        0x08001176U
#define AR_DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2 0x0400100BU
#define AR_DATA_CMD_RSP_RD_SH_MEM_EP_DONE_V2    0x05001005U
#define AR_LPAIF_INTF_TYPE_RXTX                 1U
#define AR_CODEC_DMA_TX_3_INDEX                 4U /* TX0=1, TX1=2, TX2=3, TX3=4 */

/* IO abstraction (region IDs for mockable MMIO) */
enum {
    QMIC_REG_TLMM = 0,
    QMIC_REG_LPI_TLMM = 1,
    QMIC_REG_LPI_SLEW = 2,
    QMIC_REG_VA_MACRO = 3,
    QMIC_REG_TX_MACRO = 4,
    QMIC_REG_SWR_TX   = 5,
};

typedef struct _QCOM_MIC_IO {
    void     *ctx;
    uint32_t (*rd32)(void *ctx, int region, uint32_t off);
    void     (*wr32)(void *ctx, int region, uint32_t off, uint32_t val);
    void     (*delay_us)(void *ctx, uint32_t us);
    void     (*delay_ms)(void *ctx, uint32_t ms);
    int      (*prm_clk)(void *ctx, uint32_t clk_id, uint32_t freq_hz, int enable);
    void     (*log_fn)(void *ctx, const char *msg);
} QCOM_MIC_IO;

typedef struct _QCOM_MIC_CTX {
    QCOM_MIC_IO io;
    uint8_t  initialized;
    uint8_t  streaming;
    uint8_t  wcd_dev_num;     /* SoundWire enumerated device number (1..11) */
    uint8_t  wcd_efuse_id;    /* WCD938X_DIGITAL_EFUSE_REG_0 (0=WCD9380, 5=WCD9385) */
    uint32_t swrm_version;    /* Expected 0x02000000 */
    uint8_t  cur_bank;        /* Active SoundWire bank (0 or 1) */
    uint8_t  wcmd_id;         /* Rolling SoundWire write cmd_id (0..14) */
    uint8_t  rcmd_id;         /* Rolling SoundWire read cmd_id (0..14) */
    uint8_t  page1_cache;
    uint8_t  page2_cache;
    int8_t   gain_db[2];      /* Digital TX DEC0/DEC1 gain in dB (-84..+40, default 0) */
    uint8_t  muted[2];
    uint8_t  clocks_on;
} QCOM_MIC_CTX;

/* Pack a SoundWire v2.0 FIFO command word (SWRM_REG_VAL_PACK) */
static inline uint32_t qcom_swrm_pack_cmd(uint8_t data, uint8_t dev, uint8_t id, uint16_t reg) {
    return ((uint32_t)reg & 0xFFFFU) |
           (((uint32_t)id & 0x0FU) << 16) |
           (((uint32_t)dev & 0x0FU) << 20) |
           (((uint32_t)data & 0xFFU) << 24);
}

/* Convert millivolts (1000..2850) to WCD9380 MICB_VOUT field (wcd-common.c) */
static inline uint8_t qcom_wcd_micb_vout(uint32_t mv) {
    if (mv < 1000U) mv = 1000U;
    if (mv > 2850U) mv = 2850U;
    return (uint8_t)((mv - 1000U) / 50U);
}

/* Convert dB (-84..+40) to LPASS TX Macro CDC_TXn_TX_VOL_CTL byte (signed 8-bit 1dB/step) */
static inline uint8_t qcom_tx_macro_vol_reg(int8_t db) {
    if (db < -84) db = -84;
    if (db > 40)  db = 40;
    return (uint8_t)db;
}

void qcom_mic_init_ctx(QCOM_MIC_CTX *m, const QCOM_MIC_IO *io);
int  qcom_mic_swr_write(QCOM_MIC_CTX *m, uint8_t dev, uint16_t reg, uint8_t val);
int  qcom_mic_swr_read(QCOM_MIC_CTX *m, uint8_t dev, uint16_t reg, uint8_t *out_val);
int  qcom_mic_swr_update(QCOM_MIC_CTX *m, uint8_t dev, uint16_t reg, uint8_t mask, uint8_t val);
int  qcom_mic_hw_bringup(QCOM_MIC_CTX *m);
int  qcom_mic_hw_start(QCOM_MIC_CTX *m);
void qcom_mic_hw_stop(QCOM_MIC_CTX *m);
void qcom_mic_hw_shutdown(QCOM_MIC_CTX *m);
void qcom_mic_set_gain(QCOM_MIC_CTX *m, int ch, int8_t db);
void qcom_mic_set_mute(QCOM_MIC_CTX *m, int ch, uint8_t muted);

#ifdef __cplusplus
}
#endif
