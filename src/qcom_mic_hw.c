/*
 * qcom_mic_hw.c - Linux-mainline 1:1 SM8550 Xiaomi Pad 6S Pro (sheng) Microphone Stack
 *
 * Matches:
 *   - drivers/pinctrl/qcom/pinctrl-sm8550-lpass-lpi.c + pinctrl-lpass-lpi.c
 *   - sound/soc/codecs/lpass-va-macro.c (fsgen) + lpass-tx-macro.c (DEC0/DEC1 -> TX_AIF1_CAP)
 *   - drivers/soundwire/qcom.c (SoundWire v2.0.0 TX Master @ 0x06D30000)
 *   - sound/soc/codecs/wcd938x.c + wcd938x-sdw.c + sheng HiFi.conf Mic3 (Top Stereo: ADC4/AMIC5 + ADC1/AMIC1)
 */
#include "qcom_mic_hw.h"

static inline uint32_t mic_rd32(QCOM_MIC_CTX *m, int reg_id, uint32_t off) {
    return (m && m->io.rd32) ? m->io.rd32(m->io.ctx, reg_id, off) : 0U;
}

static inline void mic_wr32(QCOM_MIC_CTX *m, int reg_id, uint32_t off, uint32_t val) {
    if (m && m->io.wr32) m->io.wr32(m->io.ctx, reg_id, off, val);
}

static inline void mic_upd32(QCOM_MIC_CTX *m, int reg_id, uint32_t off, uint32_t mask, uint32_t val) {
    uint32_t cur = mic_rd32(m, reg_id, off);
    mic_wr32(m, reg_id, off, (cur & ~mask) | (val & mask));
}

static inline void mic_delay_us(QCOM_MIC_CTX *m, uint32_t us) {
    if (m && m->io.delay_us) m->io.delay_us(m->io.ctx, us);
}

static inline void mic_delay_ms(QCOM_MIC_CTX *m, uint32_t ms) {
    if (m && m->io.delay_ms) m->io.delay_ms(m->io.ctx, ms);
}

void qcom_mic_init_ctx(QCOM_MIC_CTX *m, const QCOM_MIC_IO *io) {
    if (!m) return;
    uint8_t *p = (uint8_t *)m;
    for (size_t i = 0; i < sizeof(*m); i++) p[i] = 0;
    if (io) m->io = *io;
    m->page1_cache = 0xFFU;
    m->page2_cache = 0xFFU;
    m->gain_db[0]  = 6;   /* +6 dB clean default digital gain */
    m->gain_db[1]  = 6;
    m->muted[0]    = 0;
    m->muted[1]    = 0;
}

/* ---- SoundWire v2.0.0 SCP FIFO Command Transport (drivers/soundwire/qcom.c) ---- */

static int swrm_wait_wr_fifo_avail(QCOM_MIC_CTX *m) {
    for (uint32_t t = 0; t < 500U; t++) {
        uint32_t st = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_V2_0_CMD_FIFO_STATUS);
        uint32_t wr_cnt = (st >> 8) & 0x1FU;
        if (wr_cnt < 12U) return 0;
        mic_delay_us(m, 50U);
    }
    return -1;
}

static int swrm_wait_wr_fifo_done(QCOM_MIC_CTX *m) {
    for (uint32_t t = 0; t < 500U; t++) {
        uint32_t st = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_V2_0_CMD_FIFO_STATUS);
        uint32_t wr_cnt = (st >> 8) & 0x1FU;
        if (wr_cnt == 0U) return 0;
        mic_delay_us(m, 50U);
    }
    return -1;
}

static int swrm_wait_rd_fifo_avail(QCOM_MIC_CTX *m) {
    for (uint32_t t = 0; t < 500U; t++) {
        uint32_t st = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_V2_0_CMD_FIFO_STATUS);
        uint32_t rd_cnt = (st >> 16) & 0x1FU;
        if (rd_cnt > 0U) return 0;
        mic_delay_us(m, 50U);
    }
    return -1;
}

static uint8_t swrm_next_cmd_id(uint8_t *counter) {
    uint8_t id = *counter;
    *counter = (uint8_t)((id >= 14U) ? 0U : (id + 1U));
    return id;
}

int qcom_mic_swr_write(QCOM_MIC_CTX *m, uint8_t dev, uint16_t reg, uint8_t val) {
    if (!m) return -1;
    uint8_t cid = (dev == SWRM_BROADCAST_DEV_NUM) ? SWRM_BROADCAST_CMD_ID : swrm_next_cmd_id(&m->wcmd_id);
    if (swrm_wait_wr_fifo_avail(m) != 0) return -2;

    uint32_t packed = qcom_swrm_pack_cmd(val, dev, cid, reg);
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_V2_0_CMD_FIFO_WR_CMD, packed);

    if (dev == SWRM_BROADCAST_DEV_NUM) {
        (void)swrm_wait_wr_fifo_done(m);
        /* Wait for SPECIAL_CMD_ID_FINISHED (BIT 10) or settle 5ms */
        for (uint32_t t = 0; t < 100U; t++) {
            uint32_t ist = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_V2_0_INTERRUPT_STATUS);
            if (ist & (1U << 10)) {
                mic_wr32(m, QMIC_REG_SWR_TX, SWRM_V2_0_INTERRUPT_CLEAR, (1U << 10));
                break;
            }
            mic_delay_us(m, 100U);
        }
    } else {
        mic_delay_us(m, 50U);
    }
    return 0;
}

int qcom_mic_swr_read(QCOM_MIC_CTX *m, uint8_t dev, uint16_t reg, uint8_t *out_val) {
    if (!m || !out_val) return -1;
    uint8_t cid = swrm_next_cmd_id(&m->rcmd_id);
    uint32_t packed = qcom_swrm_pack_cmd(1U /* len=1 */, dev, cid, reg);

    if (swrm_wait_wr_fifo_avail(m) != 0) return -2;
    mic_delay_us(m, 100U);
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_V2_0_CMD_FIFO_RD_CMD, packed);
    mic_delay_us(m, 250U);

    if (swrm_wait_rd_fifo_avail(m) != 0) return -3;

    for (uint32_t attempt = 0; attempt < 3U; attempt++) {
        uint32_t rdata = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_V2_0_CMD_FIFO_RD_FIFO_ADDR);
        uint8_t got_cid = (uint8_t)((rdata >> 8) & 0x0FU);
        if (got_cid == cid) {
            *out_val = (uint8_t)(rdata & 0xFFU);
            return 0;
        }
        if (attempt < 2U) {
            mic_delay_us(m, 500U);
            mic_wr32(m, QMIC_REG_SWR_TX, SWRM_CMD_FIFO_CMD, 1U /* FLUSH */);
            mic_wr32(m, QMIC_REG_SWR_TX, SWRM_V2_0_CMD_FIFO_RD_CMD, packed);
            (void)swrm_wait_rd_fifo_avail(m);
        }
    }
    return -4;
}

int qcom_mic_swr_update(QCOM_MIC_CTX *m, uint8_t dev, uint16_t reg, uint8_t mask, uint8_t val) {
    uint8_t cur = 0;
    int rc = qcom_mic_swr_read(m, dev, reg, &cur);
    if (rc != 0) return rc;
    uint8_t nv = (uint8_t)((cur & ~mask) | (val & mask));
    return qcom_mic_swr_write(m, dev, reg, nv);
}

/* ---- Step 1: LPASS LPI Pinmux (sheng.dts tx-swr-active-state) ---- */
static void mic_configure_lpi_pins(QCOM_MIC_CTX *m) {
    /*
     * pinctrl-sm8550-lpass-lpi.c + sheng.dts:
     *   gpio0  : swr_tx_clk  (func=1, drive=2mA->0, bias-disable=0, slew=1 @ shift 0)
     *   gpio1  : swr_tx_data (func=1, drive=2mA->0, bias-bus-hold=2, slew=1 @ shift 2)
     *   gpio2  : swr_tx_data (func=1, drive=2mA->0, bias-bus-hold=2, slew=1 @ shift 4)
     *   gpio14 : swr_tx_data (func=1, drive=2mA->0, bias-bus-hold=2, slew=1 @ shift 6)
     */
    static const struct { uint32_t pin; uint32_t pull; uint32_t slew_shift; } kPins[4] = {
        {  0U, 0U /* BIAS_DISABLE */, 0U },
        {  1U, 2U /* KEEPER */,       2U },
        {  2U, 2U /* KEEPER */,       4U },
        { 14U, 2U /* KEEPER */,       6U },
    };
    for (uint32_t i = 0; i < 4U; i++) {
        uint32_t off = kPins[i].pin * LPI_TLMM_REG_OFFSET + LPI_GPIO_CFG_REG;
        /* func=1 (bits [5:2]), drive=0 (2mA, bits [8:6]), pull=bits [1:0] */
        uint32_t cfg = (1U << 2) | (0U << 6) | (kPins[i].pull & 3U);
        mic_upd32(m, QMIC_REG_LPI_TLMM, off, 0x1FFU, cfg);
        mic_upd32(m, QMIC_REG_LPI_SLEW, LPI_SLEW_RATE_CTL_REG,
                  (3U << kPins[i].slew_shift), (1U << kPins[i].slew_shift));
    }
}

/* ---- Step 2: WCD9380 Hardware Reset (TLMM GPIO 108, GPIO_ACTIVE_LOW) ---- */
static void mic_reset_wcd9380(QCOM_MIC_CTX *m) {
    uint32_t cfgOff = QMIC_WCD9380_RST_GPIO * 0x1000U;
    uint32_t ioOff  = cfgOff + 0x04U;
    /* func=0 (GPIO), OE=1 (bit 9), drive=2mA (0), no pull */
    mic_upd32(m, QMIC_REG_TLMM, cfgOff, 0x3FFU, (1U << 9));
    /* Assert active-low reset: drive LOW (bit 1 = 0) for >= 20 us (wcd938x_reset) */
    mic_wr32(m, QMIC_REG_TLMM, ioOff, 0U);
    mic_delay_us(m, 50U);
    /* Deassert reset: drive HIGH (bit 1 = 1) and wait for WCD9380 boot */
    mic_wr32(m, QMIC_REG_TLMM, ioOff, (1U << 1));
    mic_delay_ms(m, 10U);
}

static inline void mic_log(QCOM_MIC_CTX *m, const char *msg) {
    if (m && m->io.log_fn && msg) m->io.log_fn(m->io.ctx, msg);
}

/* ---- Step 3: PRM Clocks + VA Macro fsgen + TX Macro MCLK & SWR Clock ---- */
static int mic_enable_clocks(QCOM_MIC_CTX *m) {
    if (m->clocks_on) return 0;
    if (m->io.prm_clk) {
        if (m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_MACRO, 0U, 1) != 0) {
            mic_log(m, "PRM HW_CORE LPASS (macro) vote FAILED - aborting before LPASS MMIO");
            return -5;
        }
        if (m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_DCODEC, 0U, 1) != 0) {
            mic_log(m, "PRM HW_CORE DCODEC vote FAILED - aborting before LPASS MMIO");
            (void)m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_MACRO, 0U, 0);
            return -6;
        }
        if (m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_TX_MCLK, QMIC_MCLK_FREQ_HZ, 1) != 0) {
            mic_log(m, "PRM TX_CORE_MCLK (0x30C 19.2MHz) FAILED - aborting before LPASS MMIO");
            (void)m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_DCODEC, 0U, 0);
            (void)m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_MACRO, 0U, 0);
            return -7;
        }
    }
    mic_log(m, "PRM HW_CORE(LPASS+DCODEC) + TX_CORE_MCLK(0x30C 19.2MHz) ON -> configuring LPI pins");

    /* LPI pins MUST be muxed after macro/dcodec power domains & clocks are enabled */
    mic_configure_lpi_pins(m);
    mic_log(m, "LPI pins configured -> enabling VA+TX Macro clocks");

    /* VA Macro (0x06D44000) fsgen + SM8550 has_swr_master SWR clock/reset (lpass-va-macro.c:1659-1677) */
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_CLK_RST_CTRL_MCLK_CONTROL, 1U, 1U);
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_CLK_RST_CTRL_FS_CNT_CONTROL, 3U, 3U);
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_CLK_RST_CTRL_FS_CNT_CONTROL, 3U, 1U);
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_TOP_CSR_TOP_CFG0, (1U << 1), (1U << 1));
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_TOP_CSR_SWR_MIC_CTL0, 0xEEU, 0xCCU);
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_TOP_CSR_SWR_MIC_CTL1, 0xEEU, 0xCCU);
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_TOP_CSR_SWR_MIC_CTL2, 0xEEU, 0xCCU);
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_CLK_RST_CTRL_SWR_CONTROL, (1U << 1), (1U << 1));
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_CLK_RST_CTRL_SWR_CONTROL, 1U, 1U);
    mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_CLK_RST_CTRL_SWR_CONTROL, (1U << 1), 0U);

    /* TX Macro (0x06AE0000): 9.6 MHz MCLK + FS_CNT + SWR Reset/Clock Enable */
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_TOP_CSR_FREQ_MCLK, 1U, 1U);
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_CLK_RST_CTRL_MCLK_CONTROL, 1U, 1U);
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_CLK_RST_CTRL_FS_CNT_CONTROL, 1U, 1U);
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_CLK_RST_CTRL_SWR_CONTROL, (1U << 1), (1U << 1));
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_CLK_RST_CTRL_SWR_CONTROL, 1U, 1U);
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_CLK_RST_CTRL_SWR_CONTROL, (1U << 1), 0U);
    mic_delay_ms(m, 1U);
    mic_log(m, "VA(SWR+fsgen)+TX Macro clocks enabled -> probing SoundWire TX");

    m->clocks_on = 1U;
    return 0;
}

/* ---- Step 4: SoundWire TX Master v2.0.0 Init & WCD9380 Auto-Enumeration ---- */
static int mic_swrm_init_and_enum(QCOM_MIC_CTX *m) {
    m->swrm_version = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_COMP_HW_VERSION);
    if (m->swrm_version == 0U || m->swrm_version == 0xFFFFFFFFU) {
        return -10;
    }

    /* Exact qcom_swrm_init() for SWRM_VERSION_2_0_0 (SM8550) */
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_MCP_FRAME_CTRL_BANK_ADDR(0U), SWRM_FRAME_50X16);
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_ENUMERATOR_CFG_ADDR, 1U);

    /* Configure max no-pings = 0x1F (bits [21:17]) */
    mic_upd32(m, QMIC_REG_SWR_TX, SWRM_MCP_CFG_ADDR, (0x1FU << 17), (0x1FU << 17));

    /* SM8550 v2.0 EE=SWRM_EE_CPU1 (1) + V2_0_CLK_CTRL_CLK_START */
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_LINK_MANAGER_EE, SWRM_EE_CPU1);
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_V2_0_CLK_CTRL, 1U);

    /* Retries = 7 | SWRM_CONTINUE_EXEC_ON_CMD_IGNORE (BIT 31) */
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_CMD_FIFO_CFG_ADDR, 0x80000007U);

    /* COMP Enable -> Pulse IRQ -> Clear & Enable IRQs -> COMP Enable | Pulse IRQ */
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_COMP_CFG_ADDR, 1U);
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_COMP_CFG_ADDR, 2U);
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_V2_0_INTERRUPT_CLEAR, 0xFFFFFFFFU);
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_V2_0_INTERRUPT_CPU_EN, 0x0001FFFFU);
    mic_wr32(m, QMIC_REG_SWR_TX, SWRM_COMP_CFG_ADDR, 3U);

    /* Wait for SWRM_FRM_GEN_ENABLED (BIT 0 of SWRM_V2_0_LINK_STATUS) */
    int link_up = 0;
    for (uint32_t t = 0; t < 100U; t++) {
        if (mic_rd32(m, QMIC_REG_SWR_TX, SWRM_V2_0_LINK_STATUS) & 1U) {
            link_up = 1;
            break;
        }
        mic_delay_ms(m, 1U);
    }
    if (!link_up) return -11;

    /* Reset WCD9380 so it attaches cleanly onto the active SoundWire TX bus */
    mic_reset_wcd9380(m);

    /* Poll SWRM_MCP_SLV_STATUS for enumerated WCD9380 TX slave (mfr=0x0217, part=0x010d) */
    m->wcd_dev_num = 0U;
    for (uint32_t wait = 0; wait < 100U; wait++) {
        uint32_t slv_st = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_MCP_SLV_STATUS);
        for (uint8_t d = 1U; d <= 11U; d++) {
            uint32_t st = (slv_st >> (d * 2U)) & 3U;
            if (st != 1U) continue; /* SDW_SLAVE_ATTACHED == 1 */
            uint32_t id1 = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_ENUMERATOR_SLAVE_DEV_ID_1(d));
            uint32_t id2 = mic_rd32(m, QMIC_REG_SWR_TX, SWRM_ENUMERATOR_SLAVE_DEV_ID_2(d));
            if (id1 == 0U && id2 == 0U) continue;
            /*
             * qcom.c:720-722 extracts 48-bit SoundWire DevID:
             *   mfr_id  = bits [39:24] -> id1[15:8] (high), id1[23:16] (low) -> 0x0217
             *   part_id = bits [23:8]  -> id1[31:24] (high), id2[7:0] (low)  -> 0x010d
             */
            uint16_t mfr  = (uint16_t)((((id1 >> 8) & 0xFFU) << 8) | ((id1 >> 16) & 0xFFU));
            uint16_t part = (uint16_t)((((id1 >> 24) & 0xFFU) << 8) | (id2 & 0xFFU));
            if (mfr == 0x0217U && part == 0x010DU) {
                m->wcd_dev_num = d;
                break;
            }
            /* Fallback: accept first attached slave if ID layout differs */
            if (m->wcd_dev_num == 0U) m->wcd_dev_num = d;
        }
        if (m->wcd_dev_num != 0U) break;
        mic_delay_ms(m, 5U);
    }
    if (m->wcd_dev_num == 0U) return -12;

    m->cur_bank = (uint8_t)(mic_rd32(m, QMIC_REG_SWR_TX, SWRM_MCP_STATUS) & 1U);
    /* Verify live SCP read via WCD938X_DIGITAL_EFUSE_REG_0 (0x34B0) */
    uint8_t efuse = 0xFFU;
    if (qcom_mic_swr_read(m, m->wcd_dev_num, WCD938X_DIGITAL_EFUSE_REG_0, &efuse) != 0) {
        return -13;
    }
    m->wcd_efuse_id = efuse;
    return 0;
}

/* ---- Step 5: WCD9380 io_init + MICBIAS1/4=2.75V (wcd938x.c) ---- */
static int mic_wcd9380_io_init(QCOM_MIC_CTX *m) {
    uint8_t dev = m->wcd_dev_num;
    int rc = 0;

    /* Exact wcd938x_io_init() sequence from sound/soc/codecs/wcd938x.c:343-378 */
    rc |= qcom_mic_swr_update(m, dev, WCD938X_SLEEP_CTL, 0x0EU, 0x0EU);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_SLEEP_CTL, 0x80U, 0x80U);
    mic_delay_ms(m, 1U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_SLEEP_CTL, 0x40U, 0x40U);
    mic_delay_ms(m, 1U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_LDORXTX_CONFIG, 0x10U, 0x00U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_BIAS_VBG_FINE_ADJ, 0xF0U, 0x80U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_ANA_BIAS, 0x80U, 0x80U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_ANA_BIAS, 0x40U, 0x40U);
    mic_delay_ms(m, 10U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_ANA_BIAS, 0x40U, 0x00U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_HPH_NEW_INT_RDAC_GAIN_CTL, 0xF0U, 0x00U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_HPH_NEW_INT_RDAC_HD2_CTL_L_NEW, 0x1FU, 0x15U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_HPH_NEW_INT_RDAC_HD2_CTL_R_NEW, 0x1FU, 0x15U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_HPH_REFBUFF_UHQA_CTL, 0xC0U, 0x80U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_DMIC_CTL, 0x02U, 0x02U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_TX_COM_NEW_INT_TXFE_ICTRL_STG2CASC_ULP, 0xFFU, 0x14U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_TX_COM_NEW_INT_TXFE_ICTRL_STG2MAIN_ULP, 0x1FU, 0x08U);

    /* Complete Linux wcd938x_io_init(): TX request feedback, MICB noise-filter
     * resistors, TX 3/4 test block and HPH surge protection.  The original
     * implementation stopped after the TXFE ULP writes, leaving microphone
     * bias/TX noise filtering unconfigured. */
    rc |= qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_TX_REQ_FB_CTL_0, 0xFFU, 0x55U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_TX_REQ_FB_CTL_1, 0xFFU, 0x44U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_TX_REQ_FB_CTL_2, 0xFFU, 0x11U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_TX_REQ_FB_CTL_3, 0xFFU, 0x00U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_TX_REQ_FB_CTL_4, 0xFFU, 0x00U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_MICB1_TEST_CTL_1, 0xE0U, 0xE0U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_MICB2_TEST_CTL_1, 0xE0U, 0xE0U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_MICB3_TEST_CTL_1, 0xE0U, 0xE0U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_MICB4_TEST_CTL_1, 0xE0U, 0xE0U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_TX_3_4_TEST_BLK_EN2, 0x01U, 0x00U);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_HPH_SURGE_HPHLR_SURGE_EN, 0xC0U, 0xC0U);

    /* Program MICBIAS1..4 voltage = 2750 mV (sheng.dts: 0x29f630 uV -> vout_ctl = 35 = 0x23) */
    uint8_t vout = qcom_wcd_micb_vout(2750U) & 0x3FU;
    rc |= qcom_mic_swr_update(m, dev, WCD938X_ANA_MICB1, 0x3FU, vout);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_ANA_MICB2, 0x3FU, vout);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_ANA_MICB3, 0x3FU, vout);
    rc |= qcom_mic_swr_update(m, dev, WCD938X_ANA_MICB4, 0x3FU, vout);
    return rc;
}

/* ---- SoundWire Bank Switch Helper (Master DIN DP3/DP4 + Slave DP1/DP2) ---- */
static int mic_swr_configure_ports_and_switch(QCOM_MIC_CTX *m, uint8_t enable) {
    uint8_t dev = m->wcd_dev_num;
    uint8_t next_bank = (uint8_t)(m->cur_bank ^ 1U);

    /*
     * Stock sheng Android mixer_paths_kalama_mtp.xml:
     *   main mic  AMIC1/ADC1 -> ADC1 ChMap SWRM_TX2_CH1, TX SMIC MUX SWR_MIC4
     *   top  mic  AMIC5/ADC4 -> ADC4 ChMap SWRM_TX3_CH2, TX SMIC MUX SWR_MIC9
     * WCD938x slave ports: port1 = ADC1/2, port2 = ADC3/4.
     * HyperOS logical SWRM_TX2/TX3 map to physical master DIN ports 3/4, so
     * master port 3 receives ADC1 on channel 1 and port 4 receives ADC4 on channel 2.
     */
    const uint8_t  si   = 1U;
    const uint8_t  off1 = 0U;
    const uint8_t  off2 = 0U;

    /* 1. Prepare next bank frame shape on master (qcom_swrm_pre_bank_switch) */
    mic_upd32(m, QMIC_REG_SWR_TX, SWRM_MCP_FRAME_CTRL_BANK_ADDR(next_bank), 0xFFU, SWRM_FRAME_50X16);

    /* 2. Master DIN Port 3 (ADC1 channel 1, lane 1) and Port 4 (ADC4 channel 2, lane 2) */
    static const struct { uint8_t port; uint8_t ch_mask; uint8_t lane; } kMasterPorts[2] = {
        { 3U, 0x01U, 1U },
        { 4U, 0x02U, 2U },
    };
    for (uint32_t i = 0; i < 2U; i++) {
        uint8_t mp = kMasterPorts[i].port;
        uint8_t cm = enable ? kMasterPorts[i].ch_mask : 0x00U;
        mic_wr32(m, QMIC_REG_SWR_TX, SWRM_DPn_BLOCK_CTRL_1(mp), 0U /* bps - 1 = 0 */);
        uint32_t pctrl = ((uint32_t)off1 << 8) | ((uint32_t)off2 << 16) | (uint32_t)si;
        if (enable) pctrl |= ((uint32_t)cm << 24);
        mic_wr32(m, QMIC_REG_SWR_TX, SWRM_DPn_PORT_CTRL_BANK(mp, next_bank), pctrl);
        mic_wr32(m, QMIC_REG_SWR_TX, SWRM_DPn_PORT_CTRL_2_BANK(mp, next_bank), kMasterPorts[i].lane);
        mic_wr32(m, QMIC_REG_SWR_TX, SWRM_DPn_PORT_HCTRL_BANK(mp, next_bank), 0xF0U);
    }

    /* 3. WCD938x Slave TX Port 1 (ADC1 channel 1, lane 1) and Port 2 (ADC4 channel 2, lane 2) */
    static const struct { uint8_t port; uint8_t ch_mask; uint8_t lane; } kSlavePorts[2] = {
        { 1U /* WCD938X_ADC_1_2_PORT */, 0x01U, 1U },
        { 2U /* WCD938X_ADC_3_4_PORT */, 0x02U, 2U },
    };
    for (uint32_t i = 0; i < 2U; i++) {
        uint8_t sp = kSlavePorts[i].port;
        uint8_t cm = enable ? kSlavePorts[i].ch_mask : 0x00U;
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_PORTCTRL(sp), 0x00U /* ISOCH + NORMAL */);
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_BLOCKCTRL1(sp), 0x00U /* bps - 1 = 0 */);
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_SAMPLECTRL1(sp, next_bank), si);
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_SAMPLECTRL2(sp, next_bank), 0x00U);
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_OFFSETCTRL1(sp, next_bank), off1);
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_OFFSETCTRL2(sp, next_bank), off2);
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_HCTRL(sp, next_bank), 0x0FU /* (hstart=0 << 4) | hstop=0xF */);
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_LANECTRL(sp, next_bank), kSlavePorts[i].lane);
        (void)qcom_mic_swr_write(m, dev, SDW_DPN_CHANNELEN(sp, next_bank), cm);
    }

    /* 4. Broadcast bank switch (SDW_SCP_FRAMECTRL_B0/B1 -> dev 0x0F, cmd_id 0x0F) */
    uint16_t fctrl_reg = next_bank ? SDW_SCP_FRAMECTRL_B1 : SDW_SCP_FRAMECTRL_B0;
    int rc = qcom_mic_swr_write(m, SWRM_BROADCAST_DEV_NUM, fctrl_reg, (uint8_t)SWRM_FRAME_50X16);
    if (rc != 0) return rc;

    m->cur_bank = next_bank;
    return 0;
}

int qcom_mic_hw_bringup(QCOM_MIC_CTX *m) {
    if (!m) return -1;
    if (m->initialized) return 0;

    int rc = mic_enable_clocks(m);
    if (rc != 0) return rc;

    rc = mic_swrm_init_and_enum(m);
    if (rc != 0) return rc;

    rc = mic_wcd9380_io_init(m);
    if (rc != 0) return rc;

    m->initialized = 1U;
    return 0;
}

int qcom_mic_hw_start(QCOM_MIC_CTX *m) {
    if (!m) return -1;
    if (!m->initialized) {
        int rc = qcom_mic_hw_bringup(m);
        if (rc != 0) return rc;
    }

    uint8_t dev = m->wcd_dev_num;

    /* 1. Enable WCD9380 TX analog/SC/digital clocks & MICBIAS1 (AMIC1) + MICBIAS4 (AMIC5) (wcd938x.c:1379-1391) */
    (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_ANA_CLK_CTL, 0x18U, 0x18U);    /* BIT(3)=ANA_TX_CLK | BIT(4)=ANA_TX_DIV2 */
    (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_ANA_TX_CLK_CTL, 0x01U, 0x01U); /* BIT(0)=TX_SC_CLK_EN */
    /* SM8550 vendor wcd938x_enable_micbias() also sets TEST_CTL_2 bit 0
     * for MICBIAS1..4.  The previous QcomAudio path only wrote TEST_CTL_1,
     * so the MICBIAS noise filter/test controls were left at their reset
     * value and could inject hum into both microphone channels. */
    (void)qcom_mic_swr_update(m, dev, WCD938X_MICB1_TEST_CTL_2, 0x01U, 0x01U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_MICB2_TEST_CTL_2, 0x01U, 0x01U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_MICB3_TEST_CTL_2, 0x01U, 0x01U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_MICB4_TEST_CTL_2, 0x01U, 0x01U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_MICB1, 0xC0U, 0x40U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_MICB4, 0xC0U, 0x40U);
    mic_delay_ms(m, 5U);

    /* 2. WCD9380 ADC1 (AMIC1 main) & ADC4 (AMIC5 top), matching stock sheng Android audio:
     *    ADC1 -> slave port1 channel1 (master DIN port3 channel1, SWR_MIC4)
     *    ADC4 -> slave port2 channel2 (master DIN port4 channel2, SWR_MIC9)
     */
    /* WCD938X_TX_NEW_AMIC_MUX_CFG: ADC4 MUX (bit 5) = 0 (INP5 = AMIC5) */
    (void)qcom_mic_swr_update(m, dev, WCD938X_TX_NEW_AMIC_MUX_CFG, (1U << 5), 0x00U);
    /* FS_RATE_4P8 = 1 (bit 1), NO_NOTCH = 0 (bit 0) */
    (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_REQ_CTL, 0x03U, 0x02U);
    /* Analog PGA gain: ADC1/ADC4 Volume = 5 on sheng. */
    (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_TX_CH1, 0x1FU, 5U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_TX_CH4, 0x1FU, 5U);
    /* Init HPF on ADC1 (CH2 bit 6) & ADC4 (CH4 bit 5) */
    (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_TX_CH2, (1U << 6), (1U << 6));
    (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_TX_CH4, (1U << 5), (1U << 5));
    /* ADC mode = NORMAL (0x03) on TXD0 (ADC1) & TXD3 (ADC4) ONLY; TXD1 & TXD2 OFF (0x0) */
    (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_TX_ANA_MODE_0_1, 0xFFU, 0x01U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_TX_ANA_MODE_2_3, 0xFFU, 0x10U);
    /* Enable digital TX clocks for TXD0 (bit 4) & TXD3 (bit 7) ONLY (0x90) */
    (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_DIG_CLK_CTL, 0xF0U, 0x90U);
    /* SWR TX clock rate = 9.6 MHz in both banks (0x00) */
    (void)qcom_mic_swr_write(m, dev, WCD938X_DIGITAL_SWR_TX_CLK_RATE, 0x00U);

    /* 3. Enable SoundWire TX Data Ports & Bank Switch */
    int rc = mic_swr_configure_ports_and_switch(m, 1U);
    if (rc != 0) return rc;

    /* 4. LPASS TX Macro (0x06AE0000) Decimator 0 & 1:
     *    DEC0 (channel 0) <- SWR_MIC4 (master port3 ch1 = ADC1 / AMIC1 main mic)
     *    DEC1 (channel 1) <- SWR_MIC9 (master port4 ch2 = ADC4 / AMIC5 top mic)
     *    CFG1=1 selects SWR_MIC; CFG0 is the SWR_MICn input index (SWR_MIC4=5, SWR_MIC9=10).
     */
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_INP_MUX_ADC_MUXn_CFG1(0U), 0x03U, 0x01U);
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_INP_MUX_ADC_MUXn_CFG0(0U), 0x0FU, 0x05U);
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_INP_MUX_ADC_MUXn_CFG1(1U), 0x03U, 0x01U);
    mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_INP_MUX_ADC_MUXn_CFG0(1U), 0x0FU, 0x0AU);

    /* Configure DEC0 & DEC1: AMIC (bit 7 = 0), HPF 150Hz (bits [6:5] = 2), NORMAL mode, muted during startup */
    for (uint32_t d = 0; d < 2U; d++) {
        mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TXn_TX_PATH_CFG0(d), 0xE6U, (2U << 5));
        /* PCM_RATE = 4 (48 kHz), PGA_MUTE = 1 (bit 4), CLK_EN = 1 (bit 5) */
        mic_wr32(m, QMIC_REG_TX_MACRO, CDC_TXn_TX_PATH_CTL(d), (1U << 5) | (1U << 4) | 4U);
        mic_wr32(m, QMIC_REG_TX_MACRO, CDC_TXn_TX_VOL_CTL(d), qcom_tx_macro_vol_reg(m->gain_db[d]));
    }

    /* Commit the HPF cutoff (Linux tx_macro_tx_hpf_corner_freq_callback, AMIC path):
     * CDC_TXn_TX_PATH_SEC2(n) = 0x0418 + 0x80*n; F_CHANGE=bit1, ZERO_GATE=bit0.
     * Without this latch sequence the HPF value in CFG0 is not applied, so the
     * 20-200 Hz microphone rumble/hum passes straight through. */
    for (uint32_t d = 0; d < 2U; d++) {
        mic_upd32(m, QMIC_REG_TX_MACRO, (0x0418U + 0x80U * d), 0x03U, 0x02U);
        mic_upd32(m, QMIC_REG_TX_MACRO, (0x0418U + 0x80U * d), 0x03U, 0x01U);
    }

    /* Settle 20 ms, release WCD9380 HPF init, then unmute DEC0 & DEC1 */
    mic_delay_ms(m, 20U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_TX_CH2, (1U << 6), 0x00U);
    (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_TX_CH4, (1U << 6) | (1U << 5), 0x00U);

    for (uint32_t d = 0; d < 2U; d++) {
        uint32_t muteBit = m->muted[d] ? (1U << 4) : 0U;
        mic_wr32(m, QMIC_REG_TX_MACRO, CDC_TXn_TX_PATH_CTL(d), (1U << 5) | muteBit | 4U);
    }

    m->streaming = 1U;
    return 0;
}

void qcom_mic_hw_stop(QCOM_MIC_CTX *m) {
    if (!m || !m->streaming) return;

    /* 1. Mute & disable TX Macro DEC0 & DEC1 */
    for (uint32_t d = 0; d < 2U; d++) {
        mic_wr32(m, QMIC_REG_TX_MACRO, CDC_TXn_TX_PATH_CTL(d), (1U << 4) | 4U);
        mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_INP_MUX_ADC_MUXn_CFG0(d), 0x0FU, 0x00U);
    }

    /* 2. Disable SoundWire TX Data Ports via bank switch */
    if (m->wcd_dev_num != 0U) {
        (void)mic_swr_configure_ports_and_switch(m, 0U);
        uint8_t dev = m->wcd_dev_num;
        (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_DIG_CLK_CTL, 0xF0U, 0x00U);
        (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_TX_ANA_MODE_0_1, 0xFFU, 0x00U);
        (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_TX_ANA_MODE_2_3, 0xFFU, 0x00U);
        (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_ANA_TX_CLK_CTL, 0x01U, 0x00U);
        (void)qcom_mic_swr_update(m, dev, WCD938X_DIGITAL_CDC_ANA_CLK_CTL, 0x18U, 0x00U);
        (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_MICB1, 0xC0U, 0x00U);
        (void)qcom_mic_swr_update(m, dev, WCD938X_ANA_MICB4, 0xC0U, 0x00U);
    }

    m->streaming = 0U;
}

void qcom_mic_hw_shutdown(QCOM_MIC_CTX *m) {
    if (!m) return;
    qcom_mic_hw_stop(m);
    if (m->clocks_on) {
        mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_CLK_RST_CTRL_SWR_CONTROL, 1U, 0U);
        mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_CLK_RST_CTRL_FS_CNT_CONTROL, 1U, 0U);
        mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TX_CLK_RST_CTRL_MCLK_CONTROL, 1U, 0U);
        mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_CLK_RST_CTRL_FS_CNT_CONTROL, 1U, 0U);
        mic_upd32(m, QMIC_REG_VA_MACRO, CDC_VA_CLK_RST_CTRL_MCLK_CONTROL, 1U, 0U);
        if (m->io.prm_clk) {
            (void)m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_TX_MCLK, 0U, 0);
            (void)m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_DCODEC,  0U, 0);
            (void)m->io.prm_clk(m->io.ctx, QMIC_PRM_CLK_MACRO,   0U, 0);
        }
        m->clocks_on = 0U;
    }
    m->initialized = 0U;
}

void qcom_mic_set_gain(QCOM_MIC_CTX *m, int ch, int8_t db) {
    if (!m || ch < 0 || ch > 1) return;
    if (db < -84) db = -84;
    if (db > 40)  db = 40;
    m->gain_db[ch] = db;
    if (m->streaming) {
        mic_wr32(m, QMIC_REG_TX_MACRO, CDC_TXn_TX_VOL_CTL((uint32_t)ch), qcom_tx_macro_vol_reg(db));
    }
}

void qcom_mic_set_mute(QCOM_MIC_CTX *m, int ch, uint8_t muted) {
    if (!m || ch < 0 || ch > 1) return;
    m->muted[ch] = muted ? 1U : 0U;
    if (m->streaming) {
        mic_upd32(m, QMIC_REG_TX_MACRO, CDC_TXn_TX_PATH_CTL((uint32_t)ch),
                  (1U << 4), muted ? (1U << 4) : 0U);
    }
}
