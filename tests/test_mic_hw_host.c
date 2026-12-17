/*
 * Host ASan+UBSan unit test for qcom_mic_hw.c (sheng SM8550 WCD9380 + SoundWire TX + TX Macro)
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../src/qcom_mic_hw.h"

typedef struct {
    uint32_t tlmm_cfg_108;
    uint32_t tlmm_io_108;
    uint32_t rst_low_seen;
    uint32_t rst_high_after_low;
    uint32_t lpi_cfg[16];
    uint32_t lpi_slew;
    uint32_t va_regs[0x100 / 4];
    uint32_t tx_regs[0x800 / 4];
    uint32_t swr_regs[0x6000 / 4];
    uint8_t  wcd_regs[0x4000];
    uint32_t last_rd_fifo;
    uint32_t rd_fifo_cnt;
    int      prm_on[1024];
    int      bank_switches;
} MOCK_HW;

static uint32_t mock_rd32(void *ctx, int region, uint32_t off) {
    MOCK_HW *h = (MOCK_HW *)ctx;
    switch (region) {
    case QMIC_REG_TLMM:
        if (off == QMIC_WCD9380_RST_GPIO * 0x1000U) return h->tlmm_cfg_108;
        if (off == QMIC_WCD9380_RST_GPIO * 0x1000U + 4U) return h->tlmm_io_108;
        return 0U;
    case QMIC_REG_LPI_TLMM:
        return h->lpi_cfg[(off / LPI_TLMM_REG_OFFSET) & 15U];
    case QMIC_REG_LPI_SLEW:
        return h->lpi_slew;
    case QMIC_REG_VA_MACRO:
        return h->va_regs[(off / 4U) & 0x3FU];
    case QMIC_REG_TX_MACRO:
        return h->tx_regs[(off / 4U) & 0x1FFU];
    case QMIC_REG_SWR_TX:
        if (off == SWRM_COMP_HW_VERSION) return 0x02000000U;
        if (off == SWRM_V2_0_LINK_STATUS) return 1U;
        if (off == SWRM_V2_0_CMD_FIFO_STATUS) return (h->rd_fifo_cnt << 16);
        if (off == SWRM_V2_0_CMD_FIFO_RD_FIFO_ADDR) {
            if (h->rd_fifo_cnt > 0U) h->rd_fifo_cnt--;
            return h->last_rd_fifo;
        }
        if (off == SWRM_V2_0_INTERRUPT_STATUS) return (1U << 10);
        if (off == SWRM_MCP_SLV_STATUS) return (1U << (3U * 2U)); /* dev_num 3 attached */
        if (off == SWRM_ENUMERATOR_SLAVE_DEV_ID_1(3U)) {
            /* mfr=0x0217 (id1[15:8]=0x02, id1[23:16]=0x17), part_hi=0x01 (id1[31:24]) */
            return (0x01U << 24) | (0x17U << 16) | (0x02U << 8) | 0x00U;
        }
        if (off == SWRM_ENUMERATOR_SLAVE_DEV_ID_2(3U)) {
            /* part_lo=0x0d (id2[7:0]) */
            return 0x0000030DU;
        }
        if (off < sizeof(h->swr_regs)) return h->swr_regs[off / 4U];
        return 0U;
    default:
        return 0U;
    }
}

static void mock_wr32(void *ctx, int region, uint32_t off, uint32_t val) {
    MOCK_HW *h = (MOCK_HW *)ctx;
    switch (region) {
    case QMIC_REG_TLMM:
        if (off == QMIC_WCD9380_RST_GPIO * 0x1000U) h->tlmm_cfg_108 = val;
        if (off == QMIC_WCD9380_RST_GPIO * 0x1000U + 4U) {
            h->tlmm_io_108 = val;
            if (val == 0U) h->rst_low_seen = 1U;
            else if (h->rst_low_seen && (val & 2U)) h->rst_high_after_low = 1U;
        }
        break;
    case QMIC_REG_LPI_TLMM:
        h->lpi_cfg[(off / LPI_TLMM_REG_OFFSET) & 15U] = val;
        break;
    case QMIC_REG_LPI_SLEW:
        h->lpi_slew = val;
        break;
    case QMIC_REG_VA_MACRO:
        h->va_regs[(off / 4U) & 0x3FU] = val;
        break;
    case QMIC_REG_TX_MACRO:
        h->tx_regs[(off / 4U) & 0x1FFU] = val;
        break;
    case QMIC_REG_SWR_TX:
        if (off == SWRM_V2_0_CMD_FIFO_WR_CMD) {
            uint16_t reg = (uint16_t)(val & 0xFFFFU);
            uint8_t  dev = (uint8_t)((val >> 20) & 0x0FU);
            uint8_t  dat = (uint8_t)((val >> 24) & 0xFFU);
            if (dev == SWRM_BROADCAST_DEV_NUM && (reg == SDW_SCP_FRAMECTRL_B0 || reg == SDW_SCP_FRAMECTRL_B1)) {
                h->bank_switches++;
            } else if (dev == 3U && reg < sizeof(h->wcd_regs)) {
                h->wcd_regs[reg] = dat;
            }
        } else if (off == SWRM_V2_0_CMD_FIFO_RD_CMD) {
            uint16_t reg = (uint16_t)(val & 0xFFFFU);
            uint8_t  cid = (uint8_t)((val >> 16) & 0x0FU);
            uint8_t  dev = (uint8_t)((val >> 20) & 0x0FU);
            uint8_t  v   = (dev == 3U && reg < sizeof(h->wcd_regs)) ? h->wcd_regs[reg] : 0xFFU;
            h->last_rd_fifo = ((uint32_t)cid << 8) | (uint32_t)v;
            h->rd_fifo_cnt = 1U;
        } else if (off < sizeof(h->swr_regs)) {
            h->swr_regs[off / 4U] = val;
        }
        break;
    }
}

static void mock_delay_us(void *ctx, uint32_t us) { (void)ctx; (void)us; }
static void mock_delay_ms(void *ctx, uint32_t ms) { (void)ctx; (void)ms; }
static int  mock_prm_clk(void *ctx, uint32_t clk_id, uint32_t freq_hz, int en) {
    MOCK_HW *h = (MOCK_HW *)ctx;
    (void)freq_hz;
    if (clk_id < 1024U) h->prm_on[clk_id] = en;
    return 0;
}

int main(void) {
    MOCK_HW hw;
    memset(&hw, 0, sizeof(hw));
    hw.wcd_regs[WCD938X_DIGITAL_EFUSE_REG_0] = 0x00U; /* WCD9380 */

    QCOM_MIC_IO io = { &hw, mock_rd32, mock_wr32, mock_delay_us, mock_delay_ms, mock_prm_clk, NULL };
    QCOM_MIC_CTX m;
    qcom_mic_init_ctx(&m, &io);

    assert(qcom_wcd_micb_vout(2750U) == 35U);
    assert(qcom_mic_hw_bringup(&m) == 0);
    assert(m.initialized == 1U);
    assert(m.swrm_version == 0x02000000U);
    assert(m.wcd_dev_num == 3U);
    assert(m.wcd_efuse_id == 0x00U);
    assert(hw.rst_low_seen == 1U && hw.rst_high_after_low == 1U);
    assert(hw.prm_on[QMIC_PRM_CLK_TX_MCLK] == 1 && hw.prm_on[QMIC_PRM_CLK_MACRO] == 1 && hw.prm_on[QMIC_PRM_CLK_DCODEC] == 1);
    assert(hw.swr_regs[SWRM_LINK_MANAGER_EE / 4U] == SWRM_EE_CPU1);
    assert(hw.swr_regs[SWRM_MCP_FRAME_CTRL_BANK_ADDR(0) / 4U] == SWRM_FRAME_50X16);
    assert((hw.wcd_regs[WCD938X_ANA_MICB1] & 0x3FU) == 35U);
    assert((hw.wcd_regs[WCD938X_ANA_MICB4] & 0x3FU) == 35U);

    assert(qcom_mic_hw_start(&m) == 0);
    assert(m.streaming == 1U);
    assert(hw.bank_switches == 1);
    assert((hw.wcd_regs[WCD938X_ANA_MICB1] & 0xC0U) == 0x40U);
    assert((hw.wcd_regs[WCD938X_ANA_MICB4] & 0xC0U) == 0x40U);
    assert(hw.wcd_regs[SDW_DPN_CHANNELEN(1U, 1U)] == 0x01U); /* ADC1 */
    assert(hw.wcd_regs[SDW_DPN_CHANNELEN(2U, 1U)] == 0x02U); /* ADC4 */
    assert(hw.wcd_regs[SDW_DPN_LANECTRL(1U, 1U)] == 1U);
    assert(hw.wcd_regs[SDW_DPN_LANECTRL(2U, 1U)] == 2U);
    assert((hw.swr_regs[SWRM_DPn_PORT_CTRL_BANK(3U, 1U) / 4U] >> 24) == 1U);
    assert((hw.swr_regs[SWRM_DPn_PORT_CTRL_BANK(4U, 1U) / 4U] >> 24) == 2U);
    assert(hw.swr_regs[SWRM_DPn_PORT_CTRL_2_BANK(3U, 1U) / 4U] == 1U);
    assert(hw.swr_regs[SWRM_DPn_PORT_CTRL_2_BANK(4U, 1U) / 4U] == 2U);
    assert((hw.wcd_regs[WCD938X_ANA_TX_CH1] & 0x1FU) == 5U);
    assert((hw.wcd_regs[WCD938X_ANA_TX_CH4] & 0x1FU) == 5U);
    assert((hw.wcd_regs[WCD938X_MICB1_TEST_CTL_2] & 1U) == 1U);
    assert((hw.wcd_regs[WCD938X_MICB4_TEST_CTL_2] & 1U) == 1U);
    assert(hw.tx_regs[CDC_TX_INP_MUX_ADC_MUXn_CFG0(0U) / 4U] == 0x05U); /* DEC0 <- SWR_MIC4 */
    assert(hw.tx_regs[CDC_TX_INP_MUX_ADC_MUXn_CFG0(1U) / 4U] == 0x0AU); /* DEC1 <- SWR_MIC9 */
    assert(hw.tx_regs[CDC_TXn_TX_PATH_CTL(0U) / 4U] == ((1U << 5) | 4U)); /* CLK_EN, unmuted, 48kHz */
    assert(hw.tx_regs[CDC_TXn_TX_PATH_CTL(1U) / 4U] == ((1U << 5) | 4U));
    assert(hw.tx_regs[CDC_TXn_TX_VOL_CTL(0U) / 4U] == 6U);

    qcom_mic_set_gain(&m, 0, -12);
    assert(hw.tx_regs[CDC_TXn_TX_VOL_CTL(0U) / 4U] == (uint8_t)(-12));
    qcom_mic_set_mute(&m, 1, 1);
    assert((hw.tx_regs[CDC_TXn_TX_PATH_CTL(1U) / 4U] & (1U << 4)) != 0U);

    qcom_mic_hw_stop(&m);
    assert(m.streaming == 0U);
    assert(hw.bank_switches == 2);
    assert(hw.wcd_regs[SDW_DPN_CHANNELEN(1U, 0U)] == 0x00U);
    assert(hw.wcd_regs[SDW_DPN_CHANNELEN(2U, 0U)] == 0x00U);

    qcom_mic_hw_shutdown(&m);
    assert(m.initialized == 0U);
    assert(hw.prm_on[QMIC_PRM_CLK_TX_MCLK] == 0);

    printf("PASS: test_mic_hw_host\n");
    return 0;
}
