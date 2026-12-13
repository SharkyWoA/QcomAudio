/*
 * qcom_aud_hw.h - SM8550 ADSP PIL + GLink + APPS-SMMU + AudioReach + Dual CS35L43 Hardware Engine
 */
#pragma once

#include <wdm.h>

#ifndef _VCRUNTIME_H
#define _VCRUNTIME_H
#endif
#ifndef _VCRT_COMPILER_PREPROCESSOR
#define _VCRT_COMPILER_PREPROCESSOR 1
#endif
#ifndef _VCRUNTIME_DISABLED_WARNINGS
#define _VCRUNTIME_DISABLED_WARNINGS 4514
#endif

#ifndef _STDINT
#define _STDINT
typedef INT8    int8_t;
typedef UINT8   uint8_t;
typedef INT16   int16_t;
typedef UINT16  uint16_t;
typedef INT32   int32_t;
typedef UINT32  uint32_t;
typedef INT64   int64_t;
typedef UINT64  uint64_t;
#ifndef UINT8_MAX
#define UINT8_MAX  0xFFU
#endif
#ifndef UINT16_MAX
#define UINT16_MAX 0xFFFFU
#endif
#ifndef UINT32_MAX
#define UINT32_MAX 0xFFFFFFFFU
#endif
#ifndef UINT64_MAX
#define UINT64_MAX 0xFFFFFFFFFFFFFFFFULL
#endif
#endif

#include "qcom_lpass_proto.h"
#include "cirrus_fw.h"
#include "qcom_spk_eq.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef CIRRUS_HALO_DSP_ADDR_DEFINED
#define CIRRUS_HALO_DSP_ADDR_DEFINED
#define CIRRUS_HALO_XM_PACKED_BASE   0x02000000U
#define CIRRUS_HALO_XM_UNPACKED_BASE 0x02800000U
#define CIRRUS_HALO_YM_PACKED_BASE   0x02C00000U
#define CIRRUS_HALO_YM_UNPACKED_BASE 0x03400000U
#define CIRRUS_HALO_PM_PACKED_BASE   0x03800000U

/* 1:1 with Linux drivers/firmware/cirrus/cs_dsp.c cs_dsp_halo_region_to_reg() */
QCOMAUD_INLINE uint32_t cirrus_halo_dsp_addr(uint16_t mem_type, uint32_t word_offset)
{
    if (word_offset >= 0x00200000U) {
        return 0U;
    }
    switch (mem_type) {
    case CIRRUS_WMFW_HALO_XM_PACKED:
        return (CIRRUS_HALO_XM_PACKED_BASE + (word_offset * 3U)) & ~3U;
    case CIRRUS_WMFW_XM:
        return CIRRUS_HALO_XM_UNPACKED_BASE + (word_offset * 4U);
    case CIRRUS_WMFW_HALO_YM_PACKED:
        return (CIRRUS_HALO_YM_PACKED_BASE + (word_offset * 3U)) & ~3U;
    case CIRRUS_WMFW_YM:
        return CIRRUS_HALO_YM_UNPACKED_BASE + (word_offset * 4U);
    case CIRRUS_WMFW_HALO_PM_PACKED:
    case CIRRUS_WMFW_PM:
        return CIRRUS_HALO_PM_PACKED_BASE + (word_offset * 5U);
    case CIRRUS_WMFW_ABSOLUTE:
    case CIRRUS_WMDR_ABSOLUTE:
        return word_offset;
    default:
        return 0U;
    }
}
#endif

#define QCOM_AUDIO_TAG             'ADUQ'
#define QCOMAUD_SAMPLE_RATE           48000U
#define QCOMAUD_CHANNELS              2U
#define QCOMAUD_BITS_PER_SAMPLE       16U
#define QCOMAUD_BLOCK_ALIGN           4U
#define QCOMAUD_AVG_BYTES_PER_SEC     (QCOMAUD_SAMPLE_RATE * QCOMAUD_BLOCK_ALIGN) /* 192000 */
#define QCOMAUD_10MS_BYTES            1920U
#define QCOMAUD_5MS_BYTES             960U
#define QCOMAUD_2MS_BYTES             384U
#define QCOMAUD_1MS_BYTES             192U
#define QCOMAUD_HW_FIFO_BYTES         128U
#define QCOMAUD_STAGE_BYTES           8192U          /* 2x 4KB contiguous ADSP DMA staging ring */
#define QCOMAUD_MAX_NOTIFY_EVENTS     8U

/* Volume range in 1/65536 dB: -102.0 dB to 0.0 dB in 0.125 dB steps (1:1 Linux cs35l41.c dig_vol_tlv + sheng HiFi.conf AMP_GAIN=18/+18.5 dB, 0.0 dB digital max) */
#define QCOMAUD_VOL_MIN_DB_FIXED      QCOMAUD_CS35L43_VOL_MIN_DB_Q16
#define QCOMAUD_VOL_MAX_DB_FIXED      QCOMAUD_CS35L43_VOL_MAX_DB_Q16
#define QCOMAUD_VOL_STEP_DB_FIXED     QCOMAUD_CS35L43_VOL_STEP_Q16   /* 0.125 dB native CS35L43 step */
#define QCOMAUD_VOL_DEFAULT_DB_FIXED  (-24 * 65536)                  /* -24 dB comfortable stereo default at +18.5 dB AMP_GAIN */

typedef struct _QCOM_AUD_HW QCOM_AUD_HW;

/* Logging helpers (C:\Users\Public\qcom_audio.log) */
VOID QcomAudLogFmt(const char *fmt, ...);
VOID QcomAudLogFlush(VOID);

/* Lifecycle */
NTSTATUS QcomAudHwCreate(QCOM_AUD_HW **OutHw);
NTSTATUS QcomAudHwAttachIpccIrq(QCOM_AUD_HW *Hw, PCM_PARTIAL_RESOURCE_DESCRIPTOR IrqDesc);
VOID     QcomAudHwDestroy(QCOM_AUD_HW *Hw);

/* Stream management (PASSIVE_LEVEL) */
NTSTATUS QcomAudHwAttachRing(
    QCOM_AUD_HW *Hw,
    PVOID       RingVa,
    ULONGLONG   RingPa,
    ULONG       RingSize,
    ULONG       AllocSize,
    ULONG       NotificationCount,
    ULONG      *OutFifoBytes
);
VOID QcomAudHwDetachRing(QCOM_AUD_HW *Hw);

NTSTATUS QcomAudHwStartStream(QCOM_AUD_HW *Hw);
VOID     QcomAudHwStopStream(QCOM_AUD_HW *Hw, BOOLEAN ResetPosition);

/* Position & Notification Events (may be called at <= DISPATCH_LEVEL) */
VOID QcomAudHwGetPosition(
    QCOM_AUD_HW *Hw,
    ULONGLONG  *OutPlayOffset,
    ULONGLONG  *OutWriteOffset
);
NTSTATUS QcomAudHwRegisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event);
NTSTATUS QcomAudHwUnregisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event);

/* Topology Volume & Mute Controls (PASSIVE_LEVEL, safe hardware ceiling enforced) */
LONG    QcomAudHwGetVolume(QCOM_AUD_HW *Hw, LONG Channel);
VOID    QcomAudHwSetVolume(QCOM_AUD_HW *Hw, LONG Channel, LONG LevelFixedDb);
BOOLEAN QcomAudHwGetMute(QCOM_AUD_HW *Hw, LONG Channel);
VOID    QcomAudHwSetMute(QCOM_AUD_HW *Hw, LONG Channel, BOOLEAN Muted);

/* Microphone Capture Stream Management (WCD9380 + SoundWire TX + LPASS TX Macro + AudioReach TX_CODEC_DMA_TX_3) */
#define QCOMAUD_MIC_VOL_MIN_DB_FIXED     (-24 * 65536)
#define QCOMAUD_MIC_VOL_MAX_DB_FIXED     (24 * 65536)
#define QCOMAUD_MIC_VOL_STEP_DB_FIXED    (65536)       /* 1.0 dB */
#define QCOMAUD_MIC_VOL_DEFAULT_DB_FIXED (6 * 65536)   /* +6 dB */

NTSTATUS QcomAudHwCapAttachRing(
    QCOM_AUD_HW *Hw,
    PVOID        RingVa,
    ULONGLONG    RingPa,
    ULONG        RingSize,
    ULONG        AllocSize,
    ULONG        NotificationCount,
    ULONG       *OutFifoBytes
);
VOID     QcomAudHwCapDetachRing(QCOM_AUD_HW *Hw);
NTSTATUS QcomAudHwCapStartStream(QCOM_AUD_HW *Hw);
VOID     QcomAudHwCapStopStream(QCOM_AUD_HW *Hw, BOOLEAN ResetPosition);
VOID     QcomAudHwCapGetPosition(QCOM_AUD_HW *Hw, ULONGLONG *OutWriteOffset, ULONGLONG *OutReadOffset);
NTSTATUS QcomAudHwCapRegisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event);
NTSTATUS QcomAudHwCapUnregisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event);
LONG     QcomAudHwCapGetVolume(QCOM_AUD_HW *Hw, LONG Channel);
VOID     QcomAudHwCapSetVolume(QCOM_AUD_HW *Hw, LONG Channel, LONG LevelFixedDb);
BOOLEAN  QcomAudHwCapGetMute(QCOM_AUD_HW *Hw, LONG Channel);
VOID     QcomAudHwCapSetMute(QCOM_AUD_HW *Hw, LONG Channel, BOOLEAN Muted);

/* DisplayPort Audio Playback Stream Management (SM8550 DP0 -> AudioReach MODULE_ID_DISPLAY_PORT_SINK) */
typedef VOID (*QCOMAUD_DP_JACK_CB)(PVOID Context, BOOLEAN Connected);
VOID     QcomAudHwSetDpJackCallback(QCOM_AUD_HW *Hw, QCOMAUD_DP_JACK_CB Cb, PVOID Context);
BOOLEAN  QcomAudHwDpIsConnected(QCOM_AUD_HW *Hw);

NTSTATUS QcomAudHwDpAttachRing(
    QCOM_AUD_HW *Hw,
    PVOID        RingVa,
    ULONGLONG    RingPa,
    ULONG        RingSize,
    ULONG        AllocSize,
    ULONG        NotificationCount,
    ULONG       *OutFifoBytes
);
VOID     QcomAudHwDpDetachRing(QCOM_AUD_HW *Hw);
NTSTATUS QcomAudHwDpStartStream(QCOM_AUD_HW *Hw);
VOID     QcomAudHwDpStopStream(QCOM_AUD_HW *Hw, BOOLEAN ResetPosition);
VOID     QcomAudHwDpGetPosition(QCOM_AUD_HW *Hw, ULONGLONG *OutPlayOffset, ULONGLONG *OutWriteOffset);
NTSTATUS QcomAudHwDpRegisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event);
NTSTATUS QcomAudHwDpUnregisterEvent(QCOM_AUD_HW *Hw, PKEVENT Event);
LONG     QcomAudHwDpGetVolume(QCOM_AUD_HW *Hw, LONG Channel);
VOID     QcomAudHwDpSetVolume(QCOM_AUD_HW *Hw, LONG Channel, LONG LevelFixedDb);
BOOLEAN  QcomAudHwDpGetMute(QCOM_AUD_HW *Hw, LONG Channel);
VOID     QcomAudHwDpSetMute(QCOM_AUD_HW *Hw, LONG Channel, BOOLEAN Muted);

/* Live 10-band Speaker Parametric EQ & CS35L43 Tweeter Balance (PASSIVE_LEVEL) */
NTSTATUS QcomAudHwGetSpeakerEq(QCOM_AUD_HW *Hw, QCOMAUD_SPK_EQ_BLOB *OutBlob);
NTSTATUS QcomAudHwSetSpeakerEq(QCOM_AUD_HW *Hw, const QCOMAUD_SPK_EQ_BLOB *InBlob);
NTSTATUS QcomAudHwResetSpeakerEq(QCOM_AUD_HW *Hw, QCOMAUD_SPK_EQ_BLOB *OutBlob);

#ifdef __cplusplus
}
#endif
