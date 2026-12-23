/*
 * winsheng_battmgr_ipc.h - Shared kernel-to-kernel ABI between QcomAudio.sys
 * (ADSP SMEM GLink PMIC_RTR_ADSP_APPS owner) and QcomPower.sys (Windows battc.sys
 * battery miniclass driver) for Xiaomi Pad 6S Pro (sheng, SM8550).
 *
 * Keep identical across QcomAudio/src/ and QcomPower/src/.
 */
#ifndef WINSHENG_BATTMGR_IPC_H
#define WINSHENG_BATTMGR_IPC_H

#if defined(_MSC_VER) && !defined(__clang__)
#ifndef _STDINT
#define _STDINT
typedef signed char        int8_t;
typedef unsigned char      uint8_t;
typedef short              int16_t;
typedef unsigned short     uint16_t;
typedef int                int32_t;
typedef unsigned int       uint32_t;
typedef long long          int64_t;
typedef unsigned long long uint64_t;
#endif
#else
#include <stdint.h>
#endif

#define WINSHENG_BATTMGR_CB_NAME        L"\\Callback\\WinShengBattmgr"
#define WINSHENG_BATTMGR_REQ_CB_NAME    L"\\Callback\\WinShengBattmgrReq"
#define WINSHENG_BATTMGR_REQ_REFRESH     1U
#define WINSHENG_BATTMGR_REQ_CHARGE_MODE 2U
#define WINSHENG_CHARGE_MODE_AUTO        0U
#define WINSHENG_CHARGE_MODE_BYPASS      1U

#define WINSHENG_BATTMGR_MAGIC          0x54544142U /* 'BATT' */
#define WINSHENG_BATTMGR_VERSION        2U

/* ValidMask bits */
#define WINSHENG_BM_VALID_SOC           (1U << 0)
#define WINSHENG_BM_VALID_VOLT          (1U << 1)
#define WINSHENG_BM_VALID_CURR          (1U << 2)
#define WINSHENG_BM_VALID_TEMP          (1U << 3)
#define WINSHENG_BM_VALID_USB           (1U << 4)
#define WINSHENG_BM_VALID_FG12          (1U << 5)
#define WINSHENG_BM_VALID_DESIGN_FULL   (1U << 6)
#define WINSHENG_BM_VALID_TIME          (1U << 7)
#define WINSHENG_BM_VALID_STATUS        (1U << 8)
#define WINSHENG_BM_VALID_CYCLES        (1U << 9)
#define WINSHENG_BM_VALID_XM_FASTCHG    (1U << 10)
#define WINSHENG_BM_VALID_HEALTH        (1U << 11)
#define WINSHENG_BM_VALID_SMART_CHG     (1U << 12)

/* Standard Linux POWER_SUPPLY_STATUS values reported by BATT_STATUS (prop 0) */
#define WINSHENG_PSY_STATUS_UNKNOWN      0U
#define WINSHENG_PSY_STATUS_CHARGING     1U
#define WINSHENG_PSY_STATUS_DISCHARGING  2U
#define WINSHENG_PSY_STATUS_NOT_CHARGING 3U
#define WINSHENG_PSY_STATUS_FULL         4U

/* Standard Linux POWER_SUPPLY_USB_TYPE values reported by USB_TYPE / XM_BATT_REAL_TYPE */
#define WINSHENG_USB_TYPE_UNKNOWN        0U
#define WINSHENG_USB_TYPE_SDP            1U
#define WINSHENG_USB_TYPE_DCP            2U
#define WINSHENG_USB_TYPE_CDP            3U
#define WINSHENG_USB_TYPE_ACA            4U
#define WINSHENG_USB_TYPE_C              5U
#define WINSHENG_USB_TYPE_PD             6U
#define WINSHENG_USB_TYPE_PD_DRP         7U
#define WINSHENG_USB_TYPE_PD_PPS         8U
#define WINSHENG_USB_TYPE_APPLE_BRICK    9U

typedef struct _WINSHENG_BATTMGR_SNAPSHOT {
    uint32_t Magic;
    uint32_t Version;
    uint32_t Seq;
    uint32_t ValidMask;

    uint32_t Present;           /* BATT_PRESENT (prop 2) */
    uint32_t BattStatus;        /* BATT_STATUS (prop 0): WINSHENG_PSY_STATUS_* */
    uint32_t Percent;           /* 0..100 (mainline dual FG1+FG2, fallback BATT_CAPACITY/100) */
    uint32_t Fg1RmMah;          /* XM_BATT_FG1_RM (0x8a), mAh */
    uint32_t Fg1FccMah;         /* XM_BATT_FG1_FCC (0x8b), mAh */
    uint32_t Fg2RmMah;          /* XM_BATT_FG2_RM (0xa6), mAh */
    uint32_t Fg2FccMah;         /* XM_BATT_FG2_FCC (0xa7), mAh */
    uint32_t DesignMah;         /* BATT_CHG_FULL_DESIGN (prop 17) / 1000, mAh */
    uint32_t FullMah;           /* BATT_CHG_FULL (prop 18) / 1000, mAh */
    uint32_t ChargeCounterMah;  /* BATT_CHG_COUNTER (prop 15) / 1000, mAh */
    uint32_t CycleCount;        /* BATT_CYCLE_COUNT (prop 16) */

    uint32_t VoltageMv;         /* BATT_VOLT_NOW (prop 7) / 1000, mV */
    int32_t  CurrentMa;         /* -BATT_CURR_NOW (prop 9) / 1000, mA (+charging, -discharging) */
    int32_t  TempC_x100;        /* BATT_TEMP (prop 13), hundredths of degC (e.g. 2530 = 25.30C) */
    uint32_t TimeToEmptySec;    /* BATT_TTE_AVG (prop 21), seconds */
    uint32_t TimeToFullSec;     /* BATT_TTF_AVG (prop 20), seconds */

    uint32_t UsbOnline;         /* USB_ONLINE (prop 0) */
    uint32_t UsbType;           /* USB_TYPE (prop 6) */
    uint32_t UsbAdapType;       /* USB_ADAP_TYPE (prop 7) */
    uint32_t UsbVoltageMv;      /* USB_VOLT_NOW (prop 1) / 1000, mV */
    uint32_t UsbCurrentMa;      /* USB_CURR_NOW (prop 3) / 1000, mA */
    uint32_t UsbCurrentMaxMa;   /* USB_CURR_MAX (prop 4) / 1000, mA */
    uint32_t UsbInputLimitMa;   /* USB_INPUT_CURR_LIMIT (prop 5) / 1000, mA */

    uint32_t RealType;          /* XM_BATT_REAL_TYPE (0x07) */
    uint32_t PowerMaxW;         /* XM_BATT_POWER_MAX (0x33), W */
    uint32_t QuickChargeType;   /* XM_BATT_QUICK_CHARGE_TYPE (0x31) */
    uint32_t Authentic;         /* XM_BATT_AUTHENTIC (0x03): FG1 auth status */
    uint32_t SlaveAuthentic;    /* XM_BATT_SLAVE_AUTHENTIC (0xa5): FG2 auth status */
    uint32_t PdVerified;        /* XM_BATT_PD_VERIFED (0x18): MiPPS auth status */
    uint32_t FastchgMode;       /* XM_BATT_FASTCHGMODE (0x2b): MiPPS fast charge active */
    uint32_t AdapterId;         /* XM_BATT_ADAPTER_ID (0x16) */
    uint32_t AdapterSvid;       /* XM_BATT_ADAPTER_SVID (0x17) */
    uint32_t Pdo2;              /* XM_BATT_PDO2 (0x19) */
    uint32_t ApdoMax;           /* XM_BATT_APDO_MAX (0x32) */

    /* v2 additions (UniXNU-sheng#174 parity: health metadata + SM8550 smart_chg bypass) */
    uint32_t Health;            /* BATT_HEALTH (prop 1): 1=Good, 2=Overheat, 3=Dead, etc. */
    uint32_t SohPercent;        /* BATT_SOH (prop 5): 1..100% (0 = unknown) */
    uint32_t SmartChgRaw;       /* XM_PROP_SMART_CHG (0x70) normalized readback */
    uint32_t ChargeInhibited;   /* 1 when smart_chg bypass is actively holding at limit */
} WINSHENG_BATTMGR_SNAPSHOT;

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
_Static_assert(sizeof(WINSHENG_BATTMGR_SNAPSHOT) == 42U * 4U, "WINSHENG_BATTMGR_SNAPSHOT size");
#endif

#endif /* WINSHENG_BATTMGR_IPC_H */
