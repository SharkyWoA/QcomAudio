"""Run with python -m unittest discover -s tests using a native C compiler."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class CaptureTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        src = Path(__file__).resolve().parents[1] / 'src/qcom_aud_hw.c'
        self.source = src.read_text(encoding='utf-8')

    def test_capture_events(self):
        self.assertIn('480U /* num_frames_per_buffer', self.source)
        self.assertIn('KeSetEvent(&Hw->CapPumpTickEvent', self.source)
        start = self.source.split('NTSTATUS QcomAudHwCapStartStream(')[1].split('VOID QcomAudHwCapStopStream(')[0]
        self.assertLess(start.index('KeClearEvent(&Hw->CapPumpIdleEvent'), start.index('KeSetEvent(&Hw->CapPumpWakeEvent'))
        stop = self.source.split('VOID QcomAudHwCapStopStream(')[1].split('VOID QcomAudHwCapGetPosition(')[0]
        self.assertNotIn('CapPumpWakeEvent', stop)

    def test_capture(self):
        cc = os.environ.get('HOST_CC') or shutil.which('cc') or shutil.which('clang')
        if not cc:
            self.skipTest('set HOST_CC to a native C compiler')
        # Compile the actual packet copy and position paths with kernel calls stubbed out.
        def section(begin, end):
            i = self.source.index(begin)
            return self.source[i:self.source.index(end, i)]
        # Pass a complete GPR response through the driver parser and queue.
        code = STUBS + section('static uint32_t Le32(', 'static uint16_t Le16(')
        code += 'typedef struct {\n' + section('    /* Capture RD_SH_MEM_EP_DATA_BUFFER_DONE_V2', '} GLINK_CTX;')
        code += '} GLINK_CTX;\n'
        code += section('static VOID OnGprPacket(GLINK_CTX *g, const uint8_t *buf, uint32_t len) {',
                        '    if (op == DATA_CMD_RSP_WR_SH_MEM_EP_DATA_DONE_V2')
        code += section('    if (op == AR_DATA_CMD_RSP_RD_SH_MEM_EP_DONE_V2', '    if (!g->awaiting_rsp || tok')
        code += '}\n' + section('static BOOLEAN GlinkPopCapDone(', 'static BOOLEAN GprSendSync(')
        code += section('static uint32_t CapRingOffset(', 'static VOID QcomAudCapPumpThreadProc(')
        code += section('VOID QcomAudHwCapGetPosition(', 'NTSTATUS QcomAudHwCapRegisterEvent(')
        code += 'static void receive(QCOM_AUD_HW *Hw, uint32_t addrLo, uint32_t dataOff, uint32_t dataSz) {\n'
        code += '    const uint32_t slotSz=1920, period=1920, nSlots=4, tokBase=0x7000; do {\n'
        code += section('                uint32_t stageOff = addrLo -', '                /* Re-queue this slot')
        code += '} while (0); }\n' + CASES
        src = self.root / 'capture.c'
        src.write_text(code, encoding='utf-8')
        binary = self.root / 'capture.exe'
        subprocess.run([cc, '-std=c11', '-O2', str(src), '-o', str(binary)], check=True)
        subprocess.run([str(binary)], check=True, timeout=10)


STUBS = r'''
#include <stdint.h>
#include <assert.h>
#include <string.h>
#define QCOMAUD_BLOCK_ALIGN 4U
#define VOID void
#define MAX_CAP_DONE_Q 32U
#define AR_DATA_CMD_RSP_RD_SH_MEM_EP_DONE_V2 0x05001005U
#define BOOLEAN int
#define FALSE 0
#define TRUE 1
#define GlinkLockAcquire(g) ((void)0)
#define GlinkLockRelease(g) ((void)0)
#define KIRQL int
#define LONG64 int64_t
#define ULONGLONG uint64_t
#define KeAcquireSpinLock(a,b) ((void)0)
#define KeReleaseSpinLock(a,b) ((void)0)
#define KeQueryPerformanceCounter(a) ((struct clock){0})
#define KeMemoryBarrier() ((void)0)
#define RtlCopyMemory memcpy
#define ArSubmitCapBuffer(a,b,c,d) (++requeued)
#define SignalCapNotifyEvents(a) (++notifications)
struct clock { int QuadPart; };
typedef struct {
    uint8_t CapStageVa[8192], *CapRingVa;
    uint32_t CapStageDmaAddr, CapRingSize, CapLastDoneQpc;
    int64_t CapWriteBytes;
} QCOM_AUD_HW;
static unsigned notifications, shortDone, doneOk, invalid, requeued, nonZero;
static int32_t peakAbs;
'''

CASES = r'''
int main(void) {
    QCOM_AUD_HW hw = {0};
    uint64_t w, r;
    hw.CapStageDmaAddr = 0x10000;
    QcomAudHwCapGetPosition(&hw, &w, &r);
    assert(w == 0 && r == 0);
    uint8_t ring[3840] = {0};
    hw.CapRingVa = ring;
    hw.CapRingSize = sizeof(ring);
    GLINK_CTX g = {0};
    uint64_t total = 0;
    for (unsigned i = 0; i < 887; i++) {
        uint32_t slot = i % 4 * 1920, n = i ? 1920 : 576;
        for (unsigned j = 0; j < n; j++) hw.CapStageVa[slot+j] = (total+j) % 251;
        /* rd_sh_mem_ep_api.h: data_size then timestamp_lsw, timestamp_msw,
         * flags and num_frames. Exercise nonzero timestamps and low-word wrap. */
        const uint64_t ts = 0xffffd8f0ULL + i * 10000ULL;
        uint32_t packet[20] = {
            (80U << 8) | (6U << 4), 0, 0x6022, 1, 0x7000+i%4, 0x05001005,
            0, hw.CapStageDmaAddr+slot, 1, 123, n, (uint32_t)ts, (uint32_t)(ts >> 32),
            0x80000000U, 1, 0, 0, 0, 0, 0
        };
        uint32_t addr, bytes, offset, token;
        OnGprPacket(&g, (const uint8_t *)packet, sizeof(packet));
        assert(GlinkPopCapDone(&g, &addr, &bytes, &offset, &token));
        assert(token == packet[4] && addr == packet[7] && bytes == n);
        receive(&hw, addr, offset, bytes);
        for (unsigned j = 0; j < n; j++) assert(hw.CapRingVa[(total+j)%3840] == (total+j)%251);
        total += n;
        QcomAudHwCapGetPosition(&hw, &w, &r);
        assert(w == total % 3840 && r == w && notifications == total/1920);
        if (i == 438) assert(total == 841536);
    }
    assert(total == 1701696 && shortDone == 1 && doneOk == 887);
    receive(&hw, hw.CapStageDmaAddr, 0, 0);
    receive(&hw, hw.CapStageDmaAddr, 4, 1920);
    receive(&hw, hw.CapStageDmaAddr, 0, 6);
    receive(&hw, hw.CapStageDmaAddr, UINT32_MAX, 4);
    receive(&hw, hw.CapStageDmaAddr+1, 0, 1920);
    receive(&hw, hw.CapStageDmaAddr+7680, 0, 1920);
    assert(invalid == 6 && requeued == 4 && (uint64_t)hw.CapWriteBytes == total);
    /* Resume with a partially filled period and a counter beyond 4 GiB. */
    hw.CapWriteBytes = 3840LL * 1200000 + 576;
    notifications = 0;
    receive(&hw, hw.CapStageDmaAddr, 4, 576);
    assert(notifications == 0);
    receive(&hw, hw.CapStageDmaAddr, 0, 768);
    QcomAudHwCapGetPosition(&hw, &w, &r);
    assert(notifications == 1 && w == 1920 && r == w);
    return 0;
}
'''
