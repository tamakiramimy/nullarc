// PhxFB: the 780M's display as an IOFramebuffer that PhxAccel (NMXAccel) composites for WindowServer.
// Like NullMoth's NMIntelFB (phase 1), it takes over the mode the firmware (GOP) already lit, at boot in place of the
// firmware framebuffer (IONDRV), and by default leaves display engine addressing unchanged: the scan-out surface is the boot console's
// (IOPlatformExpert::getConsoleInfo), the accelerator's display pipe copies each finished frame into a write-combined CPU
// mapping of it, and a timer at the panel's refresh (measured on the display engine, measureRefresh) stands in for the VBL
// interrupt WindowServer paces an accelerated display on.
#include <IOKit/IOLib.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/graphics/IOFramebuffer.h>
#include <IOKit/graphics/IODisplay.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <pexpert/pexpert.h>
#include <kern/thread_call.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IORangeAllocator.h>
#include <IOKit/IOSubMemoryDescriptor.h>
#include <libkern/OSAtomic.h>
#include <IOKit/IOCommandGate.h>
#include <sys/sysctl.h>
#include "nvrm_vram_abi.h"
#include "nvrm_gpuva_abi.h"
#include "phx_panel_timing.h"
#include "localdp.h"

void phxAgdcInstall();   // phxagdc.cpp: the AppleGraphicsDeviceControl that reports this panel (debug.phxagdc)
void phxAgdcRemove();
void phxHoldInit(IOService *fb, unsigned bootHoldSec);   // phxagdc.cpp: debug.phxfb_hold keeps this framebuffer (and so the GPU) busy
void phxHoldAdd(IOService *fb);

#define PFBLOG(fmt, ...) IOLog("PhxFB: " fmt "\n", ##__VA_ARGS__)

static int gAlias = 1;
static bool gAliasSysctl;
SYSCTL_INT(_debug, OID_AUTO, phxfb_alias, CTLFLAG_RW | CTLFLAG_LOCKED, &gAlias, 0,
           "1 = frames are copied into the scan-out through its system-RAM address (the carve-out), 0 = through the GPU's BAR");

// The VBL tick. XNU's timer coalescing moves a kernel deadline by up to an eighth of its delay, at most 1 ms, so a
// 120 Hz tick could land anywhere in the first millisecond after the vblank it stands for. The system-critical urgency
// that is never moved is not exported to kexts (thread_call_enter_delayed_with_leeway), so the tick is armed 1.5 ms
// early and re-armed for its deadline from there, each stage with an eighth of the previous slop, until less than
// 50 us remain (debug.phxfb_vbl_staged, 0 = one plain deadline). The lateness of each tick is summed for the
// measurements, and nvrm-accel.cpp times its presents against the last tick (gPhxVblLastAbs, gPhxFrameAbs).
static int gVblStaged = 1;
static SInt64 gVblN, gVblLateUsSum, gVblLateUsMax;
uint64_t gPhxVblLastAbs, gPhxFrameAbs;
volatile uint64_t gPhxVblSeq;   // ticks so far, counted before the handlers run: the display pipe completes on the next one
SYSCTL_INT(_debug, OID_AUTO, phxfb_vbl_staged, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblStaged, 0,
           "1 = the VBL tick is armed early and re-armed until its deadline (little coalescing slop), 0 = one plain deadline");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_n, CTLFLAG_RD | CTLFLAG_LOCKED, &gVblN, "VBL ticks fired");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_late_us_sum, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblLateUsSum, "microseconds the VBL ticks fired past their deadlines, summed");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_late_us_max, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblLateUsMax, "the latest VBL tick, microseconds past its deadline (writable: 0 restarts it)");
int phxSpawnHdmi(int enable);
static int phxfb_hdmi_sysctl SYSCTL_HANDLER_ARGS;
static int phxfb_refresh_sysctl SYSCTL_HANDLER_ARGS;
SYSCTL_PROC(_debug, OID_AUTO, phxfb_hdmi, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_hdmi_sysctl, "I",
            "1 = spawn PhxHDMIHead (external 1080p60 HDMI head), 0 = terminate it");
SYSCTL_PROC(_debug, OID_AUTO, phxfb_refresh_mhz, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_KERN,
            NULL, 0, phxfb_refresh_sysctl, "I",
            "primary panel refresh in mHz (read current; write 1 to re-measure OTG0, or 24000..360000 to set VBL rate)");

// Double-buffered scan-out (f7bsc patch). The display pipe used to copy every frame straight into the one surface DCN is
// scanning, at a moment set by the software VBL tick, which has no phase relation to the panel's real vblank: the copy
// raced the scan line and fast motion tore. With this on, the copy goes into a second surface in the carve-out and
// HUBP0's primary address is then switched to it; DCN latches the new address at VUPDATE (in vblank), so a frame is
// never shown half old, half new. debug.phxfb_dbuf: 0 = off (one surface, as before), N = 2..60 trial seconds
// and then back to the original surface by itself (a trial that undoes itself if the panel shows garbage).
// Everything the code assumes is read back from the display engine first (debug.phxfb_dbuf_state says which check
// refused); any surprise turns it off and leaves the panel on the firmware's surface.
static int gDbuf = 0;
static int gDbufOffMb = 256;          // carve-out offset of the second surface, MiB (above the 256 MiB BAR window PhxBringup uses)
static int gDbufState = 0;            // 1 active, 0 not tried, < 0 the check that refused (see dbufSetup)
static int gDbufWaitMaxUs = 0;
static SInt64 gDbufFlips, gDbufWaits, gDbufWaitTimeouts, gDbufHomes, gDbufAdopted;
static uint64_t gDbufTrialEnd = 0;    // mach_absolute_time at which a trial (gDbuf > 1) ends
static volatile SInt32 gDbufGen = 0;  // bumped by every write of debug.phxfb_dbuf: a refused setup is tried again
static int phxfb_dbuf_sysctl SYSCTL_HANDLER_ARGS
{
    int v = gDbuf;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 0 && (v < 2 || v > 60)) return EINVAL;
    if (v > 1) {
        uint64_t d = 0; clock_interval_to_deadline((uint32_t)(v > 3600 ? 3600 : v), kSecondScale, &d);
        gDbufTrialEnd = d;
    } else gDbufTrialEnd = 0;
    gDbuf = v;
    OSIncrementAtomic(&gDbufGen);
    return 0;
}
SYSCTL_PROC(_debug, OID_AUTO, phxfb_dbuf, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, nullptr, 0, phxfb_dbuf_sysctl, "I",
            "double-buffered scan-out: 0 off, 2..60 trial seconds, restored on the next transaction after expiry");
SYSCTL_INT(_debug, OID_AUTO, phxfb_dbuf_off_mb, CTLFLAG_RD | CTLFLAG_LOCKED, &gDbufOffMb, 0,
           "carve-out offset of the second scan-out surface in MiB (read when double buffering starts)");
SYSCTL_INT(_debug, OID_AUTO, phxfb_dbuf_state, CTLFLAG_RD | CTLFLAG_LOCKED, &gDbufState, 0,
           "1 active, 0 not started, <0 refused: -1 no MMIO, -2 no carve-out info/alias, -3 HUBP address, -4 pitch, -5 FB window, "
           "-6 system aperture, -7 map, -8 update lock, -9 carve-out too small, -10 HUBP reprogrammed by someone else, -11 tiled");
SYSCTL_INT(_debug, OID_AUTO, phxfb_dbuf_wait_max_us, CTLFLAG_RW | CTLFLAG_LOCKED, &gDbufWaitMaxUs, 0,
           "longest wait for the previous flip to latch, us");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_dbuf_flips, CTLFLAG_RD | CTLFLAG_LOCKED, &gDbufFlips, "frames flipped to the panel");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_dbuf_waits, CTLFLAG_RD | CTLFLAG_LOCKED, &gDbufWaits, "frames that waited for the previous flip to latch");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_dbuf_wait_timeouts, CTLFLAG_RD | CTLFLAG_LOCKED, &gDbufWaitTimeouts, "waits that gave up (frame dropped)");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_dbuf_homes, CTLFLAG_RD | CTLFLAG_LOCKED, &gDbufHomes, "returns to the firmware's surface");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_dbuf_adopted, CTLFLAG_RD | CTLFLAG_LOCKED, &gDbufAdopted, "times HUBP was found on the other surface and followed");

// a frame copy with non-temporal stores: the carve-out views come out write-back, and plain stores left frames in the
// CPU cache while DCN read stale DRAM (the stripes of 2026-10-20). Both sides 8-byte aligned, bytes a multiple of 8.
static void phxNtCopy(void *dst, const void *src, uint64_t bytes)
{
    const volatile uint64_t *s = (const volatile uint64_t *)src;
    uint64_t *d = (uint64_t *)dst;
    for (uint64_t i = 0, n = bytes / 8; i < n; i++) __asm__ __volatile__("movnti %1, %0" : "=m"(d[i]) : "r"((uint64_t)s[i]));
    __asm__ __volatile__("sfence" ::: "memory");
}


static int gScanTrace, gScanStart, gScanEnd;
static SInt64 gScanVisible, gScanSamples, gInUseMismatch;
SYSCTL_INT(_debug, OID_AUTO, phxfb_trace_scan, CTLFLAG_RW | CTLFLAG_LOCKED, &gScanTrace, 0, "sample OTG0 at display copy boundaries");
SYSCTL_INT(_debug, OID_AUTO, phxfb_scan_start, CTLFLAG_RD | CTLFLAG_LOCKED, &gScanStart, 0, "last start scan line");
SYSCTL_INT(_debug, OID_AUTO, phxfb_scan_end, CTLFLAG_RD | CTLFLAG_LOCKED, &gScanEnd, 0, "last end scan line");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_scan_visible, CTLFLAG_RD | CTLFLAG_LOCKED, &gScanVisible, "copy starts during visible scan, not proof of tearing");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_scan_samples, CTLFLAG_RD | CTLFLAG_LOCKED, &gScanSamples, "valid samples");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_dbuf_mismatch, CTLFLAG_RD | CTLFLAG_LOCKED, &gInUseMismatch, "in-use mismatch, frame withheld");
static struct sysctl_oid *const kFbOids[] = { &sysctl__debug_phxfb_alias, &sysctl__debug_phxfb_vbl_staged, &sysctl__debug_phxfb_vbl_n,
                                              &sysctl__debug_phxfb_vbl_late_us_sum, &sysctl__debug_phxfb_vbl_late_us_max,
                                              &sysctl__debug_phxfb_dbuf, &sysctl__debug_phxfb_dbuf_off_mb, &sysctl__debug_phxfb_dbuf_state,
                                              &sysctl__debug_phxfb_dbuf_wait_max_us, &sysctl__debug_phxfb_dbuf_flips,
                                              &sysctl__debug_phxfb_dbuf_waits, &sysctl__debug_phxfb_dbuf_wait_timeouts,
                                              &sysctl__debug_phxfb_dbuf_homes, &sysctl__debug_phxfb_dbuf_adopted,
                                              &sysctl__debug_phxfb_trace_scan, &sysctl__debug_phxfb_scan_start, &sysctl__debug_phxfb_scan_end,
                                              &sysctl__debug_phxfb_scan_visible, &sysctl__debug_phxfb_scan_samples,
                                              &sysctl__debug_phxfb_dbuf_mismatch, &sysctl__debug_phxfb_hdmi, &sysctl__debug_phxfb_refresh_mhz };

// The panel's backlight is the display block's PWM (DCN 3.1.4 PWRSEQ0, segment 2 base 0x34c0): ACPI's _BCM only asks the
// GPU driver through ATIF (AFN7), and the firmware leaves the PWM on at full duty (period 4000, 12 bits). It is set as
// Linux's panel_cntl does without DMUB: lock the group, write the active count, unlock, wait for the pending update.
// tools/phxctl/phxbl does the same from user space. -phxbloff leaves the panel without a brightness control.
enum : uint32_t { kBlPwrSeq = 0x34c0 + 0x2f14, kBlCntl = 0x34c0 + 0x2f19, kBlPeriod = 0x34c0 + 0x2f1b, kBlLock = 0x34c0 + 0x2f1c };
// The firmware runs both PWM generators, PWRSEQ0 and PWRSEQ1 (+0x6c), at full duty, and PWRSEQ0 alone left the panel's
// brightness as it was (2026-10-25: eDP DPCD 0x721 says the panel follows its PWM pin): both get the level.
static constexpr uint32_t kBlSeqs[] = { 0, 0x2f85 - 0x2f19 };
static constexpr uint32_t kBlMax = 1024;   // the brightness parameter's range
class PhxAMDFB;
static IOService *phxBacklightCreate(PhxAMDFB *fb);

static volatile UInt32 gAllocCookieSeq = 1;
static inline uint64_t nextAllocCookie() {
    uint32_t c = (uint32_t)OSIncrementAtomic(&gAllocCookieSeq);
    return 0x5048580000000000ull | (c ? c : 1);
}

class PhxAMDFB : public IOFramebuffer {
    OSDeclareDefaultStructors(PhxAMDFB)
    friend class PhxHDMIHead;
    friend int phxSpawnHdmi(int enable);
private:
    IOPCIDevice *fPCI = nullptr;
    IOMemoryMap *fSurfMap = nullptr;   // write-combined CPU view of the scan-out surface through the BAR
    // The same surface through its system-RAM address: the 780M's VRAM is a carve-out of system memory, and amdgpu maps
    // it there on APUs rather than through the BAR. Through the BAR a 2560x1600 frame took ~110 ms to copy (~7 fps, the
    // whole desktop lagged, 2026-10-20). This view comes out write-back although it asks for write-combined (frames
    // copied with plain stores stayed in the CPU cache: stripes), so the display pipe writes it with non-temporal stores.
    IOMemoryMap *fAliasMap = nullptr;
    IOMemoryMap *fMmio = nullptr;      // BAR5, for the backlight PWM
    IOService *fBacklight = nullptr;   // the brightness parameter handler, named "backlight"
    unsigned fAliasTries = 0;
    volatile UInt32 fAliasBusy = 0;
    struct Irq { IOFBInterruptProc proc = nullptr; OSObject *target = nullptr; void *ref = nullptr; };
    Irq fVbl[4], fConnect;   // IOFramebuffer itself and, when it asks, IOAccelDisplayPipe each register a VBL handler
    thread_call_t fVblTimer = nullptr;
    uint64_t fVblNext = 0;
    volatile bool fStopping = false;
    bool fBeside = false;   // another framebuffer (the firmware's IONDRV one) already drives this GPU: not the console
    IOPhysicalAddress fBase = 0;
    uint32_t fWidth = 0, fHeight = 0, fRowBytes = 0;
    static constexpr uint64_t kFrameNs = 16666667ull;   // 60 Hz, when the refresh cannot be measured
    uint64_t fFrameNs = kFrameNs;
    bool fNative=false, fBusyDP=false;
    uint32_t fRefreshMilliHz = 60000, fHTotal = 0, fVTotal = 0;
    phx::PanelTiming fPanelTiming = {};
    bool fPanelTimingValid = false;
    static constexpr unsigned kBootHoldSec = 120;   // the boot daemon releases it sooner (debug.phxfb_hold=0)
    // The accelerator is NullMoth's, written against an NVIDIA RM: it backs each IOAccel surface with "VRAM" from the
    // framebuffer (nvAllocVram) and a GPU address from the RM (nvGpuVaAlloc/Map). On the 780M nothing on the GPU reads
    // those surfaces -- the display pipe copies finished frames by CPU, and RADV keeps its own GPU addresses in
    // PhxBringup -- so VRAM here is physically contiguous system memory (the 780M has no other kind) and a GPU address
    // is a number from a private range that never enters a page table. Without them every surface_flush WindowServer
    // makes failed ("failed to alloc GART space"), 30 times a second, and no frame reached the panel (2026-10-20).
    static constexpr uint64_t kVaBase = 0x100000000000ull, kVaSize = 1ull << 40, kVramCap = 1024ull << 20;
    IORangeAllocator *fVa = nullptr;
    volatile SInt64 fVramBytes = 0;
    volatile SInt32 fHandles = 0;
    unsigned fRmLogged = 0;
    // VRAM comes from one physically contiguous pool taken at start, while memory is still unfragmented: allocated one
    // by one, a 16 MB surface found no contiguous run hours into a session, and when WindowServer re-allocated its frame
    // on display wake the panel kept the frame from before the display slept (2026-10-21). An allocation is a
    // sub-descriptor of the pool (its handle); past the pool each one is contiguous memory of its own, as before.
    static constexpr uint64_t kPoolTry[3] = { 512ull << 20, 256ull << 20, 128ull << 20 };
    IOBufferMemoryDescriptor *fPool = nullptr;
    IORangeAllocator *fPoolRange = nullptr;
    uint8_t *fPoolKva = nullptr;
    uint64_t fPoolPhys = 0, fPoolBytes = 0;

    void poolInit() {
        for (uint64_t bytes : kPoolTry) {
            IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                kIODirectionInOut | kIOMemoryPhysicallyContiguous, bytes, 0x0000FFFFFFFFF000ull);
            if (b && b->prepare() != kIOReturnSuccess) OSSafeReleaseNULL(b);
            if (!b) continue;
            fPoolRange = IORangeAllocator::withRange(bytes, PAGE_SIZE, 0, IORangeAllocator::kLocking);
            if (!fPoolRange) { b->complete(); b->release(); return; }
            fPool = b; fPoolKva = (uint8_t *)b->getBytesNoCopy(); fPoolBytes = bytes;
            fPoolPhys = b->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
            PFBLOG("VRAM pool: %llu MB at phys 0x%llx", bytes >> 20, fPoolPhys);
            return;
        }
        PFBLOG("VRAM pool: no contiguous run of %llu MB or less, every allocation on its own", kPoolTry[2] >> 20);
    }
    void poolFree() {
        OSSafeReleaseNULL(fPoolRange);
        if (fPool) { fPool->complete(); OSSafeReleaseNULL(fPool); }
        fPoolKva = nullptr; fPoolPhys = fPoolBytes = 0;
    }

    bool poolAlloc(NVRMVramRequest *r, uint64_t bytes) {
        IORangeScalar off = 0;
        if (!fPoolRange || !fPoolRange->allocate(bytes, &off, PAGE_SIZE)) return false;
        IOSubMemoryDescriptor *s = IOSubMemoryDescriptor::withSubRange(fPool, off, bytes, kIODirectionInOut);
        if (!s) { fPoolRange->deallocate(off, bytes); return false; }
        bzero(fPoolKva + off, bytes);
        r->handle = s; r->kva = fPoolKva + off; r->actualSize = bytes; r->allocationCookie = nextAllocCookie();
        r->phys = fPoolPhys + off;
        return true;
    }

    IOReturn vramAlloc(NVRMVramRequest *r) {
        if (!r || r->version != NVRM_VRAM_ABI_VERSION || !r->size) return kIOReturnBadArgument;
        const uint64_t bytes = round_page_64(r->size);
        if ((uint64_t)OSAddAtomic64((SInt64)bytes, &fVramBytes) + bytes > kVramCap) {
            OSAddAtomic64(-(SInt64)bytes, &fVramBytes);
            if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes refused, %lld already out (cap %llu)", bytes, fVramBytes, kVramCap);
            return kIOReturnNoMemory;
        }
        if (poolAlloc(r, bytes)) {
            r->mappedTotal = (uint64_t)fVramBytes;
            if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes at phys 0x%llx from the pool (%lld out)", bytes, r->phys, fVramBytes);
            return kIOReturnSuccess;
        }
        IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
            kIODirectionInOut | kIOMemoryPhysicallyContiguous, bytes, 0x0000FFFFFFFFF000ull);
        if (b && b->prepare() != kIOReturnSuccess) OSSafeReleaseNULL(b);
        if (!b) {
            OSAddAtomic64(-(SInt64)bytes, &fVramBytes);
            if (fRmLogged++ < 16) PFBLOG("VRAM: no contiguous %llu bytes", bytes);
            return kIOReturnNoMemory;
        }
        bzero(b->getBytesNoCopy(), bytes);
        r->handle = b; r->kva = b->getBytesNoCopy(); r->actualSize = bytes; r->allocationCookie = nextAllocCookie();
        r->phys = b->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
        r->mappedTotal = (uint64_t)fVramBytes;
        if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes at phys 0x%llx (%lld out)", bytes, r->phys, fVramBytes);
        return kIOReturnSuccess;
    }
    IOReturn vramFree(NVRMVramRequest *r) {
        if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
        if (IOSubMemoryDescriptor *s = OSDynamicCast(IOSubMemoryDescriptor, (OSObject *)r->handle)) {
            const uint64_t off = (uint64_t)((uint8_t *)r->kva - fPoolKva), len = s->getLength();
            if (!fPoolRange || (uint8_t *)r->kva < fPoolKva || off + len > fPoolBytes) return kIOReturnBadArgument;
            OSAddAtomic64(-(SInt64)len, &fVramBytes);
            fPoolRange->deallocate(off, len);
            s->release();
            return kIOReturnSuccess;
        }
        IOBufferMemoryDescriptor *b = OSDynamicCast(IOBufferMemoryDescriptor, (OSObject *)r->handle);
        if (!b) return kIOReturnBadArgument;
        OSAddAtomic64(-(SInt64)b->getLength(), &fVramBytes);
        b->complete(); b->release();
        return kIOReturnSuccess;
    }
    IOReturn rmCall(const OSSymbol *fn, void *p1) {
        if (fn->isEqualTo(NVRM_GPUVA_FN_HANDLES)) {
            NVRMRmHandles *h = (NVRMRmHandles *)p1;
            if (!h || h->version != NVRM_GPUVA_ABI_VERSION) return kIOReturnBadArgument;
            h->kapiDevice = this; h->hClient = 0x50480001; h->hDevice = 0x50480002; h->hSubDevice = 0x50480003;
            return kIOReturnSuccess;
        }
        NVRMGpuVaRequest *g = (NVRMGpuVaRequest *)p1;
        if (!g || g->version != NVRM_GPUVA_ABI_VERSION) return kIOReturnBadArgument;
        if (fn->isEqualTo(NVRM_GPUVA_FN_ALLOC)) {
            const uint64_t len = round_page_64(g->size);
            uint64_t align = g->align > PAGE_SIZE ? g->align : PAGE_SIZE;
            if (align & (align - 1)) align = PAGE_SIZE;
            IORangeScalar off = 0;
            if (!fVa || !len || !fVa->allocate(len, &off, align)) { g->status = 1; return kIOReturnNoSpace; }
            g->gpuva = kVaBase + off; g->hVirt = (unsigned)OSIncrementAtomic(&fHandles) + 1; g->status = 0;
            return kIOReturnSuccess;
        }
        if (fn->isEqualTo(NVRM_GPUVA_FN_MAP)) {   // nothing to map: no GPU work reaches these surfaces
            g->hMemory = (unsigned)OSIncrementAtomic(&fHandles) + 1; g->status = 0;
            return kIOReturnSuccess;
        }
        if (fn->isEqualTo(NVRM_GPUVA_FN_FREE)) {
            if (!(g->flags & NVRM_GPUVA_FLAG_UNMAP_ONLY) && fVa && g->gpuva >= kVaBase && g->gpuva - kVaBase < kVaSize)
                fVa->deallocate(g->gpuva - kVaBase, round_page_64(g->size));
            g->status = 0;
            return kIOReturnSuccess;
        }
        return kIOReturnUnsupported;
    }

    static void vblFire(thread_call_param_t p0, thread_call_param_t) {
        PhxAMDFB *me = (PhxAMDFB *)p0;
        if (me->fStopping || me->fBlDark) return;
        const uint64_t at = mach_absolute_time(), due = me->fVblNext;
        uint64_t near; nanoseconds_to_absolutetime(50000, &near);
        if (gVblStaged && due > at + near) { thread_call_enter_delayed(me->fVblTimer, due); return; }   // an early stage
        if (due && at > due) {
            uint64_t ns; absolutetime_to_nanoseconds(at - due, &ns);
            const SInt64 us = (SInt64)(ns / 1000);
            OSAddAtomic64(us, &gVblLateUsSum);
            if (us > gVblLateUsMax) gVblLateUsMax = us;
        }
        OSAddAtomic64(1, &gVblN);
        gPhxVblLastAbs = due ? due : at;   // the vblank this tick stands for
        __atomic_add_fetch(&gPhxVblSeq, 1, __ATOMIC_RELEASE);
        for (const Irq &q : me->fVbl) {
            const IOFBInterruptProc proc = __atomic_load_n(&q.proc, __ATOMIC_ACQUIRE);
            if (proc) proc(q.target, q.ref);
        }
        uint64_t period; nanoseconds_to_absolutetime(me->fFrameNs, &period);
        const uint64_t now = mach_absolute_time();
        me->fVblNext = (me->fVblNext && me->fVblNext + period > now) ? me->fVblNext + period : now + period;
        uint64_t lead; nanoseconds_to_absolutetime(1500000, &lead);
        thread_call_enter_delayed(me->fVblTimer, gVblStaged ? me->fVblNext - lead : me->fVblNext);
    }

    // The firmware lit the panel at its native refresh, which the VBL timer and the mode must report: they said 60 Hz while
    // the panel scanned at 120 (OTG frame counter: 392 frames in 3.28 s), and WindowServer composited at 60 fps (2026-10-20).
    // Read-only: OTG0's H/V totals (DCN 3.1.4: segment 2 base 0x34c0 + 0x1b2a / 0x1b2f) and its frame counter (+0x1b4c)
    // over ~2 s: a one-frame endpoint error is 0.42% at 120 Hz, versus 16.7% over 50 ms.
    void measureRefresh() {
        fPanelTimingValid = false;
        fPanelTiming = {};
        IOMemoryMap *mm = fPCI ? fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5) : nullptr;
        if (!mm || mm->getLength() < 0x5100u * 4) { OSSafeReleaseNULL(mm); PFBLOG("refresh: no MMIO view, 60 Hz assumed"); return; }
        const volatile uint32_t *r = (const volatile uint32_t *)mm->getVirtualAddress();
        const auto timingBefore = phx::readOtgTiming(r);
        const uint32_t ctl = r[0x34c0 + 0x1b41];
        if (!(ctl & 1)) {
            mm->release();
            PFBLOG("refresh: OTG0 not enabled (ctl 0x%x), 60 Hz assumed", ctl);
            return;
        }
        const uint32_t ht = r[0x34c0 + 0x1b2a] + 1, vt = r[0x34c0 + 0x1b2f] + 1;
        const uint32_t c0 = r[0x34c0 + 0x1b4c] & 0xffffff; const uint64_t t0 = mach_absolute_time();
        IOSleep(2000);
        const uint32_t c1 = r[0x34c0 + 0x1b4c] & 0xffffff; const uint64_t t1 = mach_absolute_time();
        const auto timingAfter = phx::readOtgTiming(r);
        union {char text[16]; int value;} choice={};
        bool candidate=fWidth==2560 && fHeight==1440 && mm->getLength()>=0x5800*4 &&
          PE_parse_boot_argn("phxdp",choice.text,sizeof choice) && (choice.value==144 || !strncmp(choice.text,"144t",5)) &&
          LocalDP::Pipe{(volatile uint32_t *)mm->getVirtualAddress()}.matches(0);
        mm->release();
        uint64_t ns; absolutetime_to_nanoseconds(t1 - t0, &ns);
        const uint32_t frames = (c1 - c0) & 0xffffff;
        if (!ns || frames < 2 || ht < 100 || vt < 100) { PFBLOG("refresh: OTG0 irregular (ctl 0x%x, %u frames), 60 Hz assumed", ctl, frames); return; }
        uint32_t mhz = (uint32_t)(((uint64_t)frames * 1000000000000ull) / ns);
        static const uint32_t kStd[] = { 48000, 50000, 60000, 75000, 90000, 100000, 120000, 144000, 165000, 240000 };
        for (uint32_t k : kStd) if (mhz > k * 49 / 50 && mhz < k * 51 / 50) { mhz = k; break; }
        if (mhz < 24000 || mhz > 360000) { PFBLOG("refresh: %u mHz measured, out of range - 60 Hz assumed", mhz); return; }
        fNative=candidate && mhz==144000 && ht==2640 && vt==1480;
        setProperty("PhxDPLinkMatched",candidate);
        setProperty("PhxDPModesEnabled",fNative);
        fSelected=1;
        fRefreshMilliHz = mhz; fHTotal = ht; fVTotal = vt;
        fFrameNs = 1000000000000ull / mhz;
        fPanelTimingValid = phx::decodePanelTiming(timingBefore, timingAfter, fWidth, fHeight, mhz, fPanelTiming);
        PFBLOG("refresh: OTG0 %ux%u totals, %u frames in %llu us -> %u.%03u Hz", ht, vt, frames, ns / 1000, mhz / 1000, mhz % 1000);
    }

public:
    bool nativeDP()const{return fNative;}
    uint32_t currentRefreshMilliHz() const { return fRefreshMilliHz; }

    void applyRefreshUpdate(uint32_t mhz) {
        if (mhz == 1) {
            measureRefresh();
        } else {
            fRefreshMilliHz = mhz;
            fFrameNs = 1000000000000ull / mhz;
            if (fPanelTimingValid && fPanelTiming.hTotal && fPanelTiming.vTotal)
                fPanelTiming.pixelClock = ((uint64_t)fPanelTiming.hTotal * fPanelTiming.vTotal * mhz + 500) / 1000;
        }
        setProperty("PhxFBRefreshMilliHz", fRefreshMilliHz, 32);
        if (fHTotal) { setProperty("PhxFBHTotal", fHTotal, 32); setProperty("PhxFBVTotal", fVTotal, 32); }
        nanoseconds_to_absolutetime(fFrameNs, &gPhxFrameAbs);
        fVblNext = 0;
        if (fVblTimer && !fStopping && !fBlDark) {
            uint64_t d; clock_interval_to_deadline((uint32_t)(fFrameNs / 1000), kMicrosecondScale, &d);
            fVblNext = d;
            thread_call_enter_delayed(fVblTimer, d);
        }
        PFBLOG("refresh updated: %u.%03u Hz (fFrameNs=%llu)", fRefreshMilliHz / 1000, fRefreshMilliHz % 1000, (unsigned long long)fFrameNs);
    }

    // the backlight as 0..kBlMax of full duty; false without a running PWM
    bool backlightRead(uint32_t *level) {
        if (!fMmio || !level) return false;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        const uint32_t pc = r[kBlPeriod], period = pc & 0xffff, bits = (pc >> 16) & 0xf, cntl = r[kBlCntl];
        const uint64_t full = bits ? ((uint64_t)0x10000 * period) >> bits : 0;
        if (!full || !(cntl >> 31)) return false;
        const uint64_t l = (uint64_t)(cntl & 0xffff) * kBlMax / full;
        *level = l > kBlMax ? kBlMax : (uint32_t)l;
        return true;
    }
    // level 0 is dark, as on a MacBook: AppleBacklightDisplay puts the panel to sleep with brightness 0
    bool backlightWrite(uint32_t level) {
        if (!fMmio) return false;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        if (level > kBlMax) level = kBlMax;
        uint64_t frac = (uint64_t)level * 0x10000 / kBlMax;   // 16.16
        if (level && frac < 0x10000 / 100) frac = 0x10000 / 100;   // above dark, at least 1 % of full duty
        bool any = false;
        for (uint32_t q : kBlSeqs) {
            const uint32_t pc = r[kBlPeriod + q], period = pc & 0xffff, bits = (pc >> 16) & 0xf;
            if (!period || !bits || !(r[kBlCntl + q] >> 31)) continue;
            const uint64_t duty = frac * period;
            uint32_t cnt = (uint32_t)((duty >> bits) & 0xffff) + (uint32_t)((duty >> (bits - 1)) & 1);
            if (cnt > 0xffff) cnt = 0xffff;
            r[kBlLock + q] = r[kBlLock + q] | 0x80000000u | 1u;                 // IGNORE_MASTER_LOCK_EN, REG_LOCK
            r[kBlCntl + q] = (r[kBlCntl + q] & ~0xffffu) | cnt;                 // BL_ACTIVE_INT_FRAC_CNT
            r[kBlLock + q] = (r[kBlLock + q] | 0x80000000u) & ~1u;
            for (int i = 0; i < 100 && (r[kBlLock + q] & 0x100); i++) IODelay(100);   // REG_UPDATE_PENDING
            any = true;
        }
        if (level == 0) {
            r[kBlPwrSeq] = r[kBlPwrSeq] & ~1u;   // cut PANEL_BLON
        } else {
            r[kBlPwrSeq] = r[kBlPwrSeq] | 1u;    // enable PANEL_BLON
        }
        return any;
    }
    // Display sleep left the backlight lit over a black or torn frame (2026-10-25). Besides brightness 0, a connection
    // powered down goes dark and gets its level back on power-up; a brightness set while dark waits.
    bool fBlDark = false;
    uint32_t fBlSaved = kBlMax;
    bool backlightSet(uint32_t level) {
        if (fBlDark) { fBlSaved = level > kBlMax ? kBlMax : level; return true; }
        return backlightWrite(level);
    }
    void displayPower(bool on) {
        if (!fBacklight || on == !fBlDark) return;
        if (!on) {
            backlightRead(&fBlSaved);
            if (!fBlSaved) fBlSaved = kBlMax;
            fBlDark = true;
            backlightWrite(0);
        } else {
            fBlDark = false;
            fVblNext = 0;
            backlightWrite(fBlSaved ? fBlSaved : kBlMax);
            if (fVblTimer) {
                uint64_t d; clock_interval_to_deadline((uint32_t)(fFrameNs / 1000), kMicrosecondScale, &d);
                fVblNext = d;
                thread_call_enter_delayed(fVblTimer, d);
            }
        }
        if (fBacklight) fBacklight->setProperty("PhxDark", fBlDark);
        PFBLOG("backlight: display power %s, level %u", on ? "on" : "off", fBlSaved);
    }
    bool backlightDark() const { return fBlDark; }
    // which calls reach the panel, newest first, as the registry property PhxTrace (the brightness slider moved and no
    // brightness parameter arrived, 2026-10-25); the log does not reach the unified log
    char fTrace[16][48] = {}; unsigned fTraceN = 0;
    void trace(const char *what, uint32_t a, uint64_t v) {
        char line[48]; snprintf(line, sizeof line, "%s %c%c%c%c=0x%llx", what, (char)(a >> 24), (char)(a >> 16), (char)(a >> 8), (char)a,
                                (unsigned long long)v);
        if (fTraceN && !strcmp(line, fTrace[(fTraceN - 1) % 16])) return;   // repeats of the last call
        strlcpy(fTrace[fTraceN++ % 16], line, sizeof fTrace[0]);
        char all[16 * 48 + 16] = ""; for (unsigned i = 0; i < 16 && i < fTraceN; i++) { strlcat(all, fTrace[(fTraceN - 1 - i) % 16], sizeof all); strlcat(all, "; ", sizeof all); }
        setProperty("PhxTrace", all);
    }
    // the built-in panel is a TFT: AppleBacklightDisplay then drives it (brightness, dimming), as on a MacBook
    IOReturn getAppleSense(IOIndex idx, UInt32 *senseType, UInt32 *primary, UInt32 *extended, UInt32 *displayType) override {
        if (idx == 0) {
            if (!fBacklight) return kIOReturnUnsupported;
            if (senseType) *senseType = 0;
            if (primary) *primary = 0;
            if (extended) *extended = 0;
            if (displayType) *displayType = 2;   // kPanelTFTConnect (IOMacOSVideo.h, the NDRV headers)
            return kIOReturnSuccess;
        }
        return kIOReturnUnsupported;
    }
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn enableController() override { return kIOReturnSuccess; }
    bool isConsoleDevice() override { return !fBeside; }
    IODeviceMemory *getApertureRange(IOPixelAperture aperture) override {
        if (aperture != kIOFBSystemAperture) return nullptr;
        return IODeviceMemory::withRange(fBase, (IOPhysicalLength)fRowBytes * fHeight);
    }
    IODeviceMemory *getVRAMRange() override { return getApertureRange(kIOFBSystemAperture); }
    const char *getPixelFormats() override { return IO32BitDirectPixels "\0"; }
    int fSelected=1;
    bool accepts(int id)const{return id==1 || (fNative && (id==2 || id==3));}
    IOItemCount getDisplayModeCount() override {return fNative?3:1;}
    IOReturn getDisplayModes(IODisplayModeID *modes) override {
        if(modes){modes[0]=1;if(fNative){modes[1]=2;modes[2]=3;}}
        return kIOReturnSuccess;
    }
    IOReturn getInformationForDisplayMode(IODisplayModeID mode, IODisplayModeInformation *info) override {
        if (!accepts(mode) || !info) return kIOReturnBadArgument;
        bzero(info, sizeof(*info));
        info->maxDepthIndex = 0; info->nominalWidth = fWidth; info->nominalHeight = fHeight;
        info->refreshRate = (IOFixed1616)(((uint64_t)(fNative ? LocalDP::timings[mode-1].refreshMilliHz() : fRefreshMilliHz) << 16) / 1000);
        info->flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | (mode==1?kDisplayModeDefaultFlag:0);
        return kIOReturnSuccess;
    }
    UInt64 getPixelFormatsForDisplayMode(IODisplayModeID, IOIndex) override { return 0; }
    IOReturn getPixelInformation(IODisplayModeID mode, IOIndex depth, IOPixelAperture aperture, IOPixelInformation *pi) override {
        if (!accepts(mode) || depth != 0 || aperture != kIOFBSystemAperture || !pi) return kIOReturnUnsupportedMode;
        bzero(pi, sizeof(*pi));
        pi->bytesPerRow = fRowBytes; pi->bitsPerPixel = 32; pi->pixelType = kIORGBDirectPixels;
        pi->componentCount = 3; pi->bitsPerComponent = 8;
        pi->componentMasks[0] = 0x00FF0000; pi->componentMasks[1] = 0x0000FF00; pi->componentMasks[2] = 0x000000FF;
        strlcpy(pi->pixelFormat, IO32BitDirectPixels, sizeof(pi->pixelFormat));
        pi->activeWidth = fWidth; pi->activeHeight = fHeight;
        return kIOReturnSuccess;
    }
    IOReturn getCurrentDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { if (mode) *mode = fSelected; if (depth) *depth = 0; return kIOReturnSuccess; }
    IOReturn getStartupDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { return getCurrentDisplayMode(mode, depth); }
    IOReturn setDisplayMode(IODisplayModeID mode, IOIndex depth) override {
        if(depth || !accepts(mode))return kIOReturnUnsupportedMode;
        if(__atomic_test_and_set(&fBusyDP,__ATOMIC_ACQUIRE))return kIOReturnBusy;
        IOReturn rc=kIOReturnSuccess;
        if(mode!=fSelected){
            rc=kIOReturnNotReady;
            auto mm=(!fStopping && !fBlDark && !gDbuf && !gDbufState && fPCI)?
                fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5):nullptr;
            if(mm && mm->getLength()>=0x5800*4){
                LocalDP::Pipe hw{(volatile uint32_t *)mm->getVirtualAddress()};
                if(hw.matches(fSelected-1)){
                    if(hw.program(mode-1)){
                        fSelected=mode;
                        const auto &m=LocalDP::timings[mode-1];
                        fHTotal=m.hTotal; fVTotal=m.vTotal; fPanelTimingValid=false;
                        applyRefreshUpdate(m.refreshMilliHz()); rc=kIOReturnSuccess;
                    }else{
                        if(!hw.program(fSelected-1)) PFBLOG("DP recovery failed");
                        rc=kIOReturnIOError;
                    }
                }
            }
            OSSafeReleaseNULL(mm);
        }
        __atomic_clear(&fBusyDP,__ATOMIC_RELEASE);
        return rc;
    }
    IOReturn getTimingInfoForDisplayMode(IODisplayModeID mode, IOTimingInformation *info) override {
        if (!accepts(mode) || !info) return kIOReturnUnsupportedMode;
        bzero(info, sizeof(*info));
        info->appleTimingID = kIOTimingIDInvalid;
        if(fNative){
            const auto &m=LocalDP::timings[mode-1];
            auto &t=info->detailedInfo.v2;
            t.pixelClock=m.pixelKhz*1000ull;
            t.horizontalActive=m.hActive;t.horizontalBlanking=m.hTotal-m.hActive;
            t.horizontalSyncOffset=m.hFrontPorch;t.horizontalSyncPulseWidth=m.hSync;
            t.verticalActive=m.vActive;t.verticalBlanking=m.vTotal-m.vActive;
            t.verticalSyncOffset=m.vFrontPorch;t.verticalSyncPulseWidth=m.vSync;
            t.signalConfig=kIODigitalSignal;t.horizontalSyncConfig=kIOSyncPositivePolarity;
            info->flags=kIODetailedTimingValid;
        }else if (fPanelTimingValid) {
            const auto &p = fPanelTiming;
            auto &t = info->detailedInfo.v2;
            t.pixelClock = p.pixelClock;
            // Unknown clock error bounds stay zero; do not enable clock-based VBL throttling.
            t.horizontalActive = p.width; t.horizontalBlanking = p.hTotal - p.width;
            t.horizontalSyncOffset = p.hSyncOffset; t.horizontalSyncPulseWidth = p.hSyncWidth;
            t.verticalActive = p.height; t.verticalBlanking = p.vTotal - p.height;
            t.verticalSyncOffset = p.vSyncOffset; t.verticalSyncPulseWidth = p.vSyncWidth;
            t.signalConfig = kIODigitalSignal;
            t.horizontalSyncConfig = p.hPositive ? kIOSyncPositivePolarity : 0;
            t.verticalSyncConfig = p.vPositive ? kIOSyncPositivePolarity : 0;
            info->flags = kIODetailedTimingValid;
        }
        return kIOReturnSuccess;
    }
    IOItemCount getConnectionCount() override { return 1; }
    bool hasDDCConnect(IOIndex) override { return false; }
    IOReturn getDDCBlock(IOIndex, UInt32, IOSelect, IOOptionBits, UInt8 *, IOByteCount *) override { return kIOReturnUnsupported; }
    IOReturn registerForInterruptType(IOSelect type, IOFBInterruptProc proc, OSObject *target, void *ref, void **iref) override {
        if (type == kIOFBVBLInterruptType) {
            for (Irq &q : fVbl) if (!q.proc) {
                q.target = target; q.ref = ref; __atomic_store_n(&q.proc, proc, __ATOMIC_RELEASE);
                PFBLOG("VBL handler %u: %s", (unsigned)(&q - fVbl), target ? target->getMetaClass()->getClassName() : "(no target)");
                if (iref) *iref = &q;
                return kIOReturnSuccess;
            }
            PFBLOG("VBL handler refused: all %u taken", (unsigned)(sizeof fVbl / sizeof fVbl[0]));
            return kIOReturnNoResources;
        }
        if (type == kIOFBConnectInterruptType) { fConnect = { proc, target, ref }; if (iref) *iref = &fConnect; return kIOReturnSuccess; }
        return kIOReturnUnsupported;
    }
    IOReturn unregisterInterrupt(void *iref) override {
        for (Irq &q : fVbl) if (iref == &q) __atomic_store_n(&q.proc, (IOFBInterruptProc)nullptr, __ATOMIC_RELEASE);
        return kIOReturnSuccess;
    }
    IOReturn setInterruptState(void *, UInt32) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *, bool) override { return kIOReturnSuccess; }
    IOReturn setCLUTWithEntries(IOColorEntry *, UInt32, UInt32, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setApertureEnable(IOPixelAperture, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setStartupDisplayMode(IODisplayModeID, IOIndex) override { return kIOReturnSuccess; }
    IOCommandGate *fWakeGate = nullptr;
    bool fSysSlept = false;

    void familyDidWake() {
        IOWorkLoop *wl = getWorkLoop();
        if (!fWakeGate && wl) {
            fWakeGate = IOCommandGate::commandGate(this);
            if (fWakeGate && wl->addEventSource(fWakeGate) != kIOReturnSuccess) OSSafeReleaseNULL(fWakeGate);
        }
        if (!fWakeGate) {
            PFBLOG("system wake: no command gate on workloop, delivering direct");
            deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)true);
            deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)false);
            deliverFramebufferNotification(kIOFBNotifyDidPowerOn, (void *)false);
            pagingState = true;
            return;
        }
        fWakeGate->runAction(OSMemberFunctionCast(IOCommandGate::Action, this, &PhxAMDFB::familyDidWakeGated));
    }

    IOReturn familyDidWakeGated(void *, void *, void *, void *) {
        deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)true);
        deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)false);
        deliverFramebufferNotification(kIOFBNotifyDidPowerOn, (void *)false);
        pagingState = true;
        if (fWakeGate) fWakeGate->commandWakeup(&fServerConnect, false);
        PFBLOG("system wake: clients told DidWake, pagingState on, WindowServer woken");
        return kIOReturnSuccess;
    }

    // power and connection answers: acknowledge at once, never queue on the controller thread.
    // On wake, deliver DidWake, set pagingState, and wake WindowServer sleeping on fServerConnect.
    IOReturn setPowerState(unsigned long ordinal, IOService *) override {
        displayPower(ordinal != 0);
        if (ordinal) {
            if (!pagingState && fSysSlept) { fSysSlept = false; familyDidWake(); }
            else handleEvent(kIOFBNotifyDidPowerOn);
        } else {
            fSysSlept = true;
            handleEvent(kIOFBNotifyWillPowerOff);
        }
        return kIOPMAckImplied;
    }
    IOReturn setAttribute(IOSelect attribute, uintptr_t value) override {
        trace("attr", attribute, value);
        if (attribute == kIOWindowServerActiveAttribute) return kIOReturnSuccess;
        if (attribute == kIOPowerAttribute) {
            displayPower(value != 0);
            if (value) {
                if (!pagingState && fSysSlept) { fSysSlept = false; familyDidWake(); }
                else handleEvent(kIOFBNotifyDidPowerOn);
                return kIOReturnSuccess;
            }
            fSysSlept = true;
            handleEvent(kIOFBNotifyWillPowerOff);
            return kIOReturnSuccess;
        }
        return IOFramebuffer::setAttribute(attribute, value);
    }
    IOReturn getAttribute(IOSelect attribute, uintptr_t *value) override {
        if (attribute == kIOWindowServerActiveAttribute) { if (value) *value = 1; return kIOReturnSuccess; }
        return IOFramebuffer::getAttribute(attribute, value);
    }
    IOReturn setAttributeForConnection(IOIndex idx, IOSelect attribute, uintptr_t value) override {
        trace("conn", attribute, value);
        switch (attribute) {
        case kConnectionPower:
            displayPower(value != 0);
            return kIOReturnSuccess;
        case kConnectionColorModesSupported: case kConnectionColorDepthsSupported:
        case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported: case kConnectionColorMode:
        case kConnectionDisplayFlags: case kConnectionFlags:
            return kIOReturnSuccess;
        default: return IOFramebuffer::setAttributeForConnection(idx, attribute, value);
        }
    }
    IOReturn getAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t *value) override {
        if (idx >= 2 || !value) return kIOReturnBadArgument;
        if (idx == 0) {
            switch (attr) {
            case kConnectionEnable: case kConnectionCheckEnable: *value = 1; return kIOReturnSuccess;
            case kConnectionFlags: *value = kIOConnectionBuiltIn; return kIOReturnSuccess;
            case kConnectionColorModesSupported: case kConnectionColorMode: *value = 0x00000001; return kIOReturnSuccess;
            case kConnectionColorDepthsSupported: case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported:
                *value = 0x00000002; return kIOReturnSuccess;
            default: return IOFramebuffer::getAttributeForConnection(idx, attr, value);
            }
        } else {
            switch (attr) {
            case kConnectionEnable: case kConnectionCheckEnable: *value = 1; return kIOReturnSuccess;
            case kConnectionFlags: *value = 0; return kIOReturnSuccess;
            case kConnectionSupportsHLDDCSense: case kConnectionSupportsLLDDCSense:
                *value = 1; return kIOReturnSuccess;
            case kConnectionColorModesSupported: case kConnectionColorMode: *value = 0x00000001; return kIOReturnSuccess;
            case kConnectionColorDepthsSupported: case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported:
                *value = 0x00000002; return kIOReturnSuccess;
            default: return IOFramebuffer::getAttributeForConnection(idx, attr, value);
            }
        }
    }
    IOReturn connectFlags(IOIndex connectIndex, IODisplayModeID mode, IOOptionBits *flags) override {
        if (!flags) return kIOReturnBadArgument;
        *flags = 0;
        if (connectIndex == 0 && accepts(mode)) {
            *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | (mode==1?kDisplayModeDefaultFlag:0);
        } else if (connectIndex == 1 && mode == 2) {
            *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag;
        }
        return kIOReturnSuccess;
    }
    // The accelerator's display pipe asks for the scan-out: its CPU mapping (frames are copied in) and its physical
    // address in the GPU's VRAM aperture. With no address the pipe got no framebuffer resource, and IOAcceleratorFamily
    // marks a display pipe active only once one exists (init_framebuffer_resource sets +0x298): every WindowServer
    // transaction ended kIOReturnNotReady and no frame reached the panel (2026-10-20).
    // The scan-out through the carve-out, once PhxBringup has published where the carve-out sits (phx-fb-phys) and only
    // if that view holds the pixels the BAR shows. NULL (copy through the BAR) until then.
    IOMemoryMap *aliasMap() {
        if (fAliasMap || fAliasTries >= 3) return fAliasMap;
        if (!OSCompareAndSwap(0, 1, &fAliasBusy)) return nullptr;
        if (!fAliasMap && fAliasTries < 3) {
            fAliasTries++;
            uint64_t fbPhys = 0, barOff = ~0ull;
            if (OSIterator *it = fPCI->getChildIterator(gIOServicePlane)) {
                while (OSObject *o = it->getNextObject()) {
                    IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
                    OSNumber *n = e ? OSDynamicCast(OSNumber, e->getProperty("phx-fb-phys")) : nullptr;
                    if (n) { fbPhys = n->unsigned64BitValue(); break; }
                }
                it->release();
            }
            for (uint32_t i = 0; i < fPCI->getDeviceMemoryCount(); i++) {
                IODeviceMemory *dm = fPCI->getDeviceMemoryWithIndex(i);
                if (dm && fBase >= dm->getPhysicalAddress() && fBase - dm->getPhysicalAddress() < dm->getLength()) {
                    barOff = fBase - dm->getPhysicalAddress();
                    break;
                }
            }
            const uint64_t phys = fbPhys + barOff, bytes = (uint64_t)fRowBytes * fHeight;
            IOMemoryMap *m = nullptr;
            if (fbPhys && barOff != ~0ull)
                if (IODeviceMemory *dm = IODeviceMemory::withRange(phys, bytes)) { m = dm->map(kIOMapWriteCombineCache); dm->release(); }
            if (m) {
                const volatile uint32_t *a = (const volatile uint32_t *)m->getVirtualAddress();
                const volatile uint32_t *b = (const volatile uint32_t *)fSurfMap->getVirtualAddress();
                const uint64_t words = bytes / 4, step = words / 4096 ? words / 4096 : 1;
                unsigned same = 0, nz = 0, n = 0;
                for (uint64_t w = 0; w < words; w += step, n++) { const uint32_t x = a[w], y = b[w]; same += x == y; nz += y != 0; }
                PFBLOG("alias: scan-out at BAR offset 0x%llx = system RAM 0x%llx: %u of %u samples match the BAR (%u non-zero)",
                       barOff, phys, same, n, nz);
                if (same == n && nz) fAliasMap = m; else m->release();
            } else {
                PFBLOG("alias: carve-out 0x%llx, scan-out BAR offset 0x%llx: no system-RAM view, copying through the BAR", fbPhys, barOff);
            }
        }
        fAliasBusy = 0;
        return fAliasMap;
    }

    // ---- double-buffered scan-out (see debug.phxfb_dbuf) ----
    // DCN 3.1.4 registers, dword index in BAR5 (segment 2 base 0x34c0; Linux dcn_3_1_4_offset.h / sh_mask.h)
    enum : uint32_t {
        kSeg2 = 0x34c0,
        kHubpTiling = kSeg2 + 0x05e7,        // HUBP0_DCSURF_TILING_CONFIG, SW_MODE 4:0 (0 = linear)
        kHubpPitch = kSeg2 + 0x0607,         // HUBPREQ0_DCSURF_SURFACE_PITCH, PITCH 13:0 (pixels)
        kHubpAddrLo = kSeg2 + 0x060a,        // HUBPREQ0_DCSURF_PRIMARY_SURFACE_ADDRESS (the write that arms the flip)
        kHubpAddrHi = kSeg2 + 0x060b,        // ..._HIGH, 15:0
        kHubpFlipCtl = kSeg2 + 0x061b,       // HUBPREQ0_DCSURF_FLIP_CONTROL: 0 UPDATE_LOCK, 1 FLIP_TYPE (1 = immediate), 8 FLIP_PENDING
        kHubpInuseLo = kSeg2 + 0x0625, kHubpInuseHi = kSeg2 + 0x0626,   // DCSURF_SURFACE_EARLIEST_INUSE
        kHubpSysLo = kSeg2 + 0x0635, kHubpSysHi = kSeg2 + 0x0636,       // HUBPREQ0 system aperture, 256 KiB units
        kVmFbBase = kSeg2 + 0x0475, kVmFbTop = kSeg2 + 0x0476,          // DCN_VM_FB_LOCATION_BASE/TOP, 16 MiB units
    };
    IOLock *fDbufLock = nullptr;
    IOMemoryMap *fBackMap = nullptr;   // the second surface: carve-out system-RAM view, written with non-temporal stores
    uint64_t fMc[2] = { 0, 0 };        // DCN addresses of surface 0 (the firmware's) and surface 1
    void *fKvaBuf[2] = { nullptr, nullptr };
    uint64_t fFrameBytes = 0;
    unsigned fFront = 0;               // the surface HUBP0 was last pointed at
    bool fDbufOn = false, fDbufHeld = false;
    SInt32 fDbufGenSeen = -1;

    uint32_t mmio(uint32_t i) { return ((volatile uint32_t *)fMmio->getVirtualAddress())[i]; }
    void mmioW(uint32_t i, uint32_t v) { ((volatile uint32_t *)fMmio->getVirtualAddress())[i] = v; }
    uint64_t hubpAddr() { return ((uint64_t)(mmio(kHubpAddrHi) & 0xffff) << 32) | mmio(kHubpAddrLo); }
    void sampleScan(bool end) {
        if (fStopping || !fMmio || fMmio->getLength() < 0x5100u*4) return;
        unsigned pos = mmio(kSeg2+0x1b4a) & 0x7fff;
        if (end) { gScanEnd = (int)pos; return; }
        uint32_t blank = mmio(kSeg2+0x1b36);
        unsigned begin = blank & 0x7fff, finish = (blank>>16)&0x7fff;
        if (finish >= begin || begin - finish != fHeight) return;
        gScanStart = (int)pos;
        OSAddAtomic64(1, &gScanSamples);
        if (pos >= finish && pos < begin) OSAddAtomic64(1, &gScanVisible);
    }
    bool inUse(uint64_t expected) {
        uint32_t high = mmio(kHubpInuseHi);
        return !(high & 0xf0000000u) && ((((uint64_t)high & 0xffff)<<32)|mmio(kHubpInuseLo)) == expected;
    }
    bool flipPending() { return (mmio(kHubpFlipCtl) & 0x100u) != 0; }
    uint64_t childProp(const char *name) {
        uint64_t v = 0;
        if (OSIterator *it = fPCI->getChildIterator(gIOServicePlane)) {
            while (OSObject *o = it->getNextObject()) {
                IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
                OSNumber *n = e ? OSDynamicCast(OSNumber, e->getProperty(name)) : nullptr;
                if (n) { v = n->unsigned64BitValue(); break; }
            }
            it->release();
        }
        return v;
    }
    // waits for the last flip to latch; false when it did not within ~2.5 refreshes
    bool waitFlipLatched() {
        if (!flipPending() && inUse(fMc[fFront])) return true;
        const uint64_t t0 = mach_absolute_time();
        uint64_t limit; nanoseconds_to_absolutetime(fFrameNs * 5 / 2, &limit);
        bool ok = false;
        while (mach_absolute_time() - t0 < limit) { if (!flipPending() && inUse(fMc[fFront])) { ok = true; break; } IODelay(20); }
        uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
        if ((int)(ns / 1000) > gDbufWaitMaxUs) gDbufWaitMaxUs = (int)(ns / 1000);
        OSAddAtomic64(1, ok ? &gDbufWaits : &gDbufWaitTimeouts);
        return ok;
    }
    void hubpPoint(unsigned idx) {
        uint32_t fc = mmio(kHubpFlipCtl);
        if (fc & 0x2u) mmioW(kHubpFlipCtl, fc & ~0x2u);   // flip at VUPDATE, never immediately (an immediate flip tears)
        mmioW(kHubpAddrHi, (uint32_t)(fMc[idx] >> 32) & 0xffff);   // high first: the low write arms the flip (hubp2_program_surface_flip_and_addr)
        mmioW(kHubpAddrLo, (uint32_t)fMc[idx]);
        fFront = idx;
    }
    // lock held. Back to the firmware's surface with the newest frame in it, so a reader of the aperture (or the
    // module going away) sees what the panel showed.
    bool dbufHome(const char *why) {
        if (!fDbufOn) return true;
        if (!fMmio || !waitFlipLatched() || hubpAddr()!=fMc[fFront] || !inUse(fMc[fFront])) return false;
        if (fFront) {
            phxNtCopy(fKvaBuf[0], fKvaBuf[1], fFrameBytes);
            hubpPoint(0);
            if (!waitFlipLatched() || !inUse(fMc[0])) return false;
        }
        fDbufOn = false;
        fFront = 0;
        OSAddAtomic64(1, &gDbufHomes);
        if (gDbufState == 1) gDbufState = 0;
        PFBLOG("dbuf: back on the firmware's surface (%s)", why);
        return true;
    }
    void dbufRefuse(int state, const char *fmt, uint64_t a, uint64_t b) {
        gDbufState = state;
        PFBLOG("dbuf: refused (%d): %s 0x%llx 0x%llx", state, fmt, (unsigned long long)a, (unsigned long long)b);
    }
    // lock held. Checks everything against the running display engine, then maps the second surface.
    bool dbufSetup() {
        if (!fMmio || fMmio->getLength() < (uint64_t)(kHubpSysHi + 1) * 4) { dbufRefuse(-1, "no BAR5 view", 0, 0); return false; }
        IOMemoryMap *alias = gAlias ? aliasMap() : nullptr;
        const uint64_t fbPhys = childProp("phx-fb-phys"), fbSize = childProp("phx-fb-size"), mcBase = childProp("phx-fb-mc-base"),
                       aperLen = childProp("phx-fb-aper-len");
        if (!alias || !fbPhys || !fbSize || !mcBase || !aperLen) { dbufRefuse(-2, "carve-out phys/size or the alias view missing", fbPhys, fbSize); return false; }
        uint64_t barOff = ~0ull;
        for (uint32_t i = 0; i < fPCI->getDeviceMemoryCount(); i++) {
            IODeviceMemory *dm = fPCI->getDeviceMemoryWithIndex(i);
            if (dm && fBase >= dm->getPhysicalAddress() && fBase - dm->getPhysicalAddress() < dm->getLength()) { barOff = fBase - dm->getPhysicalAddress(); break; }
        }
        const uint64_t cur = hubpAddr();
        if (flipPending() || !inUse(cur) || barOff == ~0ull || cur != mcBase + barOff) { dbufRefuse(-3, "HUBP0 scans out / expected", cur, mcBase + barOff); return false; }
        { const uint32_t p = mmio(kHubpPitch) & 0x3fff;   // Linux writes pixels - 1 (hubp2_program_size)
        if ((p + 1 != fRowBytes / 4 && p != fRowBytes / 4) || (fRowBytes & 3)) { dbufRefuse(-4, "HUBP0 pitch / row pixels", mmio(kHubpPitch) & 0x3fff, fRowBytes / 4); return false; } }
        if (mmio(kHubpTiling) & 0x1f) { dbufRefuse(-11, "HUBP0 surface is not linear, SW_MODE", mmio(kHubpTiling) & 0x1f, 0); return false; }
        if (mmio(kHubpFlipCtl) & 0x1u) { dbufRefuse(-8, "SURFACE_UPDATE_LOCK is held, FLIP_CONTROL", mmio(kHubpFlipCtl), 0); return false; }
        const uint64_t bytes = round_page_64((uint64_t)fRowBytes * fHeight);
        const uint64_t off = 256ull << 20;
        // The live V2 allocator otherwise owns both the reference port's 512 MiB and our 256 MiB.
        if (childProp("phx-dbuf-reserved-v1") != off || aperLen != off ||
            fbSize != (4096ull << 20) || !bytes || bytes > (16ull << 20) ||
            childProp("phx-uma-pilot-offset") != off + (16ull << 20)) {
            dbufRefuse(-12, "no paired UMA reservation", off, bytes); return false;
        }
        if (off < aperLen || off < barOff + bytes || off + bytes > fbSize) { dbufRefuse(-9, "second surface offset / carve-out size", off, fbSize); return false; }
        const uint64_t mc1 = mcBase + off;
        const uint64_t fbLo = (uint64_t)(mmio(kVmFbBase) & 0xffffff) << 24, fbHi = ((uint64_t)(mmio(kVmFbTop) & 0xffffff) << 24) | 0xffffff;
        if (cur < fbLo || cur + bytes - 1 > fbHi || mc1 < fbLo || mc1 + bytes - 1 > fbHi) { dbufRefuse(-5, "outside DCN's FB window", fbLo, fbHi); return false; }
        const uint64_t sLo = (uint64_t)(mmio(kHubpSysLo) & 0x3fffffff) << 18, sHi = ((uint64_t)(mmio(kHubpSysHi) & 0x3fffffff) << 18) | 0x3ffff;
        const bool curSys = cur >= sLo && cur + bytes - 1 <= sHi, newSys = mc1 >= sLo && mc1 + bytes - 1 <= sHi;
        if (curSys != newSys) { dbufRefuse(-6, "system aperture covers one surface only", sLo, sHi); return false; }
        if (!fBackMap) {
            if (IODeviceMemory *dm = IODeviceMemory::withRange(fbPhys + off, bytes)) { fBackMap = dm->map(kIOMapWriteCombineCache); dm->release(); }
            if (!fBackMap) { dbufRefuse(-7, "second surface would not map at", fbPhys + off, bytes); return false; }
        }
        fMc[0] = cur; fMc[1] = mc1; fFrameBytes = bytes;
        fKvaBuf[0] = (void *)alias->getVirtualAddress(); fKvaBuf[1] = (void *)fBackMap->getVirtualAddress();
        phxNtCopy(fKvaBuf[1], fKvaBuf[0], bytes);   // the first flip shows the picture already on the panel
        fFront = 0; fDbufOn = true; gDbufState = 1;
        PFBLOG("dbuf: on: surface 0 at DCN 0x%llx, surface 1 at DCN 0x%llx (carve-out +0x%llx, phys 0x%llx), %llu bytes, FB window 0x%llx-0x%llx",
               (unsigned long long)fMc[0], (unsigned long long)fMc[1], (unsigned long long)off, (unsigned long long)(fbPhys + off),
               (unsigned long long)bytes, (unsigned long long)fbLo, (unsigned long long)fbHi);
        return true;
    }
    // The display pipe asks for the surface to copy the next frame into. On success the lock stays held until
    // phxScanoutFlip (with the request, to show it; with NULL, to abandon it).
    IOReturn dbufBack(NVRMVramRequest *r) {
        if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
        if (!fDbufLock || fStopping) return kIOReturnUnsupported;
        if (!gDbuf && !fDbufOn) return kIOReturnUnsupported;   // the common off case: no lock, no register reads
        IOLockLock(fDbufLock);
        const SInt32 gen = gDbufGen;
        if (gDbuf > 1 && gDbufTrialEnd && mach_absolute_time() > gDbufTrialEnd) { gDbuf = 0; gDbufTrialEnd = 0; PFBLOG("dbuf: trial over"); }
        if (!gDbuf) { bool ok=dbufHome("off"); IOLockUnlock(fDbufLock); return ok ? kIOReturnUnsupported : kIOReturnBusy; }
        if (!fDbufOn) {
            if (gDbufState < 0 && gen == fDbufGenSeen) { IOLockUnlock(fDbufLock); return kIOReturnUnsupported; }   // refused: wait for a new sysctl write
            fDbufGenSeen = gen;
            if (!dbufSetup()) { IOLockUnlock(fDbufLock); return kIOReturnUnsupported; }
        }
        // the panel must still be scanning one of ours. After a display sleep or anything else that re-programs HUBP0,
        // follow it when it points at one of the two; otherwise let go and touch nothing.
        const uint64_t cur = hubpAddr();
        if (cur != fMc[fFront]) {
            if (cur == fMc[0] || cur == fMc[1]) { fFront = cur == fMc[1] ? 1 : 0; OSAddAtomic64(1, &gDbufAdopted); }
            else { fDbufOn = false; dbufRefuse(-10, "HUBP0 re-programmed, scans out / ours", cur, fMc[fFront]); IOLockUnlock(fDbufLock); return kIOReturnUnsupported; }
        }
        // the surface not on the panel may still be read by DCN until the previous flip has latched
        if (!waitFlipLatched()) { IOLockUnlock(fDbufLock); return kIOReturnBusy; }
        if (!inUse(fMc[fFront]) || flipPending()) {
            OSAddAtomic64(1, &gInUseMismatch);
            IOLockUnlock(fDbufLock); return kIOReturnBusy;
        }
        const unsigned back = fFront ^ 1u;
        r->kva = fKvaBuf[back]; r->phys = 0; r->actualSize = fFrameBytes;
        r->width = fWidth; r->height = fHeight; r->pitch = fRowBytes; r->flags = back;
        fDbufHeld = true;
        return kIOReturnSuccess;   // lock held
    }
    IOReturn dbufFlip(NVRMVramRequest *r) {
        if (!fDbufLock || !fDbufHeld) return kIOReturnNotPermitted;
        fDbufHeld = false;
        if (r && r->version == NVRM_VRAM_ABI_VERSION && fDbufOn && r->flags < 2 && r->flags != fFront) {
            __asm__ __volatile__("sfence" ::: "memory");
            hubpPoint(r->flags);
            OSAddAtomic64(1, &gDbufFlips);
        }
        IOLockUnlock(fDbufLock);
        return kIOReturnSuccess;
    }
    void dbufStop() {
        if (!fDbufLock) return;
        IOLockLock(fDbufLock);
        if (!dbufHome("stop")) PFBLOG("dbuf: home not confirmed at stop");
        OSSafeReleaseNULL(fBackMap);
        IOLockUnlock(fDbufLock);
    }

    IOReturn callPlatformFunction(const OSSymbol *fn, bool wait, void *p1, void *p2, void *p3, void *p4) override {
        if (fn && fn->isEqualTo(PHX_FN_SCANOUT_BACK)) return dbufBack((NVRMVramRequest *)p1);
        if (fn && fn->isEqualTo(PHX_FN_SCANOUT_FLIP)) return dbufFlip((NVRMVramRequest *)p1);
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_SCANOUT)) {
            NVRMVramRequest *r = (NVRMVramRequest *)p1;
            if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
            if (!fSurfMap) return kIOReturnNotReady;
            IOMemoryMap *alias = gAlias ? aliasMap() : nullptr;
            r->kva = (void *)(alias ? alias : fSurfMap)->getVirtualAddress();
            r->phys = fBase; r->actualSize = round_page_64((uint64_t)fRowBytes * fHeight);
            r->width = fWidth; r->height = fHeight; r->pitch = fRowBytes;
            return kIOReturnSuccess;
        }
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_ALLOC)) {
            return vramAlloc((NVRMVramRequest *)p1);
        }
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_FREE)) {
            return vramFree((NVRMVramRequest *)p1);
        }
        if (fn && (fn->isEqualTo("nvFlipToSurfacePure") || fn->isEqualTo(NVRM_FLIP_FN))) {
            struct NVRMFlipRequest *f = (struct NVRMFlipRequest *)p1;
            if (!f || f->version != NVRM_FLIP_ABI_VERSION) return kIOReturnBadArgument;
            const bool home = (f->flags & 1u) != 0;
            uint64_t phys = (uint64_t)fBase;
            if (!home && f->kapiMemory) {
                IOMemoryDescriptor *md = OSDynamicCast(IOMemoryDescriptor, (OSObject *)f->kapiMemory);
                if (md) phys = (uint64_t)md->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
                else return kIOReturnBadArgument;
            }
            if (fMmio) {
                volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
                const uint32_t hubpOff = 0;
                r[0x34c0 + hubpOff + 0x060b] = (uint32_t)(phys >> 32);
                r[0x34c0 + hubpOff + 0x060a] = (uint32_t)phys;
                if (!home && f->pitch >= 4) {
                    r[0x34c0 + hubpOff + 0x0607] = f->pitch / 4;
                } else {
                    r[0x34c0 + hubpOff + 0x0607] = fRowBytes / 4;
                }
            }
            f->flipResult = 0;
            return kIOReturnSuccess;
        }
        if (fn && (fn->isEqualTo(NVRM_GPUVA_FN_HANDLES) || fn->isEqualTo(NVRM_GPUVA_FN_ALLOC) || fn->isEqualTo(NVRM_GPUVA_FN_MAP) ||
                   fn->isEqualTo(NVRM_GPUVA_FN_FREE))) {
            return rmCall(fn, p1);
        }
        return IOFramebuffer::callPlatformFunction(fn, wait, p1, p2, p3, p4);
    }
};

OSDefineMetaClassAndStructors(PhxAMDFB, IOFramebuffer)

IOService *gPhxHDMI = nullptr;

class PhxHDMINub : public IOService {
    OSDeclareDefaultStructors(PhxHDMINub)
public:
    bool attach(IOService *provider) override { return IOService::attach(provider); }
};
OSDefineMetaClassAndStructors(PhxHDMINub, IOService)

class PhxHDMIHead : public IOFramebuffer {
    OSDeclareDefaultStructors(PhxHDMIHead)
public:
    PhxAMDFB *fPrimary = nullptr;
    IOPhysicalAddress fBase = 0;
    IOMemoryMap *fMmio = nullptr;
    IOMemoryMap *fSurfMap = nullptr;
    thread_call_t fVblTimer = nullptr;
    uint64_t fVblNext = 0;
    struct Irq { IOFBInterruptProc proc = nullptr; OSObject *target = nullptr; void *ref = nullptr; };
    Irq fVbl[4] = {};
    Irq fConnect = {};

    static void vblFire(thread_call_param_t p0, thread_call_param_t) {
        PhxHDMIHead *me = (PhxHDMIHead *)p0;
        if (!me) return;
        for (const Irq &q : me->fVbl) {
            const IOFBInterruptProc proc = __atomic_load_n(&q.proc, __ATOMIC_ACQUIRE);
            if (proc) proc(q.target, q.ref);
        }
        uint64_t period; nanoseconds_to_absolutetime(16666666ull, &period);
        const uint64_t now = mach_absolute_time();
        me->fVblNext = (me->fVblNext && me->fVblNext + period > now) ? me->fVblNext + period : now + period;
        thread_call_enter_delayed(me->fVblTimer, me->fVblNext);
    }

    void enableHdmiHw() {
        if (!fMmio) return;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        r[0x34c0 + 0x218b] = 0x01000000;
        r[0x34c0 + 0x21b1] = 0x00010100;
        r[0x34c0 + 0x21b2] = 0x00000101;
        r[0x34c0 + 0x21d8] = 0x00000011;
        r[0x34c0 + 0x2094 + 0x100] = 0x00010011;
        const uint64_t phys1 = (uint64_t)fBase + 0x01000000ull;
        r[0x34c0 + 0x05c0 + 0x060b] = (uint32_t)(phys1 >> 32);
        r[0x34c0 + 0x05c0 + 0x060a] = (uint32_t)phys1;
        r[0x34c0 + 0x05c0 + 0x0607] = 1920;
    }

    bool start(IOService *provider) override {
        if (!IOFramebuffer::start(provider)) return false;
        setProperty("IOFBDependentID", 0x50485846ull << 32 | 2, 64);
        setProperty("IOFBDependentIndex", 1ull, 32);
        setProperty("IOFBGammaWidth", 8ull, 32);
        setProperty("IOFBGammaCount", 256ull, 32);
        setProperty("DisplayGammaChannels", 3ull, 32);
        setProperty("DisplayGammaEntryCount", 256ull, 32);
        setProperty("DisplayGammaEntrySize", 1ull, 32);
        setProperty("PhxFBWidth", 1920ull, 32);
        setProperty("PhxFBHeight", 1080ull, 32);
        setProperty("PhxFBRefreshMilliHz", 60000ull, 32);

        if (IODeviceMemory *sm = IODeviceMemory::withRange(fBase + 0x01000000ull, 16ull * 1024ull * 1024ull)) {
            fSurfMap = sm->map(kIOMapWriteCombineCache); sm->release();
        }
        if (!fSurfMap) {
            PFBLOG("PhxHDMIHead: failed to map scanout buffer at 0x%llx", (unsigned long long)(fBase + 0x01000000ull));
            return false;
        }
        uint32_t *pix = (uint32_t *)fSurfMap->getVirtualAddress();
        for (size_t i = 0; i < 1920 * 1080; i++) pix[i] = 0xFF102030;

        fVblTimer = thread_call_allocate(vblFire, this);
        if (fVblTimer) {
            uint64_t d; clock_interval_to_deadline(16666, kMicrosecondScale, &d);
            fVblNext = d; thread_call_enter_delayed(fVblTimer, d);
        }

        enableHdmiHw();
        registerService();
        PFBLOG("PhxHDMIHead: published 1920x1080@60Hz at phys 0x%llx", (unsigned long long)(fBase + 0x01000000ull));
        return true;
    }

    IOReturn powerStateWillChangeTo(IOPMPowerFlags, unsigned long, IOService *) override { return IOPMAckImplied; }
    IOReturn powerStateDidChangeTo(IOPMPowerFlags, unsigned long, IOService *) override { return IOPMAckImplied; }

    void stop(IOService *provider) override {
        if (fVblTimer) { thread_call_cancel(fVblTimer); while (!thread_call_free(fVblTimer)) { thread_call_cancel(fVblTimer); IOSleep(5); } fVblTimer = nullptr; }
        OSSafeReleaseNULL(fSurfMap);
        IOFramebuffer::stop(provider);
    }

    bool isConsoleDevice() override { return false; }
    IODeviceMemory *getApertureRange(IOPixelAperture aperture) override {
        if (aperture != kIOFBSystemAperture) return nullptr;
        return IODeviceMemory::withRange(fBase + 0x01000000ull, 1920 * 4 * 1080);
    }
    IODeviceMemory *getVRAMRange() override { return getApertureRange(kIOFBSystemAperture); }
    const char *getPixelFormats() override { return IO32BitDirectPixels "\0"; }
    IOItemCount getDisplayModeCount() override { return 1; }
    IOReturn getDisplayModes(IODisplayModeID *modes) override { if (modes) modes[0] = 1; return kIOReturnSuccess; }
    IOReturn getInformationForDisplayMode(IODisplayModeID mode, IODisplayModeInformation *info) override {
        if (mode != 1 || !info) return kIOReturnBadArgument;
        bzero(info, sizeof(*info));
        info->maxDepthIndex = 0; info->nominalWidth = 1920; info->nominalHeight = 1080;
        info->refreshRate = 60 << 16;
        info->flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag | kFramebufferSupportsGammaCorrection;
        return kIOReturnSuccess;
    }
    UInt64 getPixelFormatsForDisplayMode(IODisplayModeID, IOIndex) override { return 0; }
    IOReturn getPixelInformation(IODisplayModeID mode, IOIndex depth, IOPixelAperture aperture, IOPixelInformation *pi) override {
        if (mode != 1 || depth != 0 || aperture != kIOFBSystemAperture || !pi) return kIOReturnUnsupportedMode;
        bzero(pi, sizeof(*pi));
        pi->bytesPerRow = 1920 * 4; pi->bitsPerPixel = 32; pi->pixelType = kIORGBDirectPixels;
        pi->componentCount = 3; pi->bitsPerComponent = 8;
        pi->componentMasks[0] = 0x00FF0000; pi->componentMasks[1] = 0x0000FF00; pi->componentMasks[2] = 0x000000FF;
        strlcpy(pi->pixelFormat, IO32BitDirectPixels, sizeof(pi->pixelFormat));
        pi->activeWidth = 1920; pi->activeHeight = 1080;
        return kIOReturnSuccess;
    }
    IOReturn getCurrentDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { if (mode) *mode = 1; if (depth) *depth = 0; return kIOReturnSuccess; }
    IOReturn getStartupDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { return getCurrentDisplayMode(mode, depth); }
    IOReturn setDisplayMode(IODisplayModeID mode, IOIndex depth) override { return (mode == 1 && depth == 0) ? kIOReturnSuccess : kIOReturnUnsupported; }
    IOReturn getTimingInfoForDisplayMode(IODisplayModeID mode, IOTimingInformation *info) override {
        if (mode != 1 || !info) return kIOReturnUnsupportedMode;
        bzero(info, sizeof(*info));
        info->appleTimingID = kIOTimingIDInvalid;
        return kIOReturnSuccess;
    }
    IOItemCount getConnectionCount() override { return 1; }
    bool hasDDCConnect(IOIndex) override { return true; }
    IOReturn getDDCBlock(IOIndex idx, UInt32 block, IOSelect select, IOOptionBits options, UInt8 *data, IOByteCount *length) override {
        if (idx != 0 || block != 0 || !data || !length) return kIOReturnBadArgument;
        static const uint8_t kHdmiEdid[128] = {
            0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x1e, 0x6d, 0x55, 0x25, 0x01, 0x01, 0x01, 0x01,
            0x01, 0x20, 0x01, 0x03, 0x80, 0x35, 0x1e, 0x78, 0xea, 0xee, 0x95, 0xa3, 0x54, 0x4c, 0x99, 0x26,
            0x0f, 0x50, 0x54, 0xa5, 0x4b, 0x00, 0x71, 0x4f, 0x81, 0x80, 0x81, 0xc0, 0x01, 0x01, 0x01, 0x01,
            0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x02, 0x3a, 0x80, 0x18, 0x71, 0x38, 0x2d, 0x40, 0x58, 0x2c,
            0x45, 0x00, 0x10, 0x09, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x30, 0x4b, 0x1e,
            0x50, 0x0f, 0x00, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xfc, 0x00, 0x47,
            0x32, 0x35, 0x35, 0x46, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xff,
            0x00, 0x32, 0x30, 0x32, 0x36, 0x31, 0x31, 0x30, 0x39, 0x30, 0x30, 0x31, 0x0a, 0x20, 0x00, 0x68
        };
        const IOByteCount copyLen = *length < 128 ? *length : 128;
        bcopy(kHdmiEdid, data, copyLen);
        *length = copyLen;
        return kIOReturnSuccess;
    }
    IOReturn getAppleSense(IOIndex idx, UInt32 *senseType, UInt32 *primary, UInt32 *extended, UInt32 *displayType) override {
        if (senseType) *senseType = 0;
        if (primary) *primary = 6;
        if (extended) *extended = 0x22;
        if (displayType) *displayType = 20;
        return kIOReturnSuccess;
    }
    IOReturn getAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t *value) override {
        if (!value) return kIOReturnBadArgument;
        switch (attr) {
        case kConnectionEnable: case kConnectionCheckEnable: *value = 1; return kIOReturnSuccess;
        case kConnectionFlags: *value = 0; return kIOReturnSuccess;
        case kConnectionSupportsHLDDCSense: case kConnectionSupportsLLDDCSense: *value = 1; return kIOReturnSuccess;
        case kConnectionColorModesSupported: case kConnectionColorMode: *value = 0x00000001; return kIOReturnSuccess;
        case kConnectionColorDepthsSupported: case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported:
            *value = 0x00000002; return kIOReturnSuccess;
        default: return IOFramebuffer::getAttributeForConnection(idx, attr, value);
        }
    }
    IOReturn setAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t value) override {
        switch (attr) {
        case kConnectionPower: return kIOReturnSuccess;
        case kConnectionColorModesSupported: case kConnectionColorDepthsSupported:
        case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported: case kConnectionColorMode:
        case kConnectionDisplayFlags: case kConnectionFlags: return kIOReturnSuccess;
        default: return IOFramebuffer::setAttributeForConnection(idx, attr, value);
        }
    }
    IOReturn connectFlags(IOIndex connectIndex, IODisplayModeID mode, IOOptionBits *flags) override {
        if (!flags) return kIOReturnBadArgument;
        *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag;
        return kIOReturnSuccess;
    }
    IOReturn registerForInterruptType(IOSelect type, IOFBInterruptProc proc, OSObject *target, void *ref, void **iref) override {
        if (type == kIOFBVBLInterruptType) {
            for (Irq &q : fVbl) if (!q.proc) {
                q.target = target; q.ref = ref; __atomic_store_n(&q.proc, proc, __ATOMIC_RELEASE);
                if (iref) *iref = &q;
                return kIOReturnSuccess;
            }
            return kIOReturnNoResources;
        }
        if (type == kIOFBConnectInterruptType) { fConnect = { proc, target, ref }; if (iref) *iref = &fConnect; return kIOReturnSuccess; }
        return kIOReturnUnsupported;
    }
    IOReturn unregisterInterrupt(void *iref) override {
        for (Irq &q : fVbl) if (iref == &q) __atomic_store_n(&q.proc, (IOFBInterruptProc)nullptr, __ATOMIC_RELEASE);
        return kIOReturnSuccess;
    }
    IOReturn setInterruptState(void *, UInt32) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *, bool) override { return kIOReturnSuccess; }
    IOReturn setCLUTWithEntries(IOColorEntry *, UInt32, UInt32, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setApertureEnable(IOPixelAperture, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setStartupDisplayMode(IODisplayModeID, IOIndex) override { return kIOReturnSuccess; }
    IOReturn setPowerState(unsigned long, IOService *) override { return kIOPMAckImplied; }
    IOReturn setAttribute(IOSelect attr, uintptr_t val) override {
        if (attr == kIOWindowServerActiveAttribute || attr == kIOPowerAttribute) return kIOReturnSuccess;
        return IOFramebuffer::setAttribute(attr, val);
    }
    IOReturn getAttribute(IOSelect attr, uintptr_t *val) override {
        if (attr == kIOWindowServerActiveAttribute) { if (val) *val = 1; return kIOReturnSuccess; }
        return IOFramebuffer::getAttribute(attr, val);
    }
    IOReturn callPlatformFunction(const OSSymbol *fn, bool wait, void *p1, void *p2, void *p3, void *p4) override {
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_SCANOUT)) {
            NVRMVramRequest *r = (NVRMVramRequest *)p1;
            if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
            if (!fSurfMap) return kIOReturnNotReady;
            r->kva = (void *)fSurfMap->getVirtualAddress();
            r->phys = fBase + 0x01000000ull;
            r->actualSize = round_page_64(1920ull * 4 * 1080);
            r->width = 1920; r->height = 1080; r->pitch = 1920 * 4;
            return kIOReturnSuccess;
        }
        if (fPrimary) return fPrimary->callPlatformFunction(fn, wait, p1, p2, p3, p4);
        return IOFramebuffer::callPlatformFunction(fn, wait, p1, p2, p3, p4);
    }
};
OSDefineMetaClassAndStructors(PhxHDMIHead, IOFramebuffer)

static PhxAMDFB *gPhxPrimaryFB = nullptr;
static PhxHDMIHead *gPhxHDMIHead = nullptr;
static PhxHDMINub *gPhxHDMINub = nullptr;

int phxSpawnHdmi(int enable) {
    if (enable) {
        if (gPhxHDMIHead) return 0;
        if (!gPhxPrimaryFB || !gPhxPrimaryFB->fPCI) {
            PFBLOG("phxSpawnHdmi: primary FB or PCI device not ready");
            return -1;
        }

        gPhxHDMINub = new PhxHDMINub;
        if (!gPhxHDMINub) return -1;
        if (!gPhxHDMINub->init()) {
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }
        if (!gPhxHDMINub->attach(gPhxPrimaryFB->fPCI)) {
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }
        gPhxHDMINub->registerService();

        gPhxHDMIHead = new PhxHDMIHead;
        if (!gPhxHDMIHead) {
            gPhxHDMINub->detach(gPhxPrimaryFB->fPCI);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }
        if (!gPhxHDMIHead->init()) {
            gPhxHDMIHead->release();
            gPhxHDMIHead = nullptr;
            gPhxHDMINub->detach(gPhxPrimaryFB->fPCI);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }

        gPhxHDMIHead->fPrimary = gPhxPrimaryFB;
        gPhxHDMIHead->fBase = gPhxPrimaryFB->fBase;
        gPhxHDMIHead->fMmio = gPhxPrimaryFB->fMmio;
        if (gPhxHDMIHead->fMmio) gPhxHDMIHead->fMmio->retain();

        if (!gPhxHDMIHead->attach(gPhxHDMINub)) {
            gPhxHDMIHead->release();
            gPhxHDMIHead = nullptr;
            gPhxHDMINub->detach(gPhxPrimaryFB->fPCI);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            return -1;
        }

        gPhxHDMI = gPhxHDMIHead;

        if (!gPhxHDMIHead->start(gPhxHDMINub)) {
            gPhxHDMI = nullptr;
            gPhxHDMIHead->detach(gPhxHDMINub);
            gPhxHDMIHead->release();
            gPhxHDMIHead = nullptr;
            gPhxHDMINub->detach(gPhxPrimaryFB->fPCI);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
            PFBLOG("phxSpawnHdmi: PhxHDMIHead start failed");
            return -1;
        }

        PFBLOG("phxSpawnHdmi: PhxHDMIHead published (1920x1080@60Hz)");
        return 0;
    } else {
        if (!gPhxHDMIHead) return 0;
        PFBLOG("phxSpawnHdmi: stopping PhxHDMIHead");
        gPhxHDMI = nullptr;
        gPhxHDMIHead->terminate(kIOServiceRequired | kIOServiceSynchronous);
        gPhxHDMIHead->release();
        gPhxHDMIHead = nullptr;
        if (gPhxHDMINub) {
            gPhxHDMINub->terminate(kIOServiceRequired | kIOServiceSynchronous);
            gPhxHDMINub->release();
            gPhxHDMINub = nullptr;
        }
        return 0;
    }
}

static int phxfb_hdmi_sysctl SYSCTL_HANDLER_ARGS
{
    int v = (gPhxHDMI != nullptr) ? 1 : 0;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v != 0 && v != 1) return EINVAL;
    int r = phxSpawnHdmi(v);
    return r ? EIO : 0;
}

static int phxfb_refresh_sysctl SYSCTL_HANDLER_ARGS
{
    int v = gPhxPrimaryFB ? (int)gPhxPrimaryFB->currentRefreshMilliHz() : 0;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (!gPhxPrimaryFB) return ENODEV;
    if (gPhxPrimaryFB->nativeDP()) return EBUSY;
    if (v != 1 && (v < 24000 || v > 360000)) return EINVAL;
    gPhxPrimaryFB->applyRefreshUpdate((uint32_t)v);
    return 0;
}

// The panel's brightness as a display parameter. IOGraphics looks for parameter handlers under the framebuffer, and
// takes a built-in TFT panel for a backlit one (AppleBacklightDisplay) only while a service named "backlight" exists.
class PhxBacklight : public IODisplayParameterHandler {
    OSDeclareDefaultStructors(PhxBacklight)
    PhxAMDFB *fFB = nullptr;
    uint32_t fLevel = kBlMax;
public:
    static PhxBacklight *withFramebuffer(PhxAMDFB *fb) {
        PhxBacklight *b = new PhxBacklight;
        if (b && !b->init()) OSSafeReleaseNULL(b);
        if (b) { b->fFB = fb; fb->backlightRead(&b->fLevel); }
        return b;
    }
    bool setDisplay(IODisplay *display) override {
        if (!display) return true;
        OSObject *p = display->copyProperty(gIODisplayParametersKey);
        OSDictionary *cur = OSDynamicCast(OSDictionary, p);
        OSDictionary *params = cur ? OSDictionary::withDictionary(cur) : OSDictionary::withCapacity(2);
        OSSafeReleaseNULL(p);
        if (!params) return false;
        fFB->backlightRead(&fLevel);
        IODisplay::addParameter(params, gIODisplayBrightnessKey, 0, kBlMax);
        IODisplay::setParameter(params, gIODisplayBrightnessKey, (SInt32)fLevel);
        // CoreBrightness sets the linear ones, as an Intel MacBook's framebuffer offers them: with "brightness" alone
        // the slider moved and no parameter ever reached the panel (2026-10-25)
        const OSSymbol *linear[] = { gIODisplayLinearBrightnessKey, gIODisplayUsableLinearBrightnessKey };
        for (const OSSymbol *k : linear) { IODisplay::addParameter(params, k, 0, kBlMax); IODisplay::setParameter(params, k, (SInt32)fLevel); }
        display->setProperty(gIODisplayParametersKey, params);
        params->release();
        PFBLOG("backlight: brightness parameter on %s, %u of %u", display->getName(), fLevel, kBlMax);
        return true;
    }
    // the last parameter set, in the registry: PhxAMDFB's log does not reach the unified log
    uint32_t fSets = 0;
    bool doIntegerSet(OSDictionary *, const OSSymbol *paramName, UInt32 value) override {
        setProperty("PhxLastParam", const_cast<OSSymbol *>(paramName)); setProperty("PhxLastValue", value, 32); setProperty("PhxSets", ++fSets, 32);
        fFB->trace(paramName->getCStringNoCopy(), 0x20202020, value);
        if (paramName != gIODisplayBrightnessKey && paramName != gIODisplayLinearBrightnessKey
            && paramName != gIODisplayUsableLinearBrightnessKey) return false;
        if (paramName == gIODisplayBrightnessKey && value == 0) {
            fFB->displayPower(false);
            fLevel = 0;
            setProperty("PhxDark", fFB->backlightDark());
            return true;
        } else if (paramName == gIODisplayBrightnessKey && value > 0 && fFB->backlightDark()) {
            fFB->displayPower(true);
        }
        if (!fFB->backlightSet(value)) return false;
        fLevel = value > kBlMax ? kBlMax : value;
        setProperty("PhxDark", fFB->backlightDark());
        return true;
    }
    bool doDataSet(const OSSymbol *, OSData *) override { return false; }
    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *d = OSDynamicCast(OSDictionary, properties);
        if (OSCollectionIterator *it = d ? OSCollectionIterator::withCollection(d) : nullptr) {
            while (const OSSymbol *k = OSDynamicCast(OSSymbol, it->getNextObject())) fFB->trace(k->getCStringNoCopy(), 0x2a2a2a2a, 0);
            it->release();
        }
        return kIOReturnUnsupported;
    }
    bool doUpdate() override { return true; }
};
OSDefineMetaClassAndStructors(PhxBacklight, IODisplayParameterHandler)

static IOService *phxBacklightCreate(PhxAMDFB *fb)
{
    PhxBacklight *b = PhxBacklight::withFramebuffer(fb);
    if (!b) return nullptr;
    b->setName("backlight");
    if (!b->attach(fb)) { b->release(); return nullptr; }
    b->registerService();
    return b;
}

// One boot per arming: `nvram phxfb-boot=1` lets the next start take the panel, and start removes the variable and
// commits NVRAM at once, so a boot that panics after this point comes back on the firmware framebuffer without hands.
static bool takeBootArming()
{
    IORegistryEntry *opts = IORegistryEntry::fromPath("/options", gIODTPlane);
    if (!opts) return false;
    OSObject *o = opts->copyProperty("phxfb-boot");
    const bool armed = o != nullptr;
    bool stuck = false;
    OSSafeReleaseNULL(o);
    if (armed) {
        opts->removeProperty("phxfb-boot");
        // the forced commit: the throttled one (IONVRAM-SYNCNOW) left the variable in flash once, and the boot after a
        // panic took the panel again (2026-10-20)
        if (OSString *why = OSString::withCString("phxfb")) { opts->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", why); why->release(); }
        o = opts->copyProperty("phxfb-boot");
        stuck = o != nullptr;
        PFBLOG("NVRAM phxfb-boot taken (%s)", stuck ? "STILL SET: removal refused, not taking the panel" : "removed and committed");
        OSSafeReleaseNULL(o);
    }
    opts->release();
    return armed && !stuck;
}

bool PhxAMDFB::start(IOService *provider)
{
    fPCI = OSDynamicCast(IOPCIDevice, provider);
    if (!fPCI) return false;
    gPhxPrimaryFB = this;

    char arg[8];
    if (PE_parse_boot_argn("-phxfboff", arg, sizeof arg)) { PFBLOG("-phxfboff: leaving the firmware framebuffer"); return false; }
        if (!takeBootArming()) { PFBLOG("NVRAM phxfb-boot not set: leaving the firmware framebuffer this boot"); return false; }
        if (OSIterator *it = fPCI->getChildIterator(gIOServicePlane)) {
            while (OSObject *o = it->getNextObject())
                if (o != this && OSDynamicCast(IOFramebuffer, o)) fBeside = true;
            it->release();
        }
        PE_Video v;
        bzero(&v, sizeof(v));
        IOPlatformExpert *pe = getPlatform();
        if (!pe || pe->getConsoleInfo(&v) != kIOReturnSuccess || !v.v_baseAddr || v.v_depth != 32 || !v.v_width || !v.v_height ||
            v.v_rowBytes < v.v_width * 4 || v.v_width > 16384 || v.v_height > 16384) {
            PFBLOG("no usable boot console (base 0x%lx %lux%lu depth %lu row %lu): leaving the firmware framebuffer",
                   v.v_baseAddr, v.v_width, v.v_height, v.v_depth, v.v_rowBytes);
            return false;
        }
        fWidth = (uint32_t)v.v_width; fHeight = (uint32_t)v.v_height; fRowBytes = (uint32_t)v.v_rowBytes;
        uint64_t base = v.v_baseAddr;
        if (base >= 0xFFFF800000000000ull) {
            const volatile uint32_t *con = (const volatile uint32_t *)(uintptr_t)base;
            const uint32_t probeWords = 64u * 1024u / 4u;
            uint64_t found = 0;
            for (uint32_t i = 0; i < fPCI->getDeviceMemoryCount() && !found; i++) {
                IODeviceMemory *dm = fPCI->getDeviceMemoryWithIndex(i);
                if (!dm || dm->getLength() < (IOByteCount)fRowBytes * fHeight) continue;
                IODeviceMemory *sub = IODeviceMemory::withSubRange(dm, 0, 64u * 1024u);
                IOMemoryMap *m = sub ? sub->map(kIOMapInhibitCache) : nullptr;
                OSSafeReleaseNULL(sub);
                if (!m) continue;
                const volatile uint32_t *bar = (const volatile uint32_t *)m->getVirtualAddress();
                uint32_t same = 0, nz = 0;
                for (uint32_t w = 0; w < probeWords; w++) { const uint32_t a = con[w], b = bar[w]; same += a == b; nz += a != 0; }
                PFBLOG("BAR index %u at 0x%llx: %u of %u words match the console (%u non-zero)", i,
                       (unsigned long long)dm->getPhysicalAddress(), same, probeWords, nz);
                if (same == probeWords && nz) found = dm->getPhysicalAddress();
                m->release();
            }
            if (!found) { PFBLOG("the console surface is in none of the GPU's BARs: leaving the firmware framebuffer"); return false; }
            base = found;
        }
        base &= ~(uint64_t)PAGE_MASK;
        fBase = (IOPhysicalAddress)base;
        PFBLOG("console: %ux%u row %u depth %lu at physical 0x%llx", fWidth, fHeight, fRowBytes, v.v_depth, (unsigned long long)fBase);
        if (IODeviceMemory *sm = IODeviceMemory::withRange(fBase, (IOPhysicalLength)32ull * 1024ull * 1024ull)) {
            fSurfMap = sm->map(kIOMapWriteCombineCache); sm->release();
        }
        if (!fSurfMap) { PFBLOG("the console surface at 0x%llx would not map write-combined", (unsigned long long)fBase); return false; }

        setProperty("IOFBDependentID", 0x50485846ull << 32 | 1, 64);   // 'PHXF'
        setProperty("IOFBDependentIndex", 0ull, 32);

        fMmio = fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5);
        fDbufLock = IOLockAlloc();
        if (fMmio && fMmio->getLength() < (kBlLock + kBlSeqs[1] + 1) * 4) OSSafeReleaseNULL(fMmio);
        uint32_t bl = 0;
        if (PE_parse_boot_argn("-phxbloff", arg, sizeof arg)) PFBLOG("backlight: -phxbloff, no brightness control");
        else if (!backlightRead(&bl)) PFBLOG("backlight: the PWM is not running (no MMIO view, or off), no brightness control");
        else if (!(fBacklight = phxBacklightCreate(this))) PFBLOG("backlight: the handler would not attach");
        else PFBLOG("backlight: PWM at %u of %u", bl, kBlMax);

        // Measure before IOFramebuffer::start publishes the mode: the VBL timer and getTimingInfoForDisplayMode both
        // need the panel's real refresh, and the AGDC reads PhxFBRefreshMilliHz while attaching.
        measureRefresh();
        if (!IOFramebuffer::start(provider)) {
            if (fBacklight) { fBacklight->detach(this); OSSafeReleaseNULL(fBacklight); }
            OSSafeReleaseNULL(fMmio); OSSafeReleaseNULL(fSurfMap); return false;
        }

        fVa = IORangeAllocator::withRange(kVaSize - 1, PAGE_SIZE, 0, IORangeAllocator::kLocking);
        poolInit();
        setProperty("built-in", kOSBooleanTrue);
        setProperty("PhxFBWidth", fWidth, 32); setProperty("PhxFBHeight", fHeight, 32);   // the AGDC's panel timing reads these
        setProperty("PhxFBRefreshMilliHz", fRefreshMilliHz, 32);
        if (fHTotal) { setProperty("PhxFBHTotal", fHTotal, 32); setProperty("PhxFBVTotal", fVTotal, 32); }   // the AGDC's panel timing
        nanoseconds_to_absolutetime(fFrameNs, &gPhxFrameAbs);
        fVblTimer = thread_call_allocate(vblFire, this);
        if (fVblTimer) { uint64_t d; clock_interval_to_deadline((uint32_t)(fFrameNs / 1000), kMicrosecondScale, &d); fVblNext = d; thread_call_enter_delayed(fVblTimer, d); }
        static IOPMPowerState states[2] = {
            { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
            { 1, kIOPMDeviceUsable, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 },
        };
        PMinit();
        registerPowerDriver(this, states, 2);
        phxHoldInit(this, kBootHoldSec);
        phxAgdcInstall();
        if (!gAliasSysctl) { for (auto *o : kFbOids) sysctl_register_oid(o); gAliasSysctl = true; }
        PFBLOG("panel published: %ux%u row %u at 0x%llx (vbl timer %s)", fWidth, fHeight, fRowBytes,
               (unsigned long long)fBase, fVblTimer ? "running" : "MISSING");

        return true;
}

void PhxAMDFB::stop(IOService *provider)
{
    fStopping = true;
    dbufStop();   // the panel back on the firmware's surface before its mappings go
    if (gPhxPrimaryFB == this) gPhxPrimaryFB = nullptr;
    if (gPhxHDMI) {
        gPhxHDMI->terminate();
        gPhxHDMI = nullptr;
    }
    phxAgdcRemove();
    if (gAliasSysctl) { for (auto *o : kFbOids) sysctl_unregister_oid(o); gAliasSysctl = false; }
    if (fBacklight) { fBacklight->terminate(); OSSafeReleaseNULL(fBacklight); }
    if (fWakeGate) { if (IOWorkLoop *wl = getWorkLoop()) wl->removeEventSource(fWakeGate); OSSafeReleaseNULL(fWakeGate); }
    OSSafeReleaseNULL(fAliasMap);
    OSSafeReleaseNULL(fVa);
    poolFree();
    if (fDbufLock) { IOLockFree(fDbufLock); fDbufLock = nullptr; }
    if (fVblTimer) { thread_call_cancel(fVblTimer); while (!thread_call_free(fVblTimer)) { thread_call_cancel(fVblTimer); IOSleep(5); } fVblTimer = nullptr; }
    gPhxFrameAbs = 0;
    OSSafeReleaseNULL(fMmio);
    OSSafeReleaseNULL(fSurfMap);
    PMstop();
    IOFramebuffer::stop(provider);
}

void phxScanTrace(IOService *fb, bool end) {
    if (!gScanTrace || !fb || fb!=gPhxPrimaryFB) return;
    static_cast<PhxAMDFB *>(fb)->sampleScan(end);
}
