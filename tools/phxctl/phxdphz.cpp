// phxdphz.cpp — Runtime DisplayPort high-refresh-rate switcher for DCN 3.1.4 (Radeon 780M, Lecoo MINI PRO-AHP).
// Works without retraining the DP PHY when the BIOS GOP has already trained a high-bandwidth link
// (e.g. 4-lane HBR2 = 17.28 Gbps on DIG1 -> DELL S2721DGF, supporting 2560x1440@120Hz and @144Hz inside DPDTO0 600 MHz).
//
// Subcommands (run as root with phxdebug=1):
//   phxdphz status                   Read-only dump of OTG0, DPDTO0, DIG1 DP link, DISPCLK, and live measured Hz
//   phxdphz edid [out.bin]           Scan DP_AUX0..4, read DPCD + EDID over I2C-over-AUX, list all modes
//   phxdphz test <60|120|144|...>    Switch mode with a 10-second SOFT auto-revert watchdog (no reboot needed!)
//   phxdphz confirm                  Cancel the 10-second auto-revert watchdog after verifying the display looks good
//   phxdphz restore                  Immediately restore saved 60 Hz registers from /private/var/run/phxdphz.saved
//   phxdphz apply <60|120|144|...>   Apply mode without watchdog (for phxboot.sh boot-time high-Hz before WindowServer)
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cmath>
#include <cerrno>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <sys/sysctl.h>
#include <IOKit/IOKitLib.h>

#include "phx_dcn_timing.h"
#include "phx_dcn314_clk.h"

#define UC_TYPE 0x4E34384Eu
enum { SEL_HELLO = 0, SEL_READREGS = 2, SEL_DBG_WRITE_REG = 108 };

// DCN 3.1.4 register offsets (absolute dword offsets in BAR5 MMIO)
enum {
    REG_DENTIST_DISPCLK_CNTL = 0x00124,
    REG_OTG0_PIXRATE_CNTL    = 0x00140,
    REG_DPDTO0_PHASE         = 0x00141,
    REG_DPDTO0_MODULO        = 0x00142,
    REG_DPPCLK0_DTO_PARAM    = 0x00159,
    REG_DPPCLK_DTO_CTRL      = 0x00176,

    REG_VTG0_CONTROL         = 0x039ed,
    REG_OTG0_H_TOTAL         = 0x04fea,
    REG_OTG0_H_BLANK         = 0x04feb,
    REG_OTG0_H_SYNC_A        = 0x04fec,
    REG_OTG0_H_SYNC_A_CNTL   = 0x04fed,
    REG_OTG0_V_TOTAL         = 0x04fef,
    REG_OTG0_V_TOTAL_MIN     = 0x04ff0,
    REG_OTG0_V_TOTAL_MAX     = 0x04ff1,
    REG_OTG0_V_TOTAL_CNTL    = 0x04ff3,
    REG_OTG0_V_BLANK         = 0x04ff6,
    REG_OTG0_V_SYNC_A        = 0x04ff7,
    REG_OTG0_V_SYNC_A_CNTL   = 0x04ff8,
    REG_OTG0_CONTROL         = 0x05001,
    REG_OTG0_FRAME_COUNT     = 0x0500c,
    REG_OTG0_CLOCK_CONTROL   = 0x05045,
    REG_OTG0_UPDATE_LOCK     = 0x0504a,

    // DIG0 base registers (DIG n = base + n * 0x100)
    DIG0_FIFO_CTRL0          = 0x05551,
    DIG0_BE_CNTL             = 0x05571,
    DIG0_BE_EN_CNTL          = 0x05572,
    DP0_LINK_CNTL            = 0x055c8,
    DP0_PIXEL_FORMAT         = 0x055c9,
    DP0_CONFIG               = 0x055cb,
    DP0_VID_STREAM_CNTL      = 0x055cc,
    DP0_STEER_FIFO           = 0x055cd,
    DP0_VID_TIMING           = 0x055d0,
    DP0_VID_N                = 0x055d1,
    DP0_VID_M                = 0x055d2,
    DP0_MSA_TIMING_PARAM1    = 0x0560c,
    DP0_MSA_TIMING_PARAM2    = 0x0560d,
    DP0_MSA_TIMING_PARAM3    = 0x0560e,
    DP0_MSA_TIMING_PARAM4    = 0x0560f,

    // DP AUX engines (DCN 3.1.4: DMU seg2 0x34c0 + 0x1f50 + idx * 0x1c)
    AUX0_BASE                = 0x34c0 + 0x1f50,
    AUX_STRIDE               = 0x1c,
    AUX_CONTROL              = 0,
    AUX_SW_CONTROL           = 1,
    AUX_ARB_CONTROL          = 2,
    AUX_INT_CONTROL          = 3,
    AUX_SW_STATUS            = 4,
    AUX_SW_DATA              = 6,
};

static io_connect_t gConn = IO_OBJECT_NULL;
static const char *kSavedPath   = "/private/var/run/phxdphz.saved";
static const char *kConfirmPath = "/private/var/run/phxdphz.confirm";
static const char *kEdidCache   = "/Users/Shared/gpu/dp-edid.bin";

static int open_kext(void) {
    io_service_t s = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("PhxBringup"));
    if (!s) { fprintf(stderr, "ERROR: PhxBringup service not found\n"); return -1; }
    kern_return_t kr = IOServiceOpen(s, mach_task_self(), UC_TYPE, &gConn);
    IOObjectRelease(s);
    if (kr) { fprintf(stderr, "ERROR: IOServiceOpen failed (0x%08x)\n", kr); return -1; }
    uint64_t in[2] = {1, 0}, out[4] = {}; uint32_t n = 4;
    kr = IOConnectCallScalarMethod(gConn, SEL_HELLO, in, 2, out, &n);
    if (kr) { fprintf(stderr, "ERROR: Hello failed (0x%08x)\n", kr); return -1; }
    return 0;
}

static uint32_t rd(uint32_t reg) {
    uint64_t in[3] = {reg, 1, 0xFFFFFFFFull};
    uint32_t v = 0; size_t sz = 4;
    kern_return_t kr = IOConnectCallMethod(gConn, SEL_READREGS, in, 3, NULL, 0, NULL, NULL, &v, &sz);
    if (kr) { fprintf(stderr, "ERROR: read reg 0x%x failed (0x%08x, run as root?)\n", reg, kr); exit(1); }
    return v;
}

static uint32_t wr(uint32_t reg, uint32_t val) {
    uint64_t in[2] = {reg, val}, out[1] = {0}; uint32_t n = 1;
    kern_return_t kr = IOConnectCallScalarMethod(gConn, SEL_DBG_WRITE_REG, in, 2, out, &n);
    if (kr) { fprintf(stderr, "ERROR: write reg 0x%x failed (0x%08x, root + phxdebug=1?)\n", reg, kr); exit(1); }
    return (uint32_t)out[0];
}

static uint32_t cb_rd(void *, uint32_t r) { return rd(r); }
static void cb_wr(void *, uint32_t r, uint32_t v) { (void)wr(r, v); }
static void cb_delay(void *, unsigned us) { usleep(us); }

static uint64_t mono_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

// Find which DIG (0..4) currently drives an active DisplayPort video stream.
static int find_active_dp_dig(void) {
    for (int d = 0; d < 5; d++) {
        uint32_t off = (uint32_t)d * 0x100u;
        uint32_t be_en = rd(DIG0_BE_EN_CNTL + off);
        uint32_t vid = rd(DP0_VID_STREAM_CNTL + off);
        if ((be_en & 1u) && (vid & 1u)) return d;
    }
    return -1;
}

static double measure_otg0_hz(unsigned ms) {
    uint32_t c0 = rd(REG_OTG0_FRAME_COUNT) & 0xffffffu;
    uint64_t t0 = mono_ns();
    usleep(ms * 1000u);
    uint32_t c1 = rd(REG_OTG0_FRAME_COUNT) & 0xffffffu;
    uint64_t t1 = mono_ns();
    uint32_t df = (c1 - c0) & 0xffffffu;
    double dt = (double)(t1 - t0) / 1e9;
    return dt > 0 ? (double)df / dt : 0.0;
}

// ---- DP AUX engine (native DPCD + I2C-over-AUX EDID) ----
static uint32_t gAuxBase = AUX0_BASE;
static uint32_t aux_r(int r) { return rd(gAuxBase + (uint32_t)r); }
static uint32_t aux_w(int r, uint32_t v) { return wr(gAuxBase + (uint32_t)r, v); }
static void aux_put(unsigned i, uint8_t b) { aux_w(AUX_SW_DATA, 0x80000000u | (i << 16) | ((uint32_t)b << 8)); }
static uint8_t aux_pick(unsigned i) { return (uint8_t)(aux_w(AUX_SW_DATA, 0x80000000u | (i << 16) | 1u) >> 8); }
static uint8_t aux_next(void) { return (uint8_t)(aux_r(AUX_SW_DATA) >> 8); }

// Generic AUX transaction: cmd4 = 9 (native rd), 8 (native wr), 4 (i2c wr+MOT), 5 (i2c rd+MOT), 1 (i2c rd stop)
// Returns reply byte (0 = ACK) or <0 on transport error.
static int aux_xfer(unsigned cmd4, uint32_t addr, const uint8_t *wdata, int wlen,
                    int rlen, uint8_t *rdata, int *got_out, bool addr_only) {
    if (((aux_r(AUX_ARB_CONTROL) >> 2) & 3u) == 2u) return -1;
    if (!(aux_r(AUX_CONTROL) & 1u)) {
        aux_w(AUX_CONTROL, aux_r(AUX_CONTROL) | 1u);
        usleep(500);
    }
    aux_w(AUX_ARB_CONTROL, aux_r(AUX_ARB_CONTROL) | (1u << 16));
    if (((aux_r(AUX_ARB_CONTROL) >> 2) & 3u) != 1u) return -1;
    aux_w(AUX_INT_CONTROL, aux_r(AUX_INT_CONTROL) | 2u);
    for (int i = 0; i < 100 && (aux_r(AUX_SW_STATUS) & 1u); i++) usleep(100);

    uint8_t req[20];
    unsigned n = 0;
    req[n++] = (uint8_t)((cmd4 << 4) | ((addr >> 16) & 0xfu));
    req[n++] = (uint8_t)((addr >> 8) & 0xffu);
    req[n++] = (uint8_t)(addr & 0xffu);
    if (!addr_only) {
        int len = (wlen > 0) ? wlen : rlen;
        req[n++] = (uint8_t)(len - 1);
        if (wlen > 0 && wdata) {
            memcpy(req + n, wdata, (size_t)wlen);
            n += (unsigned)wlen;
        }
    }
    aux_w(AUX_SW_CONTROL, (aux_r(AUX_SW_CONTROL) & ~((0x1fu << 16) | (0xfu << 4))) | (n << 16));
    for (unsigned i = 0; i < n; i++) aux_put(i, req[i]);
    aux_w(AUX_SW_CONTROL, aux_r(AUX_SW_CONTROL) | 1u);

    uint32_t st = 0;
    for (int i = 0; i < 500 && !((st = aux_r(AUX_SW_STATUS)) & 1u); i++) usleep(100);
    int rep = -1;
    if ((st & 1u) && !(st & 0x80u) && !(st & 0x7f7f00u)) {
        unsigned got = (st >> 24) & 0x1fu;
        if (got >= 1) {
            rep = aux_pick(0);
            int dlen = (int)got - 1;
            if (got_out) *got_out = dlen;
            if (rdata && rlen > 0) {
                int take = dlen < rlen ? dlen : rlen;
                for (int i = 0; i < take; i++) rdata[i] = aux_next();
            }
        }
    }
    aux_w(AUX_INT_CONTROL, aux_r(AUX_INT_CONTROL) | 2u);
    aux_w(AUX_ARB_CONTROL, aux_r(AUX_ARB_CONTROL) | (1u << 17));
    return rep;
}

static bool dpcd_read(uint32_t addr, uint8_t *buf, int len) {
    for (int done = 0; done < len;) {
        int chunk = (len - done > 16) ? 16 : (len - done);
        int got = 0, rep = -1;
        for (int t = 0; t < 8; t++) {
            rep = aux_xfer(9, addr + (uint32_t)done, NULL, 0, chunk, buf + done, &got, false);
            if (rep < 0 || ((rep >> 4) & 3) != 2) break;
            usleep(1000);
        }
        if (rep < 0 || ((rep >> 4) & 3) != 0 || got <= 0) return false;
        done += got;
    }
    return true;
}

static int i2c_aux(unsigned cmd4, const uint8_t *w, int wlen, int rlen, uint8_t *r, int *got, bool addr_only) {
    int rep = -1;
    for (int t = 0; t < 30; t++) {
        rep = aux_xfer(cmd4, 0x50, w, wlen, rlen, r, got, addr_only);
        if (rep < 0 || !(((rep >> 4) & 0xa))) break;
        usleep(800);
    }
    return rep;
}

static int find_dp_aux_engine(uint8_t dpcd0[16], uint8_t dpcd100[4]) {
    // Prefer AUX1 first if DIG1 is active, then try all 0..4
    const int order[5] = {1, 0, 2, 3, 4};
    for (int idx = 0; idx < 5; idx++) {
        int a = order[idx];
        gAuxBase = AUX0_BASE + (uint32_t)a * AUX_STRIDE;
        uint32_t ctl = aux_r(AUX_CONTROL);
        if (ctl == 0xffffffffu) continue;
        if (dpcd_read(0x00000, dpcd0, 16) && dpcd0[0] >= 0x10 && dpcd0[0] <= 0x21) {
            memset(dpcd100, 0, 4);
            dpcd_read(0x00100, dpcd100, 4);
            return a;
        }
    }
    return -1;
}

static int read_edid_over_aux(uint8_t *edid, int max_blocks) {
    int blocks = 1;
    for (int b = 0; b < blocks && b < max_blocks; b++) {
        uint8_t off = (uint8_t)(b * 128);
        if (i2c_aux(4, &off, 1, 0, NULL, NULL, false) != 0) return 0;
        for (int done = 0; done < 128;) {
            int got = 0;
            if (i2c_aux(5, NULL, 0, 16, edid + b * 128 + done, &got, false) != 0 || got <= 0) return 0;
            done += got;
        }
        (void)i2c_aux(1, NULL, 0, 0, NULL, NULL, true);
        if (b == 0) blocks = 1 + edid[126];
    }
    if (edid[0] != 0x00 || edid[1] != 0xff || edid[7] != 0x00) return 0;
    return blocks;
}

// Parse additional DisplayID 1.3/2.0 Type I detailed timings (where high-Hz modes like 144Hz/165Hz often live on 2K monitors)
static int parse_displayid_timings(const uint8_t *edid, int total_bytes, phxtiming::Mode *out, int max_out) {
    int n = 0;
    for (int b = 1; b * 128 + 128 <= total_bytes && n < max_out; b++) {
        const uint8_t *x = edid + b * 128;
        if (x[0] != 0x70) continue; // DisplayID extension tag
        int pos = 5;
        int end = 5 + x[2];
        if (end > 127) end = 127;
        while (pos + 3 <= end && n < max_out) {
            uint8_t tag = x[pos];
            uint8_t len = x[pos + 2];
            if (pos + 3 + len > end) break;
            if (tag == 0x03 && len >= 20) { // Type I Detailed Timing (20 bytes each)
                for (int off = pos + 3; off + 20 <= pos + 3 + len && n < max_out; off += 20) {
                    const uint8_t *t = x + off;
                    uint32_t pclk10k = (uint32_t)t[0] | ((uint32_t)t[1] << 8) | ((uint32_t)t[2] << 16);
                    uint32_t pclk_khz = (pclk10k + 1) * 10;
                    uint32_t ha  = ((uint32_t)t[4]  | ((uint32_t)t[5]  << 8)) + 1;
                    uint32_t hbl = ((uint32_t)t[6]  | ((uint32_t)t[7]  << 8)) + 1;
                    uint32_t hfp = ((uint32_t)t[8]  | (((uint32_t)t[9] & 0x7f) << 8)) + 1;
                    bool hpos    = (t[9] & 0x80) != 0;
                    uint32_t hsw = ((uint32_t)t[10] | ((uint32_t)t[11] << 8)) + 1;
                    uint32_t va  = ((uint32_t)t[12] | ((uint32_t)t[13] << 8)) + 1;
                    uint32_t vbl = ((uint32_t)t[14] | ((uint32_t)t[15] << 8)) + 1;
                    uint32_t vfp = ((uint32_t)t[16] | (((uint32_t)t[17] & 0x7f) << 8)) + 1;
                    bool vpos    = (t[17] & 0x80) != 0;
                    uint32_t vsw = ((uint32_t)t[18] | ((uint32_t)t[19] << 8)) + 1;
                    if (ha && va && pclk_khz > 20000) {
                        out[n++] = {pclk_khz, ha, hfp, hsw, ha + hbl, va, vfp, vsw, va + vbl, hpos, vpos};
                    }
                }
            }
            pos += 3 + len;
        }
    }
    return n;
}

static int load_edid_modes(const char *path, phxtiming::Mode *out, int max_out) {
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    uint8_t buf[1024];
    size_t sz = fread(buf, 1, sizeof(buf), f);
    fclose(f);
    if (sz < 128) return 0;
    int n = phxtiming::modesFromEdid(buf, (uint32_t)sz, out, max_out);
    if (n < max_out) n += parse_displayid_timings(buf, (int)sz, out + n, max_out - n);
    return n;
}

// Built-in standard timings for 2560x1440 (DELL S2721DGF verified CVT-RB / CVT-RB2)
static bool resolve_mode(const char *spec, phxtiming::Mode *m, const char **src_out) {
    // Explicit aligned / diagnostic high-Hz profiles for 2560x1440 (DELL S2721DGF):
    //   144t  : native 165Hz panel blanking geometry (2640x1480, 16px aligned) @ 144.00 Hz (pclk=562.64 MHz)
    //   144rb : CVT-RB2 16px aligned (2640x1515) @ 144.00 Hz (pclk=576.00 MHz)
    //   135   : native 165Hz geometry (2640x1480) @ 135.00 Hz (pclk=527.47 MHz < 540 MHz HBR2 symclk!)
    if (strcmp(spec, "144t") == 0) {
        if (src_out) *src_out = "Aligned-144t(2640x1480)";
        *m = {562640, 2560, 8, 32, 2640, 1440, 6, 8, 1480, true, false};
        return true;
    }
    if (strcmp(spec, "144rb") == 0) {
        if (src_out) *src_out = "CVT-RB2(2640x1515)";
        *m = {576000, 2560, 8, 32, 2640, 1440, 6, 8, 1515, true, false};
        return true;
    }
    if (strcmp(spec, "135") == 0) {
        if (src_out) *src_out = "Aligned-135(pclk<540MHz)";
        *m = {527470, 2560, 8, 32, 2640, 1440, 6, 8, 1480, true, false};
        return true;
    }

    unsigned want_w = 2560, want_h = 1440, want_hz = 0;
    if (strchr(spec, 'x') || strchr(spec, 'X')) {
        if (sscanf(spec, "%ux%u@%u", &want_w, &want_h, &want_hz) != 3) return false;
    } else {
        want_hz = (unsigned)strtoul(spec, NULL, 10);
        if (!want_hz) return false;
    }

    // 1. Prefer exact timing from monitor's cached EDID if available
    phxtiming::Mode em[32];
    int n = load_edid_modes(kEdidCache, em, 32);
    for (int i = 0; i < n; i++) {
        unsigned hz = (em[i].refreshMilliHz() + 500) / 1000;
        if (em[i].hActive == want_w && em[i].vActive == want_h && hz == want_hz) {
            *m = em[i];
            if (src_out) *src_out = "EDID";
            return true;
        }
    }

    // 2. Fallback to standard VESA CVT-RB / CVT-RB2 timings for 2560x1440
    if (want_w == 2560 && want_h == 1440) {
        if (src_out) *src_out = "CVT-RB/RB2";
        if (want_hz == 60)  { *m = {241500, 2560, 48, 32, 2720, 1440, 3, 5, 1481, true, false}; return true; }
        if (want_hz == 75)  { *m = {305500, 2560, 48, 32, 2720, 1440, 3, 5, 1497, true, false}; return true; }
        if (want_hz == 100) { *m = {411250, 2560, 48, 32, 2720, 1440, 3, 5, 1512, true, false}; return true; }
        if (want_hz == 120) { *m = {497750, 2560, 48, 32, 2720, 1440, 3, 5, 1525, true, false}; return true; }
        if (want_hz == 144) { *m = {586000, 2560,  8, 32, 2640, 1440, 3, 8, 1542, true, false}; return true; }
    }
    return false;
}

static uint32_t infer_link_rate_code(int dig) {
    // Try DPCD 0x100 first? No, without touching AUX we can infer directly from current DPDTO0_PHASE & DP_VID_M/N!
    // symclk_khz = pclk_khz * N / M. Standard DP symbol clocks:
    //   0x06 (RBR)  = 162000 kHz, 0x0a (HBR) = 270000 kHz, 0x14 (HBR2) = 540000 kHz, 0x1e (HBR3) = 810000 kHz
    uint32_t off = (uint32_t)dig * 0x100u;
    uint32_t phase = rd(REG_DPDTO0_PHASE);
    uint32_t vid_n = rd(DP0_VID_N + off) & 0xffffffu;
    uint32_t vid_m = rd(DP0_VID_M + off) & 0xffffffu;
    if (!phase || !vid_n || !vid_m) return 0x14;
    double sym_khz = ((double)phase / 1000.0) * (double)vid_n / (double)vid_m;
    const uint32_t codes[4] = {0x06, 0x0a, 0x14, 0x1e};
    uint32_t best = 0x14; double best_err = 1e9;
    for (uint32_t c : codes) {
        double err = fabs(sym_khz - (double)c * 27000.0);
        if (err < best_err) { best_err = err; best = c; }
    }
    return best;
}

static void sync_phxfb_refresh(uint32_t mhz) {
    int val = (int)mhz;
    if (sysctlbyname("debug.phxfb_refresh_mhz", NULL, NULL, &val, sizeof(val)) == 0) {
        printf("  PhxAMDFB VBL synced -> %.3f Hz\n", mhz / 1000.0);
    } else {
        printf("  NOTE: debug.phxfb_refresh_mhz sysctl not present yet (install updated PhxAccel.kext to sync macOS VBL)\n");
    }
}

struct SavedState {
    int dig;
    uint32_t link_rate_code;
    uint32_t dentist, dpp_dto_param, dpp_dto_ctrl;
    uint32_t dpdto_phase, dpdto_modulo;
    uint32_t vtg_ctrl;
    uint32_t h_total, h_blank, h_sync, h_pol;
    uint32_t v_total, v_tmin, v_tmax, v_tctl, v_blank, v_sync, v_pol;
    uint32_t dp_vid_n, dp_vid_m, dp_vid_timing, dp_stream_cntl;
    uint32_t msa1, msa2, msa3, msa4;
    uint32_t phxfb_mhz;
};

static void capture_state(int dig, SavedState *s) {
    uint32_t off = (uint32_t)dig * 0x100u;
    s->dig = dig;
    s->link_rate_code = infer_link_rate_code(dig);
    s->dentist = rd(REG_DENTIST_DISPCLK_CNTL);
    s->dpp_dto_param = rd(REG_DPPCLK0_DTO_PARAM);
    s->dpp_dto_ctrl  = rd(REG_DPPCLK_DTO_CTRL);
    s->dpdto_phase   = rd(REG_DPDTO0_PHASE);
    s->dpdto_modulo  = rd(REG_DPDTO0_MODULO);
    s->vtg_ctrl      = rd(REG_VTG0_CONTROL);
    s->h_total       = rd(REG_OTG0_H_TOTAL);
    s->h_blank       = rd(REG_OTG0_H_BLANK);
    s->h_sync        = rd(REG_OTG0_H_SYNC_A);
    s->h_pol         = rd(REG_OTG0_H_SYNC_A_CNTL);
    s->v_total       = rd(REG_OTG0_V_TOTAL);
    s->v_tmin        = rd(REG_OTG0_V_TOTAL_MIN);
    s->v_tmax        = rd(REG_OTG0_V_TOTAL_MAX);
    s->v_tctl        = rd(REG_OTG0_V_TOTAL_CNTL);
    s->v_blank       = rd(REG_OTG0_V_BLANK);
    s->v_sync        = rd(REG_OTG0_V_SYNC_A);
    s->v_pol         = rd(REG_OTG0_V_SYNC_A_CNTL);
    s->dp_vid_n      = rd(DP0_VID_N + off);
    s->dp_vid_m      = rd(DP0_VID_M + off);
    s->dp_vid_timing = rd(DP0_VID_TIMING + off);
    s->dp_stream_cntl = rd(DP0_VID_STREAM_CNTL + off);
    s->msa1          = rd(DP0_MSA_TIMING_PARAM1 + off);
    s->msa2          = rd(DP0_MSA_TIMING_PARAM2 + off);
    s->msa3          = rd(DP0_MSA_TIMING_PARAM3 + off);
    s->msa4          = rd(DP0_MSA_TIMING_PARAM4 + off);
    int mhz = 60000; size_t sz = sizeof(mhz);
    if (sysctlbyname("debug.phxfb_refresh_mhz", &mhz, &sz, NULL, 0) != 0 || mhz < 24000) mhz = 60000;
    s->phxfb_mhz = (uint32_t)mhz;
}

static bool save_state_file(const SavedState &s) {
    FILE *f = fopen(kSavedPath, "wb");
    if (!f) return false;
    bool ok = fwrite(&s, sizeof(s), 1, f) == 1;
    fclose(f);
    return ok;
}

static bool load_state_file(SavedState *s) {
    FILE *f = fopen(kSavedPath, "rb");
    if (!f) return false;
    bool ok = fread(s, sizeof(*s), 1, f) == 1;
    fclose(f);
    return ok;
}

static void otg0_stop(void) {
    wr(REG_OTG0_CONTROL, rd(REG_OTG0_CONTROL) & ~1u);
    wr(REG_VTG0_CONTROL, rd(REG_VTG0_CONTROL) & ~0x80000000u);
    for (int i = 0; i < 100000; i++) {
        if (((rd(REG_OTG0_CLOCK_CONTROL) >> 16) & 1u) == 0) break;
        usleep(1);
    }
}

static void otg0_start(void) {
    wr(REG_VTG0_CONTROL, rd(REG_VTG0_CONTROL) | 0x80000000u);
    wr(REG_OTG0_CONTROL, (rd(REG_OTG0_CONTROL) & ~(3u << 8)) | (2u << 8) | 1u);
}

static void dp_stream_blank(int dig) {
    uint32_t off = (uint32_t)dig * 0x100u;
    uint32_t sc = rd(DP0_VID_STREAM_CNTL + off);
    if (sc & 1u) {
        // Defer disable to start of next VBLANK (DP_VID_STREAM_DIS_DEFER = 2) per Linux enc1_stream_encoder_dp_blank
        sc = (sc & ~(3u << 1)) | (2u << 1);
        wr(DP0_VID_STREAM_CNTL + off, sc);
        wr(DP0_VID_STREAM_CNTL + off, sc & ~1u);
        for (int i = 0; i < 5000; i++) {
            if (((rd(DP0_VID_STREAM_CNTL + off) >> 16) & 1u) == 0) break; // DP_VID_STREAM_STATUS == 0
            usleep(10);
        }
    }
    wr(DP0_STEER_FIFO + off, 0x3f000001u); // DP_STEER_FIFO_RESET = 1
    wr(DIG0_FIFO_CTRL0 + off, rd(DIG0_FIFO_CTRL0 + off) & ~1u); // disable DIG resync FIFO while blanked
}

static void dp_stream_unblank(int dig) {
    uint32_t off = (uint32_t)dig * 0x100u;
    // Per Linux enc314_stream_encoder_dp_unblank:
    // 1. Pulse DP_STEER_FIFO_RESET while stream is still disabled, then wait 100us to prime video lines
    wr(DP0_STEER_FIFO + off, 0x3f000001u);
    usleep(10);
    wr(DP0_STEER_FIFO + off, 0x3f000000u);
    usleep(100);
    // 2. Enable DP video stream
    wr(DP0_VID_STREAM_CNTL + off, rd(DP0_VID_STREAM_CNTL + off) | 1u);
    // 3. Explicitly enable & reset DIG resync FIFO AFTER DP_VID_STREAM_ENABLE (DCN 3.1.4 HW requirement)
    wr(DIG0_FIFO_CTRL0 + off, 0x1du);
    wr(DIG0_FIFO_CTRL0 + off, 0x1fu);
    wr(DIG0_FIFO_CTRL0 + off, 0x10001du);
    wr(DIG0_FIFO_CTRL0 + off, 0x1du);
    // 4. DCCG DIO FIFO resync: write DENTIST_DISPCLK_WDIVIDER = RDIVIDER
    uint32_t d = rd(REG_DENTIST_DISPCLK_CNTL);
    uint32_t rdiv = (d >> 8) & 0x7fu;
    wr(REG_DENTIST_DISPCLK_CNTL, (d & ~0x7fu) | rdiv);
}

static int restore_saved_state(const SavedState &s) {
    uint32_t off = (uint32_t)s.dig * 0x100u;
    dp_stream_blank(s.dig);
    otg0_stop();

    wr(REG_DPDTO0_PHASE, s.dpdto_phase);
    wr(REG_DPDTO0_MODULO, s.dpdto_modulo);
    wr(REG_OTG0_H_TOTAL, s.h_total);
    wr(REG_OTG0_H_BLANK, s.h_blank);
    wr(REG_OTG0_H_SYNC_A, s.h_sync);
    wr(REG_OTG0_H_SYNC_A_CNTL, s.h_pol);
    wr(REG_OTG0_V_TOTAL, s.v_total);
    wr(REG_OTG0_V_TOTAL_MIN, s.v_tmin);
    wr(REG_OTG0_V_TOTAL_MAX, s.v_tmax);
    wr(REG_OTG0_V_TOTAL_CNTL, s.v_tctl);
    wr(REG_OTG0_V_BLANK, s.v_blank);
    wr(REG_OTG0_V_SYNC_A, s.v_sync);
    wr(REG_OTG0_V_SYNC_A_CNTL, s.v_pol);
    wr(REG_VTG0_CONTROL, s.vtg_ctrl & ~0x80000000u);

    wr(DP0_MSA_TIMING_PARAM1 + off, s.msa1);
    wr(DP0_MSA_TIMING_PARAM2 + off, s.msa2);
    wr(DP0_MSA_TIMING_PARAM3 + off, s.msa3);
    wr(DP0_MSA_TIMING_PARAM4 + off, s.msa4);
    wr(DP0_VID_TIMING + off, 0);
    wr(DP0_VID_N + off, s.dp_vid_n);
    wr(DP0_VID_M + off, s.dp_vid_m);
    wr(DP0_VID_TIMING + off, s.dp_vid_timing);

    otg0_start();
    usleep(5000);
    dp_stream_unblank(s.dig);

    // Lower clocks back safely after stream is running
    wr(REG_DPPCLK0_DTO_PARAM, s.dpp_dto_param);
    wr(REG_DPPCLK_DTO_CTRL, s.dpp_dto_ctrl);

    sync_phxfb_refresh(s.phxfb_mhz);
    double hz = measure_otg0_hz(250);
    printf("Restored original state -> OTG0 live %.2f Hz\n", hz);
    return 0;
}

static int apply_dp_mode(const phxtiming::Mode &m, const char *src, bool with_watchdog) {
    int dig = find_active_dp_dig();
    if (dig < 0) {
        fprintf(stderr, "ERROR: no active DisplayPort DIG found\n");
        return 1;
    }
    uint32_t off = (uint32_t)dig * 0x100u;
    uint32_t lanes = (rd(DP0_CONFIG + off) & 0x7u) + 1u;
    uint32_t rate_code = infer_link_rate_code(dig);
    uint32_t max_pclk_link = (uint32_t)((double)lanes * rate_code * 9000.0 * 0.97); // 8bpc RGB max kHz
    uint32_t dpdto_mod = rd(REG_DPDTO0_MODULO);
    uint32_t max_pclk_dto = dpdto_mod / 1000u;

    printf("Target: %ux%u@%.2fHz (pclk=%u kHz, totals=%ux%u, source=%s)\n",
           m.hActive, m.vActive, m.refreshMilliHz() / 1000.0, m.pixelKhz, m.hTotal, m.vTotal, src);
    printf("Active DP: DIG%d, %u lanes, rate=0x%02x (%.2f Gbps/lane), max_pclk_link=%u kHz, DPDTO0_MODULO=%u kHz\n",
           dig, lanes, rate_code, rate_code * 0.27, max_pclk_link, max_pclk_dto);

    if (m.pixelKhz > max_pclk_link) {
        fprintf(stderr, "REFUSED: pixel clock %u kHz exceeds trained link capacity %u kHz\n", m.pixelKhz, max_pclk_link);
        return 2;
    }
    if (dpdto_mod && m.pixelKhz > max_pclk_dto) {
        fprintf(stderr, "REFUSED: pixel clock %u kHz exceeds DPDTO0_MODULO %u kHz (max safe ~144Hz on 600 MHz ref)\n",
                m.pixelKhz, max_pclk_dto);
        return 2;
    }

    SavedState saved{};
    capture_state(dig, &saved);
    if (!save_state_file(saved)) {
        fprintf(stderr, "ERROR: cannot write %s\n", kSavedPath);
        return 1;
    }

    // Step 1: Raise DISPCLK & DPPCLK via SMU before raising pixel clock (extra headroom for >540 MHz)
    phxdcn314::Io io{cb_rd, cb_wr, cb_delay, nullptr};
    unsigned reqClkKhz = m.pixelKhz + 40000u;
    if (reqClkKhz < 600000u) reqClkKhz = 600000u;
    auto clk = phxdcn314::raise(io, reqClkKhz, reqClkKhz, m.pixelKhz);
    printf("SMU clocks: dispResp=0x%x (%u MHz) dppResp=0x%x (%u MHz)\n",
           clk.dispResp, clk.dispMhz, clk.dppResp, clk.dppMhz);

    // Step 2: Blank/stop DP video stream (wait for DP_VID_STREAM_STATUS == 0) & OTG0 (PHY stays trained!)
    dp_stream_blank(dig);
    otg0_stop();

    // Step 3: Program DPDTO0 pixel clock & OTG0 timing
    const phxtiming::OtgRegs otg = phxtiming::otgRegs(m);
    wr(REG_DPDTO0_PHASE, m.pixelKhz * 1000u);
    wr(REG_OTG0_H_TOTAL, otg.hTotal);
    wr(REG_OTG0_H_BLANK, otg.hBlankStartEnd);
    wr(REG_OTG0_H_SYNC_A, otg.hSyncA);
    wr(REG_OTG0_H_SYNC_A_CNTL, (rd(REG_OTG0_H_SYNC_A_CNTL) & ~1u) | otg.hSyncPol);
    wr(REG_OTG0_V_TOTAL, otg.vTotal);
    wr(REG_OTG0_V_TOTAL_MIN, otg.vTotal);
    wr(REG_OTG0_V_TOTAL_MAX, otg.vTotal);
    wr(REG_OTG0_V_TOTAL_CNTL, 0);
    wr(REG_OTG0_V_BLANK, otg.vBlankStartEnd);
    wr(REG_OTG0_V_SYNC_A, otg.vSyncA);
    wr(REG_OTG0_V_SYNC_A_CNTL, (rd(REG_OTG0_V_SYNC_A_CNTL) & ~1u) | otg.vSyncPol);

    // Update VTG0_VCOUNT_INIT = vTotal - vfp (keep existing FP2/enable cleared until otg0_start)
    uint32_t vfp = m.vFrontPorch < 1 ? 1 : m.vFrontPorch;
    uint32_t vinit = m.vTotal - vfp;
    uint32_t vtg = (saved.vtg_ctrl & ~0xffff0000u) | ((vinit & 0x7fffu) << 16);
    wr(REG_VTG0_CONTROL, vtg);

    // Step 4: Program DIG1 DP MSA timing & M/N
    uint32_t hbe = (otg.hBlankStartEnd >> 16) & 0x7fffu;
    uint32_t vbe = (otg.vBlankStartEnd >> 16) & 0x7fffu;
    uint32_t msa1 = (m.hTotal << 16) | m.vTotal;
    uint32_t msa2 = (hbe << 16) | vbe;
    uint32_t msa3 = ((m.hSyncPositive ? 0u : 1u) << 31) | ((m.hSync & 0x7fffu) << 16) |
                    ((m.vSyncPositive ? 0u : 1u) << 15) | (m.vSync & 0x7fffu);
    uint32_t msa4 = (m.hActive << 16) | m.vActive;
    uint32_t vid_n = 0x8000u;
    uint32_t vid_m = (uint32_t)llround(32768.0 * (double)m.pixelKhz / ((double)rate_code * 27000.0));

    wr(DP0_MSA_TIMING_PARAM1 + off, msa1);
    wr(DP0_MSA_TIMING_PARAM2 + off, msa2);
    wr(DP0_MSA_TIMING_PARAM3 + off, msa3);
    wr(DP0_MSA_TIMING_PARAM4 + off, msa4);
    wr(DP0_VID_TIMING + off, 0);
    wr(DP0_VID_N + off, vid_n);
    wr(DP0_VID_M + off, vid_m);
    wr(DP0_VID_TIMING + off, 0x100u);

    // Step 5: Restart OTG0 & DP video stream using strict DCN 3.1.4 unblank order
    otg0_start();
    usleep(5000);
    dp_stream_unblank(dig);

    // Step 6: Verify OTG0 frame counter is ticking at target Hz & update PhxAMDFB VBL
    double live_hz = measure_otg0_hz(300);
    printf("Switched! OTG0 live measured = %.2f Hz (DP_VID_M=0x%x, MSA1=0x%08x)\n", live_hz, vid_m, msa1);

    if (live_hz < 20.0) {
        fprintf(stderr, "ERROR: OTG0 stopped ticking (%.2f Hz), reverting immediately!\n", live_hz);
        restore_saved_state(saved);
        return 3;
    }

    uint32_t snap_mhz = (uint32_t)llround(live_hz * 1000.0);
    static const uint32_t kStd[] = {48000, 50000, 60000, 75000, 90000, 100000, 120000, 135000, 144000, 165000, 240000};
    for (uint32_t k : kStd) {
        if (snap_mhz > k * 49 / 50 && snap_mhz < k * 51 / 50) { snap_mhz = k; break; }
    }
    sync_phxfb_refresh(snap_mhz);

    if (with_watchdog) {
        unlink(kConfirmPath);
        pid_t pid = fork();
        if (pid == 0) {
            setsid();
            sleep(10);
            if (access(kConfirmPath, F_OK) != 0) {
                // Re-open connection in child? Easier: exec ourselves with `restore`!
                execl("/Users/Shared/gpu/phxctl/phxdphz", "phxdphz", "restore", (char *)NULL);
            }
            _exit(0);
        }
        printf("WATCHDOG ARMED (10s): if screen is black or garbled, wait 10s for automatic restore to previous mode (%.2f Hz).\n",
               saved.phxfb_mhz / 1000.0);
        printf("If the picture looks crisp and smooth, run within 10s:  sudo /Users/Shared/gpu/phxctl/phxdphz confirm\n");
    }
    return 0;
}

static int cmd_status(void) {
    int dig = find_active_dp_dig();
    uint32_t ht = (rd(REG_OTG0_H_TOTAL) & 0x7fffu) + 1u;
    uint32_t vt = (rd(REG_OTG0_V_TOTAL) & 0x7fffu) + 1u;
    uint32_t phase = rd(REG_DPDTO0_PHASE);
    uint32_t mod   = rd(REG_DPDTO0_MODULO);
    uint32_t dent  = rd(REG_DENTIST_DISPCLK_CNTL);
    double live_hz = measure_otg0_hz(400);

    printf("OTG0: %ux%u totals, live measured = %.2f Hz (ctl=0x%08x)\n", ht, vt, live_hz, rd(REG_OTG0_CONTROL));
    printf("DPDTO0: phase=%u Hz (%.3f MHz) / modulo=%u Hz (%.3f MHz)\n", phase, phase / 1e6, mod, mod / 1e6);
    printf("DENTIST_DISPCLK_CNTL=0x%08x (rdiv=0x%x wdiv=0x%x), DPPCLK0_DTO=0x%08x ctrl=0x%08x\n",
           dent, (dent >> 8) & 0x7fu, dent & 0x7fu, rd(REG_DPPCLK0_DTO_PARAM), rd(REG_DPPCLK_DTO_CTRL));
    if (dig >= 0) {
        uint32_t off = (uint32_t)dig * 0x100u;
        uint32_t lanes = (rd(DP0_CONFIG + off) & 0x7u) + 1u;
        uint32_t rc = infer_link_rate_code(dig);
        printf("Active DP: DIG%d | %u lanes @ 0x%02x (%.2f Gbps/lane, payload ~%.2f Gbps)\n",
               dig, lanes, rc, rc * 0.27, lanes * rc * 0.27 * 0.8);
        printf("  DP_VID_N=0x%x DP_VID_M=0x%x DP_VID_TIMING=0x%x STREAM_CNTL=0x%x\n",
               rd(DP0_VID_N + off), rd(DP0_VID_M + off), rd(DP0_VID_TIMING + off), rd(DP0_VID_STREAM_CNTL + off));
        printf("  MSA1=0x%08x MSA2=0x%08x MSA3=0x%08x MSA4=0x%08x\n",
               rd(DP0_MSA_TIMING_PARAM1 + off), rd(DP0_MSA_TIMING_PARAM2 + off),
               rd(DP0_MSA_TIMING_PARAM3 + off), rd(DP0_MSA_TIMING_PARAM4 + off));
    } else {
        printf("Active DP: NONE detected\n");
    }
    int mhz = 0; size_t sz = sizeof(mhz);
    if (sysctlbyname("debug.phxfb_refresh_mhz", &mhz, &sz, NULL, 0) == 0)
        printf("PhxAMDFB: debug.phxfb_refresh_mhz = %d (%.3f Hz)\n", mhz, mhz / 1000.0);
    else
        printf("PhxAMDFB: debug.phxfb_refresh_mhz not installed yet\n");
    return 0;
}

static int cmd_edid(const char *out_path) {
    uint8_t dpcd0[16] = {}, dpcd100[4] = {};
    int a = find_dp_aux_engine(dpcd0, dpcd100);
    if (a < 0) {
        fprintf(stderr, "ERROR: no responding DP sink found on AUX0..4\n");
        return 1;
    }
    printf("DP AUX%d responding! DPCD rev=%u.%u max_rate=0x%02x (%.2f Gbps/lane) max_lanes=%u\n",
           a, dpcd0[0] >> 4, dpcd0[0] & 0xf, dpcd0[1], dpcd0[1] * 0.27, dpcd0[2] & 0x1f);
    printf("Current trained link (DPCD 0x100): rate=0x%02x (%.2f Gbps/lane) lanes=%u\n",
           dpcd100[0], dpcd100[0] * 0.27, dpcd100[1] & 0x1f);

    uint8_t edid[1024] = {};
    int blocks = read_edid_over_aux(edid, 8);
    if (blocks <= 0) {
        fprintf(stderr, "ERROR: failed to read EDID over AUX%d\n", a);
        return 1;
    }
    const char *save_to = out_path ? out_path : kEdidCache;
    if (FILE *f = fopen(save_to, "wb")) {
        fwrite(edid, 1, (size_t)blocks * 128, f);
        fclose(f);
        printf("EDID: %d block(s) (%d bytes) saved to %s\n", blocks, blocks * 128, save_to);
    }
    phxtiming::Mode modes[32];
    int n = phxtiming::modesFromEdid(edid, (uint32_t)(blocks * 128), modes, 32);
    int ndid = parse_displayid_timings(edid, blocks * 128, modes + n, 32 - n);
    printf("Parsed %d DTD + %d DisplayID modes:\n", n, ndid);
    for (int i = 0; i < n + ndid; i++) {
        const auto &m = modes[i];
        printf("  [%2d] %ux%u @ %6.2f Hz | pclk=%6u kHz | totals %ux%u | H(%u,%u,%c) V(%u,%u,%c)\n",
               i, m.hActive, m.vActive, m.refreshMilliHz() / 1000.0, m.pixelKhz,
               m.hTotal, m.vTotal, m.hFrontPorch, m.hSync, m.hSyncPositive ? '+' : '-',
               m.vFrontPorch, m.vSync, m.vSyncPositive ? '+' : '-');
    }
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: phxdphz status | edid [out.bin] | test <60|120|144> | confirm | restore | apply <60|120|144>\n");
        return 2;
    }
    if (!strcmp(argv[1], "confirm")) {
        int fd = open(kConfirmPath, O_CREAT | O_WRONLY, 0644);
        if (fd >= 0) close(fd);
        printf("Confirmed: 10-second auto-revert watchdog cancelled.\n");
        return 0;
    }
    if (open_kext() != 0) return 1;
    int rc = 0;
    if (!strcmp(argv[1], "status")) {
        rc = cmd_status();
    } else if (!strcmp(argv[1], "edid")) {
        rc = cmd_edid(argc >= 3 ? argv[2] : NULL);
    } else if (!strcmp(argv[1], "restore")) {
        SavedState s{};
        if (!load_state_file(&s)) {
            fprintf(stderr, "ERROR: no saved state at %s\n", kSavedPath);
            rc = 1;
        } else {
            rc = restore_saved_state(s);
        }
    } else if ((!strcmp(argv[1], "test") || !strcmp(argv[1], "apply")) && argc >= 3) {
        phxtiming::Mode m{};
        const char *src = "";
        if (!resolve_mode(argv[2], &m, &src)) {
            fprintf(stderr, "ERROR: unsupported mode '%s' (try 60, 120, 144, or run 'phxdphz edid' first)\n", argv[2]);
            rc = 2;
        } else {
            rc = apply_dp_mode(m, src, !strcmp(argv[1], "test"));
        }
    } else {
        fprintf(stderr, "unknown command '%s'\n", argv[1]);
        rc = 2;
    }
    IOServiceClose(gConn);
    return rc;
}
