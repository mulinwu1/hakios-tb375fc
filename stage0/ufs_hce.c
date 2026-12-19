/*
 * TB375FC next-step probe: observe the disabled MTK UFS host, optionally enable
 * HCE, observe UCRDY, disable HCE again. The explicit bypass variant may also
 * set and restore XOUFS bit 7. UFS_LINK_PROBE delegates bounded local UIC and
 * link transitions to ufs_link.c. HCE-only variants issue no UIC. None of these
 * variants programs DMA, transfer lists, SCSI, PHY or secure-call interfaces.
 *
 * The physical variant only proceeds for the measured CAP/VER and MT6897 IP
 * version and ready reference clock. Other platform prerequisites are never
 * repaired. QEMU has no MTK vendor registers: it substitutes its profile and
 * PCI BAR and does NOT execute the vendor bit manipulation.
 */
#include <stdint.h>
#include <stddef.h>
#include "ufs_hce_policy.h"
#ifdef STAGE0_DISPLAY_SNAPSHOT
#include "display_snapshot.h"
#endif
#ifdef UFS_LINK_PROBE
#include "ufs_link.h"
#endif
#ifdef UFS_COLD_READ
#include "ufs_ro.h"
#endif

#define NREG 19u
#define BASE_BYTES (32u + 3u * NREG * 4u)
#ifdef UFS_COLD_READ
#define WIRE_BYTES 592u
#define PROP "tb375fc,ufs-read"
#elif defined(UFS_LINK_PROBE)
#define WIRE_BYTES (BASE_BYTES+UFS_LINK_EXTRA_BYTES)
#define PROP "tb375fc,ufs-link"
#else
#define WIRE_BYTES BASE_BYTES
#define PROP "tb375fc,ufs-hce"
#endif
#define HCE 0x34u
#define HCS 0x30u
#define XOUFS 0x140u
enum { OK, ENTRY, PROFILE, NOT_COLD, ENABLE_TIMEOUT, NOT_UIC_READY,
       DISABLE_TIMEOUT, NOT_RESTORED, BYPASS_VERIFY_FAILED };
static const uint32_t registers[NREG] = {
    0x00, 0x08, 0x34, 0x30, 0x50, 0x54, 0x60, 0x58, 0x78,
    0x24, 0x20, 0x64, 0x18, 0x4c, 0x80, 0x140, 0x144, 0x2240, 0x300
};
static uint32_t rd(uintptr_t b, unsigned r)
{ return *(volatile uint32_t *)(b + r); }
/* HCE's documented enable bit. No generic MMIO write API is exposed. */
static void hce(uintptr_t b, uint32_t v)
{
    *(volatile uint32_t *)(b + HCE) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
#if defined(UFS_HCE_BYPASS) && !defined(STAGE0_UFS_QEMU)
static void xoufs(uintptr_t b, uint32_t v)
{
    *(volatile uint32_t *)(b+XOUFS)=v;
    __asm__ volatile("dsb sy" ::: "memory");
}
#endif
static uint64_t ticks(void)
{ uint64_t v; __asm__ volatile("isb; mrs %0, cntpct_el0" : "=r"(v)); return v; }
static uint64_t freq(void)
{ uint64_t v; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(v)); return v; }
static int wait_value(uintptr_t b, unsigned reg, uint32_t mask, uint32_t value)
{
    uint64_t start=ticks(), limit=freq()/2;
    do {
        if ((rd(b, reg) & mask) == value) return 1;
        __asm__ volatile("yield");
    } while (ticks()-start < limit);
    return 0;
}
static void snapshot(uintptr_t b, uint32_t *s)
{
    for (unsigned i=0; i<NREG; i++) {
#ifdef STAGE0_UFS_QEMU
        if (i>=15 && i<18) { s[i]=0; continue; } /* No MTK vendor registers in QEMU. */
#endif
        s[i]=rd(b, registers[i]);
    }
}
static void put32(uint8_t *p, uint32_t v)
{ p[0]=v>>24; p[1]=v>>16; p[2]=v>>8; p[3]=v; }

#if defined(UFS_COLD_READ) && !defined(STAGE0_UFS_QEMU)
/* TB375FC bring-up: the 592-byte wire only travels in the FDT, which is gone
 * after the next reboot. Also persist it as a ramoops dmesg record: the dmesg
 * zones at 0x48090000 (31 x 4096 B, PRZ flags 0 = not zapped per boot) keep a
 * valid record across reboots and pstore then exposes it as
 * /sys/fs/pstore/dmesg-ramoops-0 once Android boots. Two copies (zones 0,1). */
static void wire_to_ramoops(const uint8_t *w, uint32_t n)
{
    static const char hdr[] = "====0.000000-D\n";
    static const char tag[] = "TBWIRE1\n";
    const uint32_t hlen = sizeof(hdr) - 1, tlen = sizeof(tag) - 1;
    const uint32_t total = hlen + tlen + n;
    if (total > 4096u - 12u) return;
    for (unsigned z = 0; z < 2; z++) {
        uintptr_t base = 0x48090000u + z * 4096u;
        volatile uint32_t *h = (volatile uint32_t *)base;
        volatile uint8_t *d = (volatile uint8_t *)(base + 12u);
        h[0] = 0x43474244u; /* PERSISTENT_RAM_SIG */
        h[1] = 0u;          /* start */
        h[2] = total;       /* size */
        for (uint32_t i = 0; i < hlen; i++) d[i] = (uint8_t)hdr[i];
        for (uint32_t i = 0; i < tlen; i++) d[hlen + i] = (uint8_t)tag[i];
        for (uint32_t i = 0; i < n; i++) d[hlen + tlen + i] = w[i];
        __asm__ volatile("dsb sy" ::: "memory");
        uint64_t ctr;
        __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
        uintptr_t line = 4u << ((ctr >> 16) & 0xfu);
        uintptr_t a = base & ~(line - 1), end = base + 12u + total;
        for (; a < end; a += line) __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
        __asm__ volatile("dsb sy" ::: "memory");
    }
}
#endif

int stage0_record_blob(uint8_t *, const char *, const uint8_t *, uint32_t);
extern int stage0_last_status;
void stage0_ufs_main(uint8_t *fdt)
{
#ifdef STAGE0_DISPLAY_SNAPSHOT
    display_snapshot_set_fdt(fdt); /* save only; sampling waits for a consumed request */
#endif
    uint32_t snaps[3][NREG], status=ENTRY, writes=0, bypass_writes=0, restored=0, phases=0;
    for (unsigned j=0; j<3; j++) for (unsigned i=0; i<NREG; i++) snaps[j][i]=0;
    uint8_t wire[WIRE_BYTES];
#ifdef UFS_LINK_PROBE
    struct ufs_link_result link;
    ufs_link_init(&link);
#endif
#ifdef UFS_COLD_READ
    struct ufs_cold_result storage;
    ufs_cold_init(&storage);
#endif
    uint64_t el, ctl=0;
    __asm__ volatile("mrs %0, CurrentEL" : "=r"(el));
    if (el==4) __asm__ volatile("mrs %0, sctlr_el1" : "=r"(ctl));
    else if (el==8) __asm__ volatile("mrs %0, sctlr_el2" : "=r"(ctl));
    /* bring-up: SCTLR M/C/I bits not required off (author LK state not reproduced); keep EL and cntfrq */
    if ((el!=4 && el!=8) || !freq()) goto encode;
#ifdef UFS_DEVICE_RESET
    if(el!=4)goto encode; /* The matched runtime reset service is used from EL1 only. */
#endif
    uintptr_t b=0x112b0000;
#ifdef STAGE0_UFS_QEMU
    extern uintptr_t ufs_qemu_prepare(void);
    b=ufs_qemu_prepare();
#endif
    snapshot(b,snaps[0]); phases=1;
    status=PROFILE;
#if !defined(STAGE0_UFS_QEMU) || defined(UFS_HCE_REQUIRE_MTK_PROFILE)
#ifdef UFS_HCE_BYPASS
    if (!ufs_hce_platform_matches(snaps[0],1)) goto after;
#else
    if (!ufs_hce_platform_matches(snaps[0],0)) goto after;
#endif
#endif
    status=NOT_COLD;
    /* Accept only the zeroed disabled state measured on the first experiment.
     * Do not erase anybody's lists, interrupts, timer or pending work. */
    for (unsigned i=2; i<15; i++) if (snaps[0][i]) goto after;
    if (snaps[0][18]) goto after; /* no inherited MCQ/memory configuration */
#if defined(UFS_HCE_BYPASS) && !defined(STAGE0_UFS_QEMU)
    /* Match the complete observed value again immediately before changing a
     * single bit. Never operate on a concurrently changed control register. */
    status=PROFILE;
    if (rd(b,XOUFS)!=snaps[0][15]) goto after;
    if (!(snaps[0][15]&0x80)) {
        xoufs(b,snaps[0][15]|0x80); bypass_writes++;
        if (rd(b,XOUFS)!=(snaps[0][15]|0x80)) {
            status=BYPASS_VERIFY_FAILED;
            snapshot(b,snaps[1]); phases=2;
            goto restore_bypass;
        }
    }
#endif
#ifdef UFS_DEVICE_RESET
    status=ufs_reset_release(&link);
    if(status)goto reset_cleanup;
#endif
    hce(b,1); writes++;
    status=ENABLE_TIMEOUT;
    if (wait_value(b,HCE,1,1)) {
        status=wait_value(b,HCS,8,8) ? OK : NOT_UIC_READY;
    }
#ifdef UFS_LINK_PROBE
    if(status==OK)status=ufs_link_start(b,&link);
#endif
#ifdef UFS_COLD_READ
    if(status==OK) {
        /* LINK_STARTUP's LINERESET/owned UIC events precede transport work.
         * Fatal bits are preserved; they still refuse DMA initialization. */
        ufs_link_clear_events(b);
        ufs_cold_probe(b,&storage);
        if(storage.read.status)status=20+storage.read.status;
    }
#endif
    snapshot(b,snaps[1]); phases=2;
#ifdef UFS_LINK_PROBE
    {
        unsigned cleanup=ufs_link_quiesce(b,&link);
        if(cleanup)status=cleanup;
    }
#endif
#ifdef UFS_DEVICE_RESET
reset_cleanup:;
    {
        unsigned cleanup=ufs_reset_assert(&link);
        if(cleanup)status=cleanup;
    }
#endif
    hce(b,0); writes++;
    if (!wait_value(b,HCE,1,0)) { status=DISABLE_TIMEOUT; goto after; }
#ifdef UFS_LINK_PROBE
    ufs_link_clear_events(b);
#endif
#if defined(UFS_HCE_BYPASS) && !defined(STAGE0_UFS_QEMU)
restore_bypass:
    /* Never remove the bypass until HCE is confirmed off. Restore only our bit
     * and retain any independently changed fields for diagnosis, not repair. */
    if (bypass_writes) {
        if (rd(b,HCE)&1) { status=DISABLE_TIMEOUT; goto after; }
        uint32_t now=rd(b,XOUFS);
        xoufs(b,(now&~0x80u)|(snaps[0][15]&0x80u)); bypass_writes++;
    }
#endif
after:
    snapshot(b,snaps[2]);
    restored=1;
    for (unsigned i=0; i<NREG; i++) if (snaps[0][i]!=snaps[2][i]) restored=0;
    if ((writes || bypass_writes) && !restored && status!=DISABLE_TIMEOUT) status=NOT_RESTORED;
encode:;
#ifdef UFS_LINK_PROBE
#ifdef UFS_DEVICE_RESET
    const uint32_t version=6;
#else
    const uint32_t version=4;
#endif
#elif defined(UFS_HCE_BYPASS)
    const uint32_t version=2;
#else
    const uint32_t version=1;
#endif
#ifdef UFS_COLD_READ
    (void)version;
#ifdef UFS_M1A
    const uint32_t magic=0x55535244,wire_version=2;
#else
    const uint32_t magic=0x55535244,wire_version=1;
#endif
#else
    const uint32_t magic=0x55484345,wire_version=version;
#endif
    const uint32_t header[8]={magic,wire_version,status,writes|(bypass_writes<<16),restored,(uint32_t)el,phases,NREG};
    for (unsigned i=0; i<8; i++) put32(wire+4*i,header[i]);
    for (unsigned j=0; j<3; j++) for (unsigned i=0; i<NREG; i++)
        put32(wire+32+(j*NREG+i)*4,snaps[j][i]);
#ifdef UFS_COLD_READ
    /* Compact read protocol: retain all host snapshots, full first failure,
     * reset returns and read checksums. Only the first six UIC traces fit. */
    const uint32_t summary[6]={link.count,link.hcs,link.changed,link.restored,link.verified,link.uecpa};
    for(unsigned i=0;i<6;i++)put32(wire+260+4*i,summary[i]);
    for(unsigned i=0;i<14;i++)put32(wire+284+4*i,link.failure[i]);
    put32(wire+340,link.reset_flags);
    for(unsigned i=0;i<2;i++) {
        put32(wire+344+i*8,(uint32_t)(link.reset_result[i]>>32));
        put32(wire+348+i*8,(uint32_t)link.reset_result[i]);
    }
    ufs_cold_encode(&storage,wire+360);
    for(unsigned i=0;i<6;i++)for(unsigned j=0;j<3;j++)put32(wire+520+i*12+j*4,link.trace[i][j]);
#elif defined(UFS_LINK_PROBE)
    ufs_link_encode(&link,wire+BASE_BYTES);
#endif
#ifdef UFS_COLD_READ
    {
        /* Existence oracle: recovery adbd (uid 2000, u:r:adbd:s0) cannot open
         * /proc/device-tree files (EACCES) but stat tells exists vs ENOENT.
         * Encode a few diagnostic bits as tiny /chosen properties first so they
         * fit before the big record may consume the room. */
        static const char *const bstr[5] = {"tbb0", "tbb1", "tbb2", "tbb3", "tbb4"};
        static const char *const estr[2] = {"tbe0", "tbe1"};
        static const char *const pstr[2] = {"tbp0", "tbp1"};
        static const char *const wstr[3] = {"tbw0", "tbw1", "tbw2"};
        static const char *const cstr[5] = {"tbc0", "tbc1", "tbc2", "tbc3", "tbc4"};
        static const char *const nstr[2] = {"tbn0", "tbn1"};
        uint32_t one = 1;
        const uint8_t *pv = (const uint8_t *)&one;
        unsigned nz = 0;
        for (unsigned i = 2; i < 16; i++) if (snaps[0][i]) nz = 1;
        for (unsigned i = 0; i < 5; i++)
            if ((status >> i) & 1u) stage0_record_blob(fdt, bstr[i], pv, 4);
        for (unsigned i = 0; i < 5; i++) {
            int ok = 0;
            if (i == 0) ok = snaps[0][0] == 0x55c7051fu;
            if (i == 1) ok = snaps[0][1] == 0x400u;
            if (i == 2) ok = snaps[0][17] == 0x01440000u;
            if (i == 3) ok = (snaps[0][16] & 3u) == 3u;
            if (i == 4) ok = (snaps[0][15] & ~0x80u) == 0x102u;
            if (ok) stage0_record_blob(fdt, cstr[i], pv, 4);
        }
        if (nz) stage0_record_blob(fdt, nstr[0], pv, 4);
        if (snaps[0][18]) stage0_record_blob(fdt, nstr[1], pv, 4);
        for (unsigned i = 0; i < 2; i++)
            if ((el >> (2 + i)) & 1u) stage0_record_blob(fdt, estr[i], pv, 4);
        for (unsigned i = 0; i < 2; i++)
            if ((phases >> i) & 1u) stage0_record_blob(fdt, pstr[i], pv, 4);
        for (unsigned i = 0; i < 3; i++)
            if ((writes >> i) & 1u) stage0_record_blob(fdt, wstr[i], pv, 4);
        if (restored) stage0_record_blob(fdt, "tbr0", pv, 4);
    }
#endif
    stage0_last_status=stage0_record_blob(fdt,PROP,wire,sizeof(wire));
#ifdef UFS_COLD_READ
    wire_to_ramoops(wire,sizeof(wire));
    if (stage0_last_status) {
        /* This device's /chosen has only 496 B of page room (FDT 613904 B in the
         * 0x47c80000 0x96000 reservation), so the 592-byte record above always
         * fails S0_NO_ROOM. Record a shorter prefix under a short name; it can be
         * pulled from /proc/device-tree/chosen/tb375fc,w while in recovery. */
        static const uint32_t lens[4] = {464u, 320u, 200u, 96u};
        for (unsigned t = 0; t < 4; t++) {
            int r = stage0_record_blob(fdt, "tb375fc,w", wire, lens[t]);
            if (r == 0) { stage0_last_status = 0; break; }
            if (r == 4) break; /* S0_ALREADY */
        }
    }
#endif
    if (status==DISABLE_TIMEOUT || status==NOT_RESTORED)
        for (;;) __asm__ volatile("wfe"); /* uncertain state: platform watchdog */
#ifdef UFS_COLD_READ
    if(storage.read.status==UFS_RO_RESTORE)for(;;)__asm__ volatile("wfe");
#endif
#ifdef UFS_LINK_PROBE
    if(status==LINK_RESTORE_ERROR || status==LINK_HIBERN8_ERROR
#ifdef UFS_DEVICE_RESET
       || status==LINK_RESET_ASSERT_ERROR
#endif
       )
        for (;;) __asm__ volatile("wfe");
#endif
}
