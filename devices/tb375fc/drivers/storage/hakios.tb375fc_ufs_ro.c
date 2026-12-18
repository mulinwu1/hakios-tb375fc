/*
 * TB375FC high-performance resident 32-slot UFSHCI driver (MT6897 0x112b0000).
 *
 * Design & references:
 *   - hakios-xnu-kernel/drivers/storage/hakios.ufshc.c: resident 32-slot UTRL in
 *     VM_WIMG_WCOMB uncached memory (no per-IO list swap, zero cache-line false
 *     sharing across concurrent slots), multi-slot pipelining, clean quiesce back
 *     to stage0's transfer list.
 *   - mtk-kernel-modules-6.1/drivers/ufs/ufs-mediatek.c & ufshcd.c: HS-G4 x2 Rate B
 *     PMC via FASTAUTO, GIC SPI 168 (INTID 200) completion IRQ + hardware UTRIACR
 *     interrupt aggregation, Write Booster (QUERY_FLAG_IDN_WB_EN / WB_FLUSH_H8),
 *     L3 HIBERN8 + RefClk + SRAM + UFSCFG clock gating with async idle delay.
 *   - ios-sweet 0069: directional cache ops (CleanPoC for writes, FlushPoC for reads).
 *
 * All write targets remain strictly clamped by write_permitted():
 *   - Flight recorder: LUN2 LBA 128..135 (misc tail)
 *   - Screenshots:     LUN2 LBA 31170552..31236087 (mrdump)
 *   - 16.5 Data vol:   LUN2 tb_ipados (DV1 4 GiB or DV2 40 GiB, past M5 images)
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include <sys/msgbuf.h>
#include <sys/mount.h>
#include <sys/vnode.h>
#include <sys/sysctl.h>
#include <miscfs/devfs/devfs.h>
#include <kern/locks.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <os/atomic_private.h>
#include <machine/machine_routines.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/memory_types.h>
#include <pexpert/device_tree.h>
#include <pexpert/pexpert.h>
#include <libkern/libkern.h>
#include <pexpert/arm64/boot.h>

#include "ufs_ro.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern uint64_t kvtophys(vm_offset_t);
extern void FlushPoC_DcacheRegion(vm_offset_t va, unsigned length);
extern void CleanPoC_DcacheRegion(vm_offset_t va, size_t length);
extern void IOSleep(unsigned int milliseconds);
extern kern_return_t kernel_thread_start_priority(thread_continue_t, void *, integer_t, thread_t *);
extern void thread_deallocate(thread_t);
extern bool gic_v3_spi_attach_allowed(void);
extern kern_return_t gic_v3_spi_attach(uint32_t intid, bool edge, void (*handler)(void *, uint32_t), void *context);
extern struct msgbuf *msgbufp;
extern void tb375fc_framebuffer_report(void);
extern int tb375fc_scanout_capture_begin(uint64_t *pa) __attribute__((weak));
extern void tb375fc_scanout_capture_end(void) __attribute__((weak));

/* UFSHCI registers (JESD223) */
#define REG_CAP         0x00u
#define REG_VER         0x08u
#define REG_AHIT        0x18u
#define REG_IS          0x20u
#define REG_IE          0x24u
#define REG_HCS         0x30u
#define REG_HCE         0x34u
#define REG_UECPA       0x38u
#define REG_UTRIACR     0x4cu
#define REG_BA          0x50u
#define REG_BAU         0x54u
#define REG_DBR         0x58u
#define REG_CLR         0x5cu
#define REG_RSR         0x60u
#define REG_CNR         0x64u
#define REG_TMDBR       0x78u
#define REG_UICCMD      0x90u
#define REG_UICARG1     0x94u
#define REG_UICARG2     0x98u
#define REG_UICARG3     0x9cu
#define REG_REFCLK_CTRL 0x144u

#define IS_UTRCS        (1u << 0)
#define IS_UE           (1u << 2)
#define IS_UPMS         (1u << 4)
#define IS_UHXS         (1u << 5)
#define IS_UHES         (1u << 6)
#define IS_UCCS         (1u << 10)
#define HCS_DP          (1u << 0)
#define HCS_UTRLRDY     (1u << 1)
#define HCS_UCRDY       (1u << 3)

#define UFS_DME_HIB_ENT 0x17u
#define UFS_DME_HIB_EXT 0x18u

#define UTRD_CT_UFS     (1u << 28)
#define UTRD_DD_NONE    (0u << 25)
#define UTRD_DD_OUT     (1u << 25)
#define UTRD_DD_IN      (2u << 25)
#define UTRD_INTR       (1u << 24)  /* 1=immediate IRQ (bypass UTRIACR), 0=aggregated */

/* UTRIACR bits (JESD223): IAEN(31) | IAPWEN(24) | CTR(16) | IACTH[12:8] | IATOVAL[4:0] (x40us) */
#define UTRIACR_IAEN    (1u << 31)
#define UTRIACR_IAPWEN  (1u << 24)
#define UTRIACR_CTR     (1u << 16)

/* MT6897 GICv3 legacy UFSHCI IRQ: SPI 168 -> INTID 200 (level high) */
#define TBUFS_INTID     200u

/* MT6897 TOPCKGEN ufs_sel mux (clk-mt6897.c) */
#define TOPCK_PHYS      0x10000000ULL
#define TOPCK_UPD1      0x0008u
#define TOPCK_CFG10     0x00b0u
#define TOPCK_CFG10_SET 0x00b4u
#define TOPCK_CFG10_CLR 0x00b8u
#define TOPCK_UFS_UPD   (1u << 12)

/* Multi-slot resident transfer list + command descriptors in one uncached DMA block */
#define UFS_SLOTS       32u
#define UCD_STRIDE      4096u          /* 0x000 cmd, 0x200 resp, 0x400..0xfff = 192 PRDTs */
#define UCD_RESP_OFF    512u
#define UCD_PRDT_OFF    1024u
#define UCD_MAX_PRDT    ((UCD_STRIDE - UCD_PRDT_OFF) / 16u)  /* 192 */
#define PRD_MAX_BYTES   (256u << 10)   /* UFSHCI DBC is 18 bits: max 256 KiB per PRDT entry */
#define DMA_DESC_BYTES  (4096u + UFS_SLOTS * UCD_STRIDE)     /* 132 KiB */

/* Per-slot bounce buffers for raw char device (/dev/rtbufs0, /dev/rtbdata0) & unaligned fallback */
#define BOUNCE_SLOTS    32u
#define BOUNCE_BYTES    (256u << 10)   /* 32 x 256 KiB = 8 MiB total */
#define MAX_CMD_BYTES   (1u << 20)     /* 1 MiB max per single SCSI command */
#define MAX_CMD_BLOCKS  (MAX_CMD_BYTES / UFS_RO_BLOCK) /* 256 blocks */

/* Bounded write ranges */
#define FR_LBA          128u
#define FR_BLOCKS       8u
#define FR_MAGIC        0x52464254u    /* "TBFR" */
#define MRD_LBA         62410744u
#define MRD_BLOCKS      65536u
#define SHOT_CHUNK      64u            /* 256 KiB per PRDT entry */
#define TBI_LBA         45633528u
#define TBI_END         62410744u
#define DV1_LBA         60313592u
#define DV1_BLOCKS      1048576u
#define DV2_LBA         49827832u
#define DV2_BLOCKS      10485760u
#define DV_MAX_CHUNK    MAX_CMD_BLOCKS

_Static_assert(DV1_LBA >= TBI_LBA + 14906u * 256u && DV1_LBA + DV1_BLOCKS <= TBI_END &&
    DV2_LBA >= TBI_LBA + 14906u * 256u && DV2_LBA + DV2_BLOCKS <= DV1_LBA,
    "data volumes must stay in tb_ipados past the 27 images and apart");

static inline uint32_t rd(uintptr_t b, unsigned r) { return *(volatile uint32_t *)(b + r); }
static inline void wr(uintptr_t b, unsigned r, uint32_t v)
{
    __asm__ volatile("dsb sy" ::: "memory");
    *(volatile uint32_t *)(b + r) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
static inline void wr_doorbell(uintptr_t b, uint32_t bit)
{
    __asm__ volatile("dsb st" ::: "memory");
    *(volatile uint32_t *)(b + REG_DBR) = bit;
}
static inline void put32be(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}
static uint32_t tb375fc_crc32(const uint8_t *p, unsigned n)
{
    uint32_t c = ~0u;
    for (unsigned i = 0; i < n; i++) {
        c ^= p[i];
        for (unsigned b = 0; b < 8; b++) c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1)));
    }
    return ~c;
}
static uint64_t now_ns(void)
{
    uint64_t t, ns;
    clock_get_uptime(&t);
    absolutetime_to_nanoseconds(t, &ns);
    return ns;
}
static int wait_bits(uintptr_t b, unsigned reg, uint32_t mask, uint32_t want, uint64_t limit_us)
{
    uint64_t end = now_ns() + limit_us * 1000ULL;
    do {
        if ((rd(b, reg) & mask) == want) return 1;
        __asm__ volatile("yield");
    } while (now_ns() < end);
    return (rd(b, reg) & mask) == want;
}

/* Controller & window state */
static uintptr_t hci;
static uintptr_t topck_va;
static uint32_t orig_ufs_mux = ~0u;
static uint32_t expected_crc;
static volatile int ready;
static volatile int ufs_resident_in;
static volatile int ufs_quiescing;
static volatile int ufs_stop_workers;
static volatile int ufs_hib_worker_alive, ufs_fr_worker_alive;
static uint32_t stage0_ba, stage0_bau, stage0_ie, stage0_cnr, stage0_is;
static int bmajor = -1;

uint32_t ufs_ro_window_lba = UFS_RO_HEAD_LBA, ufs_ro_window_blocks = 1;
static uint64_t win_bytes = UFS_RO_BLOCK;
static uint32_t dv_lba = DV1_LBA, dv_blocks = DV1_BLOCKS;
uint32_t ufs_data_lba, ufs_data_blocks;
static uint32_t dv_bsize = UFS_RO_BLOCK;

/* Resident 32-slot descriptor ring (uncached VM_WIMG_WCOMB) */
struct ufs_slot {
    uint32_t idx;
    volatile uint32_t *utrd;
    volatile uint32_t *ucd;
    uint64_t ucd_pa;
    uint8_t *bounce;
    uint64_t bounce_pa;
    uint32_t bounce_cap;
};
static struct ufs_slot ufs_slots[UFS_SLOTS];
static vm_offset_t dma_desc_kmem;
static vm_offset_t dma_desc_uncached;
static uint64_t dma_desc_pa;
static uint32_t ufs_nslots = UFS_SLOTS;

/* Lock-free atomic slot & PM state */
static uint32_t ufs_free_mask;
static uint32_t ufs_bounce_free_mask;
static uint32_t ufs_slot_waiters;
static uint32_t ufs_in_flight;
static uint32_t ufs_max_in_flight;

/* ufs_pm_state: bit 31 = PM_SLEEPING (in L3 or transitioning), bits 0..30 = active_io count */
#define PM_SLEEPING 0x80000000u
static uint32_t ufs_pm_state;
static uint64_t ufs_last_io_ns;

static LCK_GRP_DECLARE(tb_ufs_grp, "tb375fc-ufs");
static LCK_MTX_DECLARE(ufs_pm_lock, &tb_ufs_grp);
static LCK_MTX_DECLARE(ufs_slot_lock, &tb_ufs_grp);
static LCK_SPIN_DECLARE(ufs_irq_lock, &tb_ufs_grp);

/* IRQ completion & tuning */
static volatile int ufs_irq_ok;
static volatile uint32_t ufs_wait_mask;
static uint32_t ufs_irq_use = 1;
static uint32_t ufs_spin_us = 80;
static uint32_t ufs_spin_qd = 2;       /* only spin when in_flight <= ufs_spin_qd */
static uint32_t ufs_iac_cfg = 0u;      /* (count<<8)|timeout_40us; 0=off (immediate IRQ on every slot) */
static uint32_t ufs_pipe_kb = 512;
static uint32_t ufs_fua_mode = 0;
static uint64_t stat_irq_cnt, stat_irq_wakes, stat_spin_hits, stat_sleeps;

/* Runtime counters */
static uint64_t stat_reads, stat_read_bytes, stat_read_ns;
static uint64_t stat_writes, stat_write_bytes, stat_write_ns, stat_write_rmw;
static uint64_t stat_syncs, stat_sync_ns;
static uint64_t stat_zcopy, stat_bounce_used;
static uint32_t uic_errors, retries;
static int wb_probed, wb_enabled_val, wb_h8_flush_val;

/* L3 HIBERN8 state (protected by ufs_pm_lock) */
static int ufs_hib_state, ufs_refclk_off, ufs_sram_off, ufs_cg_off, ufs_mtcmos_off;
static volatile int ufs_auto_hib;
static volatile int ufs_display_awake = 1;
static uint32_t ufs_hib_idle_ms = 200;
static uint32_t ufs_hib_sleep_idle_ms = 20;
static uint32_t ufs_hib_enters, ufs_hib_exits, ufs_hib_errs;
static int ufs_hib_last_err;
static uintptr_t ufs_cg_ao, ufs_cg_pdn;

/* Flight recorder & screenshots */
static uint8_t fr_buf[FR_BLOCKS * UFS_RO_BLOCK] __attribute__((aligned(4096)));
static uint32_t fr_seq, fr_writes, fr_errors;
#define SHOT_MAGIC 0x48534254u
static uint64_t shot_pa;
static uint32_t shot_w, shot_h, shot_stride, shot_blocks, shot_slots, shot_seq, shot_errors, shot_every;
static uint8_t shot_hdr[UFS_RO_BLOCK] __attribute__((aligned(4096)));
static const char *shot_why = "init";
static LCK_MTX_DECLARE(shot_mtx, &tb_ufs_grp);

/* ---- Policy clamps ---- */

static int read_permitted(uint32_t lba, uint32_t blocks)
{
    if (!blocks || blocks > MAX_CMD_BLOCKS) return 0;
    if (lba == UFS_RO_HEAD_LBA && blocks == 1) return 1;
    if (lba >= ufs_ro_window_lba && lba - ufs_ro_window_lba < ufs_ro_window_blocks &&
        ufs_ro_window_blocks - (lba - ufs_ro_window_lba) >= blocks) return 1;
    if (ufs_data_blocks && lba >= ufs_data_lba && lba - ufs_data_lba < ufs_data_blocks &&
        ufs_data_blocks - (lba - ufs_data_lba) >= blocks) return 1;
    return 0;
}

static int write_permitted(uint32_t lba, uint32_t blocks)
{
    return (lba == FR_LBA && blocks == FR_BLOCKS) ||
           (blocks >= 1 && blocks <= SHOT_CHUNK && lba >= MRD_LBA &&
            (uint64_t)lba + blocks <= (uint64_t)MRD_LBA + MRD_BLOCKS) ||
           (ufs_data_blocks == dv_blocks && ufs_data_lba == dv_lba && blocks >= 1 && blocks <= DV_MAX_CHUNK &&
            lba >= dv_lba && (uint64_t)lba + blocks <= (uint64_t)dv_lba + dv_blocks);
}

static int absorb_uic_error(uintptr_t b)
{
    if (!(rd(b, REG_IS) & IS_UE)) return 0;
    uint32_t uec[5];
    for (unsigned i = 0; i < 5; i++) uec[i] = rd(b, REG_UECPA + 4 * i);
    wr(b, REG_IS, IS_UE);
    uint32_t n = os_atomic_inc_orig(&uic_errors, relaxed);
    if (n < 16)
        printf("tb375fc-ufs: uic-error %u pa=0x%x dl=0x%x n=0x%x t=0x%x dme=0x%x\n",
            n + 1, uec[0], uec[1], uec[2], uec[3], uec[4]);
    return (uec[1] & (1u << 31)) && (uec[1] & (1u << 13)) ? -1 : 1;
}

static void ufs_apply_iac(uintptr_t b)
{
    uint32_t cfg = ufs_iac_cfg;
    uint32_t cnt = (cfg >> 8) & 0x1fu;
    uint32_t to = cfg & 0x1fu;
    if (cfg && cnt > 0 && to > 0) {
        wr(b, REG_UTRIACR, UTRIACR_IAEN | UTRIACR_IAPWEN | UTRIACR_CTR | (cnt << 8) | to);
    } else {
        wr(b, REG_UTRIACR, UTRIACR_IAPWEN);
    }
}

/* ---- MT6897 UFS HIBERN8 L3 + RefClk + SRAM + CG ---- */

static void ufs_cg_map_once(void)
{
    if (!ufs_cg_ao) ufs_cg_ao = (uintptr_t)ml_io_map(0x112b8000ULL, 0x1000);
    if (!ufs_cg_pdn) ufs_cg_pdn = (uintptr_t)ml_io_map(0x112bb000ULL, 0x1000);
}

static uint64_t ufs_mtk_smc(uint64_t cmd, uint64_t v1, uint64_t v2)
{
    register uint64_t x0 __asm__("x0") = 0xc2000276ULL;
    register uint64_t x1 __asm__("x1") = cmd;
    register uint64_t x2 __asm__("x2") = v1;
    register uint64_t x3 __asm__("x3") = v2;
    register uint64_t x4 __asm__("x4") = 0, x5 __asm__("x5") = 0, x6 __asm__("x6") = 0, x7 __asm__("x7") = 0;
    __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
        :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
    return x0;
}

static int ufs_mtk_refclk_locked(uintptr_t b, int on)
{
    if ((on && !ufs_refclk_off) || (!on && ufs_refclk_off)) return 0;
    ufs_mtk_smc(1ULL << 3, (uint64_t)on, 0);
    if (on) {
        wr(b, REG_REFCLK_CTRL, 1u);
    } else {
        delay(32);
        wr(b, REG_REFCLK_CTRL, 0u);
    }
    int ok = 0;
    for (int i = 0; i < 500; i++) {
        uint32_t v = rd(b, REG_REFCLK_CTRL);
        if (((v & 2u) >> 1) == (v & 1u)) { ok = 1; break; }
        delay(10);
    }
    if (!ok) {
        if (on) ufs_mtk_smc(1ULL << 3, 0, 1);
        else ufs_refclk_off = 1;
        return -ETIMEDOUT;
    }
    ufs_refclk_off = !on;
    if (on) delay(32);
    ufs_mtk_smc(1ULL << 3, (uint64_t)on, 1);
    return 0;
}

static int ufs_uic_hib_locked(uintptr_t b, int enter)
{
    if (!(rd(b, REG_HCS) & HCS_UCRDY)) return -EBUSY;
    wr(b, REG_IS, IS_UCCS | IS_UHES | IS_UHXS);
    wr(b, REG_UICARG1, 0);
    wr(b, REG_UICARG2, 0);
    wr(b, REG_UICARG3, 0);
    wr(b, REG_UICCMD, enter ? UFS_DME_HIB_ENT : UFS_DME_HIB_EXT);
    int ok = 0;
    for (int i = 0; i < 5000; i++) {
        if (rd(b, REG_IS) & IS_UCCS) { ok = 1; break; }
        delay(10);
    }
    if (!ok) return -ETIMEDOUT;
    uint32_t arg2 = rd(b, REG_UICARG2) & 0xffu;
    wr(b, REG_IS, IS_UCCS);
    if (arg2) return -(int)arg2;
    uint32_t bit = enter ? IS_UHES : IS_UHXS;
    ok = 0;
    for (int i = 0; i < 5000; i++) {
        if (rd(b, REG_IS) & bit) { ok = 1; break; }
        delay(10);
    }
    wr(b, REG_IS, bit);
    return ok ? 0 : -ETIMEDOUT;
}

static int ufs_hib_enter_locked(uintptr_t b, int level)
{
    int with_refclk = (level != 2);
    int r = 0;
    if (!ufs_hib_state) {
        if (rd(b, REG_DBR) || rd(b, REG_TMDBR)) return -EBUSY;
        wr(b, REG_IE, 0);
        r = ufs_uic_hib_locked(b, 1);
        if (r) {
            if (ufs_irq_ok) wr(b, REG_IE, IS_UTRCS);
            ufs_hib_errs++; ufs_hib_last_err = r;
            return r;
        }
        ufs_hib_state = 1;
        ufs_hib_enters++;
    }
    if (with_refclk && !ufs_refclk_off) {
        r = ufs_mtk_refclk_locked(b, 0);
        if (r) { ufs_hib_errs++; ufs_hib_last_err = r; return r; }
    }
    if (level >= 3 && !ufs_sram_off) {
        (void)ufs_mtk_smc(1ULL << 5, 0, 0);
        ufs_sram_off = 1;
    }
    if (level >= 3 && !ufs_cg_off && ufs_cg_ao && ufs_cg_pdn) {
        ufs_cg_off = 1;
        __asm__ volatile("dsb sy" ::: "memory");
        wr(ufs_cg_pdn, 0x8u, 0x3u);
        wr(ufs_cg_ao, 0x8u, 0xfu);
    }
    if (level >= 4 && !ufs_mtcmos_off) {
        (void)ufs_mtk_smc(1ULL << 9, 0, 0);
        ufs_mtcmos_off = 1;
    }
    return 0;
}

static int ufs_hib_exit_locked(uintptr_t b)
{
    if (!ufs_hib_state && !ufs_refclk_off && !ufs_sram_off && !ufs_cg_off && !ufs_mtcmos_off) return 0;
    int r = 0;
    if (ufs_mtcmos_off) {
        (void)ufs_mtk_smc(1ULL << 9, 1, 0);
        delay(50);
        ufs_mtcmos_off = 0;
    }
    if (ufs_cg_off && ufs_cg_ao && ufs_cg_pdn) {
        wr(ufs_cg_ao, 0xcu, 0xfu);
        wr(ufs_cg_pdn, 0xcu, 0x3u);
        delay(10);
        ufs_cg_off = 0;
    }
    if (ufs_sram_off) {
        (void)ufs_mtk_smc(1ULL << 5, 1, 0);
        delay(10);
        ufs_sram_off = 0;
    }
    if (ufs_refclk_off) {
        r = ufs_mtk_refclk_locked(b, 1);
        if (r) { ufs_hib_errs++; ufs_hib_last_err = r; return r; }
    }
    if (ufs_hib_state) {
        r = ufs_uic_hib_locked(b, 0);
        if (r) { ufs_hib_errs++; ufs_hib_last_err = r; return r; }
        ufs_hib_state = 0;
        ufs_hib_exits++;
    }
    if (ufs_irq_ok && !ufs_quiescing) {
        ufs_apply_iac(b);
        wr(b, REG_IS, IS_UTRCS);
        wr(b, REG_IE, IS_UTRCS);
    }
    return 0;
}

/* ---- GICv3 SPI 168 (INTID 200) completion interrupt ---- */

static inline void inval_dcache_after_dma(vm_offset_t va, uint32_t len)
{
    if ((va & 63u) == 0 && (len & 63u) == 0) {
        vm_offset_t p = va, end = va + len;
        for (; p < end; p += 64)
            __asm__ volatile("dc ivac, %0" :: "r"(p) : "memory");
        __asm__ volatile("dsb sy" ::: "memory");
    } else {
        FlushPoC_DcacheRegion(va, len);
    }
}

static inline void ufs_irq_reset_iac(uintptr_t b)
{
    if (ufs_iac_cfg) {
        *(volatile uint32_t *)(b + REG_UTRIACR) = UTRIACR_IAEN | UTRIACR_CTR;
    }
}

static void ufs_irq_handler(__unused void *ctx, __unused uint32_t intid)
{
    if (!hci || ufs_cg_off || ufs_hib_state || !ufs_resident_in) return;
    uint32_t is = rd(hci, REG_IS);
    if (is & IS_UTRCS) {
        *(volatile uint32_t *)(hci + REG_IS) = IS_UTRCS;
        ufs_irq_reset_iac(hci);
        __asm__ volatile("dsb st" ::: "memory");
    }
    if (is & IS_UE) (void)absorb_uic_error(hci);
    os_atomic_inc(&stat_irq_cnt, relaxed);

    lck_spin_lock(&ufs_irq_lock);
    uint32_t dbr = rd(hci, REG_DBR);
    uint32_t done = ufs_wait_mask & ~dbr;
    if (done) {
        ufs_wait_mask &= ~done;
        for (uint32_t m = done; m; m &= m - 1) {
            uint32_t idx = (uint32_t)__builtin_ctz(m);
            thread_wakeup_one((event_t)&ufs_slots[idx]);
        }
        os_atomic_inc(&stat_irq_wakes, relaxed);
    }
    lck_spin_unlock(&ufs_irq_lock);
}

static void ufs_try_attach_irq(void)
{
    static volatile int tried;
    if (tried || !ufs_irq_use || !ufs_resident_in || ufs_quiescing) return;
    if (!gic_v3_spi_attach_allowed()) return;
    if (!os_atomic_cmpxchg(&tried, 0, 1, relaxed)) return;

    lck_mtx_lock(&ufs_pm_lock);
    if (ufs_hib_state || ufs_cg_off) (void)ufs_hib_exit_locked(hci);
    wr(hci, REG_IE, 0);
    ufs_apply_iac(hci);
    wr(hci, REG_IS, IS_UTRCS);
    kern_return_t kr = gic_v3_spi_attach(TBUFS_INTID, false, ufs_irq_handler, NULL);
    if (kr == KERN_SUCCESS) {
        ufs_irq_ok = 1;
        wr(hci, REG_IE, IS_UTRCS);
    }
    lck_mtx_unlock(&ufs_pm_lock);
    printf("tb375fc-ufs: GIC SPI 168 (INTID %u, level) attach kr=%d irq_ok=%d iac=0x%x\n",
        TBUFS_INTID, kr, ufs_irq_ok, ufs_iac_cfg);
}

/* ---- Lock-free active-IO PM refcount + async idle-delayed L3 worker ---- */

static int ufs_io_begin(void)
{
    if (!ready || !ufs_resident_in || ufs_quiescing) return ENXIO;
    if (!ufs_irq_ok && ufs_irq_use) ufs_try_attach_irq();

    /* Fast path: ZERO mutex when awake! */
    uint32_t st = os_atomic_load(&ufs_pm_state, acquire);
    while (!(st & PM_SLEEPING)) {
        if (__atomic_compare_exchange_n(&ufs_pm_state, &st, st + 1u, 1, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
            return 0;
    }

    /* Slow path: UFS is in L3 or transitioning */
    lck_mtx_lock(&ufs_pm_lock);
    if (!ready || !ufs_resident_in || ufs_quiescing) {
        lck_mtx_unlock(&ufs_pm_lock);
        return ENXIO;
    }
    if (ufs_hib_state || ufs_refclk_off || ufs_sram_off || ufs_cg_off || ufs_mtcmos_off) {
        int r = ufs_hib_exit_locked(hci);
        if (r) {
            lck_mtx_unlock(&ufs_pm_lock);
            return EIO;
        }
    }
    /* Clear PM_SLEEPING and set active count = 1 (or increment if already cleared) */
    uint32_t cur = os_atomic_load(&ufs_pm_state, acquire);
    while (!__atomic_compare_exchange_n(&ufs_pm_state, &cur, (cur & ~PM_SLEEPING) + 1u, 1, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {}
    lck_mtx_unlock(&ufs_pm_lock);
    return 0;
}

static inline void ufs_io_end(void)
{
    os_atomic_store(&ufs_last_io_ns, now_ns(), relaxed);
    os_atomic_dec(&ufs_pm_state, release);
}

static void ufs_hib_idle_thread(__unused void *param, __unused wait_result_t wr_arg)
{
    ufs_hib_worker_alive = 1;
    while (!ufs_stop_workers && !ufs_quiescing) {
        uint32_t idle_ms = ufs_display_awake ? ufs_hib_idle_ms : ufs_hib_sleep_idle_ms;
        uint32_t poll_ms = (!ufs_auto_hib) ? 200 : (idle_ms > 50 ? 50 : (idle_ms > 10 ? 10 : 5));
        IOSleep(poll_ms);
        if (ufs_stop_workers || !ready || !ufs_resident_in || ufs_quiescing || !ufs_auto_hib || ufs_hib_state) continue;
        uint64_t idle_ns = (uint64_t)(ufs_display_awake ? ufs_hib_idle_ms : ufs_hib_sleep_idle_ms) * 1000000ULL;
        if (now_ns() < os_atomic_load(&ufs_last_io_ns, relaxed) + idle_ns) continue;

        lck_mtx_lock(&ufs_pm_lock);
        if (!ufs_stop_workers && ready && ufs_resident_in && !ufs_quiescing && ufs_auto_hib && !ufs_hib_state) {
            /* Atomically claim controller ONLY if active_io == 0 */
            if (os_atomic_cmpxchg(&ufs_pm_state, 0u, PM_SLEEPING, acq_rel)) {
                if (!rd(hci, REG_DBR) && !rd(hci, REG_TMDBR)) {
                    ufs_cg_map_once();
                    int rc = ufs_hib_enter_locked(hci, ufs_auto_hib);
                    if (rc != 0) os_atomic_store(&ufs_pm_state, 0u, release);
                } else {
                    os_atomic_store(&ufs_pm_state, 0u, release);
                }
            }
        }
        lck_mtx_unlock(&ufs_pm_lock);
    }
    ufs_hib_worker_alive = 0;
}

void tb375fc_ufs_set_awake(int awake);
void tb375fc_ufs_set_awake(int awake)
{
    ufs_display_awake = awake ? 1 : 0;
    if (awake && ready && hci && ufs_hib_state && !ufs_quiescing) {
        lck_mtx_lock(&ufs_pm_lock);
        if (ufs_hib_state && !ufs_quiescing) {
            (void)ufs_hib_exit_locked(hci);
            os_atomic_and(&ufs_pm_state, ~PM_SLEEPING, release);
        }
        os_atomic_store(&ufs_last_io_ns, now_ns(), relaxed);
        lck_mtx_unlock(&ufs_pm_lock);
    }
}

void tb375fc_ufs_hibern8_restore(void);
void tb375fc_ufs_hibern8_restore(void)
{
    ufs_auto_hib = 0;
    ufs_stop_workers = 1;
    for (int i = 0; i < 60 && (ufs_hib_worker_alive || ufs_fr_worker_alive); i++) IOSleep(20);
    if (!ready || !hci) return;
    lck_mtx_lock(&ufs_pm_lock);
    int r = ufs_hib_exit_locked(hci);
    os_atomic_and(&ufs_pm_state, ~PM_SLEEPING, release);
    lck_mtx_unlock(&ufs_pm_lock);
    printf("tb375fc-ufs: hibern8 restored r=%d enters=%u exits=%u errs=%u workers=%d/%d refclk=0x%x hcs=0x%x\n",
        r, ufs_hib_enters, ufs_hib_exits, ufs_hib_errs, ufs_hib_worker_alive, ufs_fr_worker_alive,
        rd(hci, REG_REFCLK_CTRL), rd(hci, REG_HCS));
}

int tb375fc_ufs_auto_hib_set(int level);
int tb375fc_ufs_auto_hib_set(int level)
{
    if (level < 0) level = 0;
    if (level > 3) level = 3;
    ufs_auto_hib = level;
    if (!ready || !hci) return -ENXIO;
    ufs_cg_map_once();
    int rc = 0;
    lck_mtx_lock(&ufs_pm_lock);
    if (level == 0) {
        rc = ufs_hib_exit_locked(hci);
        os_atomic_and(&ufs_pm_state, ~PM_SLEEPING, release);
    } else if (!ufs_display_awake && os_atomic_cmpxchg(&ufs_pm_state, 0u, PM_SLEEPING, acq_rel)) {
        if (!rd(hci, REG_DBR) && !rd(hci, REG_TMDBR)) {
            rc = ufs_hib_enter_locked(hci, level);
            if (rc != 0) os_atomic_store(&ufs_pm_state, 0u, release);
        } else {
            os_atomic_store(&ufs_pm_state, 0u, release);
        }
    }
    lck_mtx_unlock(&ufs_pm_lock);
    printf("tb375fc-ufs: auto_hib=%d awake=%d idle_ms=%u/%u rc=%d state=%d enters=%u exits=%u errs=%u\n",
        level, ufs_display_awake, ufs_hib_idle_ms, ufs_hib_sleep_idle_ms, rc,
        ufs_hib_state, ufs_hib_enters, ufs_hib_exits, ufs_hib_errs);
    return rc;
}

/* ---- Lock-free 32-slot allocator ---- */

static struct ufs_slot *ufs_slot_take(int need_bounce, int wait)
{
    for (;;) {
        if (!ready || ufs_quiescing) return NULL;
        uint32_t mask = os_atomic_load(&ufs_free_mask, acquire);
        while (mask) {
            uint32_t avail = need_bounce ? (mask & ufs_bounce_free_mask) : mask;
            if (!avail) break;
            uint32_t idx = (uint32_t)__builtin_ctz(avail);
            if (__atomic_compare_exchange_n(&ufs_free_mask, &mask, mask & ~(1u << idx), 1, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                uint32_t f = os_atomic_inc(&ufs_in_flight, relaxed);
                uint32_t mx = os_atomic_load(&ufs_max_in_flight, relaxed);
                if (f > mx) os_atomic_store(&ufs_max_in_flight, f, relaxed);
                return &ufs_slots[idx];
            }
        }
        if (!wait) return NULL;
        lck_mtx_lock(&ufs_slot_lock);
        os_atomic_inc(&ufs_slot_waiters, relaxed);
        uint32_t avail = os_atomic_load(&ufs_free_mask, acquire);
        if (need_bounce) avail &= ufs_bounce_free_mask;
        if (!avail && ready && !ufs_quiescing)
            msleep(&ufs_free_mask, &ufs_slot_lock, PRIBIO, "tbufs-slot", NULL);
        os_atomic_dec(&ufs_slot_waiters, relaxed);
        lck_mtx_unlock(&ufs_slot_lock);
    }
}

static inline void ufs_slot_give(struct ufs_slot *s)
{
    os_atomic_dec(&ufs_in_flight, relaxed);
    os_atomic_or(&ufs_free_mask, 1u << s->idx, release);
    if (os_atomic_load(&ufs_slot_waiters, acquire) > 0) {
        lck_mtx_lock(&ufs_slot_lock);
        wakeup(&ufs_free_mask);
        lck_mtx_unlock(&ufs_slot_lock);
    }
}

/* ---- Low-level slot submission & adaptive spin + IRQ completion ---- */

static inline void ucd_write32(volatile uint32_t *dst, const void *src, unsigned bytes)
{
    const uint32_t *p = (const uint32_t *)src;
    for (unsigned i = 0; i < bytes / 4; i++) dst[i] = p[i];
}

static int build_sg_prdt(struct ufs_slot *s, vm_offset_t va, uint32_t len, uint32_t *out_n)
{
    volatile uint32_t *prdt = s->ucd + (UCD_PRDT_OFF / 4);
    /* Ultra-fast path for single-page transfers (4K/8K/16K within one 16 KiB ARM64 page) */
    uint32_t page_off = (uint32_t)(va & PAGE_MASK);
    if (page_off + len <= PAGE_SIZE) {
        uint64_t pa = kvtophys(va);
        if (!pa || (pa & 3u)) return -1;
        prdt[0] = (uint32_t)pa;
        prdt[1] = (uint32_t)(pa >> 32);
        prdt[2] = 0;
        prdt[3] = len - 1;
        *out_n = 1;
        return 0;
    }

    uint32_t pos = 0, n = 0;
    while (pos < len) {
        if (n >= UCD_MAX_PRDT) return -1;
        uint64_t pa = kvtophys(va + pos);
        if (!pa || (pa & 3u)) return -1;
        uint32_t page_rem = (uint32_t)(PAGE_SIZE - ((va + pos) & PAGE_MASK));
        uint32_t seg = len - pos < page_rem ? len - pos : page_rem;
        if (seg > PRD_MAX_BYTES) seg = PRD_MAX_BYTES;
        while (pos + seg < len && seg < PRD_MAX_BYTES) {
            uint64_t next_pa = kvtophys(va + pos + seg);
            if (next_pa != pa + seg) break;
            uint32_t next_rem = (uint32_t)(PAGE_SIZE - ((va + pos + seg) & PAGE_MASK));
            uint32_t add = len - (pos + seg);
            if (add > next_rem) add = next_rem;
            if (seg + add > PRD_MAX_BYTES) add = PRD_MAX_BYTES - seg;
            seg += add;
        }
        prdt[4 * n + 0] = (uint32_t)pa;
        prdt[4 * n + 1] = (uint32_t)(pa >> 32);
        prdt[4 * n + 2] = 0;
        prdt[4 * n + 3] = seg - 1;
        pos += seg;
        n++;
    }
    *out_n = n;
    return 0;
}

static inline void build_contig_prdt(struct ufs_slot *s, uint64_t pa, uint32_t len, uint32_t *out_n)
{
    volatile uint32_t *prdt = s->ucd + (UCD_PRDT_OFF / 4);
    if (len <= PRD_MAX_BYTES) {
        prdt[0] = (uint32_t)pa;
        prdt[1] = (uint32_t)(pa >> 32);
        prdt[2] = 0;
        prdt[3] = len - 1;
        *out_n = 1;
        return;
    }
    uint32_t pos = 0, n = 0;
    while (pos < len) {
        uint32_t seg = len - pos < PRD_MAX_BYTES ? len - pos : PRD_MAX_BYTES;
        prdt[4 * n + 0] = (uint32_t)(pa + pos);
        prdt[4 * n + 1] = (uint32_t)((pa + pos) >> 32);
        prdt[4 * n + 2] = 0;
        prdt[4 * n + 3] = seg - 1;
        pos += seg;
        n++;
    }
    *out_n = n;
}

static inline void ufs_submit_slot(struct ufs_slot *s, const uint8_t upiu[32], uint32_t dw0, uint32_t n_prdt, int immediate_irq)
{
    ucd_write32(s->ucd, upiu, 32);
    volatile uint32_t *resp = s->ucd + (UCD_RESP_OFF / 4);
    /* Only first 4 dwords (16 bytes) are needed to clear response header before hardware writes it */
    resp[0] = 0; resp[1] = 0; resp[2] = 0; resp[3] = 0;

    s->utrd[0] = dw0 | ((immediate_irq || !ufs_iac_cfg) ? UTRD_INTR : 0u);
    s->utrd[1] = 0;
    s->utrd[2] = 0x0fu;
    s->utrd[3] = 0;
    s->utrd[4] = (uint32_t)s->ucd_pa;
    s->utrd[5] = (uint32_t)(s->ucd_pa >> 32);
    s->utrd[6] = ((UCD_RESP_OFF / 4) << 16) | (UCD_RESP_OFF / 4);
    s->utrd[7] = ((UCD_PRDT_OFF / 4) << 16) | n_prdt;

    wr_doorbell(hci, 1u << s->idx);
}

static int ufs_wait_slot(struct ufs_slot *s, int is_query, int allow_ua)
{
    uint32_t bit = 1u << s->idx;
    uint64_t t0 = 0;

    /* Adaptive spin: spin ONLY at low QD (<= ufs_spin_qd) to avoid 8-core CPU starvation at QD=8/16! */
    if (rd(hci, REG_DBR) & bit) {
        if (ufs_spin_us > 0 && os_atomic_load(&ufs_in_flight, relaxed) <= ufs_spin_qd) {
            t0 = now_ns();
            uint64_t spin_end = t0 + (uint64_t)ufs_spin_us * 1000ULL;
            while (rd(hci, REG_DBR) & bit) {
                if (now_ns() >= spin_end) break;
                __asm__ volatile("yield");
            }
        }
    }

    if (!(rd(hci, REG_DBR) & bit)) {
        os_atomic_inc(&stat_spin_hits, relaxed);
    } else {
        os_atomic_inc(&stat_sleeps, relaxed);
        if (!t0) t0 = now_ns();
        uint64_t deadline = t0 + 5000000000ULL;
        while (rd(hci, REG_DBR) & bit) {
            if (now_ns() >= deadline) {
                wr(hci, REG_CLR, ~bit);
                (void)wait_bits(hci, REG_DBR, bit, 0, 500000);
                printf("tb375fc-ufs: slot %u timeout dbr=0x%x is=0x%x hcs=0x%x\n",
                    s->idx, rd(hci, REG_DBR), rd(hci, REG_IS), rd(hci, REG_HCS));
                return ETIMEDOUT;
            }
            if (ufs_irq_ok) {
                boolean_t istate = ml_set_interrupts_enabled(FALSE);
                lck_spin_lock(&ufs_irq_lock);
                if (!(rd(hci, REG_DBR) & bit)) {
                    lck_spin_unlock(&ufs_irq_lock);
                    ml_set_interrupts_enabled(istate);
                    break;
                }
                ufs_wait_mask |= bit;
                assert_wait_timeout((event_t)&ufs_slots[s->idx], THREAD_UNINT, 2, 1000 * NSEC_PER_USEC);
                lck_spin_unlock(&ufs_irq_lock);
                ml_set_interrupts_enabled(istate);
                thread_block(THREAD_CONTINUE_NULL);

                if (os_atomic_load(&ufs_wait_mask, relaxed) & bit) {
                    istate = ml_set_interrupts_enabled(FALSE);
                    lck_spin_lock(&ufs_irq_lock);
                    ufs_wait_mask &= ~bit;
                    lck_spin_unlock(&ufs_irq_lock);
                    ml_set_interrupts_enabled(istate);
                }
            } else {
                uint64_t wake;
                nanoseconds_to_absolutetime(100000ULL, &wake);
                if (assert_wait_deadline_with_leeway((event_t)&ufs_slots[s->idx], THREAD_UNINT,
                    TIMEOUT_URGENCY_SYS_CRITICAL, mach_absolute_time() + wake, 0) == THREAD_WAITING)
                    thread_block(THREAD_CONTINUE_NULL);
            }
        }
    }

    __asm__ volatile("dsb ld" ::: "memory");
    uint32_t ocs = s->utrd[2] & 0xffu;
    volatile const uint8_t *resp = (volatile const uint8_t *)s->ucd + UCD_RESP_OFF;
    uint8_t expect_type = is_query ? 0x36u : 0x21u;
    uint8_t r0 = resp[0], r1 = resp[1], r2 = resp[2], r3 = resp[3], r6 = resp[6], r7 = resp[7];
    uint32_t resid = ((uint32_t)resp[12] << 24) | ((uint32_t)resp[13] << 16) |
                     ((uint32_t)resp[14] << 8) | resp[15];

    if (ocs != 0 || (r0 & 0x3fu) != expect_type || r3 != s->idx || r6 != 0) {
        if (rd(hci, REG_IS) & IS_UE) (void)absorb_uic_error(hci);
        printf("tb375fc-ufs: slot %u bad resp ocs=0x%x r0=0x%x r2=0x%x r3=0x%x r6=0x%x r7=0x%x\n",
            s->idx, ocs, r0, r2, r3, r6, r7);
        return EIO;
    }
    if (!is_query) {
        int ua = allow_ua && r7 == 0x02;
        if (r2 != UFS_RO_LUN || (r1 & 0x60) || resid != 0 || (r7 != 0 && !ua)) {
            if (rd(hci, REG_IS) & IS_UE) (void)absorb_uic_error(hci);
            printf("tb375fc-ufs: slot %u scsi err lun=%u fl=0x%x st=0x%x resid=%u sense=%02x/%02x/%02x\n",
                s->idx, r2, r1, r7, resid, resp[36] & 0x0f, resp[46], resp[47]);
            return EIO;
        }
    }
    return 0;
}

/* ---- SCSI command builders ---- */

static inline void make_read10(uint8_t upiu[32], uint8_t tag, uint32_t lba, uint32_t blocks)
{
    bzero(upiu, 32);
    upiu[0] = 0x01; upiu[1] = 0x40; upiu[2] = UFS_RO_LUN; upiu[3] = tag;
    put32be(upiu + 12, blocks * UFS_RO_BLOCK);
    upiu[16] = 0x28;
    put32be(upiu + 18, lba);
    upiu[23] = (uint8_t)(blocks >> 8);
    upiu[24] = (uint8_t)blocks;
}

static inline void make_write10(uint8_t upiu[32], uint8_t tag, uint32_t lba, uint32_t blocks, int fua)
{
    bzero(upiu, 32);
    upiu[0] = 0x01; upiu[1] = 0x20; upiu[2] = UFS_RO_LUN; upiu[3] = tag;
    put32be(upiu + 12, blocks * UFS_RO_BLOCK);
    upiu[16] = 0x2a;
    upiu[17] = fua ? 0x08 : 0x00;
    put32be(upiu + 18, lba);
    upiu[23] = (uint8_t)(blocks >> 8);
    upiu[24] = (uint8_t)blocks;
}

static inline void make_sync_cache10(uint8_t upiu[32], uint8_t tag)
{
    bzero(upiu, 32);
    upiu[0] = 0x01; upiu[1] = 0x00; upiu[2] = UFS_RO_LUN; upiu[3] = tag;
    upiu[16] = 0x35;
}

static inline void make_tur(uint8_t upiu[32], uint8_t tag)
{
    bzero(upiu, 32);
    upiu[0] = 0x01; upiu[1] = 0x00; upiu[2] = UFS_RO_LUN; upiu[3] = tag;
    upiu[16] = 0x00;
}

/* ---- Query UPIU for Write Booster ---- */

static int ufs_query_flag(uint8_t opcode, uint8_t idn, uint8_t index, uint8_t *val_out)
{
    int e = ufs_io_begin();
    if (e) return e;
    struct ufs_slot *s = ufs_slot_take(0, 1);
    if (!s) { ufs_io_end(); return ENXIO; }
    uint8_t upiu[32];
    bzero(upiu, 32);
    upiu[0] = 0x16;
    upiu[3] = (uint8_t)s->idx;
    upiu[5] = (opcode == 0x05) ? 0x01 : 0x81;
    upiu[12] = opcode;
    upiu[13] = idn;
    upiu[14] = index;
    ufs_submit_slot(s, upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, 1);
    e = ufs_wait_slot(s, 1, 0);
    if (!e && val_out) {
        volatile const uint8_t *resp = (volatile const uint8_t *)s->ucd + UCD_RESP_OFF;
        *val_out = resp[23] & 1u;
    }
    ufs_slot_give(s);
    ufs_io_end();
    return e;
}

static void ufs_probe_write_booster(void)
{
    uint8_t wb_en = 0, wb_h8 = 0;
    uint8_t idx = UFS_RO_LUN;
    int e1 = ufs_query_flag(0x05, 0x0e, idx, &wb_en);
    if (e1 != 0) { idx = 0; e1 = ufs_query_flag(0x05, 0x0e, idx, &wb_en); }
    int e2 = ufs_query_flag(0x05, 0x10, idx, &wb_h8);
    if (e1 == 0 && !wb_en) {
        if (ufs_query_flag(0x06, 0x0e, idx, NULL) == 0)
            (void)ufs_query_flag(0x05, 0x0e, idx, &wb_en);
    }
    if (e2 == 0 && !wb_h8) {
        if (ufs_query_flag(0x06, 0x10, idx, NULL) == 0)
            (void)ufs_query_flag(0x05, 0x10, idx, &wb_h8);
    }
    wb_probed = 1;
    wb_enabled_val = (e1 == 0) ? (int)wb_en : -1;
    wb_h8_flush_val = (e2 == 0) ? (int)wb_h8 : -1;
    printf("tb375fc-ufs: write-booster idx=%u wb_en=%d(e=%d) wb_flush_h8=%d(e=%d)\n",
        idx, wb_enabled_val, e1, wb_h8_flush_val, e2);
}

/* ---- Single-command physical DMA helper (for FR / screenshots / sync) ---- */

static int ufs_exec_phys_write(uint32_t lba, uint32_t blocks, uint64_t pa, int fua)
{
    if (!write_permitted(lba, blocks)) return EPERM;
    int e = ufs_io_begin();
    if (e) return e;
    struct ufs_slot *s = ufs_slot_take(0, 1);
    if (!s) { ufs_io_end(); return ENXIO; }
    uint32_t bytes = blocks * UFS_RO_BLOCK;
    uint32_t n_prdt = 0;
    for (unsigned attempt = 0; attempt < 3; attempt++) {
        uint32_t ue_before = uic_errors;
        uint8_t upiu[32];
        make_write10(upiu, (uint8_t)s->idx, lba, blocks, fua);
        build_contig_prdt(s, pa, bytes, &n_prdt);
        ufs_submit_slot(s, upiu, UTRD_CT_UFS | UTRD_DD_OUT, n_prdt, 1);
        e = ufs_wait_slot(s, 0, 0);
        if (!e || uic_errors == ue_before) break;
        os_atomic_inc(&retries, relaxed);
    }
    ufs_slot_give(s);
    ufs_io_end();
    return e;
}

static int ufs_sync_cache(void)
{
    uint64_t t0 = now_ns();
    int e = ufs_io_begin();
    if (e) return e;
    struct ufs_slot *s = ufs_slot_take(0, 1);
    if (!s) { ufs_io_end(); return ENXIO; }
    for (unsigned attempt = 0; attempt < 3; attempt++) {
        uint32_t ue_before = uic_errors;
        uint8_t upiu[32];
        make_sync_cache10(upiu, (uint8_t)s->idx);
        ufs_submit_slot(s, upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, 1);
        e = ufs_wait_slot(s, 0, 0);
        if (!e || uic_errors == ue_before) break;
        os_atomic_inc(&retries, relaxed);
    }
    ufs_slot_give(s);
    ufs_io_end();
    os_atomic_inc(&stat_syncs, relaxed);
    os_atomic_add(&stat_sync_ns, now_ns() - t0, relaxed);
    return e;
}

/* ---- Zero-Copy Pipelined SG Read/Write (for ro_strategy) ---- */

struct pipe_entry {
    struct ufs_slot *slot;
    vm_offset_t va;
    uint32_t lba;
    uint32_t blocks;
    uint32_t bytes;
    uint32_t skip;
    uint32_t take;
};

static int ufs_rw_direct_pipelined(uint32_t base_lba, uint64_t off, uint32_t len, caddr_t buf, int is_write, int fua)
{
    if ((off % UFS_RO_BLOCK) != 0 || (len % UFS_RO_BLOCK) != 0 || (((uintptr_t)buf) & 3u) != 0)
        return -1;

    uint32_t chunk_bytes = ufs_pipe_kb * 1024u;
    if (chunk_bytes < UFS_RO_BLOCK) chunk_bytes = UFS_RO_BLOCK;
    if (chunk_bytes > MAX_CMD_BYTES) chunk_bytes = MAX_CMD_BYTES;
    chunk_bytes &= ~(UFS_RO_BLOCK - 1u);

    uint32_t lba0 = base_lba + (uint32_t)(off / UFS_RO_BLOCK);
    uint32_t total_blocks = len / UFS_RO_BLOCK;
    if (is_write ? !write_permitted(lba0, total_blocks > DV_MAX_CHUNK ? DV_MAX_CHUNK : total_blocks)
                 : !read_permitted(lba0, total_blocks > MAX_CMD_BLOCKS ? MAX_CMD_BLOCKS : total_blocks))
        return EPERM;

    int e = ufs_io_begin();
    if (e) return e;

    if (is_write) CleanPoC_DcacheRegion((vm_offset_t)buf, len);
    else          FlushPoC_DcacheRegion((vm_offset_t)buf, len);

    uint64_t t0 = now_ns();

    /* Ultra-fast single-chunk path (covers all 4K..256K IOs without pipe_entry array) */
    if (len <= chunk_bytes) {
        struct ufs_slot *s = ufs_slot_take(0, 1);
        if (!s) { ufs_io_end(); return ENXIO; }
        uint32_t n_prdt = 0;
        if (build_sg_prdt(s, (vm_offset_t)buf, len, &n_prdt) != 0) {
            ufs_slot_give(s);
            ufs_io_end();
            return -1;
        }
        int imm = (os_atomic_load(&ufs_in_flight, relaxed) <= ufs_spin_qd);
        uint8_t upiu[32];
        if (is_write) make_write10(upiu, (uint8_t)s->idx, lba0, total_blocks, fua);
        else          make_read10(upiu, (uint8_t)s->idx, lba0, total_blocks);
        ufs_submit_slot(s, upiu, UTRD_CT_UFS | (is_write ? UTRD_DD_OUT : UTRD_DD_IN), n_prdt, imm);
        int r = ufs_wait_slot(s, 0, 0);
        if (r != 0) {
            for (unsigned attempt = 0; attempt < 2 && r != 0; attempt++) {
                ufs_submit_slot(s, upiu, UTRD_CT_UFS | (is_write ? UTRD_DD_OUT : UTRD_DD_IN), n_prdt, 1);
                r = ufs_wait_slot(s, 0, 0);
                os_atomic_inc(&retries, relaxed);
            }
        }
        if (r == 0 && !is_write) {
            inval_dcache_after_dma((vm_offset_t)buf, len);
            if (lba0 == UFS_RO_HEAD_LBA && ufs_ro_window_lba == UFS_RO_HEAD_LBA &&
                tb375fc_crc32((const uint8_t *)buf, UFS_RO_BLOCK) != expected_crc)
                r = EIO;
        }
        ufs_slot_give(s);
        uint64_t dt = now_ns() - t0;
        ufs_io_end();
        if (!r) {
            os_atomic_inc(&stat_zcopy, relaxed);
            if (is_write) {
                os_atomic_inc(&stat_writes, relaxed);
                os_atomic_add(&stat_write_bytes, len, relaxed);
                os_atomic_add(&stat_write_ns, dt, relaxed);
            } else {
                os_atomic_inc(&stat_reads, relaxed);
                os_atomic_add(&stat_read_bytes, len, relaxed);
                os_atomic_add(&stat_read_ns, dt, relaxed);
            }
        }
        return r;
    }

    /* Multi-chunk pipelined path (e.g. 512 KiB - 4 MiB across concurrent slots) */
    struct pipe_entry q[UFS_SLOTS];
    uint32_t head = 0, tail = 0, pos = 0;
    int error = 0;

    while ((pos < len && !error) || head != tail) {
        while (pos < len && !error && (tail - head) < UFS_SLOTS) {
            struct ufs_slot *s = ufs_slot_take(0, head == tail);
            if (!s) {
                if (head == tail) error = ENXIO;
                break;
            }
            uint32_t nbytes = len - pos < chunk_bytes ? len - pos : chunk_bytes;
            uint32_t nblk = nbytes / UFS_RO_BLOCK;
            uint32_t lba = base_lba + (uint32_t)((off + pos) / UFS_RO_BLOCK);
            if (is_write ? !write_permitted(lba, nblk) : !read_permitted(lba, nblk)) {
                ufs_slot_give(s);
                error = EPERM;
                break;
            }
            uint32_t n_prdt = 0;
            if (build_sg_prdt(s, (vm_offset_t)(buf + pos), nbytes, &n_prdt) != 0) {
                ufs_slot_give(s);
                if (head == tail && pos == 0) { ufs_io_end(); return -1; }
                error = EIO;
                break;
            }
            int imm = (pos + nbytes >= len) || (os_atomic_load(&ufs_in_flight, relaxed) <= ufs_spin_qd);
            uint8_t upiu[32];
            if (is_write) make_write10(upiu, (uint8_t)s->idx, lba, nblk, fua);
            else          make_read10(upiu, (uint8_t)s->idx, lba, nblk);
            ufs_submit_slot(s, upiu, UTRD_CT_UFS | (is_write ? UTRD_DD_OUT : UTRD_DD_IN), n_prdt, imm);

            struct pipe_entry *pe = &q[tail % UFS_SLOTS];
            pe->slot = s;
            pe->va = (vm_offset_t)(buf + pos);
            pe->lba = lba;
            pe->blocks = nblk;
            pe->bytes = nbytes;
            tail++;
            pos += nbytes;
        }
        if (head != tail) {
            struct pipe_entry *pe = &q[head % UFS_SLOTS];
            int r = ufs_wait_slot(pe->slot, 0, 0);
            if (r != 0) {
                for (unsigned attempt = 0; attempt < 2 && r != 0; attempt++) {
                    uint32_t n_prdt = 0;
                    if (build_sg_prdt(pe->slot, pe->va, pe->bytes, &n_prdt) != 0) break;
                    uint8_t upiu[32];
                    if (is_write) make_write10(upiu, (uint8_t)pe->slot->idx, pe->lba, pe->blocks, fua);
                    else          make_read10(upiu, (uint8_t)pe->slot->idx, pe->lba, pe->blocks);
                    ufs_submit_slot(pe->slot, upiu, UTRD_CT_UFS | (is_write ? UTRD_DD_OUT : UTRD_DD_IN), n_prdt, 1);
                    r = ufs_wait_slot(pe->slot, 0, 0);
                    os_atomic_inc(&retries, relaxed);
                }
            }
            if (r == 0 && !is_write) {
                inval_dcache_after_dma(pe->va, pe->bytes);
                if (pe->lba == UFS_RO_HEAD_LBA && ufs_ro_window_lba == UFS_RO_HEAD_LBA &&
                    tb375fc_crc32((const uint8_t *)pe->va, UFS_RO_BLOCK) != expected_crc)
                    r = EIO;
            }
            if (r != 0 && !error) error = r;
            ufs_slot_give(pe->slot);
            head++;
        }
    }

    uint64_t dt = now_ns() - t0;
    ufs_io_end();

    if (!error) {
        os_atomic_inc(&stat_zcopy, relaxed);
        if (is_write) {
            os_atomic_inc(&stat_writes, relaxed);
            os_atomic_add(&stat_write_bytes, len, relaxed);
            os_atomic_add(&stat_write_ns, dt, relaxed);
        } else {
            os_atomic_inc(&stat_reads, relaxed);
            os_atomic_add(&stat_read_bytes, len, relaxed);
            os_atomic_add(&stat_read_ns, dt, relaxed);
        }
    }
    return error;
}

/* ---- Pipelined Bounce Read (for uio character device & unaligned block reads) ---- */

static int ufs_read_bounce_pipelined(uint32_t base_lba, uint64_t off, uint32_t len, caddr_t dst, struct uio *uio)
{
    int e = ufs_io_begin();
    if (e) return e;

    uint64_t t0 = now_ns();
    struct pipe_entry q[BOUNCE_SLOTS];
    uint32_t head = 0, tail = 0;
    uint32_t rem = len;
    int error = 0;

    while ((rem > 0 && !error) || head != tail) {
        while (rem > 0 && !error && (tail - head) < BOUNCE_SLOTS) {
            struct ufs_slot *s = ufs_slot_take(1, head == tail);
            if (!s) {
                if (head == tail) error = ENXIO;
                break;
            }
            uint32_t lba = base_lba + (uint32_t)(off / UFS_RO_BLOCK);
            uint32_t skip = (uint32_t)(off % UFS_RO_BLOCK);
            uint32_t nblk = (skip + rem + UFS_RO_BLOCK - 1u) / UFS_RO_BLOCK;
            uint32_t max_blk = s->bounce_cap / UFS_RO_BLOCK;
            if (nblk > max_blk) nblk = max_blk;
            uint32_t wend = (base_lba == ufs_data_lba && ufs_data_blocks)
                ? (ufs_data_lba + ufs_data_blocks) : (ufs_ro_window_lba + ufs_ro_window_blocks);
            if (lba >= wend) nblk = 1;
            else if (wend - lba < nblk) nblk = wend - lba;
            if (!read_permitted(lba, nblk)) {
                ufs_slot_give(s);
                error = EPERM;
                break;
            }
            uint32_t take = nblk * UFS_RO_BLOCK - skip;
            if (take > rem) take = rem;
            uint32_t nbytes = nblk * UFS_RO_BLOCK;
            FlushPoC_DcacheRegion((vm_offset_t)s->bounce, nbytes);

            int imm = (os_atomic_load(&ufs_in_flight, relaxed) <= ufs_spin_qd);
            uint8_t upiu[32];
            uint32_t n_prdt = 0;
            make_read10(upiu, (uint8_t)s->idx, lba, nblk);
            build_contig_prdt(s, s->bounce_pa, nbytes, &n_prdt);
            ufs_submit_slot(s, upiu, UTRD_CT_UFS | UTRD_DD_IN, n_prdt, imm);

            struct pipe_entry *pe = &q[tail % BOUNCE_SLOTS];
            pe->slot = s;
            pe->lba = lba;
            pe->blocks = nblk;
            pe->bytes = nbytes;
            pe->skip = skip;
            pe->take = take;
            tail++;
            off += take;
            rem -= take;
        }
        if (head != tail) {
            struct pipe_entry *pe = &q[head % BOUNCE_SLOTS];
            int r = ufs_wait_slot(pe->slot, 0, 0);
            if (r == 0) {
                inval_dcache_after_dma((vm_offset_t)pe->slot->bounce, pe->bytes);
                if (pe->lba == UFS_RO_HEAD_LBA && ufs_ro_window_lba == UFS_RO_HEAD_LBA &&
                    tb375fc_crc32(pe->slot->bounce, UFS_RO_BLOCK) != expected_crc)
                    r = EIO;
                if (r == 0 && !error) {
                    if (uio) r = uiomove((caddr_t)pe->slot->bounce + pe->skip, (int)pe->take, uio);
                    else { bcopy(pe->slot->bounce + pe->skip, dst, pe->take); dst += pe->take; }
                }
            }
            if (r != 0 && !error) error = r;
            ufs_slot_give(pe->slot);
            head++;
        }
    }

    uint64_t dt = now_ns() - t0;
    ufs_io_end();

    if (!error) {
        os_atomic_inc(&stat_bounce_used, relaxed);
        os_atomic_inc(&stat_reads, relaxed);
        os_atomic_add(&stat_read_bytes, len, relaxed);
        os_atomic_add(&stat_read_ns, dt, relaxed);
    }
    return error;
}

/* ---- Bounce / RMW Write ---- */

static int ufs_write_bounce(uint64_t off, uint32_t len, caddr_t src, struct uio *uio, int fua)
{
    int e = ufs_io_begin();
    if (e) return e;
    uint64_t t0 = now_ns();
    int error = 0;
    uint32_t done = 0;

    while (done < len && !error) {
        struct ufs_slot *s = ufs_slot_take(1, 1);
        if (!s) { error = ENXIO; break; }
        uint32_t lba = dv_lba + (uint32_t)(off / UFS_RO_BLOCK);
        uint32_t in = (uint32_t)(off % UFS_RO_BLOCK);
        uint32_t rem = len - done;
        uint32_t nblk = 1, take;
        if (in || rem < UFS_RO_BLOCK) {
            take = UFS_RO_BLOCK - in;
            if (take > rem) take = rem;
            FlushPoC_DcacheRegion((vm_offset_t)s->bounce, UFS_RO_BLOCK);
            uint8_t upiu[32];
            uint32_t n_prdt = 0;
            make_read10(upiu, (uint8_t)s->idx, lba, 1);
            build_contig_prdt(s, s->bounce_pa, UFS_RO_BLOCK, &n_prdt);
            ufs_submit_slot(s, upiu, UTRD_CT_UFS | UTRD_DD_IN, n_prdt, 1);
            error = ufs_wait_slot(s, 0, 0);
            if (error) { ufs_slot_give(s); break; }
            FlushPoC_DcacheRegion((vm_offset_t)s->bounce, UFS_RO_BLOCK);
            os_atomic_inc(&stat_write_rmw, relaxed);
        } else {
            uint32_t max_blk = s->bounce_cap / UFS_RO_BLOCK;
            nblk = rem / UFS_RO_BLOCK;
            if (nblk > max_blk) nblk = max_blk;
            take = nblk * UFS_RO_BLOCK;
            in = 0;
        }
        if (!write_permitted(lba, nblk)) { ufs_slot_give(s); error = EPERM; break; }
        if (uio) error = uiomove((caddr_t)s->bounce + in, (int)take, uio);
        else { bcopy(src + done, s->bounce + in, take); }
        if (error) { ufs_slot_give(s); break; }

        uint32_t nbytes = nblk * UFS_RO_BLOCK;
        CleanPoC_DcacheRegion((vm_offset_t)s->bounce, nbytes);
        uint8_t upiu[32];
        uint32_t n_prdt = 0;
        make_write10(upiu, (uint8_t)s->idx, lba, nblk, fua);
        build_contig_prdt(s, s->bounce_pa, nbytes, &n_prdt);
        ufs_submit_slot(s, upiu, UTRD_CT_UFS | UTRD_DD_OUT, n_prdt, 1);
        error = ufs_wait_slot(s, 0, 0);
        ufs_slot_give(s);
        off += take;
        done += take;
    }

    uint64_t dt = now_ns() - t0;
    ufs_io_end();
    if (!error) {
        os_atomic_inc(&stat_bounce_used, relaxed);
        os_atomic_inc(&stat_writes, relaxed);
        os_atomic_add(&stat_write_bytes, len, relaxed);
        os_atomic_add(&stat_write_ns, dt, relaxed);
    }
    return error;
}

/* ---- BSD block/char device interface ---- */

#define DV_BYTES ((uint64_t)dv_blocks * UFS_RO_BLOCK)
static int dv_on(dev_t dev) { return minor(dev) == 1 && ready && ufs_data_blocks == dv_blocks; }

static int ro_open(dev_t dev, int flags, __unused int type, __unused proc_t p)
{
    if (dv_on(dev)) return 0;
    if (minor(dev) || !ready) return ENXIO;
    return (flags & FWRITE) ? EROFS : 0;
}
static int ro_close(__unused dev_t d, __unused int f, __unused int t, __unused proc_t p) { return 0; }

static void ro_strategy(buf_t bp)
{
    uint32_t n = buf_count(bp);
    daddr64_t block = buf_blkno(bp);
    int error = 0;
    caddr_t dst;
    buf_setresid(bp, n);

    if (dv_on(buf_device(bp))) {
        int fl = buf_flags(bp);
        uint64_t at = (uint64_t)block * dv_bsize;
        if ((fl & B_PHYS) && !(fl & B_CLUSTER)) error = EINVAL;
        else if (block < 0 || at > DV_BYTES || n > DV_BYTES - at) error = EINVAL;
        if (error || !n) goto done;
        error = buf_map(bp, &dst);
        if (error) goto done;
        int is_write = !(fl & B_READ);
        int fua = ufs_fua_mode ? 1 : 0;
        error = ufs_rw_direct_pipelined(dv_lba, at, n, dst, is_write, fua);
        if (error < 0) {
            error = is_write ? ufs_write_bounce(at, n, dst, NULL, fua)
                             : ufs_read_bounce_pipelined(dv_lba, at, n, dst, NULL);
        }
        if (!error) buf_setresid(bp, 0);
        buf_unmap(bp);
        goto done;
    }

    if (!ready || minor(buf_device(bp))) error = ENXIO;
    else if (!(buf_flags(bp) & B_READ)) error = EROFS;
    else if (buf_flags(bp) & B_PHYS) error = EINVAL;
    else if (block < 0 || (uint64_t)block > win_bytes / DEV_BSIZE ||
             n > win_bytes - (uint64_t)block * DEV_BSIZE) error = EINVAL;
    if (error || !n) goto done;
    error = buf_map(bp, &dst);
    if (error) goto done;
    {
        uint64_t at = (uint64_t)block * DEV_BSIZE;
        error = ufs_rw_direct_pipelined(ufs_ro_window_lba, at, n, dst, 0, 0);
        if (error < 0)
            error = ufs_read_bounce_pipelined(ufs_ro_window_lba, at, n, dst, NULL);
    }
    if (!error) buf_setresid(bp, 0);
    buf_unmap(bp);

done:
    if (error) buf_seterror(bp, error);
    buf_biodone(bp);
}

static int ro_ioctl(dev_t dev, u_long cmd, caddr_t out, __unused int f, __unused proc_t p)
{
    int is_dv = dv_on(dev);
    if (!is_dv && (!ready || minor(dev))) return ENXIO;
    uint32_t bsize = is_dv ? dv_bsize : DEV_BSIZE;
    uint64_t total_bytes = is_dv ? DV_BYTES : win_bytes;
    uint64_t max_io = (4u << 20);

    switch (cmd) {
    case DKIOCGETBLOCKSIZE: *(uint32_t *)out = bsize; return 0;
    case DKIOCSETBLOCKSIZE:
        if (is_dv) {
            if (*(uint32_t *)out != DEV_BSIZE && *(uint32_t *)out != UFS_RO_BLOCK) return EINVAL;
            dv_bsize = *(uint32_t *)out;
            return 0;
        }
        return (*(uint32_t *)out == DEV_BSIZE) ? 0 : EINVAL;
    case DKIOCGETPHYSICALBLOCKSIZE: *(uint32_t *)out = UFS_RO_BLOCK; return 0;
    case DKIOCGETBLOCKCOUNT: *(uint64_t *)out = total_bytes / bsize; return 0;
    case DKIOCISWRITABLE: *(uint32_t *)out = is_dv ? 1u : 0u; return 0;
    case DKIOCISSOLIDSTATE: *(uint32_t *)out = 1u; return 0;
    case DKIOCGETFEATURES: *(uint32_t *)out = 0u; return 0;
    case DKIOCGETCOMMANDPOOLSIZE: *(uint32_t *)out = ufs_nslots; return 0;
    case DKIOCGETMAXBLOCKCOUNTREAD: *(uint64_t *)out = max_io / bsize; return 0;
    case DKIOCGETMAXBLOCKCOUNTWRITE: *(uint64_t *)out = is_dv ? (max_io / bsize) : 0ULL; return 0;
    case DKIOCGETMAXBYTECOUNTREAD: *(uint64_t *)out = max_io; return 0;
    case DKIOCGETMAXBYTECOUNTWRITE: *(uint64_t *)out = is_dv ? max_io : 0ULL; return 0;
    case DKIOCGETMAXSEGMENTCOUNTREAD: *(uint64_t *)out = UCD_MAX_PRDT; return 0;
    case DKIOCGETMAXSEGMENTCOUNTWRITE: *(uint64_t *)out = is_dv ? UCD_MAX_PRDT : 0ULL; return 0;
    case DKIOCGETMAXSEGMENTBYTECOUNTREAD: *(uint64_t *)out = max_io; return 0;
    case DKIOCGETMAXSEGMENTBYTECOUNTWRITE: *(uint64_t *)out = is_dv ? max_io : 0ULL; return 0;
    case DKIOCGETMINSEGMENTALIGNMENTBYTECOUNT: *(uint64_t *)out = 4ULL; return 0;
    case DKIOCGETMAXSEGMENTADDRESSABLEBITCOUNT: *(uint64_t *)out = 64ULL; return 0;
    case DKIOCSYNCHRONIZE:
    case DKIOCSYNCHRONIZECACHE:
        return is_dv ? ufs_sync_cache() : 0;
    default:
        return ENOTTY;
    }
}

static int ro_size(dev_t d)
{
    if (dv_on(d)) return (int)dv_bsize;
    return ready ? (int)(win_bytes / DEV_BSIZE) : -1;
}

static int ro_read(dev_t d, struct uio *u, __unused int f)
{
    off_t off = uio_offset(u);
    user_ssize_t n = uio_resid(u);
    if (dv_on(d)) {
        if (off < 0 || (uint64_t)off > DV_BYTES || n < 0 || (uint64_t)n > DV_BYTES - (uint64_t)off) return EINVAL;
        return n ? ufs_read_bounce_pipelined(dv_lba, (uint64_t)off, (uint32_t)n, NULL, u) : 0;
    }
    if (!ready || minor(d)) return ENXIO;
    if (off < 0 || (uint64_t)off > win_bytes || n < 0 || (uint64_t)n > win_bytes - (uint64_t)off) return EINVAL;
    return n ? ufs_read_bounce_pipelined(ufs_ro_window_lba, (uint64_t)off, (uint32_t)n, NULL, u) : 0;
}

static int ro_write(dev_t d, struct uio *u, __unused int f)
{
    off_t off = uio_offset(u);
    user_ssize_t n = uio_resid(u);
    if (!dv_on(d)) return EROFS;
    if (off < 0 || (uint64_t)off > DV_BYTES || n < 0 || (uint64_t)n > DV_BYTES - (uint64_t)off) return EINVAL;
    return n ? ufs_write_bounce((uint64_t)off, (uint32_t)n, NULL, u, ufs_fua_mode ? 1 : 0) : 0;
}

static const struct bdevsw ro_bdev = {
    .d_open = ro_open, .d_close = ro_close, .d_strategy = ro_strategy, .d_ioctl = ro_ioctl,
    .d_dump = eno_dump, .d_psize = ro_size, .d_type = D_DISK,
};
static const struct cdevsw ro_cdev = {
    .d_open = ro_open, .d_close = ro_close, .d_read = ro_read, .d_write = ro_write,
    .d_ioctl = ro_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_ttys = NULL,
    .d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat,
    .d_reserved_1 = eno_getc, .d_reserved_2 = eno_putc, .d_type = D_DISK,
};

/* ---- Flight recorder & Screenshots ---- */

struct tb_loader_live {
    uint64_t magic, heartbeat;
    const char *log;
    const uint32_t *log_len, *log_ring_at;
    const bool *log_wrapped;
    uint64_t log_head, log_ring;
};
extern struct tb_loader_live loader_live;

static void fr_flush(void)
{
    const struct tb_loader_live *l = &loader_live;
    if (!ready || ufs_quiescing || ufs_stop_workers || !l->log || !l->log_len || !l->log_ring_at || !l->log_wrapped) return;
    static const char marker[] = "\n--- kernel message buffer ---\n";
    struct msgbuf *mb = msgbufp;
    unsigned kernel_take = 0, kernel_at = 0, kernel_size = 0;
    if (mb && mb->msg_magic == MSG_MAGIC && mb->msg_size > 0 &&
        mb->msg_bufc && mb->msg_bufx >= 0 && mb->msg_bufx <= mb->msg_size) {
        kernel_size = (unsigned)mb->msg_size;
        kernel_at = (unsigned)mb->msg_bufx % kernel_size;
        kernel_take = kernel_size < 8192 ? kernel_size : 8192;
    }
    unsigned cap = sizeof(fr_buf) - 64 - kernel_take - (sizeof(marker) - 1), take = 0;
    bzero(fr_buf, sizeof(fr_buf));
    if (!*l->log_wrapped) {
        unsigned len = *l->log_len;
        take = cap < len ? cap : len;
        for (unsigned i = 0; i < take; i++) fr_buf[64 + i] = (uint8_t)l->log[len - take + i];
    } else {
        unsigned ring = (unsigned)l->log_ring, at = *l->log_ring_at;
        take = cap < ring ? cap : ring;
        for (unsigned i = 0; i < take; i++)
            fr_buf[64 + i] = (uint8_t)l->log[l->log_head + (at + ring - take + i) % ring];
    }
    bcopy(marker, fr_buf + 64 + take, sizeof(marker) - 1);
    take += sizeof(marker) - 1;
    for (unsigned i = 0; i < kernel_take; i++)
        fr_buf[64 + take + i] = (uint8_t)mb->msg_bufc[(kernel_at + kernel_size - kernel_take + i) % kernel_size];
    take += kernel_take;
    for (unsigned i = 0; i < take; i++) if (!fr_buf[64 + i]) fr_buf[64 + i] = ' ';
    uint64_t now = now_ns();
    put32be(fr_buf, FR_MAGIC); put32be(fr_buf + 4, 1); put32be(fr_buf + 8, ++fr_seq); put32be(fr_buf + 12, take);
    put32be(fr_buf + 16, (uint32_t)(now / 1000000)); put32be(fr_buf + 20, tb375fc_crc32(fr_buf + 64, take));
    CleanPoC_DcacheRegion((vm_offset_t)fr_buf, sizeof(fr_buf));
    int e = ufs_exec_phys_write(FR_LBA, FR_BLOCKS, kvtophys((vm_offset_t)fr_buf), 0);
    if (e) { if (fr_errors++ < 4) printf("tb375fc-ufs: flight-recorder write error %d\n", e); }
    else fr_writes++;
}

static void fr_thread(__unused void *param, __unused wait_result_t wr_arg)
{
    ufs_fr_worker_alive = 1;
    while (!ufs_stop_workers && !ufs_quiescing) {
        if (ufs_auto_hib) { IOSleep(200); continue; }
        IOSleep(500);
        if (ufs_stop_workers || ufs_quiescing) break;
        fr_flush();
    }
    ufs_fr_worker_alive = 0;
}

static void shot_take(uint32_t tag)
{
    uint64_t frame_pa = shot_pa;
    int scanout_held = (tb375fc_scanout_capture_begin && tb375fc_scanout_capture_end) ?
        tb375fc_scanout_capture_begin(&frame_pa) : 0;
    uint32_t slot = shot_seq % shot_slots, base = MRD_LBA + slot * (shot_blocks + 1);
    uint64_t t0 = now_ns();
    bzero(shot_hdr, sizeof(shot_hdr));
    CleanPoC_DcacheRegion((vm_offset_t)shot_hdr, sizeof(shot_hdr));
    int e = ufs_exec_phys_write(base, 1, kvtophys((vm_offset_t)shot_hdr), 0);
    for (uint32_t off = 0; !e && off < shot_blocks; off += SHOT_CHUNK) {
        uint32_t n = (shot_blocks - off < SHOT_CHUNK) ? (shot_blocks - off) : SHOT_CHUNK;
        __asm__ volatile("dsb sy" ::: "memory");
        e = ufs_exec_phys_write(base + 1 + off, n, frame_pa + (uint64_t)off * UFS_RO_BLOCK, 0);
    }
    uint32_t ms = (uint32_t)((now_ns() - t0) / 1000000);
    if (!e) {
        put32be(shot_hdr, SHOT_MAGIC); put32be(shot_hdr + 4, 1); put32be(shot_hdr + 8, shot_seq);
        put32be(shot_hdr + 12, (uint32_t)(t0 / 1000000)); put32be(shot_hdr + 16, shot_w);
        put32be(shot_hdr + 20, shot_h); put32be(shot_hdr + 24, shot_stride); put32be(shot_hdr + 28, shot_blocks);
        put32be(shot_hdr + 32, ms); put32be(shot_hdr + 36, (uint32_t)frame_pa); put32be(shot_hdr + 40, (uint32_t)(frame_pa >> 32));
        put32be(shot_hdr + 48, tag);
        CleanPoC_DcacheRegion((vm_offset_t)shot_hdr, sizeof(shot_hdr));
        e = ufs_exec_phys_write(base, 1, kvtophys((vm_offset_t)shot_hdr), 1);
    }
    printf("tb375fc-shot: seq=%u slot=%u lba=%u blocks=%u ms=%u error=%d tag=%u\n",
        shot_seq, slot, base, shot_blocks, ms, e, tag);
    shot_seq++;
    if (scanout_held) tb375fc_scanout_capture_end();
}

static int sysctl_tbshot_now(__unused struct sysctl_oid *oidp, __unused void *arg1, __unused int arg2, struct sysctl_req *req)
{
    int tag = 0, error = sysctl_handle_int(oidp, &tag, 0, req);
    if (error || !req->newptr) return error;
    if (!shot_slots || !ready) {
        printf("tb375fc-shot: request tag=%d refused why=%s\n", tag, shot_slots ? "not-ready" : shot_why);
        return ENXIO;
    }
    lck_mtx_lock(&shot_mtx);
    shot_take((uint32_t)tag);
    lck_mtx_unlock(&shot_mtx);
    tb375fc_framebuffer_report();
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, tbshot_now, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_tbshot_now, "I",
    "TB375FC: write a tag to take one screenshot now");

static void shot_thread(__unused void *param, __unused wait_result_t wr_arg)
{
    for (;;) {
        IOSleep(shot_every * 1000);
        if (ufs_quiescing || ufs_stop_workers) continue;
        if (!shot_slots) printf("tb375fc-shot: disabled why=%s\n", shot_why);
        else if (ready) { lck_mtx_lock(&shot_mtx); shot_take(0); lck_mtx_unlock(&shot_mtx); }
    }
}

static void shot_init(void)
{
    DTEntry entry;
    const uint64_t *reg; const uint32_t *val; unsigned size;
    thread_t th;
    if (!PE_parse_boot_argn("tbshot", &shot_every, sizeof(shot_every)) || !shot_every) return;
    const char *why = "fbcon-node";
    uint64_t limit = 0;
    if (SecureDTFindEntry("name", "tb375fc-fbcon", &entry) == kSuccess &&
        SecureDTGetProperty(entry, "reg", (void const **)&reg, &size) == kSuccess && size >= 16) {
        shot_pa = reg[0]; limit = reg[1];
        if (SecureDTGetProperty(entry, "width", (void const **)&val, &size) == kSuccess) shot_w = *val;
        if (SecureDTGetProperty(entry, "height", (void const **)&val, &size) == kSuccess) shot_h = *val;
        if (SecureDTGetProperty(entry, "stride", (void const **)&val, &size) == kSuccess) shot_stride = *val;
    } else if (PE_state.bootArgs) {
        const boot_args *ba = (const boot_args *)PE_state.bootArgs;
        why = "boot-video";
        shot_pa = ba->Video.v_baseAddr; shot_w = (uint32_t)ba->Video.v_width;
        shot_h = (uint32_t)ba->Video.v_height; shot_stride = (uint32_t)ba->Video.v_rowBytes;
        limit = (uint64_t)shot_stride * shot_h;
        if (ba->Video.v_depth != 32) goto bad;
    } else goto bad;
    why = "geometry";
    if (!shot_pa || (shot_pa & 4095) || !shot_w || !shot_h || shot_stride < shot_w * 4 ||
        (uint64_t)shot_stride * shot_h > limit) goto bad;
    shot_blocks = (uint32_t)(((uint64_t)shot_stride * shot_h + UFS_RO_BLOCK - 1) / UFS_RO_BLOCK);
    shot_slots = MRD_BLOCKS / (shot_blocks + 1);
    why = "slots";
    if (!shot_slots) goto bad;
    why = "thread";
    if (kernel_thread_start_priority(shot_thread, NULL, 80, &th) != KERN_SUCCESS) goto bad;
    thread_deallocate(th);
    shot_why = "ok";
    printf("tb375fc-shot: every %u s, fb pa=0x%llx %ux%u stride %u, %u slots x %u blocks at mrdump LBA %u\n",
        shot_every, shot_pa, shot_w, shot_h, shot_stride, shot_slots, shot_blocks + 1, MRD_LBA);
    return;
bad:
    shot_slots = 0; shot_why = why;
    printf("tb375fc-shot: disabled why=%s\n", why);
}

/* ---- Sysctls (diagnostics & live tunables) ---- */

static int ufs_hib_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    int value = ufs_mtcmos_off ? 4 : (ufs_sram_off ? 3 : (ufs_hib_state ? (ufs_refclk_off ? 1 : 2) : 0));
    int r = sysctl_handle_int(oidp, &value, 0, req);
    if (r || !req->newptr) return r;
    if (value < 0 || value > 4) return EINVAL;
    if (!ready || !hci) return ENXIO;
    ufs_cg_map_once();
    lck_mtx_lock(&ufs_pm_lock);
    int rc = 0;
    if (value == 0) {
        rc = ufs_hib_exit_locked(hci);
        os_atomic_and(&ufs_pm_state, ~PM_SLEEPING, release);
    } else if (os_atomic_cmpxchg(&ufs_pm_state, 0u, PM_SLEEPING, acq_rel)) {
        rc = ufs_hib_enter_locked(hci, value);
        if (rc != 0) os_atomic_store(&ufs_pm_state, 0u, release);
    } else {
        rc = -EBUSY;
    }
    uint32_t hcs = (!ufs_mtcmos_off && !ufs_cg_off) ? rd(hci, REG_HCS) : 0xdead0000u;
    uint32_t ref = (!ufs_mtcmos_off && !ufs_cg_off) ? rd(hci, REG_REFCLK_CTRL) : 0xdead0000u;
    lck_mtx_unlock(&ufs_pm_lock);
    printf("tb375fc-ufs: hib req=%d rc=%d state=%d ref=%d sram=%d cg=%d hcs=0x%x refclk=0x%x enters=%u exits=%u errs=%u\n",
        value, rc, ufs_hib_state, ufs_refclk_off, ufs_sram_off, ufs_cg_off, hcs, ref, ufs_hib_enters, ufs_hib_exits, ufs_hib_errs);
    return rc ? EIO : 0;
}
SYSCTL_PROC(_kern, OID_AUTO, tbufs_hib, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, ufs_hib_sysctl, "I", "UFS HIBERN8: 0=active, 1=hib+refclk, 2=hib_only, 3=+sram+cg");

static char ufs_hib_buf[256];
static int ufs_hib_stat_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    int ok = (hci && !ufs_mtcmos_off && !ufs_cg_off);
    snprintf(ufs_hib_buf, sizeof(ufs_hib_buf),
        "state=%d ref=%d sram=%d cg=%d auto=%d awake=%d idle_ms=%u/%u enters=%u exits=%u errs=%u last=%d hcs=0x%x refclk=0x%x",
        ufs_hib_state, ufs_refclk_off, ufs_sram_off, ufs_cg_off, ufs_auto_hib, ufs_display_awake,
        ufs_hib_idle_ms, ufs_hib_sleep_idle_ms, ufs_hib_enters, ufs_hib_exits, ufs_hib_errs, ufs_hib_last_err,
        ok ? rd(hci, REG_HCS) : 0xdead0000u, ok ? rd(hci, REG_REFCLK_CTRL) : 0xdead0000u);
    return SYSCTL_OUT(req, ufs_hib_buf, strlen(ufs_hib_buf) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, tbufs_hib_stat, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, ufs_hib_stat_sysctl, "A", "UFS HIBERN8 statistics");

static char ufs_stat_buf[384];
static int ufs_stat_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
    uint32_t mux = topck_va ? ((rd(topck_va, TOPCK_CFG10) >> 24) & 7u) : 99u;
    uint64_t r_mbps = stat_read_ns ? (stat_read_bytes * 1000ULL / stat_read_ns) : 0;
    uint64_t w_mbps = stat_write_ns ? (stat_write_bytes * 1000ULL / stat_write_ns) : 0;
    snprintf(ufs_stat_buf, sizeof(ufs_stat_buf),
        "slots=%u max_qd=%u irq=%d(n=%llu,wake=%llu,spin=%llu,slp=%llu,iac=0x%x) "
        "rd=%llu(%lluMiB,%lluMB/s) wr=%llu(%lluMiB,%lluMB/s,rmw=%llu) sync=%llu(%llums) "
        "zcopy=%llu bnc=%llu uic=%u ret=%u wb=%d/%d mux=%u",
        ufs_nslots, ufs_max_in_flight, ufs_irq_ok, stat_irq_cnt, stat_irq_wakes, stat_spin_hits, stat_sleeps,
        ufs_iac_cfg, stat_reads, stat_read_bytes >> 20, r_mbps,
        stat_writes, stat_write_bytes >> 20, w_mbps, stat_write_rmw,
        stat_syncs, stat_sync_ns / 1000000ULL,
        stat_zcopy, stat_bounce_used, uic_errors, retries, wb_enabled_val, wb_h8_flush_val, mux);
    return SYSCTL_OUT(req, ufs_stat_buf, strlen(ufs_stat_buf) + 1);
}
SYSCTL_PROC(_kern, OID_AUTO, tbufs_stat, CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED,
    NULL, 0, ufs_stat_sysctl, "A", "TB375FC UFS performance statistics");

static int ufs_iac_sysctl SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    uint32_t val = ufs_iac_cfg;
    int r = sysctl_handle_int(oidp, &val, 0, req);
    if (r || !req->newptr) return r;
    ufs_iac_cfg = val;
    if (ready && hci && !ufs_hib_state && !ufs_cg_off) {
        lck_mtx_lock(&ufs_pm_lock);
        if (!ufs_hib_state && !ufs_cg_off) ufs_apply_iac(hci);
        lck_mtx_unlock(&ufs_pm_lock);
    }
    return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, tbufs_iac, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED,
    NULL, 0, ufs_iac_sysctl, "I", "UTRIACR aggregation: (count<<8)|timeout_40us, 0=off");

SYSCTL_INT(_kern, OID_AUTO, tbufs_auto_hib, CTLFLAG_RW | CTLFLAG_LOCKED,
    (int *)&ufs_auto_hib, 0, "Auto UFS L3 level (0=off, 3=hib+refclk+sram+cg)");
SYSCTL_UINT(_kern, OID_AUTO, tbufs_hib_idle_ms, CTLFLAG_RW | CTLFLAG_LOCKED,
    &ufs_hib_idle_ms, 0, "Idle ms before UFS L3 while screen awake");
SYSCTL_UINT(_kern, OID_AUTO, tbufs_hib_sleep_idle_ms, CTLFLAG_RW | CTLFLAG_LOCKED,
    &ufs_hib_sleep_idle_ms, 0, "Idle ms before UFS L3 while screen off");
SYSCTL_UINT(_kern, OID_AUTO, tbufs_spin_us, CTLFLAG_RW | CTLFLAG_LOCKED,
    &ufs_spin_us, 0, "Short spin us before sleeping on UFS completion IRQ");
SYSCTL_UINT(_kern, OID_AUTO, tbufs_spin_qd, CTLFLAG_RW | CTLFLAG_LOCKED,
    &ufs_spin_qd, 0, "Max in-flight QD that spins (above this sleeps immediately on IRQ)");
SYSCTL_UINT(_kern, OID_AUTO, tbufs_pipe_kb, CTLFLAG_RW | CTLFLAG_LOCKED,
    &ufs_pipe_kb, 0, "Pipelined SG chunk size in KiB (default 256)");
SYSCTL_UINT(_kern, OID_AUTO, tbufs_fua, CTLFLAG_RW | CTLFLAG_LOCKED,
    &ufs_fua_mode, 0, "Force FUA on every tbdata0 write (0=cached+SYNCHRONIZE_CACHE, 1=FUA)");

/* ---- UniPro HS-G4 x2 Rate B link power mode change ---- */

static int dme_get(uintptr_t b, unsigned op, unsigned attr, uint32_t *out)
{
    uint64_t start = now_ns();
    while (!(rd(b, REG_HCS) & HCS_UCRDY)) if (now_ns() - start > 100000000ULL) return -1;
    wr(b, REG_IS, IS_UCCS);
    wr(b, REG_UICARG1, attr << 16); wr(b, REG_UICARG2, 0); wr(b, REG_UICARG3, 0);
    wr(b, REG_UICCMD, op);
    start = now_ns();
    while (!(rd(b, REG_IS) & IS_UCCS)) if (now_ns() - start > 100000000ULL) return -2;
    uint32_t result = rd(b, REG_UICARG2) & 255u;
    *out = rd(b, REG_UICARG3);
    wr(b, REG_IS, IS_UCCS);
    return (int)result;
}

static int dme_set(uintptr_t b, unsigned attr, uint32_t value)
{
    uint64_t start = now_ns();
    while (!(rd(b, REG_HCS) & HCS_UCRDY)) if (now_ns() - start > 100000000ULL) return -1;
    wr(b, REG_IS, IS_UCCS);
    wr(b, REG_UICARG1, attr << 16); wr(b, REG_UICARG2, 0); wr(b, REG_UICARG3, value);
    wr(b, REG_UICCMD, 2);
    start = now_ns();
    while (!(rd(b, REG_IS) & IS_UCCS)) if (now_ns() - start > 100000000ULL) return -2;
    int result = (int)(rd(b, REG_UICARG2) & 255u);
    wr(b, REG_IS, IS_UCCS);
    return result;
}

static int change_pwr_mode(uintptr_t b, uint32_t mode)
{
    wr(b, REG_IS, IS_UPMS);
    int e = dme_set(b, 0x1571, mode);
    if (e) return 100 + e;
    uint64_t start = now_ns();
    while (!(rd(b, REG_IS) & IS_UPMS)) if (now_ns() - start > 500000000ULL) return -3;
    wr(b, REG_IS, IS_UPMS);
    uint32_t upmcrs = (rd(b, REG_HCS) >> 8) & 7u;
    return upmcrs == 1 ? 0 : 200 + (int)upmcrs;
}

static int power_mode_hs(uintptr_t b, uint32_t lanes_tx, uint32_t lanes_rx, uint32_t gear)
{
    static const unsigned sync[] = { 0x1552, 0x1554, 0x1556, 0x15d0, 0x15d6 };
    static const unsigned user[] = { 0x15b0, 0x15b1, 0x15b2, 0x15b3, 0x15b4, 0x15b5, 0xd041, 0xd042, 0xd043 };
    static const uint32_t userv[] = { 8191, 65535, 32767, 8191, 65535, 32767, 8191, 65535, 32767 };
    int e;
#define S(a, v) do { if ((e = dme_set(b, (a), (v)))) return ((a) << 8) | (e & 255); } while (0)
    for (unsigned i = 0; i < 5; i++) {
        uint32_t v = 0;
        if (!dme_get(b, 1, sync[i], &v) && v < 0x48) S(sync[i], 0x48);
    }
    S(0x1569, 1); S(0x1568, 1); S(0x1584, 1); S(0x1583, 1);
    S(0x1560, lanes_tx); S(0x1580, lanes_rx); S(0x156a, 2); S(0x15d4, 3);
    for (unsigned i = 0; i < 9; i++) S(user[i], userv[i]);
    if ((e = change_pwr_mode(b, 0x44))) return 0x10000 | (e & 0xffff);
    S(0x15d4, gear >= 4 ? 1 : 3);
    S(0x1583, gear); S(0x1580, lanes_rx); S(0x1584, 1);
    S(0x1568, gear); S(0x1560, lanes_tx); S(0x1569, 1); S(0x156a, 2);
    for (unsigned i = 0; i < 9; i++) S(user[i], userv[i]);
    if ((e = change_pwr_mode(b, 0x11))) return 0x20000 | (e & 0xffff);
#undef S
    return 0;
}

static void link_probe(uintptr_t b)
{
    static const unsigned attrs[] = { 0x1571, 0x1568, 0x1583, 0x1560, 0x1580, 0x156a, 0x1561, 0x1581, 0x1587 };
    uint32_t v[10] = {0}, peer = 0;
    int e[10] = {0};
    for (unsigned i = 0; i < 9; i++) e[i] = dme_get(b, 1, attrs[i], &v[i]);
    e[9] = dme_get(b, 3, 0x1587, &peer);
    printf("tb375fc-ufs: link pwrmode=0x%x txgear=%u rxgear=%u lanes=%u/%u hsseries=%u conn=%u/%u maxrxhs=%u peer=%u\n",
        v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], peer);
    uint32_t keep = 0;
    PE_parse_boot_argn("tbufs_pwm", &keep, sizeof(keep));
    for (unsigned i = 0; i < 10; i++) if (e[i]) return;
    if (keep || v[0] != 0x55 || !v[6] || !v[7] || v[6] > 2 || v[7] > 2 || !v[8] || !peer) return;
    uint32_t gear = v[8] < peer ? v[8] : peer;
    if (gear > 5) gear = 5;
    int r = power_mode_hs(b, v[6], v[7], gear);
    for (unsigned i = 0; i < 9; i++) e[i] = dme_get(b, 1, attrs[i], &v[i]);
    printf("tb375fc-ufs: pmc result=0x%x -> pwrmode=0x%x txgear=%u rxgear=%u lanes=%u/%u hsseries=%u hcs=0x%x is=0x%x\n",
        r, v[0], v[1], v[2], v[3], v[4], v[5], rd(b, REG_HCS), rd(b, REG_IS));
    wr(b, REG_IS, rd(b, REG_IS) & (IS_UCCS | IS_UPMS | IS_UE));
}

/* ---- Resident 32-slot controller switch-in & quiesce back to stage0 ---- */

static int ufs_resident_setup(uintptr_t b)
{
    uint32_t cap = rd(b, REG_CAP);
    uint32_t hw_slots = (cap & 0x1fu) + 1u;
    if (hw_slots < UFS_SLOTS) ufs_nslots = hw_slots;
    if (!(cap & (1u << 24))) {
        printf("tb375fc-ufs: controller lacks 64-bit DMA (CAP=0x%x)\n", cap);
        return -1;
    }

    if (kmem_alloc_contig(kernel_map, &dma_desc_kmem, DMA_DESC_BYTES, PAGE_MASK, 0, 0,
        KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
        printf("tb375fc-ufs: kmem_alloc_contig(%u) failed\n", DMA_DESC_BYTES);
        return -1;
    }
    FlushPoC_DcacheRegion(dma_desc_kmem, DMA_DESC_BYTES);
    dma_desc_pa = kvtophys(dma_desc_kmem);
    if (!dma_desc_pa || (dma_desc_pa & 1023u)) return -1;
    dma_desc_uncached = ml_io_map_unmappable((vm_offset_t)dma_desc_pa, DMA_DESC_BYTES, VM_WIMG_WCOMB);
    if (!dma_desc_uncached) return -1;

    ufs_free_mask = 0;
    ufs_bounce_free_mask = 0;
    uint32_t bounce_ok = 0;
    for (uint32_t i = 0; i < ufs_nslots; i++) {
        struct ufs_slot *s = &ufs_slots[i];
        s->idx = i;
        s->utrd = (volatile uint32_t *)(dma_desc_uncached + i * 32u);
        s->ucd = (volatile uint32_t *)(dma_desc_uncached + 4096u + i * UCD_STRIDE);
        s->ucd_pa = dma_desc_pa + 4096u + i * UCD_STRIDE;
        s->bounce = NULL;
        s->bounce_pa = 0;
        s->bounce_cap = 0;
        if (i < BOUNCE_SLOTS) {
            vm_offset_t bva = 0;
            uint32_t bsz = BOUNCE_BYTES;
            if (kmem_alloc_contig(kernel_map, &bva, bsz, PAGE_MASK, 0, 0,
                KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
                bsz = 64u << 10;
                if (kmem_alloc_contig(kernel_map, &bva, bsz, PAGE_MASK, 0, 0,
                    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS)
                    bva = 0;
            }
            if (bva) {
                s->bounce = (uint8_t *)bva;
                s->bounce_pa = kvtophys(bva);
                s->bounce_cap = bsz;
                FlushPoC_DcacheRegion(bva, bsz);
                ufs_bounce_free_mask |= (1u << i);
                bounce_ok++;
            }
        }
        ufs_free_mask |= (1u << i);
    }
    if (!bounce_ok) return -1;

    stage0_ba = rd(b, REG_BA);
    stage0_bau = rd(b, REG_BAU);
    stage0_ie = rd(b, REG_IE);
    stage0_cnr = rd(b, REG_CNR);
    stage0_is = rd(b, REG_IS);

    if (rd(b, REG_HCE) != 1 || (rd(b, REG_HCS) & (HCS_DP | HCS_UTRLRDY)) != (HCS_DP | HCS_UTRLRDY) ||
        rd(b, REG_DBR) || rd(b, REG_TMDBR)) {
        printf("tb375fc-ufs: bad entry state hce=%u hcs=0x%x dbr=0x%x tmdbr=0x%x\n",
            rd(b, REG_HCE), rd(b, REG_HCS), rd(b, REG_DBR), rd(b, REG_TMDBR));
        return -1;
    }

    wr(b, REG_IE, 0);
    wr(b, REG_RSR, 0);
    if (!wait_bits(b, REG_RSR, 1, 0, 50000)) return -1;
    wr(b, REG_BA, (uint32_t)dma_desc_pa);
    wr(b, REG_BAU, (uint32_t)(dma_desc_pa >> 32));
    wr(b, REG_RSR, 1);
    if (!wait_bits(b, REG_RSR, 1, 1, 50000)) {
        wr(b, REG_BA, stage0_ba); wr(b, REG_BAU, stage0_bau); wr(b, REG_RSR, 1);
        return -1;
    }
    ufs_resident_in = 1;
    ready = 1;

    struct ufs_slot *s = ufs_slot_take(0, 1);
    uint8_t upiu[32];
    make_tur(upiu, (uint8_t)s->idx);
    ufs_submit_slot(s, upiu, UTRD_CT_UFS | UTRD_DD_NONE, 0, 1);
    int te = ufs_wait_slot(s, 0, 1);
    ufs_slot_give(s);
    if (te) {
        ready = 0; ufs_resident_in = 0;
        wr(b, REG_RSR, 0); (void)wait_bits(b, REG_RSR, 1, 0, 50000);
        wr(b, REG_BA, stage0_ba); wr(b, REG_BAU, stage0_bau); wr(b, REG_RSR, 1);
        return -1;
    }
    printf("tb375fc-ufs: resident 32-slot engine active pa=0x%llx slots=%u bounce=%ux%uKiB stage0=%08x:%08x is=0x%x cnr=0x%x\n",
        dma_desc_pa, ufs_nslots, bounce_ok, ufs_slots[0].bounce_cap >> 10, stage0_bau, stage0_ba, stage0_is, stage0_cnr);
    return 0;
}

static void ufs_restore_stage0_list(int can_print)
{
    ufs_quiescing = 1;
    ready = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    if (!hci || !ufs_resident_in) return;

    if (ufs_hib_state || ufs_refclk_off || ufs_sram_off || ufs_cg_off || ufs_mtcmos_off)
        (void)ufs_hib_exit_locked(hci);

    /* Disable UFS interrupt generation & aggregation; gic_v3_irq_quiesce() restores the GIC SPI line */
    wr(hci, REG_IE, 0);
    wr(hci, REG_UTRIACR, UTRIACR_IAPWEN);
    wr(hci, REG_AHIT, 0);
    ufs_irq_ok = 0;

    if (!wait_bits(hci, REG_DBR, ~0u, 0, 1000000)) {
        wr(hci, REG_CLR, 0);
        (void)wait_bits(hci, REG_DBR, ~0u, 0, 500000);
    }

    wr(hci, REG_RSR, 0);
    (void)wait_bits(hci, REG_RSR, 1, 0, 50000);
    (void)absorb_uic_error(hci);
    wr(hci, REG_CNR, rd(hci, REG_CNR));
    wr(hci, REG_IS, rd(hci, REG_IS));
    wr(hci, REG_BA, stage0_ba);
    wr(hci, REG_BAU, stage0_bau);
    wr(hci, REG_RSR, 1);
    (void)wait_bits(hci, REG_RSR, 1, 1, 50000);
    wr(hci, REG_IE, stage0_ie);
    ufs_resident_in = 0;

    if (can_print) {
        printf("tb375fc-ufs: quiesced back to stage0 ba=%08x:%08x rsr=%u dbr=0x%x ie=0x%x is=0x%x cnr=0x%x iacr=0x%x hcs=0x%x\n",
            rd(hci, REG_BAU), rd(hci, REG_BA), rd(hci, REG_RSR), rd(hci, REG_DBR),
            rd(hci, REG_IE), rd(hci, REG_IS), rd(hci, REG_CNR), rd(hci, REG_UTRIACR), rd(hci, REG_HCS));
    }
}

void hakios_ufs_quiesce(void);
void hakios_ufs_quiesce(void)
{
    ufs_restore_stage0_list(0);
}

/* ---- Init & Unmount ---- */

void tb375fc_ufs_ro_init(void);
void tb375fc_ufs_ro_init(void)
{
    DTEntry chosen, armio;
    const void *raw, *kind;
    unsigned bytes, kind_bytes;
    uint64_t handoff[6] = {0, 0, 0, 0, UFS_RO_HEAD_LBA, 1};
    static int tried;
    if (tried++) return;
    if (SecureDTLookupEntry(NULL, "/chosen", &chosen) != kSuccess ||
        SecureDTGetProperty(chosen, "tb375fc-ufs-ro", &raw, &bytes) != kSuccess) return;
    const char *why = "handoff-size";
    if (bytes != 32 && bytes != 48) goto bad;
    bcopy(raw, handoff, bytes);
    why = "window";
    if (!((handoff[4] == UFS_RO_HEAD_LBA && handoff[5] == 1) ||
          (handoff[4] >= 200704 && handoff[5] >= 1 && handoff[4] + handoff[5] <= 200704 + 16384) ||
          (handoff[4] >= 45633528 && handoff[5] >= 1 && handoff[4] + handoff[5] <= 45633528 + 16777216) ||
          (handoff[4] >= 1492992 && handoff[5] >= 1 && handoff[4] + handoff[5] <= 1492992 + 1310720))) goto bad;
    ufs_ro_window_lba = (uint32_t)handoff[4];
    ufs_ro_window_blocks = (uint32_t)handoff[5];
    win_bytes = (uint64_t)ufs_ro_window_blocks * UFS_RO_BLOCK;
    why = "platform";
    if (SecureDTLookupEntry(NULL, "/arm-io", &armio) != kSuccess ||
        SecureDTGetProperty(armio, "device_type", &kind, &kind_bytes) != kSuccess) goto bad;
    int physical = (kind_bytes == 7 && !memcmp(kind, "mt6897", 7));
    int qemu = (kind_bytes == 10 && !memcmp(kind, "qemu-virt", 10));
    if (handoff[0] != 1 || handoff[2] != 0x3000 || handoff[3] > UINT32_MAX ||
        !((physical && handoff[1] == 0x112b0000) || (qemu && handoff[1] == 0x10000000))) goto bad;
    expected_crc = (uint32_t)handoff[3];
    hci = ml_io_map(handoff[1], handoff[2]);
    why = "map";
    if (!hci) goto bad;

    PE_parse_boot_argn("tbufs_irq", &ufs_irq_use, sizeof(ufs_irq_use));
    PE_parse_boot_argn("tbufs_spin_us", &ufs_spin_us, sizeof(ufs_spin_us));
    PE_parse_boot_argn("tbufs_spin_qd", &ufs_spin_qd, sizeof(ufs_spin_qd));
    PE_parse_boot_argn("tbufs_iac", &ufs_iac_cfg, sizeof(ufs_iac_cfg));
    PE_parse_boot_argn("tbufs_pipe_kb", &ufs_pipe_kb, sizeof(ufs_pipe_kb));
    PE_parse_boot_argn("tbufs_fua", &ufs_fua_mode, sizeof(ufs_fua_mode));
    PE_parse_boot_argn("tbufs_hib_idle_ms", &ufs_hib_idle_ms, sizeof(ufs_hib_idle_ms));

    if (physical) {
        topck_va = (uintptr_t)ml_io_map(TOPCK_PHYS, 0x1000);
        if (topck_va) {
            uint32_t cfg10 = rd(topck_va, TOPCK_CFG10);
            orig_ufs_mux = (cfg10 >> 24) & 7u;
            printf("tb375fc-ufs: TOPCKGEN CLK_CFG_10=0x%x ufs_sel_mux=%u\n", cfg10, orig_ufs_mux);
        }
        link_probe(hci);
    }

    why = "resident-setup";
    if (ufs_resident_setup(hci) != 0) goto bad;

    if (physical) {
        ufs_probe_write_booster();
        ufs_try_attach_irq();
    }

    why = "devsw";
    int bm = bdevsw_add(-1, &ro_bdev);
    if (bm < 0) goto bad;
    int cm = cdevsw_add_with_bdev(-1, &ro_cdev, bm);
    if (cm < 0) { bdevsw_remove(bm, &ro_bdev); goto bad; }
    void *bn = devfs_make_node(makedev(bm, 0), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0400, "tbufs0");
    void *cn = devfs_make_node(makedev(cm, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0400, "rtbufs0");
    if (!bn || !cn) {
        if (bn) devfs_remove(bn);
        if (cn) devfs_remove(cn);
        cdevsw_remove(cm, &ro_cdev); bdevsw_remove(bm, &ro_bdev); goto bad;
    }
    bmajor = bm;
    os_atomic_store(&ufs_last_io_ns, now_ns(), relaxed);

    if (physical) {
        thread_t hth;
        if (kernel_thread_start_priority(ufs_hib_idle_thread, NULL, 70, &hth) == KERN_SUCCESS)
            thread_deallocate(hth);
        uint32_t fr = 1;
        PE_parse_boot_argn("tbfr", &fr, sizeof(fr));
        if (fr) {
            thread_t fth;
            if (kernel_thread_start_priority(fr_thread, NULL, 95, &fth) == KERN_SUCCESS) {
                thread_deallocate(fth);
                printf("tb375fc-ufs: flight recorder: LUN2 LBA %u x%u every 0.5 s\n", FR_LBA, FR_BLOCKS);
            }
        }
        shot_init();

        uint32_t dv = 0;
        PE_parse_boot_argn("tbdata", &dv, sizeof(dv));
        if (dv == 1 || dv == 2) {
            if (dv == 2) { dv_lba = DV2_LBA; dv_blocks = DV2_BLOCKS; }
            ufs_data_lba = dv_lba; ufs_data_blocks = dv_blocks;
            void *db = devfs_make_node(makedev(bm, 1), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "tbdata0");
            void *dc = devfs_make_node(makedev(cm, 1), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "rtbdata0");
            if (!db || !dc || !write_permitted(dv_lba, 1) || write_permitted(dv_lba - 1, 1) ||
                write_permitted(dv_lba + dv_blocks - 1, 2) || write_permitted(TBI_LBA, 1)) {
                ufs_data_lba = ufs_data_blocks = 0;
                if (db) devfs_remove(db);
                if (dc) devfs_remove(dc);
                printf("tb375fc-data: refused (nodes or clamp check)\n");
            } else {
                printf("tb375fc-data: published /dev/tbdata0 /dev/rtbdata0 rw lun=2 lba=%u blocks=%u max_chunk=%u fua=%u\n",
                    dv_lba, dv_blocks, DV_MAX_CHUNK, ufs_fua_mode);
            }
        }
    }

    printf("tb375fc-ufs: published /dev/tbufs0 /dev/rtbufs0 ro lun=2 lba=%u blocks=%u crc=0x%08x platform=%s\n",
        ufs_ro_window_lba, ufs_ro_window_blocks, expected_crc, physical ? "physical" : "qemu");
    return;
bad:
    printf("tb375fc-ufs: init refused why=%s bytes=%u lba=%llu blocks=%llu\n", why, bytes, handoff[4], handoff[5]);
}

/* Orderly return: unmount /private/var cleanly, flush UFS cache, and restore stage0's list while USB log is live */
static fsid_t dv_fsid;
static int dv_found;
static volatile int dv_unmount_done = -1;

static int dv_find(mount_t mp, __unused void *arg)
{
    struct vfsstatfs *sf = vfs_statfs(mp);
    if (sf && !strncmp(sf->f_fstypename, "hfs", MFSNAMELEN) && !strcmp(sf->f_mntonname, "/private/var") &&
        !strcmp(sf->f_mntfromname, "/dev/tbdata0")) {
        dv_fsid = sf->f_fsid;
        dv_found = 1;
        return VFS_RETURNED_DONE;
    }
    return VFS_RETURNED;
}

static void dv_unmount_thread(__unused void *param, __unused wait_result_t wr_arg)
{
    dv_unmount_done = vfs_unmountbyfsid(&dv_fsid, MNT_FORCE, vfs_context_kernel());
}

void hakios_var_save_on_return(void);
void hakios_var_save_on_return(void)
{
    static int once;
    uint32_t ms = 15000, waited = 0;
    thread_t th;
    if (once++ || !ready) return;
    if (ufs_data_blocks == dv_blocks) {
        PE_parse_boot_argn("tbdata_unmount_ms", &ms, sizeof(ms));
        dv_found = 0;
        vfs_iterate(0, dv_find, NULL);
        if (!dv_found) {
            printf("tb375fc-data: return: no HFS /private/var from /dev/tbdata0 mounted\n");
        } else {
            printf("tb375fc-data: return: unmounting /private/var (forced), writes=%llu (%llu MiB) syncs=%llu\n",
                stat_writes, stat_write_bytes >> 20, stat_syncs);
            if (kernel_thread_start_priority(dv_unmount_thread, NULL, 80, &th) == KERN_SUCCESS) {
                thread_deallocate(th);
                while (dv_unmount_done < 0 && waited < ms) { IOSleep(20); waited += 20; }
            }
            int sync_e = ufs_sync_cache();
            if (dv_unmount_done < 0)
                printf("tb375fc-data: return: unmount still running after %u ms; sync=%d\n", waited, sync_e);
            else
                printf("tb375fc-data: return: unmount error=%d after %u ms, sync=%d, writes=%llu rd=%llu max_qd=%u irqs=%llu\n",
                    dv_unmount_done, waited, sync_e, stat_writes, stat_reads, ufs_max_in_flight, stat_irq_cnt);
        }
    }
    /* Restore stage0's UTRL list now while USB live logging is still up */
    ufs_restore_stage0_list(1);
}

int tb375fc_ufs_ro_rootdev(dev_t *dev);
int tb375fc_ufs_ro_rootdev(dev_t *dev)
{
    tb375fc_ufs_ro_init();
    if (!ready || bmajor < 0 || ufs_ro_window_lba == UFS_RO_HEAD_LBA) return ENXIO;
    *dev = makedev(bmajor, 0);
    return 0;
}
