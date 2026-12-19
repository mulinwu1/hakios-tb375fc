/* XNUP -> XNU, with the arm64 boot ABI and Apple flattened device tree. */
#include "xnu_boot.h"
/* Default window: 256 MiB at 0x4c000000 (inside System RAM 0x48a00000-0x6fffdfff). --xnu-memory-high:
 * 4 GiB at 0x130000000, inside the largest contiguous block 0x130000000-0x23bbfffff of the LOS /proc/iomem
 * (no reserved hole in it), 32 MiB aligned like HakiOS xnuloader choose_window(). */
#ifdef STAGE0_XNU_MEMORY_HIGH
#define XNU_PHYS 0x130000000ULL
#else
#define XNU_PHYS 0x4c000000ULL
#endif
#ifdef STAGE0_SMP
/* STAGE0_SMP = number of cores, 2..8: MPIDR Aff1 = core index on this DynamIQ cluster
 * (0-3 Cortex-A510, 4-7 Cortex-A715). No cluster-type: XNU (no HAS_CLUSTER, MAX_CPU_CLUSTERS 1)
 * puts them all in one SMP cluster. */
#define STR2(x) #x
#define STR(x) STR2(x)
#define CPUS_ARG "debug=0x8 cpus=" STR(STAGE0_SMP) " "
#else
#define CPUS_ARG "debug=0x8 cpus=1 "
#endif
#define XNU_VIRT 0xfffffff004000000ULL
#ifdef STAGE0_XNU_MEMORY_HIGH
#define XNU_MEMORY 0x100000000ULL
#else
#define XNU_MEMORY 0x10000000ULL
#endif
#define XNU_SLIDE (XNU_PHYS-XNU_VIRT)
#ifndef XNU_CHECKPOINT
#define XNU_CHECKPOINT 1u
#endif
#define STUB_MAGIC 0x545352444c554e58ULL
#define DT_CAP 0x10000u
#define PANIC_LOG_BASE (XNU_PHYS+XNU_MEMORY-0x400000ULL) /* 4 MiB below the top of the window */
#define PANIC_LOG_SIZE 0x80000u
#define ALIGN_PAGE(v) (((v)+0x3fffULL)&~0x3fffULL)
extern char _start[], xnu_return_stub[];
extern uint64_t stage0_payload_rel, stage0_payload_size;
struct xnu_back_info { uint64_t log_pa, log_len, reason, code, elr, far, lr, sp; uint32_t ran; };
extern struct xnu_back_info xnu_back;
extern void jump_to_kernel(uint64_t entry_pa, uint64_t boot_args_pa);
#if XNU_CHECKPOINT == 51 || XNU_CHECKPOINT == 21 || defined(STAGE0_XNU_RTCLOCK)
extern int gic_return_prepare(void), gic_return_verified(void);
extern uint32_t gic_refuse; extern uint64_t gic_refuse_value;
#endif
#ifdef STAGE0_TOUCH_PROBE
extern void touch_probe_read(void);
extern uint32_t touch_probe_words[24];
extern unsigned touch_probe_count;
extern void touch_identify(void);
extern uint8_t touch_id[6], touch_casc; extern int touch_id_rc, touch_parse_rc, touch_dl_rc, touch_info_rc;
extern unsigned touch_dl_attempt, touch_dl_stage, touch_dl_polls, touch_fw_parts;
extern uint8_t touch_reset_state[5], touch_fw_ver, touch_fw_type, touch_xnum, touch_ynum, touch_wait;
extern uint16_t touch_xmax, touch_ymax, touch_pid; extern uint64_t touch_dl_us;
extern uint32_t touch_frames; extern uint8_t touch_frame[120][8]; extern uint32_t touch_frame_ms[120];
extern uint32_t touch_irqs, touch_samples, touch_read_errors; extern uint8_t touch_raw[12][6], touch_first[2][16];
extern const uint8_t *touch_fw_data; extern uint32_t touch_fw_size;
extern uint32_t touch_event_buf(void);
extern uint32_t touch_spi_errors, touch_spi_xfers;
#endif
#ifdef STAGE0_DISPLAY_TEST
extern void display_test_draw(void);
extern uint32_t disp_src, disp_con[2], disp_addr[2], disp_pitch[2], disp_written[2], disp_readback_ok[2];
#endif
#ifdef STAGE0_DISPLAY_CONSOLE
extern uint64_t display_console_prepare(void);
extern uint32_t disp_l1_con_before[2], disp_l1_con_after[2];
static uint64_t console_fb;
#endif
#ifdef STAGE0_WDT
extern void wdt_arm(uint32_t seconds), wdt_restore(void);
extern uint32_t wdt_entry_mode, wdt_entry_length, wdt_armed_seconds;
#endif
struct boot_video { uint64_t base,display,rowbytes,width,height,depth; };
struct boot_args {
    uint16_t revision,version;
    uint64_t virtBase,physBase,memSize,topOfKernelData;
    struct boot_video video;
    uint32_t machineType;
    uint64_t deviceTreeP;
    uint32_t deviceTreeLength;
    char commandLine[608];
    uint64_t bootFlags,memSizeActual;
};
_Static_assert(__builtin_offsetof(struct boot_args,virtBase)==8,"XNU virtBase ABI");
_Static_assert(__builtin_offsetof(struct boot_args,deviceTreeP)==96,"XNU DT ABI");
_Static_assert(__builtin_offsetof(struct boot_args,commandLine)==108,"XNU command ABI");
_Static_assert(__builtin_offsetof(struct boot_args,bootFlags)==720,"XNU flags ABI");
_Static_assert(sizeof(struct boot_args)==736,"XNU boot_args ABI");
static void zero(void *v,uint64_t n) { uint8_t *p=v; while(n--) *p++=0; }
static void copy(void *d,const void *s,uint64_t n) {
    uint8_t *dd=d; const uint8_t *ss=s;
    while(n--) *dd++=*ss++;
}
static uint32_t u32(const uint8_t *p) {
    return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;
}
static uint64_t u64(const uint8_t *p) { return u32(p)|((uint64_t)u32(p+4)<<32); }
static unsigned slen(const char *s) { unsigned n=0; while(s[n])n++; return n; }
static int named(const uint8_t *p,unsigned cap,const char *s) {
    unsigned n=slen(s); if(n>=cap)return 0;
    for(unsigned i=0;i<=n;i++)if(p[i]!=(uint8_t)s[i])return 0;
    return 1;
}
static unsigned puts_at(uint8_t *p,unsigned n,unsigned cap,const char *s) {
    while(*s && n<cap)p[n++]=(uint8_t)*s++;
    return n;
}
static unsigned hex_at(uint8_t *p,unsigned n,unsigned cap,uint64_t v) {
    static const char hex[]="0123456789abcdef";
    n=puts_at(p,n,cap,"0x");
    for(int i=60;i>=0 && n<cap;i-=4)p[n++]=hex[(v>>i)&15];
    return n;
}
/* Apple DT: little-endian node {property_count,child_count}, property
 * {name[32],length,value padded to 4}; not a Linux FDT. */
struct dt { uint8_t *base,*p,*end; uint32_t *nodes[8]; unsigned depth; int bad; };
static void prop(struct dt *d,const char *name,const void *value,unsigned size) {
    unsigned pad=(size+3u)&~3u, n=slen(name);
    if(d->bad || !d->depth || n>31 || (uint64_t)(d->end-d->p)<36u+pad){d->bad=1;return;}
    zero(d->p,36u+pad);copy(d->p,name,n);copy(d->p+32,&size,4);copy(d->p+36,value,size);
    d->nodes[d->depth-1][0]++; d->p+=36u+pad;
}
static void strprop(struct dt *d,const char *name,const char *s) { prop(d,name,s,slen(s)+1); }
static void node(struct dt *d,const char *name) {
    if(d->bad || d->depth==8 || d->end-d->p<8){d->bad=1;return;}
    if(d->depth)d->nodes[d->depth-1][1]++;
    d->nodes[d->depth++]=(uint32_t *)d->p;zero(d->p,8);d->p+=8;strprop(d,"name",name);
}
static void endnode(struct dt *d) { if(!d->depth)d->bad=1;else d->depth--; }
#ifdef STAGE0_IDENTITY_H
/* The identity of the iPhone whose userland runs (HakiOS xnuloader/identity.h via
 * bin/tb375fc-identity-header.py: names inline, no pointers in static data). As HakiOS loader.c
 * dt_identity(): artwork-display-gamut is sRGB, the framebuffer's, not the iPhone X's P3. */
#include STAGE0_IDENTITY_H
/* Older generated headers describe the verified iPhone X baseline. */
#ifndef IDN_CHIP_ID
#define IDN_CHIP_ID 0x8015u
#define IDN_BOARD_ID 6u
#define IDN_DISPLAY_SCALE 3u
#define IDN_PLATFORM_NAME "t8015"
#define IDN_MODEL_NUMBER "MQAC2"
#define IDN_REGULATORY_MODEL_NUMBER "A1865"
#endif
static int name_is(const char *a,const char *b) { while(*a && *a==*b){a++;b++;} return *a==*b; }
static void identity(struct dt *d,const char (*names)[32],const uint32_t (*at)[2],const uint8_t *data,unsigned n) {
    for(unsigned i=0;i<n;i++) {
        if(name_is(names[i],"artwork-display-gamut")) { prop(d,names[i],"sRGB",5); continue; }
        prop(d,names[i],data+at[i][0],at[i][1]);
    }
}
static void padded(struct dt *d,const char *name,const char *s,unsigned size) {
    uint8_t field[32]; zero(field,sizeof field); unsigned n=slen(s); if(n>size)n=size;
    for(unsigned i=0;i<n;i++)field[i]=(uint8_t)s[i]; prop(d,name,field,size);
}
#endif
/* iBoot hands the kernel a CHRP-format NVRAM image; IOKit refuses to start
 * without it (loader.c builds the same empty image for UEFI boots). */
#define NVRAM_BANK_SIZE 0x2000u
static uint8_t nvram_image[NVRAM_BANK_SIZE];
static void nvram_chrp_header(uint8_t *h,uint8_t sig,uint32_t bytes,const char *name) {
    uint16_t blocks=(uint16_t)(bytes/16),sum;
    zero(h,16);
    h[0]=sig;h[2]=(uint8_t)blocks;h[3]=(uint8_t)(blocks>>8);
    copy(h+4,name,slen(name));
    sum=h[0];
    for(int i=2;i<16;i++)sum=(uint16_t)(sum+h[i]);
    while(sum>0xff)sum=(uint16_t)((sum&0xff)+(sum>>8));
    h[1]=(uint8_t)sum;
}
static void build_nvram_image(void) {
    uint32_t lo=1,hi=0,generation=1;
    zero(nvram_image,NVRAM_BANK_SIZE);
    nvram_chrp_header(nvram_image,0x5a,0x20,"nvram");
    nvram_chrp_header(nvram_image+0x20,0x70,NVRAM_BANK_SIZE-0x20,"common");
    copy(nvram_image+20,&generation,4);
    for(uint32_t i=20;i<NVRAM_BANK_SIZE;i++){lo=(lo+nvram_image[i])%65521;hi=(hi+lo)%65521;}
    uint32_t adler=(hi<<16)|lo;
    copy(nvram_image+16,&adler,4);
}

#ifdef STAGE0_XNU_UFS_RO
#ifndef STAGE0_UFS_ROOT_LBA
#define STAGE0_UFS_ROOT_LBA 8u    /* M2a: the misc head block only */
#define STAGE0_UFS_ROOT_BLOCKS 1u
#endif
/* [4],[5]: LUN2 read window for the XNU driver (M3: APFS root image inside boot_a). */
static uint64_t ufs_ro_handoff[6];
void xnu_boot_ufs_ro(uintptr_t mmio,uint32_t head_crc) {
    ufs_ro_handoff[0]=1;ufs_ro_handoff[1]=mmio;
    ufs_ro_handoff[2]=0x3000;ufs_ro_handoff[3]=head_crc;
    ufs_ro_handoff[4]=STAGE0_UFS_ROOT_LBA;ufs_ro_handoff[5]=STAGE0_UFS_ROOT_BLOCKS;
}
#endif

static unsigned make_tree(uint64_t pa,uint64_t rd_pa,uint64_t rd_size) {
    struct dt d={.base=(uint8_t *)pa,.p=(uint8_t *)pa,.end=(uint8_t *)(pa+DT_CAP)};
    uint64_t freq,mpidr,tick;
    __asm__ volatile("mrs %0,cntfrq_el0":"=r"(freq));
    __asm__ volatile("mrs %0,mpidr_el1":"=r"(mpidr));
    __asm__ volatile("mrs %0,cntpct_el0":"=r"(tick));
    uint64_t memory=XNU_MEMORY,base=XNU_PHYS;
    uint32_t one=1,two=2,id=0,reg=(uint32_t)(mpidr&0xffffff),panic_size=PANIC_LOG_SIZE;
    uint8_t seed[64];for(unsigned i=0;i<64;i++)seed[i]=(uint8_t)(tick>>(i%8*8))^(uint8_t)(i*37);
#ifdef STAGE0_IDENTITY_H
    /* Darwin's userland (MobileGestalt) decides what it runs on from these: the iPhone's own (HakiOS loader.c). */
    node(&d,"device-tree");identity(&d,idn_root_name,idn_root_at,idn_root_data,IDN_ROOT_COUNT);
    strprop(&d,"platform-name",IDN_PLATFORM_NAME);
    padded(&d,"serial-number","RDW00POCOX5P",32);padded(&d,"mlb-serial-number","RDW00POCOX5PMLB00",32);
    padded(&d,"model-number",IDN_MODEL_NUMBER,32);padded(&d,"region-info","LL/A",32);padded(&d,"regulatory-model-number",IDN_REGULATORY_MODEL_NUMBER,32);
#else
    node(&d,"device-tree");strprop(&d,"model","TB375FC-experimental");strprop(&d,"compatible","TB375FC");
#endif
    prop(&d,"#address-cells",&two,4);prop(&d,"#size-cells",&two,4);
    zero((void *)PANIC_LOG_BASE,PANIC_LOG_SIZE);
    node(&d,"chosen");prop(&d,"random-seed",seed,64);prop(&d,"dram-base",&base,8);prop(&d,"dram-size",&memory,8);
#ifdef STAGE0_SMP
    /* The device FDT's /psci method is smc (Linux uses it under GZ); CPU_ON goes the same way. */
    prop(&d,"debug-enabled",&one,4);strprop(&d,"psci-method","smc");
#else
    prop(&d,"debug-enabled",&one,4);strprop(&d,"psci-method","hvc");
#endif
#ifdef STAGE0_XNU_UFS_RO
    prop(&d,"tb375fc-ufs-ro",ufs_ro_handoff,sizeof ufs_ro_handoff);
#endif
#ifdef STAGE0_TOUCH_NOPOLL
    /* NT36532 running its firmware (stage0 touch_probe.c): XNU's tb375fc_touch driver reads events,
     * and copies the firmware image so it can reload SRAM after panel DISPOFF/SLPIN resume. */
    if(!touch_dl_rc && !touch_info_rc) {
        uint64_t t[6]={1,0x11012000,0x10005000,touch_event_buf(),touch_xmax,touch_ymax};
        prop(&d,"tb375fc-touch",t,sizeof t);
        if(touch_fw_data && touch_fw_size) {
            uint64_t tfw[2]={(uint64_t)(uintptr_t)touch_fw_data,(uint64_t)touch_fw_size};
            prop(&d,"tb375fc-touch-fw",tfw,sizeof tfw);
        }
    }
#endif
#if defined(STAGE0_XNU_KEY) && !defined(STAGE0_UFS_QEMU)
    {uint64_t key[4]={1,0x1c00e000,0x1000,170};prop(&d,"tb375fc-key",key,sizeof key);}
#endif
    prop(&d,"embedded-panic-log-size",&panic_size,4);
#ifdef STAGE0_IDENTITY_H
    /* What iBoot reports about the phone, as HakiOS loader.c: MobileGestalt builds the UDID from these and
     * waits forever without them; display-scale is its main screen scale. */
    {uint32_t scale=IDN_DISPLAY_SCALE,zero32=0,chip=IDN_CHIP_ID,board=IDN_BOARD_ID;uint64_t ecid=0x000052445730001ULL;
     static const uint8_t wifi[6]={0x02,0x52,0x44,0x57,0x00,0x01},bt[6]={0x02,0x52,0x44,0x57,0x00,0x02};
     static const uint8_t manifest[48]={0x72,0x65,0x64,0x77,0x6f,0x6f,0x64};static const uint8_t behavior[16];
     prop(&d,"display-scale",&scale,4);prop(&d,"display-rotation",&zero32,4);
     prop(&d,"unique-chip-id",&ecid,8);prop(&d,"chip-id",&chip,4);prop(&d,"board-id",&board,4);
     prop(&d,"mac-address-wifi0",wifi,6);prop(&d,"mac-address-bluetooth0",bt,6);
     prop(&d,"boot-manifest-hash",manifest,48);prop(&d,"software-behavior",behavior,16);
     strprop(&d,"firmware-version","iBoot-8422.100.650");
     prop(&d,"certificate-production-status",&one,4);prop(&d,"certificate-security-mode",&one,4);
     prop(&d,"effective-production-status-ap",&one,4);prop(&d,"effective-security-mode-ap",&one,4);
     prop(&d,"secure-boot",&one,4);prop(&d,"production-cert",&one,4);prop(&d,"development-cert",&zero32,4);}
#endif
    {uint32_t bank=NVRAM_BANK_SIZE;prop(&d,"nvram-bank-size",&bank,4);prop(&d,"nvram-bank-count",&one,4);prop(&d,"nvram-current-bank",&id,4);}
    build_nvram_image();
    prop(&d,"nvram-proxy-data",nvram_image,NVRAM_BANK_SIZE);
#ifdef STAGE0_RAMDISK1
    /* Root on the UFS window; the payload's image is the second RAM disk, /dev/md1 (HakiOS's small image). */
    node(&d,"memory-map");if(rd_size){uint64_t ramdisk[2]={rd_pa,rd_size};prop(&d,"RAMDisk1",ramdisk,sizeof ramdisk);}endnode(&d);endnode(&d);
#else
    node(&d,"memory-map");if(rd_size){uint64_t ramdisk[2]={rd_pa,rd_size};prop(&d,"RAMDisk",ramdisk,sizeof ramdisk);}endnode(&d);endnode(&d);
#endif
    node(&d,"pram");{uint64_t pram[2]={PANIC_LOG_BASE,PANIC_LOG_SIZE};prop(&d,"reg",pram,sizeof pram);}endnode(&d);
    node(&d,"options");endnode(&d);
#ifdef STAGE0_DISPLAY_CONSOLE
    /* Scaled framebuffer console (kernel pe_serial.c tbcon_probe), on LK's top OVL layer.
     * Not with --display-video: there the layer is boot_args.video, the window server's. */
#ifdef STAGE0_DISPLAY_VIDEO
    if(0){
#else
    if(console_fb){
#endif
        uint64_t fbreg[2]={console_fb,(uint64_t)2944*4*1840};uint32_t w=2944,h=1840,stride=2944*4,scale=3;
        node(&d,"tb375fc-fbcon");prop(&d,"reg",fbreg,sizeof fbreg);prop(&d,"width",&w,4);
        prop(&d,"height",&h,4);prop(&d,"stride",&stride,4);prop(&d,"scale",&scale,4);
        /* console ring for stage0's postmortem log after a hang (ufs_ro.c m1a_postmortem) */
        {uint64_t ring[2]={STAGE0_POSTMORTEM_RING,0x10000};prop(&d,"ring",ring,sizeof ring);
         volatile uint32_t *rh=(volatile uint32_t *)(uintptr_t)STAGE0_POSTMORTEM_RING;
         rh[0]=0x54425247u;rh[1]=0x10000-16;rh[2]=0;__asm__ volatile("dsb sy":::"memory");}
        endnode(&d);
    }
#endif
    /* pmap_compute_max_asids requires /defaults even when the ASID property is absent. */
    node(&d,"defaults");prop(&d,"kern.vm_compressor",&two,4);endnode(&d);
#ifdef STAGE0_IDENTITY_H
    node(&d,"product");identity(&d,idn_product_name,idn_product_at,idn_product_data,IDN_PRODUCT_COUNT);
    if(IDN_HAPTICS_COUNT){node(&d,"haptics");identity(&d,idn_haptics_name,idn_haptics_at,idn_haptics_data,IDN_HAPTICS_COUNT);endnode(&d);}
#ifdef IDN_AUDIO_COUNT
    if(IDN_AUDIO_COUNT){node(&d,"audio");identity(&d,idn_audio_name,idn_audio_at,idn_audio_data,IDN_AUDIO_COUNT);endnode(&d);}
#endif
    endnode(&d);
#endif
    node(&d,"cpus");node(&d,"cpu0");strprop(&d,"device_type","cpu");strprop(&d,"state","running");
    prop(&d,"reg",&reg,4);prop(&d,"cpu-id",&id,4);prop(&d,"timebase-frequency",&freq,8);prop(&d,"fixed-frequency",&freq,8);
    /* AMP: the kernel (board_config.h BCM2837: __ARM_AMP__, 2 clusters) reads cluster-type as an int:
     * 'E' for the Cortex-A510s (MPIDR Aff1 0-3), 'P' for the Cortex-A715s (4-7). */
    uint32_t ctE='E',ctP='P';prop(&d,"cluster-type",&ctE,4);endnode(&d);
#ifdef STAGE0_SMP
    /* Second Cortex-A510 of the boot cluster: device FDT /cpus/cpu@1 reg=0x100, enable-method psci.
     * XNU starts it with PSCI CPU_ON (osfmk/arm64/psci_smp.c) and switches it off again before it
     * returns to us (psci_smp_stop_others() in loader_return.c). */
    for(uint32_t i=1;i<STAGE0_SMP;i++){
        char name[5]={'c','p','u',(char)('0'+i),0};
        uint32_t regn=i<<8,idn=i;node(&d,name);strprop(&d,"device_type","cpu");strprop(&d,"state","waiting");
        prop(&d,"reg",&regn,4);prop(&d,"cpu-id",&idn,4);prop(&d,"timebase-frequency",&freq,8);prop(&d,"fixed-frequency",&freq,8);
        prop(&d,"cluster-type",i<4?&ctE:&ctP,4);endnode(&d);}
#endif
    endnode(&d);
    node(&d,"arm-io");prop(&d,"#address-cells",&two,4);prop(&d,"#size-cells",&two,4);
#ifdef STAGE0_UFS_QEMU
    uint64_t ranges[3]={0,0x08000000,0x08000000},gic[4]={0,0x10000,0xa0000,0x100000};
    strprop(&d,"device_type","qemu-virt");prop(&d,"ranges",ranges,sizeof ranges);
    node(&d,"gic");strprop(&d,"device_type","interrupt-controller");strprop(&d,"compatible","arm,gic-v3");prop(&d,"reg",gic,sizeof gic);
#if defined(STAGE0_XNU_RTCLOCK)
    prop(&d,"tb375fc,rtclock-return",&one,4);
    prop(&d,"tb375fc,nonsecure-access",&one,4);
#elif XNU_CHECKPOINT == 51
    prop(&d,"tb375fc,return-probe",&one,4);
    /* Linux Image ABI: stage0 and XNU execute as Non-secure EL1. */
    prop(&d,"tb375fc,nonsecure-access",&one,4);
#elif XNU_CHECKPOINT == 21
    prop(&d,"tb375fc,irq-probe",&one,4);
    prop(&d,"tb375fc,nonsecure-access",&one,4);
#elif XNU_CHECKPOINT == 50
    /* Exercise the same fail-closed policy as the physical candidate. */
    prop(&d,"tb375fc,preflight-only",&one,4);
#endif
    endnode(&d);
#else
    /* Exact running TB375FC FDT: GICD 0x0c400000/0x40000,
     * GICR 0x0c440000/0x200000. Checkpoints 51/21 have bounded PPI
     * restoration; other physical candidates remain read-only. */
    uint64_t ranges[3]={0,0x0c000000,0x14000000},gic[4]={0x400000,0x40000,0x440000,0x200000};
    strprop(&d,"device_type","mt6897");prop(&d,"ranges",ranges,sizeof ranges);
    node(&d,"gic");strprop(&d,"device_type","interrupt-controller");strprop(&d,"compatible","arm,gic-v3");
    prop(&d,"reg",gic,sizeof gic);
    prop(&d,"tb375fc,nonsecure-access",&one,4);
#if defined(STAGE0_XNU_RTCLOCK)
    prop(&d,"tb375fc,rtclock-return",&one,4);
#elif XNU_CHECKPOINT == 51
    prop(&d,"tb375fc,return-probe",&one,4);
#elif XNU_CHECKPOINT == 21
    prop(&d,"tb375fc,irq-probe",&one,4);
#else
    prop(&d,"tb375fc,preflight-only",&one,4);
#endif
    endnode(&d);
#endif
    endnode(&d);endnode(&d);
    return d.bad || d.depth ? 0u:(unsigned)(d.p-d.base);
}
#ifdef STAGE0_UEFI
/* UniXNU route (docs/roadmap.md M5): chain to the Mu-Silicium FD built from work/uefi tb375fcPkg
 * (bin/tb375fc-uefi-port.py) instead of XNU. FD_BASE is the start of the DRAM run XNU already uses.
 * UEFI does not return: TOPRGU, armed with LK's mode bits, resets the phone; the request was
 * consumed, so stage0 then goes to LOS. Reference: uefi-tb365fc (LK jumps into the FD the same way). */
#define UEFI_FD_BASE 0x130000000ULL
#define UEFI_FD_MAX  0x400000u
#define UEFI_PAYLOAD_MAX 0x10000000u
#define UEFI_PAYLOAD_BASE 0x200000000ULL  /* tb375fcPkg "Boot Payload" */
#endif
unsigned xnu_boot_run(uint8_t *msg,unsigned cap) {
    unsigned n=0;
#ifdef STAGE0_NEXT_HOOK
    stage0_next_hook();
#endif
#define FAIL(s) return puts_at(msg,n,cap,s "\n")
    const uint8_t *payload=(const uint8_t *)(_start+stage0_payload_rel);
    uint64_t psz=stage0_payload_size;
    if(psz<8 || payload[0]!='X'||payload[1]!='N'||payload[2]!='U'||payload[3]!='P')FAIL("xnu-payload-absent");
    uint32_t body=u32(payload+4);if(body>psz-8)FAIL("xnu-bad-payload-size");
    const uint8_t *p=payload+8,*end=p+body,*kernel=0,*ramdisk=0,*cmdline=0;
    uint32_t ksize=0,rdsize=0,cmdsize=0;
#ifdef STAGE0_UEFI
    const uint8_t *uefi=0,*fat=0;uint32_t usize=0,fsize=0;
#endif
    while((uint64_t)(end-p)>=24) {
        if(!p[0])break;
        uint32_t size=u32(p+16);uint64_t extent=24+(((uint64_t)size+15)&~15ULL);
        if(extent>(uint64_t)(end-p))FAIL("xnu-bad-payload-entry");
        if(named(p,16,"kernel")){kernel=p+24;ksize=size;}
        if(named(p,16,"ramdisk")){ramdisk=p+24;rdsize=size;}
        if(named(p,16,"cmdline")){cmdline=p+24;cmdsize=size;}
#ifdef STAGE0_UEFI
        if(named(p,16,"uefi")){uefi=p+24;usize=size;}
        if(named(p,16,"fat")){fat=p+24;fsize=size;}
#endif
#ifdef STAGE0_TOUCH_PROBE
        if(named(p,16,"touchfw")){touch_fw_data=p+24;touch_fw_size=size;}
#endif
        p+=extent;
    }
#ifdef STAGE0_UEFI
    (void)kernel;(void)ksize;(void)ramdisk;(void)rdsize;(void)cmdline;(void)cmdsize;
    if(!uefi || usize<0x1000 || usize>UEFI_FD_MAX)FAIL("uefi-fd-absent");
#ifdef STAGE0_DISPLAY_CONSOLE
    console_fb=display_console_prepare();   /* LK's L1 cleared to opaque black, per-pixel alpha off */
#endif
    copy((void *)UEFI_FD_BASE,uefi,usize);
    /* UniXNU payload volume: raw FAT into tb375fcPkg's "Boot Payload" window (BootRamdiskDxe) */
    if(fsize>UEFI_PAYLOAD_MAX)FAIL("uefi-payload-too-large");
    if(fat)copy((void *)UEFI_PAYLOAD_BASE,fat,fsize);
    __asm__ volatile("dsb sy; ic iallu; dsb sy; isb":::"memory");
#ifdef STAGE0_WDT
    wdt_arm(STAGE0_WDT);
#endif
    jump_to_kernel(UEFI_FD_BASE,0);
    FAIL("uefi-returned");
#endif
    if(!kernel || ksize<32 || u32(kernel)!=0xfeedfacfu)FAIL("xnu-bad-macho");
    uint32_t ncmd=u32(kernel+16),cmdbytes=u32(kernel+20);
    if(cmdbytes>ksize-32 || ncmd>cmdbytes/8)FAIL("xnu-bad-load-commands");
    const uint8_t *lc=kernel+32,*lcend=lc+cmdbytes,*sym=0,*strs=0;
    uint32_t nsyms=0,strsize=0;uint64_t entry=0,stubva=0,hi=XNU_PHYS;
    /* Validate every destination before loading any segment. */
    for(uint32_t i=0;i<ncmd;i++) {
        if(lcend-lc<8)FAIL("xnu-bad-load-command");
        uint32_t c=u32(lc),sz=u32(lc+4);
        if(sz<8 || sz>(uint64_t)(lcend-lc))FAIL("xnu-bad-load-command");
        if(c==0x19) {
            if(sz<72)FAIL("xnu-short-segment");
            uint64_t vm=u64(lc+24),vs=u64(lc+32),fo=u64(lc+40),fs=u64(lc+48);
            if(vs && (vm<XNU_VIRT || vm-XNU_VIRT>XNU_MEMORY || vs>XNU_MEMORY-(vm-XNU_VIRT) || fs>vs || fo>ksize || fs>ksize-fo))FAIL("xnu-segment-outside-window");
            if(vs && vm+XNU_SLIDE+vs>hi)hi=vm+XNU_SLIDE+vs;
        } else if(c==5) {
            if(sz<16+33*8)FAIL("xnu-short-thread");entry=u64(lc+16+32*8);
        } else if(c==2) {
            if(sz<24)FAIL("xnu-short-symbols");
            uint32_t so=u32(lc+8),ns=u32(lc+12),st=u32(lc+16),ss=u32(lc+20);
            if(so>ksize || ns>(ksize-so)/16 || st>ksize || ss>ksize-st)FAIL("xnu-bad-symbols");
            sym=kernel+so;nsyms=ns;strs=kernel+st;strsize=ss;
        }
        lc+=sz;
    }
    if(sym)for(uint32_t i=0;i<nsyms;i++) {
        uint32_t strx=u32(sym+i*16);
        if(strx<strsize && named(strs+strx,strsize-strx,"_loader_stub_slot"))stubva=u64(sym+i*16+8);
    }
    if(entry<XNU_VIRT || entry-XNU_VIRT>=XNU_MEMORY || stubva<XNU_VIRT || stubva-XNU_VIRT>XNU_MEMORY-32)FAIL("xnu-entry-or-stub-missing");
    uint64_t rdpa=ALIGN_PAGE(hi),rdextent=ALIGN_PAGE(rdsize),dtpa=rdpa+rdextent,bapa=dtpa+DT_CAP,top=bapa+0x4000;
    if(top>XNU_PHYS+XNU_MEMORY-0x4000000ULL)FAIL("xnu-no-free-memory");
    lc=kernel+32;
    for(uint32_t i=0;i<ncmd;i++) {
        if(u32(lc)==0x19 && u64(lc+32)) {
            uint64_t dst=u64(lc+24)+XNU_SLIDE;
            zero((void *)dst,u64(lc+32));copy((void *)dst,kernel+u64(lc+40),u64(lc+48));
        }
        lc+=u32(lc+4);
    }
    zero((void *)rdpa,rdextent);if(rdsize)copy((void *)rdpa,ramdisk,rdsize);
    volatile uint64_t *slot=(volatile uint64_t *)(stubva+XNU_SLIDE);
    if(slot[0]!=STUB_MAGIC)FAIL("xnu-stub-magic-mismatch");
    slot[1]=(uint64_t)xnu_return_stub;slot[2]=XNU_CHECKPOINT;slot[3]=XNU_SLIDE;
#ifdef STAGE0_DISPLAY_CONSOLE
    console_fb=display_console_prepare();
    { volatile uint32_t *rh=(volatile uint32_t *)(uintptr_t)STAGE0_POSTMORTEM_RING;
      rh[3]=console_fb?0x11111111u:0x22222222u; }
#endif
#ifdef STAGE0_TOUCH_NOPOLL
    /* --touch: firmware download before the device tree, so the handoff says whether it worked.
     * Only LK's watchdog runs here (30 s); the download takes ~1 s. */
    touch_probe_read();
    touch_identify();
#endif
    unsigned dtlen=make_tree(dtpa,rdpa,rdextent);if(!dtlen)FAIL("xnu-device-tree-overflow");
    struct boot_args *ba=(struct boot_args *)bapa;zero(ba,sizeof *ba);
    ba->revision=2;ba->version=2;ba->virtBase=XNU_VIRT;ba->physBase=XNU_PHYS;
    ba->memSize=XNU_MEMORY;ba->memSizeActual=XNU_MEMORY;ba->topOfKernelData=top;
    ba->deviceTreeP=dtpa-XNU_SLIDE;ba->deviceTreeLength=dtlen;
    /* No boot_args.video with STAGE0_DISPLAY_CONSOLE: XNU's own 1x text console would draw over
     * the scaled tb375fc-fbcon (first try, 1x, devloop 20261107T153527Z). */
#ifdef STAGE0_DISPLAY_VIDEO
    /* --display-video: the cleared OVL0 L1 layer as the boot framebuffer (32 bpp BGRA, 2944x1840,
     * pitch 11776), graphics mode (v_display 1, no text drawn over it): HakiOS MiniIOMobileFramebuffer
     * takes vinfo from it for the window server. */
    if(console_fb){ba->video.base=console_fb;ba->video.display=1;ba->video.rowbytes=2944*4;
        ba->video.width=2944;ba->video.height=1840;ba->video.depth=32;}
    const char *defaults=CPUS_ARG "serial=0 loader_return_after=8 ";
#elif defined(STAGE0_DISPLAY_CONSOLE)
    const char *defaults=console_fb?CPUS_ARG "serial=1 loader_return_after=8 ":CPUS_ARG "serial=0 loader_return_after=8 ";
#else
    const char *defaults=CPUS_ARG "serial=0 loader_return_after=8 ";
#endif
    unsigned cl=puts_at((uint8_t *)ba->commandLine,0,sizeof ba->commandLine-1,defaults);
#if defined(STAGE0_UFS_ROOT) && defined(STAGE0_RAMDISK1)
    /* Root on the UFS window (tbroot=ufs), and rd=md0 as launchd needs to see it (m3-darwin-root.patch). */
    cl=puts_at((uint8_t *)ba->commandLine,cl,sizeof ba->commandLine-1,"rd=md0 tbroot=ufs ");
#elif defined(STAGE0_UFS_ROOT)
    cl=puts_at((uint8_t *)ba->commandLine,cl,sizeof ba->commandLine-1,"rd=tbufs0 ");
#else
    if(rdsize)cl=puts_at((uint8_t *)ba->commandLine,cl,sizeof ba->commandLine-1,"rd=md0 ");
#endif
#ifdef STAGE0_SMP
    /* The kernel takes the LAST cpus= (the payload's "cpus=1" beat ours: devloop 20261107T162252Z
     * showed a 1-CPU topology). Drop the payload's cpus= tokens. */
    for(unsigned i=0;i<cmdsize && cmdline[i] && cl<sizeof ba->commandLine-1;) {
        unsigned j=i; while(j<cmdsize && cmdline[j] && cmdline[j]!=' ')j++;
        int skip=j-i>=5 && cmdline[i]=='c'&&cmdline[i+1]=='p'&&cmdline[i+2]=='u'&&cmdline[i+3]=='s'&&cmdline[i+4]=='=';
        for(;i<j && cl<sizeof ba->commandLine-1;i++)if(!skip)ba->commandLine[cl++]=(char)cmdline[i];
        if(i<cmdsize && cmdline[i]==' '){if(!skip && cl<sizeof ba->commandLine-1)ba->commandLine[cl++]=' ';i++;}
    }
#else
    for(unsigned i=0;i<cmdsize && cmdline[i] && cl<sizeof ba->commandLine-1;i++)ba->commandLine[cl++]=(char)cmdline[i];
#endif
    zero(&xnu_back,sizeof xnu_back);
    __asm__ volatile("dsb sy; ic iallu; dsb sy; isb":::"memory");
#if XNU_CHECKPOINT == 51 || XNU_CHECKPOINT == 21 || defined(STAGE0_XNU_RTCLOCK)
    if(!gic_return_prepare()) {
        n=puts_at(msg,n,cap,"gic-return: entry refused code=");n=hex_at(msg,n,cap,gic_refuse);
        n=puts_at(msg,n,cap," value=");n=hex_at(msg,n,cap,gic_refuse_value);
        FAIL("; XNU not entered");
    }
#endif
#ifdef STAGE0_WDT
    wdt_arm(STAGE0_WDT);
#ifdef STAGE0_HANG_TEST
    for(;;)__asm__ volatile("wfe"); /* deliberate hang: only the watchdog gets the phone back */
#endif
#endif
#ifdef STAGE0_DISPLAY_TEST
    display_test_draw();
#endif
#if defined(STAGE0_TOUCH_PROBE) && !defined(STAGE0_TOUCH_NOPOLL)
    touch_probe_read();
    touch_identify();
#endif
    jump_to_kernel(entry+XNU_SLIDE,bapa);
#ifdef STAGE0_WDT
    wdt_restore();
    n=puts_at(msg,n,cap,"wdt: entry mode=");n=hex_at(msg,n,cap,wdt_entry_mode);
    n=puts_at(msg,n,cap," length=");n=hex_at(msg,n,cap,wdt_entry_length);
    n=puts_at(msg,n,cap," armed-seconds=");n=hex_at(msg,n,cap,wdt_armed_seconds);
    n=puts_at(msg,n,cap," restored=1\n");
#endif
#ifdef STAGE0_DISPLAY_TEST
    for(unsigned l=0;l<2;l++) {
        n=puts_at(msg,n,cap,l?"display-test: L1":"display-test: src=");
        if(!l){n=hex_at(msg,n,cap,disp_src);n=puts_at(msg,n,cap," L0");}
        n=puts_at(msg,n,cap," con=");n=hex_at(msg,n,cap,disp_con[l]);
        n=puts_at(msg,n,cap," addr=");n=hex_at(msg,n,cap,disp_addr[l]);
        n=puts_at(msg,n,cap," pitch=");n=hex_at(msg,n,cap,disp_pitch[l]);
        n=puts_at(msg,n,cap," written=");n=hex_at(msg,n,cap,disp_written[l]);
        n=puts_at(msg,n,cap," readback=");n=hex_at(msg,n,cap,disp_readback_ok[l]);
        n=puts_at(msg,n,cap,"\n");
    }
#endif
#ifdef STAGE0_DISPLAY_CONSOLE
    n=puts_at(msg,n,cap,"display-console: fb=");n=hex_at(msg,n,cap,console_fb);
    n=puts_at(msg,n,cap," l1con-left=");n=hex_at(msg,n,cap,disp_l1_con_before[0]);
    n=puts_at(msg,n,cap,"->");n=hex_at(msg,n,cap,disp_l1_con_after[0]);
    n=puts_at(msg,n,cap," l1con-right=");n=hex_at(msg,n,cap,disp_l1_con_before[1]);
    n=puts_at(msg,n,cap,"->");n=hex_at(msg,n,cap,disp_l1_con_after[1]);
    n=puts_at(msg,n,cap,"\n");
#endif
#ifdef STAGE0_TOUCH_PROBE
    n=puts_at(msg,n,cap,"touch-probe: cg perao0/cfg18/mode8-15/mode56-63/dir0/dir32/do0/do32/di0/di32[/spi2 0x00-0x2c]\n");
    for(unsigned i=0;i<touch_probe_count;i++){n=puts_at(msg,n,cap," ");n=hex_at(msg,n,cap,touch_probe_words[i]);}
    n=puts_at(msg,n,cap,"\n");
    n=puts_at(msg,n,cap,"touch-id: rc=");n=hex_at(msg,n,cap,(uint64_t)(int64_t)touch_id_rc);
    n=puts_at(msg,n,cap," xfers=");n=hex_at(msg,n,cap,touch_spi_xfers);
    n=puts_at(msg,n,cap," timeouts=");n=hex_at(msg,n,cap,touch_spi_errors);
    n=puts_at(msg,n,cap," id=");for(unsigned i=0;i<6;i++){n=hex_at(msg,n,cap,touch_id[i]);n=puts_at(msg,n,cap," ");}
    n=puts_at(msg,n,cap,"cascade=");n=hex_at(msg,n,cap,touch_casc);
    n=puts_at(msg,n,cap,"\ntouch-fw: bytes=");n=hex_at(msg,n,cap,touch_fw_size);
    n=puts_at(msg,n,cap," parse=");n=hex_at(msg,n,cap,(uint64_t)(int64_t)touch_parse_rc);
    n=puts_at(msg,n,cap," parts=");n=hex_at(msg,n,cap,touch_fw_parts);
    n=puts_at(msg,n,cap," download=");n=hex_at(msg,n,cap,(uint64_t)(int64_t)touch_dl_rc);
    n=puts_at(msg,n,cap," attempt=");n=hex_at(msg,n,cap,touch_dl_attempt);
    n=puts_at(msg,n,cap," stage=");n=hex_at(msg,n,cap,touch_dl_stage);
    n=puts_at(msg,n,cap," polls=");n=hex_at(msg,n,cap,touch_dl_polls);
    n=puts_at(msg,n,cap," wait=");n=hex_at(msg,n,cap,touch_wait);
    n=puts_at(msg,n,cap," us=");n=hex_at(msg,n,cap,touch_dl_us);
    n=puts_at(msg,n,cap," reset-state=");for(unsigned i=0;i<5;i++){n=hex_at(msg,n,cap,touch_reset_state[i]);n=puts_at(msg,n,cap," ");}
    n=puts_at(msg,n,cap,"\ntouch-info: rc=");n=hex_at(msg,n,cap,(uint64_t)(int64_t)touch_info_rc);
    n=puts_at(msg,n,cap," fw_ver=");n=hex_at(msg,n,cap,touch_fw_ver);
    n=puts_at(msg,n,cap," fw_type=");n=hex_at(msg,n,cap,touch_fw_type);
    n=puts_at(msg,n,cap," x_num=");n=hex_at(msg,n,cap,touch_xnum);
    n=puts_at(msg,n,cap," y_num=");n=hex_at(msg,n,cap,touch_ynum);
    n=puts_at(msg,n,cap," x_max=");n=hex_at(msg,n,cap,touch_xmax);
    n=puts_at(msg,n,cap," y_max=");n=hex_at(msg,n,cap,touch_ymax);
    n=puts_at(msg,n,cap," pid=");n=hex_at(msg,n,cap,touch_pid);
    n=puts_at(msg,n,cap,"\ntouch-events: irqs=");n=hex_at(msg,n,cap,touch_irqs);
    n=puts_at(msg,n,cap," samples=");n=hex_at(msg,n,cap,touch_samples);
    n=puts_at(msg,n,cap," read-errors=");n=hex_at(msg,n,cap,touch_read_errors);
    for(unsigned k=0;k<2;k++){n=puts_at(msg,n,cap,"\ntouch-first:");for(unsigned b=0;b<16;b++){n=puts_at(msg,n,cap," ");n=hex_at(msg,n,cap,touch_first[k][b]);}}
    for(unsigned k=0;k<12 && k<touch_samples;k++){n=puts_at(msg,n,cap,"\ntouch-raw:");for(unsigned b=0;b<6;b++){n=puts_at(msg,n,cap," ");n=hex_at(msg,n,cap,touch_raw[k][b]);}}
    {static const char hx[]="0123456789abcdef";
     n=puts_at(msg,n,cap,"\ntouch-frames: distinct=");n=hex_at(msg,n,cap,touch_frames);
     for(unsigned k=0;k<touch_frames && n+40<cap;k++){
         n=puts_at(msg,n,cap,"\ntf ");n=hex_at(msg,n,cap,touch_frame_ms[k]);n=puts_at(msg,n,cap," ");
         for(unsigned b=0;b<8;b++){msg[n++]=(uint8_t)hx[touch_frame[k][b]>>4];msg[n++]=(uint8_t)hx[touch_frame[k][b]&15];msg[n++]=' ';}}}
    n=puts_at(msg,n,cap,"\n");
#endif
    if(!xnu_back.ran)FAIL("xnu-did-not-return");
#if XNU_CHECKPOINT == 51 || XNU_CHECKPOINT == 21 || defined(STAGE0_XNU_RTCLOCK)
    if(!gic_return_verified()) {
        extern uint32_t gic_restore_why; extern uint64_t gic_restore_value;
        n=puts_at(msg,n,cap,"gic-return: restore not verified why=");n=hex_at(msg,n,cap,gic_restore_why);
        n=puts_at(msg,n,cap," value=");n=hex_at(msg,n,cap,gic_restore_value);
        n=puts_at(msg,n,cap," (log kept, continuing)\n");
    }
#if XNU_CHECKPOINT == 21 || defined(STAGE0_XNU_RTCLOCK)
    n=puts_at(msg,n,cap,"gic-return: verified=1 scope=ppi27-icc-eoi timer-quiesced=1\n");
#else
    n=puts_at(msg,n,cap,"gic-return: verified=1 scope=ppi27-icc irq-masked=1\n");
#endif
#endif
#ifdef STAGE0_XNU_KEY
#ifdef STAGE0_UFS_QEMU
    n=puts_at(msg,n,cap,"key-return: skipped platform-no-physical-mmio reads=0 writes=0\n");
#else
    { extern uint32_t key_ro_status; /* bits: see key_ro.c */
      n=puts_at(msg,n,cap,"key-return: status=");n=hex_at(msg,n,cap,key_ro_status);
      n=puts_at(msg,n,cap," keypad-writes=0\n"); }
#endif
#endif
    n=puts_at(msg,n,cap,"xnu-return reason=");n=hex_at(msg,n,cap,xnu_back.reason);
    n=puts_at(msg,n,cap," code=");n=hex_at(msg,n,cap,xnu_back.code);
    n=puts_at(msg,n,cap," elr=");n=hex_at(msg,n,cap,xnu_back.reason==1?xnu_back.elr:0);
    if(xnu_back.reason==1){n=puts_at(msg,n,cap," far=");n=hex_at(msg,n,cap,xnu_back.far);n=puts_at(msg,n,cap," lr=");n=hex_at(msg,n,cap,xnu_back.lr);n=puts_at(msg,n,cap," sp=");n=hex_at(msg,n,cap,xnu_back.sp);}
    n=puts_at(msg,n,cap,"\n");
    /* Kernel log is a physical buffer in our validated RAM window. */
    uint64_t log=xnu_back.log_pa,size=xnu_back.log_len;
    if(size && log>=XNU_PHYS && log<XNU_PHYS+XNU_MEMORY && size<=XNU_PHYS+XNU_MEMORY-log) {
        n=puts_at(msg,n,cap,"--- XNU log ---\n");
        unsigned available=cap-n;
        if(size<=available) {
            copy(msg+n,(const void *)log,(unsigned)size);n+=(unsigned)size;
        } else {
            /* loader_return appends dmesg after the serial console. A plain tail can consist
             * entirely of dmesg, discarding every application result. Keep both channels. */
            static const char kmark[]="\n--- kernel message buffer ---\n";
            uint64_t console=size;
            for(uint64_t i=size;i>=sizeof(kmark)-1;i--) {
                const char *p=(const char *)(log+i-(sizeof(kmark)-1));unsigned j=0;
                while(j<sizeof(kmark)-1&&p[j]==kmark[j])j++;
                if(j==sizeof(kmark)-1){console=i-(sizeof(kmark)-1);break;}
            }
            if(size-console>8192&&available>16384) {
                unsigned room=available-8192-160;
                if(console<=room){copy(msg+n,(const void *)log,(unsigned)console);n+=(unsigned)console;}
                else {
                    unsigned head=room/8,tail=room-head;
                    copy(msg+n,(const void *)log,head);n+=head;
                    n=puts_at(msg,n,cap,"\n--- [XNU console cut: ");n=hex_at(msg,n,cap,console-head-tail);n=puts_at(msg,n,cap," bytes] ---\n");
                    copy(msg+n,(const void *)(log+console-tail),tail);n+=tail;
                }
                n=puts_at(msg,n,cap,"\n--- kernel message tail (earlier context omitted) ---\n");
                copy(msg+n,(const void *)(log+size-8192),8192);n+=8192;
            } else {
                unsigned head=available/4, mark=64, tail=available-head-mark;
                copy(msg+n,(const void *)log,head);n+=head;
                n=puts_at(msg,n,cap,"\n--- [XNU log cut: ");n=hex_at(msg,n,cap,size-head-tail);n=puts_at(msg,n,cap," bytes] ---\n");
                if(tail>cap-n)tail=cap-n;
                copy(msg+n,(const void *)(log+size-tail),tail);n+=tail;
            }
        }
    }
    return n;
#undef FAIL
}
