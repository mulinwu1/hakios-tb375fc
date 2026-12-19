/*
 * Borrow an already initialized legacy UFSHCI transfer list, issue only TUR and
 * two fixed READ(10)s, then restore the previous list. No UIC, reset, query,
 * task-management, encryption or device-to-host-direction alternatives exist.
 *
 * Standard layouts: Linux include/ufs/ufshci.h and include/ufs/ufs.h.
 * Protocol completion is polled with a physical-counter deadline. MMU/cache
 * must be off; DMA buffers belong to stage0 beyond the embedded Linux Image.
 */
#include "ufs_ro.h"
#ifdef UFS_M1B
#include "xnu_boot.h"
#endif
#ifdef STAGE0_DISPLAY_SNAPSHOT
#include "display_snapshot.h"
#ifdef STAGE0_DISPLAY_READPROBE
#include "display_readprobe.h"
#endif
#endif

#define CAP 0x00
#define VER 0x08
#define AHIT 0x18
#define IS 0x20
#define IE 0x24
#define HCS 0x30
#define HCE 0x34
#define IACR 0x4c
#define BA 0x50
#define BAU 0x54
#define DBR 0x58
#define CLR 0x5c
#define RSR 0x60
#define CNR 0x64
#define TMDBR 0x78
#define FATAL ((1u << 2) | (1u << 11) | (1u << 12) | (1u << 16) | (1u << 17))
#define CT (1u << 28)
#define DOUT (1u << 25)
#define DIN (2u << 25)
#define RESP 512u
#define PRDT 1024u
#define UCD_BYTES 1152u

/* The same fixed READ(10) engine is compiled by the bounded XNU BSD driver.
 * CPU accesses remain virtual; only descriptor DMA addresses are translated. */
#ifdef UFS_RO_KERNEL
#define UFS_DMA(p) ((uintptr_t)kvtophys((vm_offset_t)(p)))
#else
#define UFS_DMA(p) ((uintptr_t)(p))
#endif

#ifdef __aarch64__
static const uint32_t regs[UFS_RO_SNAPSHOT_WORDS] = {
    CAP, VER, HCE, HCS, BA, BAU, RSR, DBR, TMDBR, IE, IS, CNR, AHIT, IACR, 0x80
};
static uint32_t list[256] __attribute__((aligned(1024)));
static uint8_t command[UCD_BYTES] __attribute__((aligned(128)));
static uint8_t data[UFS_RO_BLOCK * UFS_RO_TAIL_BLOCKS] __attribute__((aligned(4096)));
#endif

static uint32_t get32(const uint8_t *p)
{ return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3]; }
static void put32(uint8_t *p, uint32_t v)
{ p[0] = v >> 24; p[1] = v >> 16; p[2] = v >> 8; p[3] = v; }

/* Validate the complete descriptor, CDB, DMA destinations and fixed read ranges
 * immediately before each doorbell. Reject every unspecified/reserved bit. */
int ufs_ro_permitted(const uint32_t *d, const uint8_t *c,
                     uintptr_t ca, uintptr_t da)
{
    uint32_t n = get32(c + 12), lba = get32(c + 18);
    uint32_t blocks = (uint32_t)c[23] << 8 | c[24];
    int read = c[16] == 0x28;
    if (d[0] != (CT | (read ? DIN : 0)) || d[1] || d[2] != 15 || d[3] ||
        d[4] != (uint32_t)ca || d[5] != (uint32_t)((uint64_t)ca >> 32) ||
        d[6] != ((RESP / 4) << 16 | RESP / 4) ||
        d[7] != ((PRDT / 4) << 16 | (read ? 1u : 0u))) return 0;
    if (c[0] != 1 || c[1] != (read ? 0x40 : 0) || c[2] != UFS_RO_LUN || c[3]) return 0;
    for (unsigned i = 4; i < 12; i++) if (c[i]) return 0;
    if (read) {
#ifdef UFS_RO_KERNEL
        /* XNU driver only: single-block reads inside the LUN2 window stage0 handed over
         * (M3 UFS root: the APFS image inside boot_a). Writes are never widened. */
        extern uint32_t ufs_ro_window_lba, ufs_ro_window_blocks, ufs_data_lba, ufs_data_blocks;
        /* 2026-11-10: 1..UFS_RO_TAIL_BLOCKS (64 KiB) per READ(10), the whole run inside one window. */
        int in_window = blocks >= 1 && blocks <= UFS_RO_TAIL_BLOCKS && ((lba >= ufs_ro_window_lba &&
                        lba - ufs_ro_window_lba < ufs_ro_window_blocks &&
                        ufs_ro_window_blocks - (lba - ufs_ro_window_lba) >= blocks) ||
                        (ufs_data_blocks && lba >= ufs_data_lba && lba - ufs_data_lba < ufs_data_blocks &&
                        ufs_data_blocks - (lba - ufs_data_lba) >= blocks));
#else
        int in_window = 0;
#endif
        if (!((lba == UFS_RO_HEAD_LBA && blocks == 1) || in_window ||
              (lba == UFS_RO_TAIL_LBA && blocks == UFS_RO_TAIL_BLOCKS)) ||
            n != blocks * UFS_RO_BLOCK || c[17] || c[22] || c[25]) return 0;
        const uint32_t *p = (const uint32_t *)(c + PRDT);
        if (p[0] != (uint32_t)da || p[1] != (uint32_t)((uint64_t)da >> 32) ||
            p[2] || p[3] != n - 1) return 0;
        for (unsigned i = 26; i < 32; i++) if (c[i]) return 0;
    } else {
        if (n) return 0;
        for (unsigned i = 16; i < 32; i++) if (c[i]) return 0;
        for (unsigned i = PRDT; i < PRDT + 16; i++) if (c[i]) return 0;
    }
    return 1;
}

/* Device initialization only. SET_FLAG is restricted to fDeviceInit (IDN 1),
 * never descriptors, attributes, write protection, RPMB or other flags. */
int ufs_init_permitted(const uint32_t *d,const uint8_t *c,uintptr_t ca)
{
    if(d[0]!=CT || d[1] || d[2]!=15 || d[3] || d[4]!=(uint32_t)ca ||
       d[5]!=(uint32_t)((uint64_t)ca>>32) ||
       d[6]!=((RESP/4)<<16|RESP/4) || d[7]!=(PRDT/4)<<16)return 0;
    int query=c[0]==0x16;
    if(c[0]!=0 && !query)return 0;
    if(query && !((c[5]==0x81 && c[12]==6) || (c[5]==1 && c[12]==5)))return 0;
    if(query && c[13]!=1)return 0;
    for(unsigned i=1;i<UCD_BYTES;i++) {
        if(query && (i==5 || i==12 || i==13))continue;
        if(c[i])return 0;
    }
    return 1;
}

/* M1a bounded write predicate: permits ONLY WRITE(10) to LUN 2 LBA 120 (1 block,
 * request consume) or LBA 121 (15 blocks, log area). Never LBA 8 (bootctrl),
 * never any other LBA/LUN/length, never encryption or reserved bits. */
int ufs_m1a_write_permitted(const uint32_t *d,const uint8_t *c,
                            uintptr_t ca,uintptr_t da)
{
    uint32_t n=get32(c+12),lba=get32(c+18);
    uint32_t blocks=(uint32_t)c[23]<<8|c[24];
    if(d[0]!=(CT|DOUT) || d[1] || d[2]!=15 || d[3] ||
       d[4]!=(uint32_t)ca || d[5]!=(uint32_t)((uint64_t)ca>>32) ||
       d[6]!=((RESP/4)<<16|RESP/4) || d[7]!=((PRDT/4)<<16|1u))return 0;
    if(c[0]!=1 || c[1]!=0x20 || c[2]!=UFS_RO_LUN || c[3])return 0;
    for(unsigned i=4;i<12;i++)if(c[i])return 0;
    if(c[16]!=0x2a || c[17] || c[22] || c[25])return 0;
    /* LBA 121 x7: the postmortem log, leaving 128..135 to XNU's flight recorder */
    if(!((lba==UFS_RO_TAIL_LBA && blocks==1) ||
         (lba==UFS_RO_TAIL_LBA+1 && blocks==UFS_RO_TAIL_BLOCKS-1) ||
         (lba==UFS_RO_TAIL_LBA+1 && blocks==7)) ||
       n!=blocks*UFS_RO_BLOCK)return 0;
    const uint32_t *p=(const uint32_t *)(c+PRDT);
    if(p[0]!=(uint32_t)da || p[1]!=(uint32_t)((uint64_t)da>>32) ||
       p[2] || p[3]!=n-1)return 0;
    for(unsigned i=26;i<32;i++)if(c[i])return 0;
    return 1;
}

static void zero(void *v, size_t n)
{ uint8_t *p = v; for (size_t i = 0; i < n; i++) p[i] = 0; }
#ifdef __aarch64__
static uint32_t crc32(const uint8_t *p, unsigned n)
{
    uint32_t c = ~0u;
    for (unsigned i = 0; i < n; i++) {
        c ^= p[i];
        for (unsigned b = 0; b < 8; b++) c = c >> 1 ^ (0xedb88320u & (0u - (c & 1)));
    }
    return ~c;
}

static void barrier(void) { __asm__ volatile("dsb sy" ::: "memory"); }
static uint64_t ticks(void)
{ uint64_t t; __asm__ volatile("isb; mrs %0, cntpct_el0" : "=r"(t)); return t; }
static uint64_t frequency(void)
{ uint64_t t; __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(t)); return t; }
static uint32_t rd(uintptr_t b, unsigned r)
{ return *(volatile uint32_t *)(b + r); }
static void wr(uintptr_t b, unsigned r, uint32_t v)
{ *(volatile uint32_t *)(b + r) = v; barrier(); }
static int wait_bits(uintptr_t b, unsigned reg, uint32_t mask, uint32_t want)
{
    uint64_t start = ticks(), limit = frequency() / 2; /* 500 ms, no unbounded waits */
    do {
        if ((rd(b, reg) & mask) == want) return 1;
        __asm__ volatile("yield");
    } while (ticks() - start < limit);
    return 0;
}
static void cache(void *v, size_t n)
{
    uint64_t ctr; __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    uintptr_t line = 4ul << ((ctr >> 16) & 15), end = (uintptr_t)v + n;
    for (uintptr_t p = (uintptr_t)v & ~(line - 1); p < end; p += line)
        __asm__ volatile("dc civac, %0" : : "r"(p) : "memory");
    barrier();
}
static void snapshot(uintptr_t b, uint32_t *v)
{ for (unsigned i = 0; i < UFS_RO_SNAPSHOT_WORDS; i++) v[i] = rd(b, regs[i]); }
static unsigned fail(uintptr_t b,struct ufs_ro_result *r,unsigned status)
{
    if(!r->failure_valid) {r->failure_valid=1;r->failure_is=rd(b,IS);r->failure_dbr=rd(b,DBR);}
    return status;
}

static int issue(uintptr_t b, struct ufs_ro_result *r, uint32_t lba, unsigned blocks)
{
    unsigned n = blocks * UFS_RO_BLOCK;
#ifdef UFS_RO_KERNEL
    /* XNU: only the bytes this command uses (was 64 KiB zeroed + cleaned twice per 4 KiB read). */
    unsigned dn = n;
    zero(list, 32); zero(command, sizeof(command));
#else
    unsigned dn = sizeof(data);
    zero(list, sizeof(list)); zero(command, sizeof(command)); zero(data, sizeof(data));
#endif
    command[0] = 1; command[1] = blocks ? 0x40 : 0; command[2] = UFS_RO_LUN;
    put32(command + 12, n);
    if (blocks) {
        command[16] = 0x28; put32(command + 18, lba);
        command[23] = blocks >> 8; command[24] = blocks;
        uint32_t *p = (uint32_t *)(command + PRDT);
        p[0] = UFS_DMA(data); p[1] = (uint64_t)UFS_DMA(data) >> 32;
        p[3] = n - 1;
    }
    list[0] = CT | (blocks ? DIN : 0); list[2] = 15;
    list[4] = UFS_DMA(command); list[5] = (uint64_t)UFS_DMA(command) >> 32;
    list[6] = (RESP / 4) << 16 | RESP / 4;
    list[7] = (PRDT / 4) << 16 | (blocks ? 1 : 0);
    cache(list, sizeof(list)); cache(command, sizeof(command)); cache(data, dn);
    if (!ufs_ro_permitted(list, command, UFS_DMA(command), UFS_DMA(data)) ||
        rd(b, BA) != (uint32_t)UFS_DMA(list) ||
        rd(b, BAU) != (uint32_t)((uint64_t)UFS_DMA(list) >> 32) ||
        rd(b, RSR) != 1 || rd(b, DBR) || rd(b, TMDBR) || (rd(b, IS) & FATAL))
        return fail(b,r,UFS_RO_POLICY);
    r->commands++;
    wr(b, DBR, 1);
    if (!wait_bits(b, DBR, 1, 0)) return fail(b,r,UFS_RO_TIMEOUT);
    cache(list, 32); cache(command, sizeof(command)); cache(data, dn);
    r->ocs = list[2] & 255;
    const uint8_t *p = command + RESP;
    r->response = get32(p + 4);
    if (!r->head_bytes) for (unsigned i = 0; i < 64; i++) r->head[i] = p[i];
    unsigned sense_len = (unsigned)p[32] << 8 | p[33];
    unsigned format = p[34] & 0x7f;
    unsigned key = (format == 0x70 || format == 0x71) ? p[36] & 15 :
                   (format == 0x72 || format == 0x73) ? p[35] & 15 : 0;
    int unit_attention = !blocks && p[7] == 2 && p[6] <= 1 &&
                         sense_len >= 8 && key == 6;
    if (r->ocs || p[0] != 0x21 || p[2] != UFS_RO_LUN || p[3] || (p[6] && !unit_attention) ||
        (p[1] & 0x60) || get32(p + 12) || (rd(b, IS) & FATAL)) return fail(b,r,UFS_RO_RESPONSE);
    /* TUR may consume one Unit Attention. Never accept CHECK CONDITION for a read. */
    if (p[7] && !unit_attention)
        return fail(b,r,UFS_RO_RESPONSE);
    r->completed++;
#ifdef UFS_RO_KERNEL
    if (blocks && lba != UFS_RO_HEAD_LBA) { r->head_bytes = n; r->head_crc = 0; return UFS_RO_OK; }  /* CRC only for the head check */
#endif
    if (blocks == 1) {
        r->head_bytes = n; r->head_crc = crc32(data, n);
        for (unsigned i = 0; i < sizeof(r->head); i++) r->head[i] = data[i];
    } else if (blocks) { r->tail_bytes = n; r->tail_crc = crc32(data, n); }
    return UFS_RO_OK;
}

#ifdef UFS_M1A
#define TX_CAP (UFS_RO_BLOCK * (UFS_RO_TAIL_BLOCKS - 1))
static uint8_t tx_data[TX_CAP] __attribute__((aligned(4096)));
static int issue_write(uintptr_t b,struct ufs_ro_result *r,uint32_t lba,unsigned blocks)
{
    zero(list,sizeof(list));zero(command,sizeof(command));
    unsigned n=blocks*UFS_RO_BLOCK;
    command[0]=1;command[1]=0x20;command[2]=UFS_RO_LUN;
    put32(command+12,n);
    command[16]=0x2a;put32(command+18,lba);
    command[23]=blocks>>8;command[24]=blocks;
    uint32_t *prdt=(uint32_t *)(command+PRDT);
    prdt[0]=(uintptr_t)tx_data;prdt[1]=(uint64_t)(uintptr_t)tx_data>>32;
    prdt[3]=n-1;
    list[0]=CT|DOUT;list[2]=15;
    list[4]=(uintptr_t)command;list[5]=(uint64_t)(uintptr_t)command>>32;
    list[6]=(RESP/4)<<16|RESP/4;list[7]=(PRDT/4)<<16|1;
    cache(list,sizeof(list));cache(command,sizeof(command));cache(tx_data,n);
    if(!ufs_m1a_write_permitted(list,command,(uintptr_t)command,(uintptr_t)tx_data) ||
       rd(b,BA)!=(uint32_t)(uintptr_t)list ||
       rd(b,BAU)!=(uint32_t)((uint64_t)(uintptr_t)list>>32) ||
       rd(b,RSR)!=1 || rd(b,DBR) || rd(b,TMDBR) || (rd(b,IS)&FATAL))
        return fail(b,r,UFS_RO_POLICY);
    r->commands++;r->write_sent++;
    wr(b,DBR,1);
    if(!wait_bits(b,DBR,1,0))return fail(b,r,UFS_RO_TIMEOUT);
    cache(list,sizeof(list));cache(command,sizeof(command));
    r->ocs=list[2]&255;
    const uint8_t *p=command+RESP;
    r->response=get32(p+4);
    if(r->ocs || p[0]!=0x21 || p[2]!=UFS_RO_LUN || p[3] || p[6] || p[7] ||
       (p[1]&0x60) || get32(p+12) || (rd(b,IS)&FATAL))
        return fail(b,r,UFS_RO_RESPONSE);
    r->completed++;r->write_completed++;
    wr(b,CNR,rd(b,CNR)&1);wr(b,IS,rd(b,IS)&1);
    return UFS_RO_OK;
}
static unsigned put_str(uint8_t *dst,unsigned pos,const char *s)
{
    while(*s && pos<4096)dst[pos++]=(uint8_t)*s++;
    return pos;
}
static unsigned put_hex(uint8_t *dst,unsigned pos,uint64_t v)
{
    static const char hex[]="0123456789abcdef";
    dst[pos++]='0';dst[pos++]='x';
    for(int s=60;s>=0;s-=4)dst[pos++]=hex[(v>>s)&15];
    return pos;
}
#ifdef STAGE0_POSTMORTEM_RING
/* A boot after an XNU that never came back (watchdog reset, hang): LBA120 still says "consumed"
 * (M1AD state 2) and no log was written. XNU's console (pe_serial.c tbcon) mirrored everything it
 * printed into a ring in DRAM below the XNU window, which a warm reset leaves alone (HakiOS
 * mtkloader recovers XNU's log the same way). Write the ring's tail as the log of that request,
 * same M1AL format as a normal return, then mark LBA120 state 4 so it is done once. */
#define RING_MAGIC 0x54425247u /* "TBRG" */
static int m1a_postmortem(uintptr_t b,struct ufs_ro_result *r)
{
    uint32_t seq=get32(data+12),token=get32(data+16);
    uint8_t tag[64];
    for(unsigned i=0;i<64;i++)tag[i]=data[64+i];
    tag[63]=0;
    /* Mark first, then touch DRAM: if reading it hangs (a protected region did, once, and every
     * boot after that looped here: devloop 20261107T163946Z), the next boot sees state 4 and
     * goes straight to LOS. */
    zero(tx_data,UFS_RO_BLOCK);
    put32(tx_data,0x4d314144u); /* "M1AD" */
    put32(tx_data+4,1u);
    put32(tx_data+8,4u);        /* postmortem taken */
    put32(tx_data+12,seq);
    put32(tx_data+16,token);
    for(unsigned i=0;i<64;i++)tx_data[64+i]=tag[i];
    put32(tx_data+20,crc32(tx_data+64,4032));
    int st=issue_write(b,r,UFS_RO_TAIL_LBA,1);
    if(st)return st;
    /* LBA 121..127 only: 128..135 hold XNU's flight recorder (hakios.tb375fc_ufs_ro.c), the log of
     * the run that hung, which DRAM no longer has after the watchdog reset. */
    const unsigned log_bytes=UFS_RO_BLOCK*7;
    zero(tx_data,log_bytes);
    uint8_t *msg=tx_data+64;
    unsigned len=0,cap=log_bytes-64;
    len=put_str(msg,len,"TB375FC stage0 postmortem: XNU did not return (hang or watchdog reset). tag=");
    len=put_str(msg,len,(const char *)tag);
    len=put_str(msg,len,"\n");
    const volatile uint32_t *h=(const volatile uint32_t *)(uintptr_t)STAGE0_POSTMORTEM_RING;
    const volatile uint8_t *ring=(const volatile uint8_t *)(uintptr_t)(STAGE0_POSTMORTEM_RING+16);
    uint32_t size=h[1],head=h[2];
    len=put_str(msg,len,"diag: rh3="); len=put_hex(msg,len,h[3]);
    len=put_str(msg,len," src="); len=put_hex(msg,len,*(volatile uint32_t *)0x1440202cu);
    len=put_str(msg,len," c1="); len=put_hex(msg,len,*(volatile uint32_t *)0x14402050u);
    len=put_str(msg,len," a1="); len=put_hex(msg,len,*(volatile uint32_t *)0x14402f60u);
    len=put_str(msg,len," p1="); len=put_hex(msg,len,*(volatile uint32_t *)0x14402064u);
    len=put_str(msg,len,"\n");
    if(h[0]==RING_MAGIC && size && size<=0x10000-16) {
        len=put_str(msg,len,"--- console ring (last bytes) ---\n");
        uint32_t n=head<size?head:size;
        if(n>cap-len)n=cap-len;
        for(uint32_t i=0,start=head-n;i<n;i++)msg[len++]=ring[(start+i)%size];
    } else {
        len=put_str(msg,len,"no console ring in DRAM (wiped by the reset, or XNU died before the console)\n");
    }
    put32(tx_data,0x4d31414cu); /* "M1AL" */
    put32(tx_data+4,1u);
    put32(tx_data+8,seq);
    put32(tx_data+12,token);
    put32(tx_data+16,len);
    put32(tx_data+20,crc32(msg,len));
    r->log_crc=crc32(tx_data,log_bytes);
    r->stage=5;
    st=issue_write(b,r,UFS_RO_TAIL_LBA+1,7);
    if(st)return st;
    r->m1a_state=4;
    return UFS_RO_OK;
}
#endif
static int m1a_process(uintptr_t b,struct ufs_ro_result *r)
{
#ifdef STAGE0_POSTMORTEM_RING
    if(get32(data)==0x4d314144u && get32(data+4)==1u && get32(data+8)==2u)
        return m1a_postmortem(b,r);
#endif
    r->m1a_state=1; /* idle: no armed request */
    if(get32(data)!=0x4d314152u || get32(data+4)!=1u || get32(data+8)!=1u)
        return UFS_RO_OK;
    uint32_t seq=get32(data+12),token=get32(data+16),req_crc=get32(data+20);
    if(crc32(data+64,4032)!=req_crc) {
        r->m1a_state=2; /* invalid request checksum */
        return UFS_RO_OK;
    }
    uint8_t tag[64];
    for(unsigned i=0;i<64;i++)tag[i]=data[64+i];
    tag[63]=0;
    /* Step 1: Disarm/consume request block (LBA 120) BEFORE any further work. */
    zero(tx_data,UFS_RO_BLOCK);
    put32(tx_data,0x4d314144u); /* "M1AD" */
    put32(tx_data+4,1u);
    put32(tx_data+8,2u);        /* consumed */
    put32(tx_data+12,seq);
    put32(tx_data+16,token);
    for(unsigned i=0;i<64;i++)tx_data[64+i]=tag[i];
    put32(tx_data+20,crc32(tx_data+64,4032));
    uint32_t expect_hdr_crc=crc32(tx_data,UFS_RO_BLOCK);
    r->stage=4;
    int st=issue_write(b,r,UFS_RO_TAIL_LBA,1);
    if(st)return st;
    /* Step 2: Format loader diagnostic log into LBA 121..135 (15 blocks = 60 KiB). */
    const unsigned log_bytes=UFS_RO_BLOCK*(UFS_RO_TAIL_BLOCKS-1);
    zero(tx_data,log_bytes);
    uint64_t el=0,midr=0,mpidr=0,cntfrq=0,cntpct=0;
    __asm__ volatile("mrs %0, CurrentEL":"=r"(el));
    __asm__ volatile("mrs %0, midr_el1":"=r"(midr));
    __asm__ volatile("mrs %0, mpidr_el1":"=r"(mpidr));
    __asm__ volatile("mrs %0, cntfrq_el0":"=r"(cntfrq));
    __asm__ volatile("isb; mrs %0, cntpct_el0":"=r"(cntpct));
    unsigned len=0;
    uint8_t *msg=tx_data+64;
    len=put_str(msg,len,"TB375FC stage0 M1a partition channel OK\nseq=");
    len=put_hex(msg,len,seq);
    len=put_str(msg,len," token=");
    len=put_hex(msg,len,token);
    len=put_str(msg,len," el=");
    len=put_hex(msg,len,el>>2);
    len=put_str(msg,len," midr=");
    len=put_hex(msg,len,midr);
    len=put_str(msg,len," mpidr=");
    len=put_hex(msg,len,mpidr);
    len=put_str(msg,len," cntfrq=");
    len=put_hex(msg,len,cntfrq);
    len=put_str(msg,len," cntpct=");
    len=put_hex(msg,len,cntpct);
    len=put_str(msg,len," tag=");
    len=put_str(msg,len,(const char *)tag);
    len=put_str(msg,len,"\n");
#ifdef UFS_M1B
#ifdef STAGE0_NEXT_HOOK
    stage0_next_hook(); /* write the head of the log before XNU runs: a kernel that hangs silently is not lost entirely */
#endif
#ifdef STAGE0_DISPLAY_SNAPSHOT
    /* Request already consumed; no display reads occur for an unarmed boot. */
#ifdef STAGE0_DISPLAY_READPROBE
    len+=display_readprobe_log(msg+len, TX_CAP-64-len);
#else
    len+=display_snapshot_log(msg+len, TX_CAP-64-len);
#endif
#endif
#ifdef STAGE0_XNU_UFS_RO
    xnu_boot_ufs_ro(b, r->head_crc);
#endif
    len+=xnu_boot_run(msg+len, TX_CAP-64-len);
    /* debug marker: xnu_boot_run returned (checkpoint hit). Write M1AD state 5 to LBA120
     * right away (saving the first 8 KiB of tx_data in data[]), then continue as before.
     * Final state seen from Android: 5 = returned then log/verify path did not finish,
     * 3 = the whole path finished, 4 = postmortem (xnu never returned). */
    {
        for (unsigned i = 0; i < 8192; i++) data[i] = tx_data[i];
        zero(tx_data, UFS_RO_BLOCK);
        put32(tx_data, 0x4d314144u); put32(tx_data + 4, 1u); put32(tx_data + 8, 5u);
        put32(tx_data + 12, seq); put32(tx_data + 16, token);
        for (unsigned i = 0; i < 64; i++) tx_data[64 + i] = tag[i];
        put32(tx_data + 20, crc32(tx_data + 64, 4032));
        expect_hdr_crc = crc32(tx_data, UFS_RO_BLOCK);
        (void)issue_write(b, r, UFS_RO_TAIL_LBA, 1);
        for (unsigned i = 0; i < 8192; i++) tx_data[i] = data[i];
    }
#endif
    uint32_t body_crc=crc32(msg,len);
    put32(tx_data,0x4d31414cu); /* "M1AL" */
    put32(tx_data+4,1u);
    put32(tx_data+8,seq);
    put32(tx_data+12,token);
    put32(tx_data+16,len);
    put32(tx_data+20,body_crc);
    put32(tx_data+24,(uint32_t)(el>>2));
    put32(tx_data+28,(uint32_t)cntfrq);
    put32(tx_data+32,(uint32_t)(cntpct>>32));
    put32(tx_data+36,(uint32_t)cntpct);
    r->log_crc=crc32(tx_data,log_bytes);
    r->stage=5;
    st=issue_write(b,r,UFS_RO_TAIL_LBA+1,UFS_RO_TAIL_BLOCKS-1);
    if(st)return st;
    /* Step 3: Read back all 16 tail blocks (LBA 120..135) and verify both CRCs. */
    r->stage=6;
    st=issue(b,r,UFS_RO_TAIL_LBA,UFS_RO_TAIL_BLOCKS);
    if(st)return st;
    if(crc32(data,UFS_RO_BLOCK)!=expect_hdr_crc ||
       crc32(data+UFS_RO_BLOCK,log_bytes)!=r->log_crc)
        return fail(b,r,UFS_RO_WRITE_VERIFY);
    r->m1a_state=3; /* consumed, logged and readback-verified */
    return UFS_RO_OK;
}
#endif

#ifndef UFS_RO_KERNEL
void ufs_ro_probe(uintptr_t b, struct ufs_ro_result *r)
{
    zero(r, sizeof(*r)); r->ocs = 15;
    uint64_t el, ctl;
    __asm__ volatile("mrs %0, CurrentEL" : "=r"(el));
    if (el == 4) __asm__ volatile("mrs %0, sctlr_el1" : "=r"(ctl));
    else if (el == 8) __asm__ volatile("mrs %0, sctlr_el2" : "=r"(ctl));
    else { r->status = UFS_RO_ENTRY; return; }
    /* bring-up: SCTLR M/C/I bits not required off (author LK state not reproduced); keep only cntfrq */
    if (!frequency()) { r->status = UFS_RO_ENTRY; return; }
    snapshot(b, r->before);
    r->status = UFS_RO_PRECHECK;
    /* bring-up: precheck skipped; try the controller switch sequence anyway */ if (0) goto done;
    if (!(rd(b, CAP) & (1u << 24)) &&
        (((uint64_t)(uintptr_t)list + sizeof(list) - 1) >> 32 ||
         ((uint64_t)(uintptr_t)command + sizeof(command) - 1) >> 32 ||
#ifdef UFS_M1A
         ((uint64_t)(uintptr_t)tx_data + sizeof(tx_data) - 1) >> 32 ||
#endif
         ((uint64_t)(uintptr_t)data + sizeof(data) - 1) >> 32)) {
        r->status = UFS_RO_DMA_RANGE; goto done;
    }
    uint32_t old_lo = rd(b, BA), old_hi = rd(b, BAU), old_ie = rd(b, IE);
    uint32_t old_is = rd(b, IS), old_cnr = rd(b, CNR);
    wr(b, IE, 0); wr(b, RSR, 0);
    r->status = UFS_RO_STOP;
    if (wait_bits(b, RSR, 1, 0) && !rd(b, DBR)) {
        wr(b, BA, (uintptr_t)list); wr(b, BAU, (uint64_t)(uintptr_t)list >> 32);
        wr(b, RSR, 1);
        r->status = UFS_RO_SWITCH;
        if (wait_bits(b, RSR, 1, 1)) {
            r->stage = 1; r->status = issue(b, r, 0, 0);
#ifdef UFS_COLD_READ
            /* A fresh reset may report one Unit Attention. Require a clean
             * TUR before reading; a second CHECK CONDITION is an error. */
            if(!r->status && (r->response&255)==2) {
                r->status=issue(b,r,0,0);
                if(!r->status && (r->response&255))r->status=fail(b,r,UFS_RO_RESPONSE);
            }
#endif
            if (!r->status) { r->stage = 2; r->status = issue(b, r, UFS_RO_HEAD_LBA, 1); }
            if (!r->status) { r->stage = 3; r->status = issue(b, r, UFS_RO_TAIL_LBA, UFS_RO_TAIL_BLOCKS); }
#ifdef UFS_M1A
            if (!r->status) r->status = m1a_process(b, r);
#endif
        }
    }
    /* A timed-out command must not DMA into Linux later. Clear only our slot,
     * stop its list, and change the base only once the doorbell is empty. */
    if (rd(b, BA) == (uint32_t)(uintptr_t)list &&
        rd(b, BAU) == (uint32_t)((uint64_t)(uintptr_t)list >> 32) && (rd(b, DBR) & 1)) {
        wr(b, CLR, ~1u);
        (void)wait_bits(b, DBR, 1, 0);
    }
    wr(b, RSR, 0);
    if (wait_bits(b, RSR, 1, 0) && rd(b, DBR) == 0) {
        wr(b, CNR, (rd(b, CNR) & ~old_cnr) & 1);
        wr(b, IS, (rd(b, IS) & ~old_is) & 1);
        wr(b, BA, old_lo); wr(b, BAU, old_hi); wr(b, RSR, 1);
        r->restored = wait_bits(b, RSR, 1, 1) && rd(b, BA) == old_lo &&
                      rd(b, BAU) == old_hi && rd(b, DBR) == 0;
    }
    if (!r->restored) r->status = UFS_RO_RESTORE;
    wr(b, IE, old_ie);
done:
    snapshot(b, r->after);
}
#endif /* !UFS_RO_KERNEL */

#ifdef UFS_COLD_READ
void ufs_cold_init(struct ufs_cold_result *r)
{ zero(r,sizeof(*r));r->read.status=UFS_RO_ENTRY;r->ocs=15; }
static unsigned dev_issue(uintptr_t b,struct ufs_cold_result *r,unsigned op)
{
    zero(list,sizeof(list));zero(command,sizeof(command));
    if(op) {command[0]=0x16;command[5]=op==6?0x81:1;command[12]=op;command[13]=1;}
    list[0]=CT;list[2]=15;list[4]=(uintptr_t)command;
    list[5]=(uint64_t)(uintptr_t)command>>32;
    list[6]=(RESP/4)<<16|RESP/4;list[7]=(PRDT/4)<<16;
    cache(list,sizeof(list));cache(command,sizeof(command));
    if(!ufs_init_permitted(list,command,(uintptr_t)command) || rd(b,BA)!=(uint32_t)(uintptr_t)list ||
       rd(b,BAU)!=(uint32_t)((uint64_t)(uintptr_t)list>>32) || rd(b,RSR)!=1 ||
       rd(b,DBR) || rd(b,TMDBR) || (rd(b,IS)&FATAL))return UFS_RO_POLICY;
    r->sent++;wr(b,DBR,1);
    if(!wait_bits(b,DBR,1,0))return UFS_RO_TIMEOUT;
    cache(list,sizeof(list));cache(command,sizeof(command));
    const uint8_t *p=command+RESP;r->ocs=list[2]&255;r->response=get32(p+4);
    for(unsigned i=0;i<64;i++)r->read.head[i]=p[i];
    if(r->ocs || p[0]!=(op?0x36:0x20) || p[1] || p[2] || p[3] ||
       p[6] || p[7] || p[8] || p[10] || p[11] || (rd(b,IS)&FATAL))return UFS_RO_RESPONSE;
    if(op && (p[12]!=op || p[13]!=1 || p[14] || p[15] || p[18] || p[19]))return UFS_RO_RESPONSE;
    if(op==5) {r->flag=get32(p+20);if(r->flag>1)return UFS_RO_RESPONSE;}
    r->completed++;wr(b,CNR,rd(b,CNR)&1);wr(b,IS,rd(b,IS)&1);
    return UFS_RO_OK;
}
void ufs_cold_probe(uintptr_t b,struct ufs_cold_result *r)
{
    ufs_cold_init(r);r->read.status=UFS_RO_PRECHECK;
    if(rd(b,HCE)!=1 || (rd(b,HCS)&0xb)!=0xb || rd(b,BA) || rd(b,BAU) ||
       rd(b,RSR) || rd(b,DBR) || rd(b,TMDBR) || rd(b,IE) || rd(b,CNR) ||
       rd(b,AHIT) || rd(b,IACR) || (rd(b,IS)&FATAL))return;
    r->read.status=UFS_RO_DMA_RANGE;
    if(!(rd(b,CAP)&(1u<<24)) && (((uint64_t)(uintptr_t)list+sizeof(list)-1)>>32 ||
       ((uint64_t)(uintptr_t)command+sizeof(command)-1)>>32 ||
#ifdef UFS_M1A
       ((uint64_t)(uintptr_t)tx_data+sizeof(tx_data)-1)>>32 ||
#endif
       ((uint64_t)(uintptr_t)data+sizeof(data)-1)>>32))return;
    zero(list,sizeof(list));cache(list,sizeof(list));
    wr(b,BA,(uintptr_t)list);wr(b,BAU,(uint64_t)(uintptr_t)list>>32);wr(b,RSR,1);
    r->read.status=UFS_RO_SWITCH;
    if(!wait_bits(b,RSR,1,1))goto cleanup;
    r->stage=1;r->read.status=dev_issue(b,r,0);if(r->read.status)goto cleanup;
    r->stage=2;r->read.status=dev_issue(b,r,6);if(r->read.status)goto cleanup;
    r->stage=3;r->flag=1;
    uint64_t start=ticks(),limit=frequency();
    do {
        r->polls++;r->read.status=dev_issue(b,r,5);if(r->read.status)goto cleanup;
        if(!r->flag)break;
        uint64_t t=ticks();while(ticks()-t<frequency()/1000)__asm__ volatile("yield");
    } while(ticks()-start<limit && r->polls<1024);
    if(r->flag) {r->read.status=UFS_RO_INIT_BUSY;goto cleanup;}
    r->stage=4;ufs_ro_probe(b,&r->read);
cleanup:
    r->is=r->read.failure_valid?r->read.failure_is:rd(b,IS);
    r->dbr=r->read.failure_valid?r->read.failure_dbr:rd(b,DBR);
    if(rd(b,DBR)&1) {wr(b,CLR,~1u);(void)wait_bits(b,DBR,1,0);}
    wr(b,RSR,0);
    if(wait_bits(b,RSR,1,0) && !rd(b,DBR)) {
        wr(b,CNR,rd(b,CNR)&1);wr(b,IS,rd(b,IS)&1);
        wr(b,BA,0);wr(b,BAU,0);
        r->restored=!rd(b,BA) && !rd(b,BAU) && !rd(b,RSR) && !rd(b,DBR);
    }
    if(!r->restored)r->read.status=UFS_RO_RESTORE;
}
void ufs_cold_encode(const struct ufs_cold_result *r,uint8_t *p)
{
    const struct ufs_ro_result *a=&r->read;
    const uint32_t h[24]={a->status,r->restored,r->stage,r->sent,r->completed,r->polls,
        r->flag,r->ocs,r->response,a->commands,a->completed,a->stage,a->ocs,a->response,
        a->head_bytes,a->head_crc,a->tail_bytes,a->tail_crc,r->is,r->dbr,
#ifdef UFS_M1A
        a->m1a_state,(a->write_sent<<16)|a->write_completed,
        a->log_crc,(uint32_t)(uintptr_t)list
#else
        (uint32_t)(uintptr_t)list,(uint32_t)((uint64_t)(uintptr_t)list>>32),
        (uint32_t)(uintptr_t)command,(uint32_t)(uintptr_t)data
#endif
    };
    for(unsigned i=0;i<24;i++)put32(p+4*i,h[i]);
    for(unsigned i=0;i<64;i++)p[96+i]=a->head[i];
}
#endif
#else
/* Host tests exercise the actual policy and encoding, never an emulated HCI. */
void ufs_ro_probe(uintptr_t b, struct ufs_ro_result *r)
{ (void)b; zero(r, sizeof(*r)); r->status = UFS_RO_ENTRY; }
#endif

void ufs_ro_encode(const struct ufs_ro_result *r, uint8_t *w)
{
    const uint32_t header[16] = {0x55465331, 1, r->status, r->restored, r->commands,
        r->completed, UFS_RO_LUN, UFS_RO_BLOCK, UFS_RO_HEAD_LBA, r->head_bytes,
        r->head_crc, UFS_RO_TAIL_LBA, r->tail_bytes, r->tail_crc, r->ocs,
        r->stage << 24 | (r->response & 0xffffff)};
    for (unsigned i = 0; i < 16; i++) put32(w + i * 4, header[i]);
    for (unsigned i = 0; i < UFS_RO_SNAPSHOT_WORDS; i++) {
        put32(w + 64 + i * 4, r->before[i]);
        put32(w + 64 + UFS_RO_SNAPSHOT_WORDS * 4 + i * 4, r->after[i]);
    }
    for (unsigned i = 0; i < 64; i++) w[64 + 2 * UFS_RO_SNAPSHOT_WORDS * 4 + i] = r->head[i];
}

#if defined(__aarch64__) && !defined(UFS_COLD_READ) && !defined(UFS_RO_KERNEL)
int stage0_record_blob(uint8_t *, const char *, const uint8_t *, uint32_t);
extern int stage0_last_status;
void stage0_ufs_main(uint8_t *fdt)
{
    struct ufs_ro_result result;
    uint8_t wire[UFS_RO_RESULT_BYTES];
    uintptr_t base = 0x112b0000;
#ifdef STAGE0_UFS_QEMU
    extern uintptr_t ufs_qemu_prepare(void);
    base = ufs_qemu_prepare();
#endif
    ufs_ro_probe(base, &result);
    ufs_ro_encode(&result, wire);
    stage0_last_status = stage0_record_blob(fdt, UFS_RO_PROP, wire, sizeof(wire));
    /* Never hand memory to Linux while an unquiesced DMA engine might still
     * own it. No controller reset here: let the platform watchdog recover. */
    if (result.status == UFS_RO_RESTORE) for (;;) __asm__ volatile("wfe");
}
#endif
