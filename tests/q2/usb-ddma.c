/* Compiles the exact descriptor engine used by usb.c, not a Python replica. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../hw/mips/x2000/usb-ddma.h"

static uint8_t mem[131072], data[65536];
static unsigned calls, fail_at;
static bool access_mem(void *opaque, uint32_t addr, void *buf, size_t len, bool write)
{
    (void)opaque;
    calls++;
    if ((fail_at && calls == fail_at) || addr > sizeof(mem) ||
        len > sizeof(mem) - addr) { return false; }
    if (write) { memcpy(mem + addr, buf, len); }
    else { memcpy(buf, mem + addr, len); }
    return true;
}
static void descriptor(unsigned addr, uint32_t status, unsigned buf)
{
    ddma_put32(mem + addr, status); ddma_put32(mem + addr + 4, buf);
}
static uint32_t status(unsigned addr) { return ddma_get32(mem + addr); }
static void reset(void) { memset(mem, 0, sizeof(mem)); calls = fail_at = 0; }
static DdmaResult transfer(DdmaState *s, uint32_t *cursor, unsigned size, bool in)
{
    return ddma_transfer(s, cursor, access_mem, NULL, data, size, 64, in, false);
}
static void out_cross_descriptor(void)
{
    reset(); descriptor(8, 16, 4096);
    descriptor(16, DDMA_LAST | DDMA_IOC | 128, 4112);
    DdmaState s = {0}; uint32_t cursor = 8;
    for (unsigned i=0;i<64;i++) { data[i]=i+1; }
    DdmaResult r=transfer(&s,&cursor,64,false);
    assert(r.bytes==64 && !r.complete && !r.error && s.active);
    assert(cursor==16 && (status(8)&DDMA_OWNER)==DDMA_DONE);
    assert((status(16)&DDMA_COUNT)==80);
    assert(!memcmp(mem+4096,data,64));
    memset(data,0x55,16);r=transfer(&s,&cursor,16,false);
    assert(r.bytes==16 && r.complete && !r.error);
    assert((status(16)&DDMA_COUNT)==64);
    assert(!memcmp(mem+4160,data,16));
}
static void out_overflow(void)
{
    reset(); descriptor(8, DDMA_LAST | DDMA_IOC | 16,4096);
    DdmaState s={0};uint32_t cursor=8;
    memset(data,0x33,64);
    DdmaResult r=transfer(&s,&cursor,64,false);
    assert(r.error && !r.complete && !r.interrupt && r.bytes==16);
    assert((status(8)&(3u<<28))==(3u<<28));
    assert(mem[4112]==0);
}
int main(int argc, char **argv)
{
    if(argc==2 && !strcmp(argv[1],"out-cross")){out_cross_descriptor();return 0;}
    if(argc==2 && !strcmp(argv[1],"out-overflow")){out_overflow();return 0;}
    out_cross_descriptor();out_overflow();
    reset(); descriptor(8, DDMA_OWNER | DDMA_LAST | 16, 4096);
    DdmaState s = {0}; uint32_t cursor = 8;
    DdmaResult r = transfer(&s, &cursor, 16, true);
    assert(r.blocked && !r.complete && !r.error && calls == 1);
    assert(status(8) == (DDMA_OWNER | DDMA_LAST | 16));

    reset(); descriptor(8, DDMA_LAST | DDMA_IOC | 128, 4096);
    for (unsigned i = 0; i < 128; i++) { mem[4096+i] = i; }
    s = (DdmaState){0}; cursor = 8;
    r = transfer(&s, &cursor, 64, true);
    assert(r.bytes == 64 && !r.complete && !r.interrupt && s.active);
    assert((status(8) & DDMA_OWNER) == DDMA_BUSY);
    assert((status(8) & DDMA_COUNT) == 64);
    assert(!memcmp(data, mem+4096, 64));
    r = transfer(&s, &cursor, 64, true);
    assert(r.bytes == 64 && r.complete && r.interrupt && !s.active);
    assert((status(8) & DDMA_OWNER) == DDMA_DONE);
    assert(!(status(8) & DDMA_COUNT));
    assert(!memcmp(data, mem+4160, 64));

    /* OUT short and SETUP close descriptors with exact residual counts. */
    reset(); descriptor(8, DDMA_LAST | DDMA_IOC | 64, 4096);
    s = (DdmaState){0}; cursor = 8; memset(data, 0x5a, 8);
    r = ddma_transfer(&s, &cursor, access_mem, NULL, data, 8, 64, false, true);
    assert(r.bytes == 8 && r.complete && r.interrupt);
    assert((status(8) & (DDMA_OWNER | DDMA_COUNT | DDMA_SETUP)) ==
           (DDMA_DONE | DDMA_SETUP | 56));
    assert(!memcmp(mem+4096, data, 8));
    reset(); descriptor(8, DDMA_LAST | DDMA_IOC | 64, 4096);
    s = (DdmaState){0}; cursor = 8;
    r = transfer(&s, &cursor, 0, false);
    assert(r.complete && r.bytes == 0 && (status(8) & DDMA_COUNT) == 64);

    /* An IOC before Last raises notification without retiring the chain. */
    reset(); descriptor(8, DDMA_IOC | 64, 4096);
    descriptor(16, DDMA_LAST | DDMA_IOC | 16, 4160);
    s = (DdmaState){0}; cursor = 8;
    r = transfer(&s, &cursor, 64, true);
    assert(!r.complete && r.interrupt && cursor == 16);
    r = transfer(&s, &cursor, 16, true);
    assert(r.complete && r.interrupt);

    /* Every memory stage can fail; none may claim successful completion. */
    for (unsigned fault = 1; fault <= 4; fault++) {
        reset(); descriptor(8, DDMA_LAST | DDMA_IOC | 16, 4096);
        fail_at = fault; s = (DdmaState){0}; cursor = 8;
        r = transfer(&s, &cursor, 16, true);
        assert(r.error && !r.complete && !r.interrupt && calls == fault);
        assert((status(8) & DDMA_OWNER) != DDMA_DONE);
    }
    reset(); s = (DdmaState){0}; cursor = UINT32_MAX - 3;
    r = transfer(&s, &cursor, 1, true); assert(r.error && calls == 0);
    reset(); descriptor(8, DDMA_LAST | 16, UINT32_MAX - 7);
    s = (DdmaState){0}; cursor = 8;
    r = transfer(&s, &cursor, 16, true); assert(r.error && calls == 2);

    /* OUT packet boundaries are independent of descriptor boundaries. */
    uint32_t out_seed = 0xabcdef01;
    for(unsigned trial=0;trial<1000;trial++) {
        reset();unsigned capacity=0;
        for(unsigned d=0;d<8;d++) {
            out_seed=out_seed*1664525+1013904223;
            unsigned size=128+out_seed%512;
            descriptor(8+d*8,size|(d==7?DDMA_LAST|DDMA_IOC:0),4096+capacity);
            capacity+=size;
        }
        memset(mem+4096,0xa5,capacity);
        unsigned payload=capacity-1-out_seed%127,put_bytes=0;
        s=(DdmaState){0};cursor=8;
        while(put_bytes<payload) {
            unsigned packet=payload-put_bytes<64?payload-put_bytes:64;
            for(unsigned i=0;i<packet;i++) {data[i]=(put_bytes+i)*37;}
            r=transfer(&s,&cursor,packet,false);
            assert(!r.error && !r.blocked && r.bytes==packet);
            put_bytes+=packet;
            assert(!r.complete || put_bytes==payload);
        }
        if(!r.complete) {r=transfer(&s,&cursor,0,false);}
        assert(r.complete && !r.error);
        for(unsigned i=0;i<payload;i++) {assert(mem[4096+i]==(uint8_t)(i*37));}
        for(unsigned i=payload;i<capacity;i++) {assert(mem[4096+i]==0xa5);}
    }
    /* Seeded packet/chain segmentation proves no skipped or duplicated bytes. */
    uint32_t seed = 0x10305070;
    for (unsigned trial = 0; trial < 1000; trial++) {
        reset(); unsigned total = 0;
        for (unsigned d = 0; d < 8; d++) {
            seed = seed * 1664525 + 1013904223;
            unsigned len = 1 + (seed % 1024);
            descriptor(8 + d*8, len | (d == 7 ? DDMA_LAST | DDMA_IOC : 0),
                       4096 + total);
            for (unsigned j = 0; j < len; j++) { mem[4096+total+j] = (total+j)*37; }
            total += len;
        }
        unsigned got = 0; s = (DdmaState){0}; cursor = 8;
        do {
            seed = seed * 1664525 + 1013904223;
            unsigned budget = 1 + seed % 700;
            r = transfer(&s, &cursor, budget, true);
            assert(!r.error && !r.blocked && r.bytes <= budget);
            assert(!memcmp(data, mem + 4096 + got, r.bytes));
            got += r.bytes;
            assert(got <= total);
        } while (!r.complete);
        assert(got == total);
        for (unsigned d = 0; d < 8; d++) {
            assert((status(8+d*8) & (DDMA_OWNER | DDMA_COUNT)) == DDMA_DONE);
        }
    }
    /* Malformed endless zero-byte chains are bounded. */
    reset(); s = (DdmaState){0}; cursor = 8;
    r = transfer(&s, &cursor, 1, true);
    assert(r.error && calls == 64*3);
    puts("PASS: ownership, partial/chain/short/SETUP/ZLP, 4 DMA faults, 1000 seeded IN+1000 OUT chains");
}
