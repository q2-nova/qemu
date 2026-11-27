#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "abi.h"

#define CPU_INTC_SOURCE 0x00
#define CPU_INTC_MASK 0x04
#define CPU_INTC_STRIDE 0x100
#define TAIL_WORD 0x58b17ab1
#define LIMIT_MS 1500
#define POLL_US 1000
#define CONTROL_MS 20

extern const unsigned char firmware_start[], firmware_end[];

static volatile unsigned char *tcsm;
static volatile word *cpm, *intc4, *cpu_intc, *pdma;
static volatile struct exchange *exchange;
static unsigned char saved_tcsm[TCSM_SIZE];
static word saved_dmr1, saved_dmcs, saved_dmint;
static word saved_pdma_gate, saved_intc_gate;
static atomic_uint cpu1_count;
static atomic_int cpu1_cpu = -1;
static atomic_bool stop_worker;
static volatile sig_atomic_t interrupted;

static void on_signal(int signo)
{
    interrupted = signo;
}

static int pin_cpu(unsigned int cpu)
{
    cpu_set_t set;

    CPU_ZERO(&set);
    CPU_SET(cpu, &set);
    return sched_setaffinity(0, sizeof(set), &set);
}

static void *cpu1_worker(void *unused)
{
    (void)unused;
    if (pin_cpu(1) != 0)
        return NULL;
    atomic_store(&cpu1_cpu, sched_getcpu());
    while (!atomic_load(&stop_worker)) {
        atomic_fetch_add(&cpu1_count, 1);
        usleep(POLL_US);
    }
    return NULL;
}

static void *map_region(int fd, off_t physical, size_t length, int write)
{
    void *mapped = mmap(NULL, length, PROT_READ | (write ? PROT_WRITE : 0),
                        MAP_SHARED, fd, physical);
    if (mapped == MAP_FAILED) {
        fprintf(stderr, "mmap %#lx: %s\n", (unsigned long)physical, strerror(errno));
        return NULL;
    }
    return mapped;
}

static int wait_value(volatile word *address, word mask, word expected)
{
    for (int ms = 0; ms < LIMIT_MS && !interrupted; ms++) {
        if ((*address & mask) == expected)
            return 0;
        usleep(POLL_US);
    }
    fprintf(stderr, "timeout expected=%08x actual=%08x mask=%08x\n",
            expected, *address, mask);
    return -1;
}

static int verify_stable(volatile word *address, word mask, word expected)
{
    for (int ms = 0; ms < CONTROL_MS && !interrupted; ms++) {
        if ((*address & mask) != expected) {
            fprintf(stderr, "unexpected change expected=%08x actual=%08x mask=%08x\n",
                    expected, *address, mask);
            return -1;
        }
        usleep(POLL_US);
    }
    return interrupted ? -1 : 0;
}

static word prepare_request(word sequence, word offset)
{
    word checksum = 2166136261u;

    exchange->offset = offset;
    for (word i = 0; i < PAYLOAD_SIZE; i++) {
        unsigned char value = sequence * 29 + i * 13;

        exchange->ring[(offset + i) % RING_SIZE] = value;
        checksum = (checksum ^ value) * 16777619u;
    }
    xburst0_sync();
    exchange->request = sequence;
    xburst0_sync();
    return checksum;
}

static void ring_doorbell(void)
{
    cpm[SFTINT_OFF / 4] = 1;
    xburst0_sync();
}

static int receive_reply(word sequence, word checksum, int linux_irq, int test_mask)
{
    if (wait_value(&exchange->response, ~0u, sequence) ||
        wait_value(&pdma[DMNMB_OFF / 4], ~0u, sequence))
        return -1;
    if (exchange->checksum != checksum || exchange->tail != TAIL_WORD ||
        !(exchange->irq_intctl & 1) || exchange->irq_epc < TCSM_LOCAL ||
        exchange->irq_epc >= MCU_SHARED) {
        fprintf(stderr, "reply mismatch sequence=%u checksum=%08x expected=%08x tail=%08x intctl=%08x epc=%08x\n",
                sequence, exchange->checksum, checksum, exchange->tail,
                exchange->irq_intctl, exchange->irq_epc);
        return -1;
    }
    if (linux_irq) {
        if (wait_value(&pdma[DMINT_OFF / 4], DMINT_NORMAL_PENDING, 0))
            return -1;
    } else {
        if (wait_value(&pdma[DMINT_OFF / 4], DMINT_NORMAL_PENDING, DMINT_NORMAL_PENDING))
            return -1;
        if (test_mask) {
            if (verify_stable(&cpu_intc[CPU_INTC_SOURCE / 4], IRQ5, 0))
                return -1;
            pdma[DMINT_OFF / 4] = DMINT_SECURITY_MASK | DMINT_NORMAL_PENDING;
        }
        if (wait_value(&cpu_intc[CPU_INTC_SOURCE / 4], IRQ5, IRQ5))
            return -1;
        pdma[DMINT_OFF / 4] = DMINT_SECURITY_MASK;
        if (wait_value(&cpu_intc[CPU_INTC_SOURCE / 4], IRQ5, 0))
            return -1;
    }
    printf("XBURST0 reply seq=%u checksum=%08x count=%u intctl=%08x epc=%08x waits=%u\n",
           sequence, checksum, exchange->irq_count, exchange->irq_intctl,
           exchange->irq_epc, exchange->wait_count);
    return 0;
}

static void load_fixture(void)
{
    for (size_t i = 0; i < (size_t)(firmware_end - firmware_start); i++)
        tcsm[i] = firmware_start[i];
    for (size_t i = 0; i < sizeof(*exchange); i++)
        tcsm[SHARED_OFF + i] = 0;
    *(volatile word *)(tcsm + TAIL_OFF) = TAIL_WORD;
    xburst0_sync();
}

static void restore_mask_and_reset(void)
{
    cpm[SFTINT_OFF / 4] = 0;
    /* DMINT.N_IMSK is writable only while the MCU is out of reset. */
    pdma[DMINT_OFF / 4] = saved_dmint;
    xburst0_sync();
    pdma[DMCS_OFF / 4] = saved_dmcs;
}

static int start_mcu(word dmint)
{
    pdma[DMCS_OFF / 4] = saved_dmcs & ~DMCS_RESET;
    if (wait_value(&exchange->ready, ~0u, READY_MAGIC))
        return -1;
    pdma[DMINT_OFF / 4] = dmint;
    return wait_value(&pdma[DMINT_OFF / 4], ~0u, dmint);
}

static int restore_fixture(void)
{
    int mailbox_restored = 1;

    if (!(pdma[DMCS_OFF / 4] & DMCS_RESET)) {
        /* Release any abort checkpoint before handing mailbox retirement to the MCU. */
        pdma[DMINT_OFF / 4] = saved_dmint | DMINT_NORMAL_MASK;
        exchange->race_arm = READY_MAGIC;
        exchange->hold_request = 0;
        exchange->race_release = 1;
        intc4[DMR1_OFF / 4] = saved_dmr1 & ~SOFT_IRQ;
        xburst0_sync();
        ring_doorbell();
        mailbox_restored = !wait_value(&exchange->race_arm, ~0u, 0);
    }
    restore_mask_and_reset();
    if (wait_value(&pdma[DMCS_OFF / 4], DMCS_RESET, DMCS_RESET))
        return -1;
    cpm[SFTINT_OFF / 4] = 0;
    intc4[DMR1_OFF / 4] = saved_dmr1;
    pdma[DMINT_OFF / 4] = saved_dmint;
    for (size_t i = 0; i < TCSM_SIZE; i++)
        tcsm[i] = saved_tcsm[i];
    xburst0_sync();
    for (size_t i = 0; i < TCSM_SIZE; i++) {
        if (tcsm[i] != saved_tcsm[i])
            return -1;
    }
    return !mailbox_restored || intc4[DMR1_OFF / 4] != saved_dmr1 ||
           pdma[DMINT_OFF / 4] != saved_dmint ||
           pdma[DMNMB_OFF / 4] != 0 ||
           cpm[SFTINT_OFF / 4] != 0;
}

static void set_gate(word offset, word mask, word state)
{
    word current = cpm[offset / 4];

    if ((current & mask) != state) {
        cpm[offset / 4] = (current & ~mask) | state;
        xburst0_sync();
    }
}

static int restore_gates(void)
{
    set_gate(CLKGR1_OFF, INTC4_GATE, saved_intc_gate);
    set_gate(CLKGR0_OFF, PDMA_GATE, saved_pdma_gate);
    return (cpm[CLKGR1_OFF / 4] & INTC4_GATE) != saved_intc_gate ||
           (cpm[CLKGR0_OFF / 4] & PDMA_GATE) != saved_pdma_gate;
}

static int run_fixture(int linux_irq)
{
    word checksum;

    load_fixture();
    intc4[DMR1_OFF / 4] = saved_dmr1 | SOFT_IRQ;

    if (!linux_irq && verify_stable(&exchange->ready, ~0u, 0))
        return -1;
    /* Force one request after the firmware's loop check and before its WAIT. */
    exchange->race_arm = !linux_irq;
    xburst0_sync();
    if (start_mcu(DMINT_SECURITY_MASK | (linux_irq ? 0 : DMINT_NORMAL_MASK)))
        return -1;
    if (!linux_irq && wait_value(&exchange->race_ready, ~0u, 1))
        return -1;

    checksum = prepare_request(1, 55);
    ring_doorbell();
    if (!linux_irq &&
        (verify_stable(&exchange->irq_count, ~0u, 0) ||
         verify_stable(&exchange->response, ~0u, 0)))
        return -1;
    intc4[DMR1_OFF / 4] = saved_dmr1 & ~SOFT_IRQ;
    if (!linux_irq && wait_value(&exchange->irq_count, ~0u, 1))
        return -1;
    exchange->race_release = 1;
    if (receive_reply(1, checksum, linux_irq, !linux_irq))
        return -1;
    if (linux_irq)
        return verify_stable(&exchange->response, ~0u, 1);

    for (word seq = 2; seq <= 9; seq++) {
        if (wait_value(&exchange->wait_count, ~0u, seq) ||
            wait_value(&pdma[DMCS_OFF / 4], DMCS_SLEEP, DMCS_SLEEP))
            return -1;
        checksum = prepare_request(seq, seq * 23 % RING_SIZE);
        ring_doorbell();
        if (receive_reply(seq, checksum, 0, 0))
            return -1;
    }
    if (wait_value(&exchange->wait_count, ~0u, 10) ||
        wait_value(&pdma[DMCS_OFF / 4], DMCS_SLEEP, DMCS_SLEEP))
        return -1;
    exchange->hold_request = 1;
    prepare_request(10, 61);
    ring_doorbell();
    if (wait_value(&exchange->saw_request, ~0u, 10))
        return -1;
    restore_mask_and_reset();
    if (wait_value(&pdma[DMCS_OFF / 4], DMCS_RESET, DMCS_RESET))
        return -1;
    exchange->hold_request = 0;
    if (verify_stable(&exchange->response, ~0u, 9) ||
        verify_stable(&pdma[DMINT_OFF / 4], DMINT_NORMAL_PENDING, 0))
        return -1;

    printf("XBURST0 reset preserved previous reply and dropped seq=10\n");
    load_fixture();
    if (start_mcu(DMINT_SECURITY_MASK))
        return -1;
    checksum = prepare_request(11, 62);
    ring_doorbell();
    return receive_reply(11, checksum, 0, 0);
}

int main(int argc, char **argv)
{
    int fd, rc, restored;
    word cpu_mask0, cpu_mask1;
    int preflight, linux_irq;
    unsigned int start_count, end_count;
    pthread_t worker;
    struct sigaction action = { .sa_handler = on_signal };

    if (argc != 2 || (strcmp(argv[1], "--preflight") &&
                      strcmp(argv[1], "--run-owned") &&
                      strcmp(argv[1], "--linux-irq"))) {
        fprintf(stderr, "usage: %s --preflight | --run-owned | --linux-irq\n", argv[0]);
        return 2;
    }
    preflight = !strcmp(argv[1], "--preflight");
    linux_irq = !strcmp(argv[1], "--linux-irq");
    if ((size_t)(firmware_end - firmware_start) > SHARED_OFF)
        return 2;
    fd = open("/dev/mem", (preflight ? O_RDONLY : O_RDWR) | O_SYNC);
    if (fd < 0) {
        perror("/dev/mem");
        return 1;
    }
    tcsm = map_region(fd, TCSM_PHYS, TCSM_SIZE, !preflight);
    cpm = map_region(fd, CPM_PHYS, 4096, !preflight);
    intc4 = map_region(fd, INTC_PHYS, 4096, !preflight);
    cpu_intc = map_region(fd, CPU_INTC_PHYS, 4096, 0);
    pdma = map_region(fd, PDMA_MCU_PHYS, 4096, !preflight);
    close(fd);
    if (!tcsm || !cpm || !intc4 || !cpu_intc || !pdma)
        return 1;
    if (!preflight && (sigaction(SIGINT, &action, NULL) ||
                       sigaction(SIGTERM, &action, NULL)))
        return 1;
    saved_pdma_gate = cpm[CLKGR0_OFF / 4] & PDMA_GATE;
    saved_intc_gate = cpm[CLKGR1_OFF / 4] & INTC4_GATE;
    printf("XBURST0 preflight pdma-gated=%d intc4-gated=%d\n",
           !!saved_pdma_gate, !!saved_intc_gate);
    if (preflight && (saved_pdma_gate || saved_intc_gate)) {
        fprintf(stderr, "clock-gated registers could not be inspected\n");
        return 1;
    }
    if (!preflight) {
        set_gate(CLKGR0_OFF, PDMA_GATE, 0);
        set_gate(CLKGR1_OFF, INTC4_GATE, 0);
        if ((cpm[CLKGR0_OFF / 4] & PDMA_GATE) || (cpm[CLKGR1_OFF / 4] & INTC4_GATE)) {
            fprintf(stderr, "clock enable failed\n");
            goto fail;
        }
    }
    exchange = (volatile void *)(tcsm + SHARED_OFF);
    saved_dmr1 = intc4[DMR1_OFF / 4];
    saved_dmcs = pdma[DMCS_OFF / 4] & (0x00ffff00 | DMCS_RESET | DMCS_SECURITY);
    saved_dmint = pdma[DMINT_OFF / 4];
    cpu_mask0 = cpu_intc[CPU_INTC_MASK / 4];
    cpu_mask1 = cpu_intc[(CPU_INTC_MASK + CPU_INTC_STRIDE) / 4];
    printf("XBURST0 preflight dmcs=%08x dmint=%08x dmnmb=%08x dmr1=%08x icmr0=%08x icmr1=%08x sftint=%08x\n",
           saved_dmcs, saved_dmint, pdma[DMNMB_OFF / 4], saved_dmr1,
           cpu_mask0, cpu_mask1, cpm[SFTINT_OFF / 4]);
    if (!(saved_dmcs & DMCS_RESET) || (saved_dmcs & DMCS_SECURITY) ||
        (saved_dmint & ~(DMINT_SECURITY_MASK | DMINT_NORMAL_MASK)) ||
        !(saved_dmint & DMINT_SECURITY_MASK) || pdma[DMNMB_OFF / 4] ||
        cpm[SFTINT_OFF / 4] || intc4[DMR0_OFF / 4] != ~0u ||
        (saved_dmr1 | SOFT_IRQ) != ~0u ||
        !!(cpu_mask0 & cpu_mask1 & IRQ5) == linux_irq) {
        fprintf(stderr, "MCU or mailbox is active, inaccessible or routed unexpectedly\n");
        goto fail;
    }
    if (preflight)
        return 0;

    if (pin_cpu(0) || sched_getcpu() != 0 ||
        pthread_create(&worker, NULL, cpu1_worker, NULL)) {
        fprintf(stderr, "could not establish both Linux workers\n");
        goto fail;
    }
    for (int ms = 0; ms < LIMIT_MS && !atomic_load(&cpu1_count); ms++)
        usleep(POLL_US);
    if (atomic_load(&cpu1_cpu) != 1 || !atomic_load(&cpu1_count)) {
        fprintf(stderr, "no progress on Linux CPU1\n");
        atomic_store(&stop_worker, 1);
        pthread_join(worker, NULL);
        goto fail;
    }
    for (size_t i = 0; i < TCSM_SIZE; i++)
        saved_tcsm[i] = tcsm[i];
    start_count = atomic_load(&cpu1_count);
    rc = run_fixture(linux_irq);
    end_count = atomic_load(&cpu1_count);
    /* Cleanup must run even if the bounded experiment was interrupted. */
    if (interrupted)
        rc = -1;
    interrupted = 0;
    restored = restore_fixture();
    restored |= restore_gates();
    atomic_store(&stop_worker, 1);
    pthread_join(worker, NULL);
    printf("XBURST0 cleanup=%s cpu0=%d cpu1=%d cpu1-progress=%u\n",
           restored ? "failed" : "verified", sched_getcpu(),
           atomic_load(&cpu1_cpu), end_count - start_count);
    if (rc || restored || interrupted || end_count == start_count)
        return 1;
    printf("XBURST0 PASS mode=%s\n", linux_irq ? "linux-irq" : "polling");
    return 0;

fail:
    if (!preflight && restore_gates())
        fprintf(stderr, "clock restoration failed\n");
    return 1;
}
