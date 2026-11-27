#include "abi.h"

extern void idle_until_irq(volatile struct exchange *exchange, word irq_count);

void firmware(void)
{
    volatile struct exchange *exchange = (void *)MCU_SHARED;
    volatile word *mailbox = (void *)(MCU_PDMA + DMNMB_OFF);
    word handled = 0;

    __asm__ volatile("mtc0 %0, $12; ehb" :: "r"(1) : "memory");
    exchange->ready = READY_MAGIC;
    for (;;) {
        word irq_count = exchange->irq_count;

        /* The host publishes READY_MAGIC here to retire this mailbox. */
        if (exchange->race_arm == READY_MAGIC) {
            *mailbox = 0;
            xburst0_sync();
            exchange->race_arm = 0;
            for (;;)
                idle_until_irq(exchange, exchange->irq_count);
        }

        if (irq_count != handled) {
            word seq = exchange->request;
            const volatile unsigned char *payload = exchange->ring;
            word offset = exchange->offset;
            word checksum = 2166136261u;

            exchange->saw_request = seq;
            while (exchange->hold_request)
                continue;
            if (exchange->ddr_phys) {
                payload = (void *)exchange->ddr_phys;
                offset = 0;
            }
            for (word index = 0; index < PAYLOAD_SIZE; index++)
                checksum = (checksum ^ payload[(offset + index) % RING_SIZE]) * 16777619u;
            exchange->checksum = checksum;
            exchange->tail = *(volatile word *)(TCSM_LOCAL + TAIL_OFF);
            xburst0_sync();
            exchange->response = seq;
            xburst0_sync();
            *mailbox = seq;
            handled = irq_count;
        }

        if (exchange->race_arm == 1 && !exchange->race_ready) {
            exchange->race_ready = 1;
            xburst0_sync();
            while (!exchange->race_release)
                continue;
        }

        exchange->wait_count++;
        xburst0_sync();
        idle_until_irq(exchange, handled);
    }
}
