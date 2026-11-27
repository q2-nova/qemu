#define TCSM_PHYS 0x13422000
#define TCSM_LOCAL 0xf4000000
#define TCSM_SIZE 0x8000
#define SHARED_OFF 0x4000
#define MCU_STACK_TOP 0x7000
#define TAIL_OFF 0x7ffc

#define CPM_PHYS 0x10000000
#define SFTINT_OFF 0xbc
#define CLKGR0_OFF 0x20
#define CLKGR1_OFF 0x28
#define PDMA_GATE (1u << 21)
#define INTC4_GATE (1u << 26)
#define INTC_PHYS 0x10001000
#define DSR0_OFF 0x34
#define DMR0_OFF 0x38
#define DPR0_OFF 0x3c
#define DSR1_OFF 0x40
#define DMR1_OFF 0x44
#define DPR1_OFF 0x48
#define CPU_INTC_PHYS 0x12300000
#define IRQ5 (1 << 5)
#define SOFT_IRQ (1 << 1)
#define PDMA_MCU_PHYS 0x13421000
#define DMCS_OFF 0x30
#define DMNMB_OFF 0x34
#define DMINT_OFF 0x3c
#define DMCS_RESET 1
#define DMCS_SLEEP 0x80000000
#define DMCS_SECURITY (1 << 30)
#define DMINT_NORMAL_MASK 1
#define DMINT_SECURITY_MASK 2
#define DMINT_NORMAL_PENDING (1 << 16)
#define DMINT_SECURITY_PENDING (1 << 17)

#define MCU_SHARED (TCSM_LOCAL + SHARED_OFF)
#define MCU_CPM CPM_PHYS
#define MCU_PDMA PDMA_MCU_PHYS
#define IRQ_COUNT_OFF 4
#define IRQ_INTCTL_OFF 8
#define IRQ_EPC_OFF 12
#define WAIT_STATUS_OFF 140
#define WAIT_CAUSE_OFF 144
#define WAIT_RESUME_OFF 148
#define WAIT_LANDING_NOPS 8
#define BOUNDARY_MODE_OFF 152
#define BOUNDARY_CHECKED_OFF 156
#define BOUNDARY_RELEASE_OFF 160
#define BOUNDARY_START_OFF 164
#define BOUNDARY_END_OFF 168
#define BOUNDARY_SKIPPED_OFF 172
#define BOUNDARY_UNGUARDED 1
#define BOUNDARY_GUARDED 2

#define READY_MAGIC 0x58423031
#define RING_SIZE 64
#define PAYLOAD_SIZE 23

#ifndef __ASSEMBLER__
typedef unsigned int word;

struct exchange {
    word ready;
    word irq_count;
    word irq_intctl;
    word irq_epc;
    word request;
    word response;
    word checksum;
    word tail;
    word offset;
    word ddr_phys;
    word hold_request;
    word saw_request;
    word race_arm;
    word race_ready;
    word race_release;
    word wait_count;
    unsigned char ring[RING_SIZE];
    word wait_mode;
    word wait_release;
    word wait_armed;
    word wait_status;
    word wait_cause;
    word wait_resume;
    word boundary_mode;
    word boundary_checked;
    word boundary_release;
    word boundary_start;
    word boundary_end;
    word boundary_skipped;
};

#define CHECK_OFFSET(field, offset) \
    _Static_assert(__builtin_offsetof(struct exchange, field) == offset, #field)
CHECK_OFFSET(irq_count, IRQ_COUNT_OFF);
CHECK_OFFSET(irq_intctl, IRQ_INTCTL_OFF);
CHECK_OFFSET(irq_epc, IRQ_EPC_OFF);
CHECK_OFFSET(wait_status, WAIT_STATUS_OFF);
CHECK_OFFSET(wait_cause, WAIT_CAUSE_OFF);
CHECK_OFFSET(wait_resume, WAIT_RESUME_OFF);
CHECK_OFFSET(boundary_mode, BOUNDARY_MODE_OFF);
CHECK_OFFSET(boundary_checked, BOUNDARY_CHECKED_OFF);
CHECK_OFFSET(boundary_release, BOUNDARY_RELEASE_OFF);
CHECK_OFFSET(boundary_start, BOUNDARY_START_OFF);
CHECK_OFFSET(boundary_end, BOUNDARY_END_OFF);
CHECK_OFFSET(boundary_skipped, BOUNDARY_SKIPPED_OFF);
#undef CHECK_OFFSET

static inline void xburst0_sync(void)
{
    __asm__ volatile("sync" ::: "memory");
}
#endif
