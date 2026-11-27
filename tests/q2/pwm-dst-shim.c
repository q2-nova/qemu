/* Component DST: actual provider operations through actual QEMU PWM MMIO.
 * Timer/lock/ownership fault boundaries are explicit test shims, not a kernel.
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <stddef.h>
typedef uint64_t u64;
typedef uint32_t u32;
typedef uint64_t hwaddr;
typedef unsigned int spinlock_t;
typedef int MemoryRegion;
#define BIT(n) (1U << (n))
#define NSEC_PER_SEC 1000000000ULL
#define PWM_POLARITY_NORMAL 0
#define DIV_ROUND_UP_ULL(n,d) (((n)+(d)-1)/(d))
#define spin_lock_irqsave(lock, flags) ((void)(lock), (flags)=0)
#define spin_unlock_irqrestore(lock, flags) ((void)(lock), (void)(flags))
#define readl_poll_timeout(addr,val,cond,delay,timeout) ((val)=readl(addr),(cond)?0:-ETIMEDOUT)
/* DEFINITIONS */
/* MODEL TYPE */
static X2000Pwm model;
static X2000Pwm *the_pwm = &model;
static void pwm_power(void) {}
/* MODEL FUNCTIONS */
struct x2000_pwm { unsigned char *base; unsigned long rate; spinlock_t lock; };
struct pwm_chip { struct x2000_pwm *data; };
struct pwm_device { unsigned int hwpwm; };
struct pwm_state { u64 period, duty_cycle; bool enabled; int polarity; };
static struct x2000_pwm provider = { .base=(unsigned char *)&model };
static struct pwm_chip chip = { &provider };
static struct x2000_pwm *pwmchip_get_drvdata(struct pwm_chip *c) { return c->data; }
static u64 mul_u64_u32_div(u64 v,u32 m,u32 d) { return v*m/d; }
static int fault;
static unsigned target, writes;
static u32 readl(void *addr) {
    unsigned off=(unsigned char *)addr-provider.base;
    if (off==PWM_BUSY && fault==2) return BIT(target);
    return pwm_read(&model,off,4);
}
static void writel(u32 v,void *addr) {
    unsigned off=(unsigned char *)addr-provider.base;
    writes++; pwm_write(&model,off,v,4);
}
static int x2000_pwm_dma_wait_stopped(struct x2000_pwm *p,unsigned n) {
    (void)p; (void)n; return fault==1 ? -ETIMEDOUT : 0;
}
/* PROVIDER FUNCTIONS */
void dst_reset(unsigned long rate) {
    memset(&model,0,sizeof(model)); provider.rate=rate; writes=0; fault=0;
    /* Unrelated channels may retain mode/loop bits while their DMA is stopped.
     * The DMA engine itself is outside this component model.
     */
    model.reg[PWM_DCR0/4]=0xa5a5; model.reg[PWM_DCR1/4]=0x5a5a;
}
int dst_apply(unsigned n,u64 period,u64 duty,int enabled,int polarity,int injected_fault,int baseline) {
    struct pwm_device pwm={n}; struct pwm_state s={period,duty,enabled,polarity};
    target=n; fault=injected_fault; writes=0;
    int ret=baseline ? baseline_apply(&chip,&pwm,&s) : x2000_pwm_apply(&chip,&pwm,&s);
    fault=0; return ret;
}
unsigned dst_writes(void) { return writes; }
double dst_duty(unsigned n) { return x2000_pwm_duty(n); }
u32 dst_reg(unsigned off) { return pwm_read(&model,off,4); }
u32 dst_wave(unsigned n) { return model.wcfg[n]; }
void dst_state(unsigned n,u64 *state) {
    struct pwm_device pwm={n}; struct pwm_state s={0};
    x2000_pwm_get_state(&chip,&pwm,&s);
    state[0]=s.period; state[1]=s.duty_cycle; state[2]=s.enabled;
}
