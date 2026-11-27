/* O32 Linux ABI negative control: generated xMSA signal frame only. */
#define _GNU_SOURCE
#include <stdint.h>
#include <stddef.h>
#include <signal.h>
#include <string.h>
#include <sys/resource.h>
#include <stdio.h>

/* Mirrors Linux asm/sigcontext.h and asm/ucontext.h, not glibc's larger sigset. */
struct saved {
    uint32_t regmask, status;
    uint64_t pc, regs[32], fpregs[32];
    uint32_t owned, fpc, eir, used, dsp, pad;
    uint64_t hi, lo;
    uint32_t dsp_regs[6];
};
struct msa { uint32_t magic, size; uint64_t upper[32]; uint32_t csr, pad, end; };
_Static_assert(sizeof(void *)==4,"O32 only");
_Static_assert(sizeof(struct saved)==592,"Linux O32 sigcontext ABI");
_Static_assert(offsetof(struct msa,end)==272,"Linux xMSA ABI");
extern int msa_available_asm(void);
volatile sig_atomic_t msa_signal_count;
static volatile sig_atomic_t mode, valid;
static void handler(int sig,siginfo_t *info,void *context) {
    (void)sig;(void)info;
    struct saved *sc=(void *)((char *)context+24);
    struct msa *m=(void *)((char *)sc+sizeof(*sc)+16);
    valid=(sc->used&8) && m->magic==0x784d5341 && m->size==272 && m->end==0x78454e44;
    if(!valid)return;
    if(mode==1)m->magic^=1;
    if(mode==2)m->size-=8;
    if(mode==3)m->end^=1;
}
int main(int argc,char **argv) {
    struct rlimit core={0,0};if(setrlimit(RLIMIT_CORE,&core))return 65;
    if(argc==2&&!strcmp(argv[1],"--bad-magic"))mode=1;
    else if(argc==2&&!strcmp(argv[1],"--bad-size"))mode=2;
    else if(argc==2&&!strcmp(argv[1],"--bad-end"))mode=3;
    else if(argc!=1)return 64;
    struct sigaction sa={0};sa.sa_sigaction=handler;sa.sa_flags=SA_SIGINFO;sigemptyset(&sa.sa_mask);
    if(sigaction(SIGUSR1,&sa,NULL)||msa_available_asm()!=0x07070707||raise(SIGUSR1))return 66;
    printf("{\"schema\":1,\"msa_frame_valid\":%s,\"mode\":%d,\"returned\":true}\n",valid?"true":"false",mode);
    return valid&&!mode?0:1;
}
