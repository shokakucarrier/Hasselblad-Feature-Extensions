/* X2D 4.2.0: Dynamic AF-C stability wait following /blackbox/x2d-afc-response.txt.
 * Preserves /tmp/x2d-afc-settle.json startup contract with atomic publish. */
#include <stdint.h>
#include "afc_settle_policy.h"

typedef uintptr_t U;
extern int open(const char*,int,...),close(int),rename(const char*,const char*),getpid(void),mprotect(void*,U,int),setpriority(int,int,int);
extern long read(int,void*,U),write(int,const void*,U),readlink(const char*,char*,U);
extern char *getenv(const char*);
extern int snprintf(char*,U,const char*,...);
extern int pthread_create(U*,const void*,void*(*)(void*),void*),pthread_detach(U);
struct TS {long seconds,nanoseconds;};
extern int nanosleep(const struct TS*,struct TS*),clock_gettime(int,struct TS*);

#include "afc_startup_order.h"
#include "afc_response_config.h"
#include "afc_bus.h"

struct DlInfo { U addr; const char *name; const void *phdr; unsigned short phnum; };
extern int dl_iterate_phdr(int(*)(struct DlInfo*,U,void*),void*);
extern void *dlsym(void*,const char*);

static U base;
static int current_mode = X2D_AFC_MODE_DEFAULT;
static int (*fn_phase_get_z_state)(struct X2dAfZState *);
static uint32_t g_fast_settles = 0;

#include "settle_layout.h"

static int equal(const char *a,const char *b){while(*a&&*a==*b){++a;++b;}return *a==*b;}
static int library(struct DlInfo *d,U n,void *x){(void)n;(void)x;
    if(!d->name)return 0;const char *p=d->name;
    for(const char *q=p;*q;++q)if(*q=='/')p=q+1;
    if(equal(p,"libaaa.so")){base=d->addr;return 1;}return 0;
}
__attribute__((noinline)) static int quick(int channel){
    int original=((int(*)(int))(base+QUICK_OFFSET))(channel);
    if(original!=1 || channel!=0)return original;
    int afc=((int(*)(int))(base+MODE_OFFSET))(channel);
    if(afc!=1)return original;
    U common=((U(*)(int))(base+COMMON_OFFSET))(channel);
    if(!common)return original;
    unsigned stable=*(unsigned*)(common+16);
    unsigned fps100=((unsigned(*)(int))(base+FPS_OFFSET))(channel);
    int mode=__atomic_load_n(&current_mode,__ATOMIC_ACQUIRE);
    int settle_fast=0;
    int (*fn_z)(struct X2dAfZState *)=__atomic_load_n(&fn_phase_get_z_state,__ATOMIC_ACQUIRE);
    if(fn_z){
        struct X2dAfZState z;
        if(fn_z(&z)&&z.settle_fast)settle_fast=1;
    }
    int res=afc_settle_result_for_state(original,(unsigned)channel,afc,stable,fps100,mode,settle_fast);
    if(settle_fast&&res==0)__atomic_add_fetch(&g_fast_settles,1u,__ATOMIC_RELAXED);
    return res;
}
__attribute__((noinline)) static int attach(void){
    for(unsigned i=0;i<CHECK_COUNT;++i)
        for(unsigned j=0;j<checks[i].size;++j)
            if(((unsigned char*)(base+checks[i].offset))[j]!=checks[i].bytes[j])return 2;
    U *slot=(U*)(base+QUICK_SLOT),page=(U)slot&~(U)4095;
    if(*slot!=base+QUICK_OFFSET)return 3;
    if(mprotect((void*)page,4096,3))return 4;
    __atomic_store_n(slot,(U)quick,__ATOMIC_RELEASE);
    if(mprotect((void*)page,4096,1)){
        __atomic_store_n(slot,base+QUICK_OFFSET,__ATOMIC_RELEASE);
        return mprotect((void*)page,4096,1)?6:5;
    }
    return 0;
}
static void publish_state(int r,int mode){
    char text[320];
    unsigned frames=afc_settle_frames_for_mode(mode);
    int bus_linked=(__atomic_load_n(&fn_phase_get_z_state,__ATOMIC_ACQUIRE)!=0);
    uint32_t fast_n=__atomic_load_n(&g_fast_settles,__ATOMIC_RELAXED);
    int len=snprintf(text,sizeof(text),
        "{\"protocol\":1,\"ready\":%s,\"reason\":%d,\"pid\":%d,\"mode\":%d,\"settleFrames\":%u,\"busLinked\":%s,\"fastSettles\":%u,\"nativeParametersModified\":false}\n",
        r?"false":"true",r,getpid(),mode,frames,bus_linked?"true":"false",fast_n);
    if(len<=0||(U)len>=sizeof(text))return;
    /* AArch64 O_WRONLY|O_CREAT|O_TRUNC|O_CLOEXEC|O_NOFOLLOW = 0x88241 */
    int f=open("/tmp/x2d-afc-settle.next",0x88241,0644);
    if(f>=0){
        long w=write(f,text,(U)len);
        close(f);
        if(w==len)rename("/tmp/x2d-afc-settle.next","/tmp/x2d-afc-settle.json");
    }
}
__attribute__((noinline)) static void* startup(void*unused){
    (void)unused;
    setpriority(0,0,15);
    for(unsigned i=0;i<120&&!base;++i){
        dl_iterate_phdr(library,0);
        if(!base){struct TS delay={0,250000000};nanosleep(&delay,0);}
    }
    int mode=afc_response_read_direct();
    __atomic_store_n(&current_mode,mode,__ATOMIC_RELEASE);
    int rc=!base?1:!afc_wait_predecessors(2)?10:attach();
    publish_state(rc,mode);
    if(rc)return 0;
    int last_published=mode;
    uint32_t last_fast=0;
    int last_linked=0;
    for(;;){
        struct TS delay={0,250000000};
        nanosleep(&delay,0);
        if(!__atomic_load_n(&fn_phase_get_z_state,__ATOMIC_ACQUIRE)){
            /* RTLD_DEFAULT on Android AArch64 is (void*)0 */
            void *sym=dlsym((void*)0,"x2d_afc_phase_get_z_state");
            if(sym)__atomic_store_n(&fn_phase_get_z_state,(int(*)(struct X2dAfZState*))sym,__ATOMIC_RELEASE);
        }
        int latest=afc_response_read_direct();
        __atomic_store_n(&current_mode,latest,__ATOMIC_RELEASE);
        uint32_t cur_fast=__atomic_load_n(&g_fast_settles,__ATOMIC_RELAXED);
        int cur_linked=(__atomic_load_n(&fn_phase_get_z_state,__ATOMIC_ACQUIRE)!=0);
        if(latest!=last_published||cur_fast!=last_fast||cur_linked!=last_linked){
            publish_state(0,latest);
            last_published=latest;
            last_fast=cur_fast;
            last_linked=cur_linked;
        }
    }
    return 0;
}
__attribute__((constructor)) static void install(void){
    char *on=getenv("X2D_AFC_SETTLE_33MS");if(!on||!equal(on,"1"))return;
    char path[128];long n=readlink("/proc/self/exe",path,sizeof(path)-1);
    if(n<=0||n>=(long)sizeof(path)-1)return;path[n]=0;
    if(!equal(path,"/system/bin/camera-service"))return;
    U thread;
    if(pthread_create(&thread,0,startup,0)){publish_state(7,X2D_AFC_MODE_DEFAULT);return;}
    pthread_detach(thread);
}
