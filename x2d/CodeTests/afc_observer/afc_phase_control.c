/* X2D 4.2.0: Plan A AF-C Stability + PDAF-First Direct Drive preload library.
 * Replaces original libx2d_afc_phase.so (removing its 4->5 retrigger booster and
 * enabling low-information gate, deadband/hysteresis, post-lock hold, and PDAF
 * direct-peak promotion in AF-C only). Zero modification to stock binaries or params. */
#include <stdint.h>
#include "afc_phase_policy.h"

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

struct DlInfo { U addr; const char *name; const void *phdr; unsigned short phnum; };
extern int dl_iterate_phdr(int(*)(struct DlInfo*,U,void*),void*);
extern void *dlopen(const char*,int);
extern void *dlsym(void*,const char*);

static U base;
static int current_mode = X2D_AFC_MODE_DEFAULT;
static struct AfcPhaseState phase_state;
static uint64_t (*fn_track_last_move_us)(void);
static int (*fn_track_face_active)(void);

static inline int track_recently_moved(uint64_t us){
    uint64_t (*fn)(void)=__atomic_load_n(&fn_track_last_move_us,__ATOMIC_ACQUIRE);
    if(!fn)return 0;
    uint64_t moved=fn();
    return moved!=0&&us>=moved&&(us-moved)<=220000ULL;
}

static inline int track_face_active(void){
    int (*fn)(void)=__atomic_load_n(&fn_track_face_active,__ATOMIC_ACQUIRE);
    return fn ? (fn()!=0) : 0;
}

#include "phase_layout.h"

static uint64_t now_us(void){
    struct TS t;
    if(clock_gettime(1,&t))return 0;
    return (uint64_t)t.seconds*1000000ULL+(uint64_t)t.nanoseconds/1000ULL;
}
static int equal(const char *a,const char *b){while(*a&&*a==*b){++a;++b;}return *a==*b;}
static int library(struct DlInfo *d,U n,void *x){(void)n;(void)x;
    if(!d->name)return 0;const char *p=d->name;
    for(const char *q=p;*q;++q)if(*q=='/')p=q+1;
    if(equal(p,"libaaa.so")){base=d->addr;return 1;}return 0;
}

static int active_afc_still(int ch){
    if(ch!=0)return 0;
    if(!((int(*)(int))(base+AFC_MODE_OFFSET))(ch))return 0;
    if(((int(*)(int))(base+REC_MODE_OFFSET))(ch))return 0;
    return 1;
}

__attribute__((noinline)) static int hook_pdaf_run(int ch){
    int rc=((int(*)(int))(base+PDAF_RUN_OFFSET))(ch);
    if(!active_afc_still(ch))return rc;
    uint64_t us=now_us();
    int mode=__atomic_load_n(&current_mode,__ATOMIC_ACQUIRE);
    U pdaf=((U(*)(int))(base+PDAF_HANDLE_OFFSET))(ch);
    if(!pdaf)return rc;
    int32_t raw_conf=*(int32_t*)(pdaf+0x0c);
    int32_t defocus=*(int32_t*)(pdaf+0x10);
    int32_t periodic_flag=*(int32_t*)(pdaf+0x14);
    uint32_t conf_level=*(uint32_t*)(pdaf+0x18);
    int32_t is_multi_depth=*(int32_t*)(pdaf+0x1c);
    double spf=1.0;
    if(((int(*)(int,double*))(base+STEPS_FDELTA_OFFSET))(ch,&spf)!=0||!(spf>0.01&&spf<100000.0))spf=1.0;
    int32_t abs_def=defocus<0?-defocus:defocus;
    float fdelta=(float)((double)abs_def/spf);
    int imu=((int(*)(int))(base+IMU_MOVING_OFFSET))(ch)&0xff;
    int haf_state=((int(*)(int))(base+HAF_STATE_OFFSET))(ch)&0xff;
    uint64_t cur_fv=0;
    U cdaf_comm=((U(*)(int))(base+CDAF_COMMON_OFFSET))(ch);
    if(cdaf_comm)cur_fv=*(uint64_t*)(cdaf_comm+0x08);
    int32_t cur_pos=((int(*)(int))(base+LENS_POS_OFFSET))(ch);
    int32_t inf_pos=((int(*)(int))(base+INF_POS_OFFSET))(ch);
    int32_t near_pos=((int(*)(int))(base+NEAR_POS_OFFSET))(ch);
    afc_phase_on_pdaf(&phase_state,mode,us,defocus,conf_level,raw_conf,periodic_flag,
                      is_multi_depth,fdelta,imu,haf_state==0,cur_fv,cur_pos,
                      inf_pos,near_pos,track_recently_moved(us));
    return rc;
}

__attribute__((noinline)) static int hook_afc_score(int ch,int alg){
    int orig=((int(*)(int,int))(base+AFC_SCORE_OFFSET))(ch,alg);
    if(!active_afc_still(ch))return orig;
    uint64_t us=now_us();
    int mode=__atomic_load_n(&current_mode,__ATOMIC_ACQUIRE);
    uint32_t tick=((uint32_t(*)(void))(base+TICK_COUNT_OFFSET))();
    uint32_t done_tick=((uint32_t(*)(int))(base+AF_DONE_TICK_OFFSET))(ch);
    uint32_t elapsed_ms=tick-done_tick;
    return afc_phase_filter_score(&phase_state,mode,alg,orig,us,elapsed_ms,track_recently_moved(us));
}

__attribute__((noinline)) static int hook_is_ready(int ch){
    int orig=((int(*)(int))(base+IS_READY_OFFSET))(ch);
    if(orig!=1||!active_afc_still(ch))return orig;
    uint64_t us=now_us();
    int mode=__atomic_load_n(&current_mode,__ATOMIC_ACQUIRE);
    uint32_t tick=((uint32_t(*)(void))(base+TICK_COUNT_OFFSET))();
    uint32_t done_tick=((uint32_t(*)(int))(base+AF_DONE_TICK_OFFSET))(ch);
    uint32_t elapsed_ms=tick-done_tick;
    return afc_phase_filter_ready(&phase_state,mode,orig,us,elapsed_ms,track_recently_moved(us));
}

__attribute__((noinline)) static void hook_set_peak_info(int ch,int alg,int peak_pos,uint8_t conf){
    if(alg==1&&active_afc_still(ch)){
        uint64_t us=now_us();
        int mode=__atomic_load_n(&current_mode,__ATOMIC_ACQUIRE);
        U hparam=((U(*)(int))(base+HYBRID_PARAM_OFFSET))(ch);
        U pdaf=((U(*)(int))(base+PDAF_HANDLE_OFFSET))(ch);
        if(hparam&&pdaf){
            uint8_t dir_peak_thr=*(uint8_t*)(hparam+0x38);
            uint8_t direct_thr=*(uint8_t*)(hparam+0x51);
            uint8_t peak_thr=*(uint8_t*)(hparam+0x52);
            uint8_t check_peak_min=*(uint8_t*)(hparam+0x66);
            int32_t raw_conf=*(int32_t*)(pdaf+0x0c);
            int32_t defocus=*(int32_t*)(pdaf+0x10);
            int32_t periodic_flag=*(int32_t*)(pdaf+0x14);
            uint32_t pdaf_conf=*(uint32_t*)(pdaf+0x18);
            int32_t is_multi_depth=*(int32_t*)(pdaf+0x1c);
            double spf=1.0;
            if(((int(*)(int,double*))(base+STEPS_FDELTA_OFFSET))(ch,&spf)!=0||!(spf>0.01&&spf<100000.0))spf=1.0;
            int32_t inf_pos=((int(*)(int))(base+INF_POS_OFFSET))(ch);
            int32_t near_pos=((int(*)(int))(base+NEAR_POS_OFFSET))(ch);
            int32_t adj_peak=peak_pos;
            conf=afc_phase_filter_peak_conf(&phase_state,mode,&adj_peak,inf_pos,near_pos,conf,
                                            dir_peak_thr,direct_thr,peak_thr,check_peak_min,
                                            pdaf_conf,raw_conf,periodic_flag,is_multi_depth,
                                            defocus,track_face_active(),spf,us);
            peak_pos=adj_peak;
        }
    }
    ((void(*)(int,int,int,uint8_t))(base+SET_PEAK_OFFSET))(ch,alg,peak_pos,conf);
}

__attribute__((noinline)) static int hook_dir_stage_get_peak(void *policy_ctx){
    int rc=((int(*)(void*))(base+DIR_PEAK_OFFSET))(policy_ctx);
    if(rc==1&&policy_ctx){
        U ctx=(U)policy_ctx;
        int ch=*(int32_t*)ctx;
        uint8_t alg=*(uint8_t*)(ctx+0x8d);
        if(alg==1&&active_afc_still(ch)){
            int32_t inf_pos=((int(*)(int))(base+INF_POS_OFFSET))(ch);
            int32_t near_pos=((int(*)(int))(base+NEAR_POS_OFFSET))(ch);
            afc_phase_sanitize_dir_peak_cmds(
                &phase_state,
                (int32_t*)(ctx+0x98),
                inf_pos, near_pos,
                (uint32_t*)(ctx+0x34), (int32_t*)(ctx+0x38), (uint32_t*)(ctx+0x3c),
                (uint32_t*)(ctx+0x9c), (int32_t*)(ctx+0xa0), (uint32_t*)(ctx+0xa4));
        }
    }
    return rc;
}

static int patch_slot(U slot_off,U orig_off,U replacement){
    U *slot=(U*)(base+slot_off);
    U page=(U)slot&~(U)4095;
    if(*slot!=base+orig_off)return 3;
    if(mprotect((void*)page,4096,3))return 4;
    __atomic_store_n(slot,replacement,__ATOMIC_RELEASE);
    if(mprotect((void*)page,4096,1)){
        __atomic_store_n(slot,base+orig_off,__ATOMIC_RELEASE);
        return mprotect((void*)page,4096,1)?6:5;
    }
    return 0;
}

static void unpatch_slot(U slot_off,U orig_off){
    U *slot=(U*)(base+slot_off);
    U page=(U)slot&~(U)4095;
    if(!mprotect((void*)page,4096,3)){
        __atomic_store_n(slot,base+orig_off,__ATOMIC_RELEASE);
        mprotect((void*)page,4096,1);
    }
}

__attribute__((noinline)) static int attach(void){
    for(unsigned i=0;i<PHASE_CHECK_COUNT;++i)
        for(unsigned j=0;j<phase_checks[i].size;++j)
            if(((unsigned char*)(base+phase_checks[i].offset))[j]!=phase_checks[i].bytes[j])return 2;
    struct { U slot, orig, fn; } hooks[5] = {
        { PDAF_RUN_SLOT,  PDAF_RUN_OFFSET,  (U)hook_pdaf_run },
        { AFC_SCORE_SLOT, AFC_SCORE_OFFSET, (U)hook_afc_score },
        { IS_READY_SLOT,  IS_READY_OFFSET,  (U)hook_is_ready },
        { SET_PEAK_SLOT,  SET_PEAK_OFFSET,  (U)hook_set_peak_info },
        { DIR_PEAK_SLOT,  DIR_PEAK_OFFSET,  (U)hook_dir_stage_get_peak },
    };
    for(unsigned i=0;i<5;++i){
        int rc=patch_slot(hooks[i].slot,hooks[i].orig,hooks[i].fn);
        if(rc){
            for(unsigned k=0;k<i;++k)unpatch_slot(hooks[k].slot,hooks[k].orig);
            return rc;
        }
    }
    return 0;
}

static void publish_state(int r,int mode){
    char text[896];
    int len=snprintf(text,sizeof(text),
        "{\"protocol\":1,\"ready\":%s,\"reason\":%d,\"pid\":%d,\"mode\":%d,"
        "\"freshPhaseRequired\":true,\"lowInformationRetriggerGate\":true,\"pdafFirstDirect\":true,"
        "\"cdafFvScoring\":true,\"pdafActiveIndep\":true,\"gateRevision\":10,\"suppressedLowInfo\":%u,"
        "\"suppressedDeadband\":%u,\"suppressedStaticCdaf\":%u,\"suppressedCooldown\":%u,"
        "\"suppressedPdafBias\":%u,\"pdafDirectPromotions\":%u,\"pdafFallbackLowConf\":%u,"
        "\"pdafFallbackOsc\":%u,\"pdafScanCmdSanitized\":%u,\"pdafIndepTriggers\":%u,"
        "\"pdafFeedforwardApplied\":%u,\"pdafTrust\":%d,\"pdafFvPasses\":%u,\"pdafFvRejects\":%u,"
        "\"lockedFv\":%llu,\"lastFv\":%llu,\"lastPdafRawConf\":%d,\"lastPdafRlt\":%u,"
        "\"dirPeakThr\":%u,\"nativeParametersModified\":false}\n",
        r?"false":"true",r,getpid(),mode,
        phase_state.suppressed_low_info,phase_state.suppressed_deadband,
        phase_state.suppressed_static_cdaf,phase_state.suppressed_cooldown,
        phase_state.suppressed_pdaf_bias,
        phase_state.pdaf_direct_promotions,phase_state.pdaf_fallback_low_conf,
        phase_state.pdaf_fallback_osc,phase_state.pdaf_scan_cmd_sanitized,
        phase_state.pdaf_indep_triggers,phase_state.pdaf_feedforward_applied,
        phase_state.pdaf_trust,phase_state.pdaf_fv_passes,phase_state.pdaf_fv_rejects,
        (unsigned long long)phase_state.locked_fv,(unsigned long long)phase_state.last_fv,
        phase_state.last_raw_conf,phase_state.last_conf_level,(unsigned)phase_state.last_dir_peak_thr);
    if(len<=0||(U)len>=sizeof(text))return;
    int f=open("/tmp/x2d-afc-phase.next",0x88241,0644);
    if(f>=0){
        long w=write(f,text,(U)len);
        close(f);
        if(w==len)rename("/tmp/x2d-afc-phase.next","/tmp/x2d-afc-phase.json");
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
    /* Fail-safe optional load of 3D-Tracking backend (RTLD_NOW|RTLD_GLOBAL|RTLD_NODELETE = 0x1102) */
    void *trk_h=dlopen("/system/lib64/libx2d_afc_track.so",0x1102);
    void *sym=dlsym(trk_h?trk_h:(void*)0,"x2d_afc_track_last_move_us");
    if(sym)__atomic_store_n(&fn_track_last_move_us,(uint64_t(*)(void))sym,__ATOMIC_RELEASE);
    void *fsym=dlsym(trk_h?trk_h:(void*)0,"x2d_afc_track_face_active");
    if(fsym)__atomic_store_n(&fn_track_face_active,(int(*)(void))fsym,__ATOMIC_RELEASE);
    int rc=!base?1:!afc_wait_predecessors(3)?10:attach();
    publish_state(rc,mode);
    if(rc)return 0;
    int last_mode=mode;
    uint32_t last_sum=0;
    for(;;){
        struct TS delay={0,250000000};
        nanosleep(&delay,0);
        int latest=afc_response_read_direct();
        __atomic_store_n(&current_mode,latest,__ATOMIC_RELEASE);
        uint32_t sum=__atomic_load_n(&phase_state.suppressed_low_info,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_deadband,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_static_cdaf,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_cooldown,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_pdaf_bias,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_direct_promotions,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_fallback_low_conf,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_fallback_osc,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_scan_cmd_sanitized,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_indep_triggers,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_feedforward_applied,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_fv_passes,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_fv_rejects,__ATOMIC_RELAXED);
        if(latest!=last_mode||sum!=last_sum){
            publish_state(0,latest);
            last_mode=latest;
            last_sum=sum;
        }
    }
    return 0;
}

__attribute__((constructor)) static void install(void){
    char *on=getenv("X2D_AFC_PHASE_PRIORITY");if(!on||!equal(on,"1"))return;
    char path[128];long n=readlink("/proc/self/exe",path,sizeof(path)-1);
    if(n<=0||n>=(long)sizeof(path)-1)return;path[n]=0;
    if(!equal(path,"/system/bin/camera-service"))return;
    U thread;
    if(pthread_create(&thread,0,startup,0)){publish_state(7,X2D_AFC_MODE_DEFAULT);return;}
    pthread_detach(thread);
}
