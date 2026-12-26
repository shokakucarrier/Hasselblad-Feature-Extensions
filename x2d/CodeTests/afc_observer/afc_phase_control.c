/* X2D 4.2.0: Plan A AF-C Stability + PDAF-First Direct Drive preload library.
 * Replaces original libx2d_afc_phase.so (removing its 4->5 retrigger booster and
 * enabling low-information gate, deadband/hysteresis, post-lock hold, and PDAF
 * direct-peak promotion in AF-C only). Zero modification to stock binaries or params. */
#include <stdint.h>
#include "afc_phase_policy.h"
#include "afc_ae_policy.h"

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
#include "afc_dfd.h"
#include "afc_multizone_pdaf.h"
#include "afc_trace.h"

struct DlInfo { U addr; const char *name; const void *phdr; unsigned short phnum; };
extern int dl_iterate_phdr(int(*)(struct DlInfo*,U,void*),void*);
extern void *dlopen(const char*,int);
extern void *dlsym(void*,const char*);

static U base;
static int current_mode = X2D_AFC_MODE_DEFAULT;
static struct AfcPhaseState phase_state;
static struct AfcAeState ae_state;
static struct X2dDfdState dfd_state;
static uint32_t ae_hook_seen = 0;
static int32_t ae_hook_diag = 0;
static uint32_t g_af_fps_centi = 0;
static uint32_t g_afc_ready_ms = 0;
static uint32_t g_afc_interval_ms = 0;
static uint32_t g_pdaf_roi_expanded = 0;
static uint32_t g_bus_roi_overrides = 0;
static uint32_t g_bus_roi_lead_applied = 0;
static uint32_t g_bus_roi_stat_pushes = 0;
static int32_t  g_last_applied_roi_x = -1;
static int32_t  g_last_applied_roi_y = -1;
static uint32_t g_last_bus_roi_used = 0;
static uint32_t g_base_roi_seq = 0;
static struct AfcPdafRoi24 g_base_roi;
static struct AfcTraceRing g_trace_ring;
static char g_trace_csv_buf[12288];
static int g_mz_aux_ready = 0;
static int g_mz_stock_appended = 0;
static uint32_t g_mz_appends = 0;
static uint32_t g_mz_last_valid_aux = 0;
static uint32_t g_mz_weighted_fusions = 0;
static uint32_t g_mz_outliers_rejected = 0;
static uint32_t g_mz_center_relays = 0;
static uint64_t (*fn_track_last_move_us)(void);
static int (*fn_track_face_active)(void);
static int (*fn_track_session_active)(void);
static int (*fn_track_get_sharpness)(struct X2dRoiSharpness *);
static int (*fn_track_get_xy_state)(struct X2dAfXyState *);
static uint32_t g_z_seq = 0;
static struct X2dAfZState g_z_state;

static inline void publish_z_state(const struct X2dAfZState *s){
    uint32_t seq=__atomic_load_n(&g_z_seq,__ATOMIC_RELAXED);
    __atomic_store_n(&g_z_seq,seq+1u,__ATOMIC_RELEASE);
    g_z_state=*s;
    __atomic_store_n(&g_z_seq,seq+2u,__ATOMIC_RELEASE);
}

__attribute__((visibility("default")))
int x2d_afc_phase_get_z_state(struct X2dAfZState *out){
    if(!out)return 0;
    for(int tries=0;tries<4;++tries){
        uint32_t s1=__atomic_load_n(&g_z_seq,__ATOMIC_ACQUIRE);
        if(s1==0u||(s1&1u)!=0u)continue;
        struct X2dAfZState snap=g_z_state;
        uint32_t s2=__atomic_load_n(&g_z_seq,__ATOMIC_ACQUIRE);
        if(s1==s2){*out=snap;return 1;}
    }
    return 0;
}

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

static inline int track_session_active(void){
    int (*fn)(void)=__atomic_load_n(&fn_track_session_active,__ATOMIC_ACQUIRE);
    return fn ? (fn()!=0) : 0;
}

static inline const struct X2dRoiSharpness *track_read_sharpness(struct X2dRoiSharpness *buf){
    int (*fn)(struct X2dRoiSharpness *)=__atomic_load_n(&fn_track_get_sharpness,__ATOMIC_ACQUIRE);
    if(!fn||!buf)return 0;
    return fn(buf) ? buf : 0;
}

static inline void save_base_roi(const struct AfcPdafRoi24 *r){
    uint32_t seq=__atomic_load_n(&g_base_roi_seq,__ATOMIC_RELAXED);
    __atomic_store_n(&g_base_roi_seq,seq+1u,__ATOMIC_RELEASE);
    g_base_roi=*r;
    __atomic_store_n(&g_base_roi_seq,seq+2u,__ATOMIC_RELEASE);
}

static inline int read_base_roi(struct AfcPdafRoi24 *out){
    if(!out)return 0;
    for(int tries=0;tries<4;++tries){
        uint32_t s1=__atomic_load_n(&g_base_roi_seq,__ATOMIC_ACQUIRE);
        if(s1==0u||(s1&1u)!=0u)continue;
        struct AfcPdafRoi24 snap=g_base_roi;
        uint32_t s2=__atomic_load_n(&g_base_roi_seq,__ATOMIC_ACQUIRE);
        if(s1==s2){*out=snap;return 1;}
    }
    return 0;
}

static inline const struct X2dAfXyState *track_read_xy_state(struct X2dAfXyState *buf){
    int (*fn)(struct X2dAfXyState *)=__atomic_load_n(&fn_track_get_xy_state,__ATOMIC_ACQUIRE);
    if(!fn||!buf)return 0;
    return fn(buf) ? buf : 0;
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
    if(!((int(*)(int))(base+AFC_MODE_OFFSET))(ch)&&!track_session_active())return 0;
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
    int imu_lvl=((int(*)(int))(base+AF_IMU_LEVEL_OFFSET))(ch)&0x7;
    int gmv_lvl=((int(*)(int))(base+AF_GMV_LEVEL_OFFSET))(ch)&0x7;
    uint32_t lv_shu_us=((uint32_t(*)(int))(base+AF_LV_SHUTTER_US_OFFSET))(ch);
    int haf_state=((int(*)(int))(base+HAF_STATE_OFFSET))(ch)&0xff;
    uint64_t cur_fv=0;
    U cdaf_comm=((U(*)(int))(base+CDAF_COMMON_OFFSET))(ch);
    if(cdaf_comm)cur_fv=*(uint64_t*)(cdaf_comm+0x08);
    int32_t cur_pos=((int(*)(int))(base+LENS_POS_OFFSET))(ch);
    int32_t inf_pos=((int(*)(int))(base+INF_POS_OFFSET))(ch);
    int32_t near_pos=((int(*)(int))(base+NEAR_POS_OFFSET))(ch);
    struct X2dRoiSharpness roi_buf;
    const struct X2dRoiSharpness *roi_p=track_read_sharpness(&roi_buf);
    int trk_mov=track_recently_moved(us);
    float af_fps=((float(*)(int))(base+AF_FRAME_RATE_OFFSET))(ch);
    if(af_fps>0.0f&&af_fps<1000.0f)__atomic_store_n(&g_af_fps_centi,(uint32_t)(af_fps*100.0f+0.5f),__ATOMIC_RELAXED);
    U afc_param=((U(*)(int))(base+AFC_PARAM_OFFSET))(ch);
    if(afc_param){
        __atomic_store_n(&g_afc_ready_ms,*(uint32_t*)(afc_param+0x28),__ATOMIC_RELAXED);
        __atomic_store_n(&g_afc_interval_ms,*(uint32_t*)(afc_param+0x30),__ATOMIC_RELAXED);
    }
    struct X2dAfXyState xy_buf;
    const struct X2dAfXyState *xy_p=track_read_xy_state(&xy_buf);
    if(xy_p)afc_phase_on_xy_state(&phase_state,xy_p,us);
    afc_phase_update_motion_blur(&phase_state,imu_lvl,gmv_lvl,lv_shu_us,trk_mov,roi_p);
    afc_phase_on_pdaf(&phase_state,mode,us,defocus,conf_level,raw_conf,periodic_flag,
                      is_multi_depth,fdelta,imu,haf_state==0,cur_fv,cur_pos,
                      inf_pos,near_pos,trk_mov,roi_p);
    /* Conservative DFD engine: spf-adaptive prior + online kappa^2 self-calibration.
     * Also feeds optical blur sigma^2 into X2dAfZState to protect 3D-Tracking template! */
    uint32_t dfd_pdaf_conf = (conf_level >= 2u && raw_conf > 0) ? (uint32_t)raw_conf : 0u;
    afc_dfd_on_frame(&dfd_state,us,cur_pos,inf_pos,near_pos,spf,
                     defocus,dfd_pdaf_conf,periodic_flag,roi_p);
    struct X2dAfZState zs;
    afc_phase_build_z_state(&phase_state,__atomic_load_n(&dfd_state.last_sigma2_milli,__ATOMIC_RELAXED),
                            us,haf_state==0,&zs);
    publish_z_state(&zs);
    /* Rev 27: Record 60Hz frame snapshot into 128-frame (~2s) lock-free blackbox ring buffer */
    {
        struct AfcTraceEntry te;
        te.ts_us = us;
        te.lens_pos = cur_pos;
        te.defocus = defocus;
        te.fdelta_centi = (int32_t)(fdelta * 100.0f + 0.5f);
        te.raw_conf = raw_conf;
        te.target_pos = phase_state.last_cmd_target_pos;
        te.roi_x = (int16_t)__atomic_load_n(&g_last_applied_roi_x, __ATOMIC_RELAXED);
        te.roi_y = (int16_t)__atomic_load_n(&g_last_applied_roi_y, __ATOMIC_RELAXED);
        te.rlt = (uint8_t)(conf_level > 255u ? 255u : conf_level);
        te.af_state = (uint8_t)phase_state.af_state;
        te.pan = (uint8_t)(afc_phase_pan_recent(&phase_state, us) ? 1u : 0u);
        uint8_t flg = 0u;
        if (periodic_flag) flg |= X2D_TRC_FLG_PERIODIC;
        if (is_multi_depth) flg |= X2D_TRC_FLG_MULTI_DEPTH;
        if (haf_state == 0) flg |= X2D_TRC_FLG_HAF_IDLE;
        if (afc_phase_z_pursuit(&phase_state, us)) flg |= X2D_TRC_FLG_Z_PURSUIT;
        if (__atomic_load_n(&g_last_bus_roi_used, __ATOMIC_RELAXED)) flg |= X2D_TRC_FLG_BUS_ROI;
        if (phase_state.roi_breathing_expanded) flg |= X2D_TRC_FLG_ROI_BREATH;
        if (afc_phase_cdaf_verify_active(&phase_state, us)) flg |= X2D_TRC_FLG_CDAF_RESCUE;
        int cur_sgn = defocus > 0 ? 1 : (defocus < 0 ? -1 : 0);
        if (afc_phase_true_depth_motion(&phase_state, cur_sgn, fdelta, is_multi_depth, us)) {
            flg |= X2D_TRC_FLG_TRUE_Z_MOT;
        }
        te.flags = flg;
        te.event = X2D_TRC_EV_TICK;
        te.pad[0] = 0u; te.pad[1] = 0u; te.pad[2] = 0u;
        afc_trace_push(&g_trace_ring, &te);
    }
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
            int32_t cur_pos=((int(*)(int))(base+LENS_POS_OFFSET))(ch);
            int32_t inf_pos=((int(*)(int))(base+INF_POS_OFFSET))(ch);
            int32_t near_pos=((int(*)(int))(base+NEAR_POS_OFFSET))(ch);
            int32_t adj_peak=peak_pos;
            /* Rev 23: Removed dead per-frame multizone hot-path overhead (libaaa.so hardcodes 1 ROI).
             * Replaced by Adaptive Single-ROI Breathing in hook_pdaf_type3_roi. */
            conf=afc_phase_filter_peak_conf(&phase_state,mode,&adj_peak,cur_pos,inf_pos,near_pos,conf,
                                            dir_peak_thr,direct_thr,peak_thr,check_peak_min,
                                            pdaf_conf,raw_conf,periodic_flag,is_multi_depth,
                                            defocus,track_face_active(),spf,us);
            if(phase_state.last_peak_event!=0u){
                afc_trace_annotate_latest(&g_trace_ring,us,adj_peak,(uint8_t)phase_state.last_peak_event);
            }
            /* Rev 25: Keep DFD strictly in shadow/blur-sensor mode (zero uncalibrated motor jumps).
             * Live telemetry showed 196 DFD jumps with 10.34 F-delta error during pan/motion blur! */
            peak_pos=adj_peak;
        }
    }
    ((void(*)(int,int,int,uint8_t))(base+SET_PEAK_OFFSET))(ch,alg,peak_pos,conf);
}

__attribute__((noinline)) static void hook_set_peak_range(int ch,int alg,int left,int right,uint8_t range_conf){
    if(alg==1&&active_afc_still(ch)){
        uint64_t us=now_us();
        int32_t l=left,r=right;
        range_conf=afc_phase_filter_peak_range(&phase_state,&l,&r,range_conf,us);
        left=l;
        right=r;
    }
    ((void(*)(int,int,int,int,uint8_t))(base+SET_PEAK_RANGE_OFFSET))(ch,alg,left,right,range_conf);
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

__attribute__((noinline)) static int hook_goto_peak_refine(void *policy_ctx){
    int rc=((int(*)(void*))(base+GOTO_REFINE_OFFSET))(policy_ctx);
    if(!policy_ctx)return rc;
    U ctx=(U)policy_ctx;
    int ch=*(int32_t*)ctx;
    if(!active_afc_still(ch))return rc;
    int32_t inf_pos=((int(*)(int))(base+INF_POS_OFFSET))(ch);
    int32_t near_pos=((int(*)(int))(base+NEAR_POS_OFFSET))(ch);
    if(rc==1){
        uint8_t alg=*(uint8_t*)(ctx+0x8d);
        if(alg==1){
            int32_t pk=*(int32_t*)(ctx+0x98);
            if(inf_pos<near_pos){
                if(pk<inf_pos)pk=inf_pos;
                if(pk>near_pos)pk=near_pos;
                *(int32_t*)(ctx+0x98)=pk;
            }
            *(uint32_t*)(ctx+0x9c)=1u;
            *(int32_t*)(ctx+0xa0)=pk;
            *(uint32_t*)(ctx+0xa4)=0u;
        }
        return 1;
    }
    U pdaf=((U(*)(int))(base+PDAF_HANDLE_OFFSET))(ch);
    if(!pdaf)return rc;
    uint8_t cur_alg=*(uint8_t*)(ctx+0x8d);
    int32_t old_peak=*(int32_t*)(ctx+0x98);
    int32_t raw_conf=*(int32_t*)(pdaf+0x0c);
    int32_t defocus=*(int32_t*)(pdaf+0x10);
    int32_t periodic_flag=*(int32_t*)(pdaf+0x14);
    uint32_t conf_level=*(uint32_t*)(pdaf+0x18);
    int32_t is_multi_depth=*(int32_t*)(pdaf+0x1c);
    double spf=1.0;
    if(((int(*)(int,double*))(base+STEPS_FDELTA_OFFSET))(ch,&spf)!=0||!(spf>0.01&&spf<100000.0))spf=1.0;
    int32_t cur_pos=((int(*)(int))(base+LENS_POS_OFFSET))(ch);
    int mode=__atomic_load_n(&current_mode,__ATOMIC_ACQUIRE);
    uint64_t us=now_us();
    int32_t new_peak=old_peak;
    if(afc_phase_in_flight_retarget(&phase_state,mode,cur_alg,old_peak,cur_pos,inf_pos,near_pos,
                                    defocus,conf_level,raw_conf,periodic_flag,is_multi_depth,
                                    spf,us,&new_peak)){
        afc_trace_annotate_latest(&g_trace_ring,us,new_peak,X2D_TRC_EV_RETARGET);
        *(uint8_t*)(ctx+0x8c)=1u;
        *(uint8_t*)(ctx+0x8d)=1u;
        *(uint8_t*)(ctx+0x94)=120u;
        *(int32_t*)(ctx+0x98)=new_peak;
        *(uint32_t*)(ctx+0x9c)=1u;
        *(int32_t*)(ctx+0xa0)=new_peak;
        *(uint32_t*)(ctx+0xa4)=0u;
        return 1;
    }
    if(phase_state.last_peak_event!=0u){
        afc_trace_annotate_latest(&g_trace_ring,us,old_peak,(uint8_t)phase_state.last_peak_event);
    }
    /* Rev 25: Removed in-flight DFD blind-jump override — motion blur during pan/tracking
     * dropped raw_conf<35 and triggered false 10-F-delta DFD jumps mid-flight! */
    return rc;
}

__attribute__((noinline)) static int hook_ae_shu_iris_iso_ctrl(
    void *ae_ctx0,void *ae_ctx1,int antflk_mode,int sensor_mode,
    void *step_target_param,void *liveview_rst){
    int rc=((int(*)(void*,void*,int,int,void*,void*))(base+AE_SHU_CTRL_OFFSET))(
        ae_ctx0,ae_ctx1,antflk_mode,sensor_mode,step_target_param,liveview_rst);
    __atomic_store_n(&ae_hook_seen,1u,__ATOMIC_RELAXED);
    if(rc!=0||!ae_ctx1||!step_target_param||!liveview_rst){__atomic_store_n(&ae_hook_diag,1,__ATOMIC_RELAXED);return rc;}
    if(!active_afc_still(0)){__atomic_store_n(&ae_hook_diag,2,__ATOMIC_RELAXED);return rc;}

    const uint8_t *stp=(const uint8_t*)step_target_param;
    /* Still LiveView ONLY (is_video_mode == 0); never touch video recording */
    if(*(const int32_t*)(stp+0x10)!=0){__atomic_store_n(&ae_hook_diag,3,__ATOMIC_RELAXED);return rc;}

    uint32_t idx10=*(const uint32_t*)(stp+0x18);
    uint32_t idx11=*(const uint32_t*)(stp+0x1c);
    if(idx10>=16u||idx11>=8u||(uint32_t)sensor_mode>=32u){__atomic_store_n(&ae_hook_diag,4,__ATOMIC_RELAXED);return rc;}

    const uint8_t *ctx=(const uint8_t*)ae_ctx1;
    const uint8_t *ctx340=ctx+0x340UL;
    const uint8_t *tbase=ctx340+(U)idx11*0x19458UL+(U)idx10*0x1548UL+0x8cUL+(U)(uint32_t)sensor_mode*0x18UL;
    int hw_min_agc=(int)(*(const int16_t*)(tbase+0xd80UL));
    int hw_max_agc=(int)(*(const int16_t*)(tbase+0xd82UL));
    int hw_min_shu=(int)(*(const int16_t*)(ctx340+0x3346cUL));
    int hw_max_shu=(int)(*(const int16_t*)(ctx340+0x3346eUL));

    int det_antflk=*(const int32_t*)(ctx+0x39190UL);
    int eff_antflk=afc_ae_resolve_antflk(antflk_mode,det_antflk);

    uint64_t us=now_us();
    int afc_active=track_session_active();
    if(!afc_active){
        uint64_t lp=__atomic_load_n(&phase_state.last_pdaf_us,__ATOMIC_RELAXED);
        if(lp!=0&&us>=lp&&(us-lp)<=220000ULL)afc_active=1;
    }
    int moving=track_recently_moved(us)||
               (__atomic_load_n(&phase_state.last_imu_level,__ATOMIC_RELAXED)>=1)||
               (__atomic_load_n(&phase_state.last_gmv_level,__ATOMIC_RELAXED)>=1)||
               (__atomic_load_n(&phase_state.motion_blur_score,__ATOMIC_RELAXED)>=35u);
    int mode=__atomic_load_n(&current_mode,__ATOMIC_ACQUIRE);

    uint8_t *rst=(uint8_t*)liveview_rst;
    int16_t shu_idx=*(int16_t*)(rst+0x10);
    int16_t agc_idx=*(int16_t*)(rst+0x24);
    __atomic_store_n(&ae_hook_diag,5,__ATOMIC_RELAXED);
    int delta=afc_ae_apply_shutter_floor(&ae_state,mode,afc_active,moving,eff_antflk,
                                         hw_min_shu,hw_max_shu,hw_min_agc,hw_max_agc,
                                         &shu_idx,&agc_idx);
    if(delta>0){
        *(int16_t*)(rst+0x10)=shu_idx;
        *(int16_t*)(rst+0x24)=agc_idx;
        ((void(*)(uint16_t,float*))(base+AE_SHU_VAL_BY_IDX_OFFSET))((uint16_t)shu_idx,(float*)(rst+0x18));
        ((void(*)(uint16_t,float*))(base+AE_GAIN_BY_AGC_IDX_OFFSET))((uint16_t)agc_idx,(float*)(rst+0x2c));
    }
    return rc;
}

/* Rev 20: Keep single-ROI compact expansion (>= 8% x 10% for sparse IMX461 Eye/Face AF), but
 * NEVER call pdaf_type3_append_roi! Stock libaaa.so calculate_pdaf_stat:818 (0xcbe48: cmp w8, #2)
 * hard-rejects roi_count >= 2 ("Currently, support is only implemented for 1 roi area. Exiting")
 * and aborts PDAF stat computation completely, freezing defocus at its last value and causing
 * endless same-direction motor walk while reporting green lock! */
__attribute__((noinline)) static int hook_pdaf_type3_roi(int ch,const void *roi){
    int (*orig)(int,const void*)=(int(*)(int,const void*))(base+PDAF_TYPE3_ROI_OFFSET);
    __atomic_store_n(&g_mz_stock_appended,0,__ATOMIC_RELEASE);
    __atomic_store_n(&g_mz_aux_ready,0,__ATOMIC_RELEASE);
    if(!roi||!active_afc_still(ch)){
        return orig(ch,roi);
    }
    const struct AfcPdafRoi24 *in=(const struct AfcPdafRoi24*)roi;
    if(!(in->w>0.001f&&in->w<0.99f&&in->h>0.001f&&in->h<0.99f&&
         in->x>=0.0f&&in->x<=1.0f&&in->y>=0.0f&&in->y<=1.0f)){
        return orig(ch,roi);
    }
    save_base_roi(in);
    /* Rev 23+27: Zero-Latency Bus-Direct PDAF ROI + Adaptive Single-ROI Breathing (100% legal 1-ROI path):
     *  - Reads live 60Hz (roi_norm_x, roi_norm_y) + 1-frame velocity lead straight from lock-free
     *    X2dAfXyState (<1 us), bypassing 50-67ms Qt/IPC/ISP lag without altering UI display box!
     *  - Keeps compact 0.08 x 0.10 floor normally, breathing to 0.14 x 0.16 on stationary starvation. */
    struct X2dAfXyState xy_buf;
    const struct X2dAfXyState *xy_p=track_read_xy_state(&xy_buf);
    uint64_t us=now_us();
    int breathe=__atomic_load_n(&phase_state.roi_breathing_expanded,__ATOMIC_RELAXED);
    int face_act=track_face_active();
    struct AfcPdafRoi24 out=*in;
    int lead_used=0;
    int bus_used=afc_phase_compute_direct_pdaf_roi(
        in->x,in->y,in->w,in->h,xy_p,us,breathe,face_act,
        &out.x,&out.y,&out.w,&out.h,&lead_used);
    int32_t cx_n=(int32_t)((out.x+out.w*0.5f)*10000.0f+0.5f);
    int32_t cy_n=(int32_t)((out.y+out.h*0.5f)*10000.0f+0.5f);
    __atomic_store_n(&g_last_applied_roi_x,cx_n,__ATOMIC_RELAXED);
    __atomic_store_n(&g_last_applied_roi_y,cy_n,__ATOMIC_RELAXED);
    __atomic_store_n(&g_last_bus_roi_used,bus_used?1u:0u,__ATOMIC_RELAXED);
    if(bus_used)__atomic_add_fetch(&g_bus_roi_overrides,1u,__ATOMIC_RELAXED);
    if(lead_used)__atomic_add_fetch(&g_bus_roi_lead_applied,1u,__ATOMIC_RELAXED);
    if(out.w>in->w+0.001f||out.h>in->h+0.001f){
        __atomic_add_fetch(&g_pdaf_roi_expanded,1u,__ATOMIC_RELAXED);
    }
    return orig(ch,&out);
}

/* Rev 27: Per-frame hardware PDAF stat config hook (runs every 60Hz frame in AFTsk right before
 * DSP/ISP computes PDAF stats). Refreshes pdaf_type3_ctx[ch]'s ROI directly from lock-free bus
 * even on frames where Qt/IPC hasn't sent setFocus_point yet! */
__attribute__((noinline)) static int hook_pdaf_type3_get_stat_cfg(int ch,int arg1,void *wh,void **out_cfg){
    int (*orig_cfg)(int,int,void*,void**)=(int(*)(int,int,void*,void**))(base+PDAF_TYPE3_GET_STAT_CFG_OFFSET);
    int rc=orig_cfg(ch,arg1,wh,out_cfg);
    if(rc!=0||!active_afc_still(ch)||track_face_active())return rc;
    struct AfcPdafRoi24 base_r;
    if(!read_base_roi(&base_r))return rc;
    struct X2dAfXyState xy_buf;
    const struct X2dAfXyState *xy_p=track_read_xy_state(&xy_buf);
    if(!xy_p||!xy_p->roi_valid)return rc;
    uint64_t us=now_us();
    int breathe=__atomic_load_n(&phase_state.roi_breathing_expanded,__ATOMIC_RELAXED);
    struct AfcPdafRoi24 out=base_r;
    int lead_used=0;
    int bus_used=afc_phase_compute_direct_pdaf_roi(
        base_r.x,base_r.y,base_r.w,base_r.h,xy_p,us,breathe,0,
        &out.x,&out.y,&out.w,&out.h,&lead_used);
    if(bus_used){
        ((int(*)(int,const void*))(base+PDAF_TYPE3_ROI_OFFSET))(ch,&out);
        int32_t cx_n=(int32_t)((out.x+out.w*0.5f)*10000.0f+0.5f);
        int32_t cy_n=(int32_t)((out.y+out.h*0.5f)*10000.0f+0.5f);
        __atomic_store_n(&g_last_applied_roi_x,cx_n,__ATOMIC_RELAXED);
        __atomic_store_n(&g_last_applied_roi_y,cy_n,__ATOMIC_RELAXED);
        __atomic_store_n(&g_last_bus_roi_used,1u,__ATOMIC_RELAXED);
        __atomic_add_fetch(&g_bus_roi_stat_pushes,1u,__ATOMIC_RELAXED);
        if(lead_used)__atomic_add_fetch(&g_bus_roi_lead_applied,1u,__ATOMIC_RELAXED);
    }
    return rc;
}

__attribute__((noinline)) static int hook_pdaf_type3_append_roi(int ch,const void *roi){
    int (*orig)(int,const void*)=(int(*)(int,const void*))(base+PDAF_TYPE3_APPEND_ROI_OFFSET);
    if(roi&&active_afc_still(ch)){
        __atomic_store_n(&g_mz_stock_appended,1,__ATOMIC_RELEASE);
    }
    return orig(ch,roi);
}

__attribute__((noinline)) static int hook_pdaf_type3_statistics(int ch,void *stats){
    int (*orig)(int,void*)=(int(*)(int,void*))(base+PDAF_TYPE3_STATS_OFFSET);
    return orig(ch,stats);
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
    struct { U slot, orig, fn; } hooks[12] = {
        { PDAF_RUN_SLOT,              PDAF_RUN_OFFSET,              (U)hook_pdaf_run },
        { AFC_SCORE_SLOT,             AFC_SCORE_OFFSET,             (U)hook_afc_score },
        { IS_READY_SLOT,              IS_READY_OFFSET,              (U)hook_is_ready },
        { SET_PEAK_SLOT,              SET_PEAK_OFFSET,              (U)hook_set_peak_info },
        { SET_PEAK_RANGE_SLOT,        SET_PEAK_RANGE_OFFSET,        (U)hook_set_peak_range },
        { DIR_PEAK_SLOT,              DIR_PEAK_OFFSET,              (U)hook_dir_stage_get_peak },
        { GOTO_REFINE_SLOT,           GOTO_REFINE_OFFSET,           (U)hook_goto_peak_refine },
        { AE_SHU_CTRL_SLOT,           AE_SHU_CTRL_OFFSET,           (U)hook_ae_shu_iris_iso_ctrl },
        { PDAF_TYPE3_ROI_SLOT,        PDAF_TYPE3_ROI_OFFSET,        (U)hook_pdaf_type3_roi },
        { PDAF_TYPE3_APPEND_ROI_SLOT, PDAF_TYPE3_APPEND_ROI_OFFSET, (U)hook_pdaf_type3_append_roi },
        { PDAF_TYPE3_STATS_SLOT,      PDAF_TYPE3_STATS_OFFSET,      (U)hook_pdaf_type3_statistics },
        { PDAF_TYPE3_GET_STAT_CFG_SLOT, PDAF_TYPE3_GET_STAT_CFG_OFFSET, (U)hook_pdaf_type3_get_stat_cfg },
    };
    for(unsigned i=0;i<12;++i){
        int rc=patch_slot(hooks[i].slot,hooks[i].orig,hooks[i].fn);
        if(rc){
            for(unsigned k=0;k<i;++k)unpatch_slot(hooks[k].slot,hooks[k].orig);
            return rc;
        }
    }
    return 0;
}

static void dump_trace_csv(void){
    size_t len=afc_trace_format_csv(&g_trace_ring,g_trace_csv_buf,sizeof(g_trace_csv_buf));
    if(len==0u)return;
    int f=open("/tmp/x2d-afc-trace.next",0x88241,0644);
    if(f>=0){
        long w=write(f,g_trace_csv_buf,(U)len);
        close(f);
        if(w==(long)len){
            rename("/tmp/x2d-afc-trace.next","/tmp/x2d-afc-trace.csv");
            __atomic_add_fetch(&g_trace_ring.dumps_written,1u,__ATOMIC_RELAXED);
        }
    }
}

static void publish_state(int r,int mode){
    char text[2560];
    uint32_t dfd_pairs=__atomic_load_n(&dfd_state.pairs_total,__ATOMIC_RELAXED);
    uint32_t dfd_mean_err_centi=dfd_pairs?((uint32_t)((dfd_state.sum_abs_err_fd/(double)dfd_pairs)*100.0+0.5)):0u;
    uint32_t dfd_prior_k2_milli=(uint32_t)(dfd_state.prior_kappa2*1000.0+0.5);
    uint32_t dfd_k2_milli=(uint32_t)(dfd_state.kappa2_ema*1000.0+0.5);
    uint32_t dfd_spf_centi=(uint32_t)(dfd_state.last_spf*100.0+0.5);
    int32_t kz_vel_fd_centi = 0;
    if (phase_state.last_spf >= 0.5) {
        double vfd = (phase_state.kz.eff_vel_sps != 0.0 ? phase_state.kz.eff_vel_sps : phase_state.kz.vel) / phase_state.last_spf;
        kz_vel_fd_centi = (int32_t)(vfd * 100.0);
    }
    int len=snprintf(text,sizeof(text),
        "{\"protocol\":1,\"ready\":%s,\"reason\":%d,\"pid\":%d,\"mode\":%d,"
        "\"freshPhaseRequired\":true,\"lowInformationRetriggerGate\":true,\"pdafFirstDirect\":true,"
        "\"cdafFvScoring\":true,\"pdafActiveIndep\":true,\"passiveContrastGate\":true,"
        "\"lvShutterFloor\":true,\"motionBlurSoftGate\":true,\"zPursuit\":true,\"inFlightServo\":true,\"twoScaleEyePdaf\":true,"
        "\"directBusRoi\":true,\"traceBlackbox\":true,\"cdafRangeFirewall\":true,\"kalmanZ\":true,\"gateRevision\":28,"
        "\"cdafRangeBlocks\":%u,\"kalmanVelFdCenti\":%d,"
        "\"afState\":%u,\"roiBreathExp\":%u,\"inflightLagGuard\":%u,\"targetSwitchResets\":%u,"
        "\"busRoiOverrides\":%u,\"busRoiLeadApplied\":%u,\"busRoiStatPushes\":%u,"
        "\"trueZMotionBypasses\":%u,\"traceDumps\":%u,"
        "\"pdafRoiExpanded\":%u,"
        "\"suppressedLowInfo\":%u,\"suppressedDeadband\":%u,\"suppressedStaticCdaf\":%u,"
        "\"suppressedContrastHold\":%u,\"suppressedCooldown\":%u,\"suppressedPdafBias\":%u,"
        "\"pdafDirectPromotions\":%u,\"pdafFallbackLowConf\":%u,\"pdafFallbackOsc\":%u,"
        "\"pdafScanCmdSanitized\":%u,\"pdafBacktrackEliminated\":%u,\"pdafSpikeClamped\":%u,"
        "\"pdafLargeDamped\":%u,\"pdafOorFastJumps\":%u,\"pdafInflightRetargets\":%u,"
        "\"pdafSilentHolds\":%u,\"pdafBgJumpSuppressed\":%u,\"blurContrastDownweighted\":%u,"
        "\"pdafIndepTriggers\":%u,\"pdafFeedforwardApplied\":%u,"
        "\"zPursuitTriggers\":%u,\"zLeadApplied\":%u,\"zVelSps\":%d,"
        "\"afFpsCenti\":%u,\"afcReadyMs\":%u,\"afcIntervalMs\":%u,"
        "\"pdafTrust\":%d,\"pdafFvPasses\":%u,\"pdafFvRejects\":%u,"
        "\"lockedFv\":%llu,\"lastFv\":%llu,\"lockedRoiHfLf\":%u,\"lastRoiHfLf\":%u,"
        "\"motionBlurScore\":%u,\"lvShutterUs\":%u,"
        "\"lvAeBoosted\":%u,\"lvAeClamped\":%u,\"lvAeDiag\":%d,\"lvStockShuIdx\":%d,\"lvBoostShuIdx\":%d,"
        "\"lvStockAgcIdx\":%d,\"lvBoostAgcIdx\":%d,\"lvHwMinAgcIdx\":%d,\"lvAntflk\":%d,"
        "\"lastPdafRawConf\":%d,\"lastPdafRlt\":%u,\"dirPeakThr\":%u,"
        "\"dfdActive\":true,\"dfdPairs\":%u,\"dfdDirOk\":%u,\"dfdMeanErrFdCenti\":%u,"
        "\"dfdPriorK2Milli\":%u,\"dfdK2Milli\":%u,\"dfdCalibN\":%u,\"dfdSpfCenti\":%u,"
        "\"dfdLastSig2Milli\":%u,\"dfdAssistJumps\":%u,\"dfdAssistInflight\":%u,"
        "\"mzActive\":false,\"mzAppends\":%u,\"mzValidAux\":%u,\"mzWeightedFusions\":%u,"
        "\"mzOutliersRejected\":%u,\"mzCenterRelays\":%u,\"nativeParametersModified\":false}\n",
        r?"false":"true",r,getpid(),mode,
        phase_state.cdaf_range_firewall_blocks,kz_vel_fd_centi,
        phase_state.af_state,phase_state.roi_breathing_events,
        phase_state.inflight_lag_guarded,phase_state.target_switch_resets,
        __atomic_load_n(&g_bus_roi_overrides,__ATOMIC_RELAXED),
        __atomic_load_n(&g_bus_roi_lead_applied,__ATOMIC_RELAXED),
        __atomic_load_n(&g_bus_roi_stat_pushes,__ATOMIC_RELAXED),
        phase_state.true_z_motion_bypasses,
        __atomic_load_n(&g_trace_ring.dumps_written,__ATOMIC_RELAXED),
        __atomic_load_n(&g_pdaf_roi_expanded,__ATOMIC_RELAXED),
        phase_state.suppressed_low_info,phase_state.suppressed_deadband,
        phase_state.suppressed_static_cdaf,phase_state.suppressed_contrast_hold,
        phase_state.suppressed_cooldown,phase_state.suppressed_pdaf_bias,
        phase_state.pdaf_direct_promotions,phase_state.pdaf_fallback_low_conf,
        phase_state.pdaf_fallback_osc,phase_state.pdaf_scan_cmd_sanitized,
        phase_state.pdaf_backtrack_eliminated,phase_state.pdaf_spike_clamped,
        phase_state.pdaf_large_damped,phase_state.pdaf_oor_fast_jumps,
        phase_state.pdaf_inflight_retargets,phase_state.pdaf_silent_holds,
        phase_state.pdaf_bg_jump_suppressed,
        phase_state.contrast_blur_downweighted,phase_state.pdaf_indep_triggers,
        phase_state.pdaf_feedforward_applied,
        phase_state.z_pursuit_triggers,phase_state.z_lead_applied,(int)phase_state.z_eff_vel_sps,
        __atomic_load_n(&g_af_fps_centi,__ATOMIC_RELAXED),
        __atomic_load_n(&g_afc_ready_ms,__ATOMIC_RELAXED),
        __atomic_load_n(&g_afc_interval_ms,__ATOMIC_RELAXED),
        phase_state.pdaf_trust,
        phase_state.pdaf_fv_passes,phase_state.pdaf_fv_rejects,
        (unsigned long long)phase_state.locked_fv,(unsigned long long)phase_state.last_fv,
        phase_state.locked_roi_hflf,phase_state.last_roi_hflf,
        __atomic_load_n(&phase_state.motion_blur_score,__ATOMIC_RELAXED),
        __atomic_load_n(&phase_state.last_lv_shutter_us,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_state.boost_frames,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_state.clamped_noise_frames,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_hook_diag,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_state.last_stock_shu_idx,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_state.last_boost_shu_idx,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_state.last_stock_agc_idx,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_state.last_boost_agc_idx,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_state.last_hw_min_agc_idx,__ATOMIC_RELAXED),
        __atomic_load_n(&ae_state.last_antflk_eff,__ATOMIC_RELAXED),
        phase_state.last_raw_conf,phase_state.last_conf_level,(unsigned)phase_state.last_dir_peak_thr,
        dfd_pairs,
        __atomic_load_n(&dfd_state.dir_ok,__ATOMIC_RELAXED),
        dfd_mean_err_centi,dfd_prior_k2_milli,dfd_k2_milli,
        __atomic_load_n(&dfd_state.calib_samples,__ATOMIC_RELAXED),
        dfd_spf_centi,
        __atomic_load_n(&dfd_state.last_sigma2_milli,__ATOMIC_RELAXED),
        __atomic_load_n(&dfd_state.assist_jumps,__ATOMIC_RELAXED),
        __atomic_load_n(&dfd_state.assist_inflight,__ATOMIC_RELAXED),
        __atomic_load_n(&g_mz_appends,__ATOMIC_RELAXED),
        __atomic_load_n(&g_mz_last_valid_aux,__ATOMIC_RELAXED),
        __atomic_load_n(&g_mz_weighted_fusions,__ATOMIC_RELAXED),
        __atomic_load_n(&g_mz_outliers_rejected,__ATOMIC_RELAXED),
        __atomic_load_n(&g_mz_center_relays,__ATOMIC_RELAXED));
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
    afc_dfd_init(&dfd_state);
    /* Fail-safe optional load of 3D-Tracking backend (RTLD_NOW|RTLD_GLOBAL|RTLD_NODELETE = 0x1102) */
    void *trk_h=dlopen("/system/lib64/libx2d_afc_track.so",0x1102);
    void *sym=dlsym(trk_h?trk_h:(void*)0,"x2d_afc_track_last_move_us");
    if(sym)__atomic_store_n(&fn_track_last_move_us,(uint64_t(*)(void))sym,__ATOMIC_RELEASE);
    void *fsym=dlsym(trk_h?trk_h:(void*)0,"x2d_afc_track_face_active");
    if(fsym)__atomic_store_n(&fn_track_face_active,(int(*)(void))fsym,__ATOMIC_RELEASE);
    void *sasym=dlsym(trk_h?trk_h:(void*)0,"x2d_afc_track_session_active");
    if(sasym)__atomic_store_n(&fn_track_session_active,(int(*)(void))sasym,__ATOMIC_RELEASE);
    void *ssym=dlsym(trk_h?trk_h:(void*)0,"x2d_afc_track_get_sharpness");
    if(ssym)__atomic_store_n(&fn_track_get_sharpness,(int(*)(struct X2dRoiSharpness*))ssym,__ATOMIC_RELEASE);
    void *xysym=dlsym(trk_h?trk_h:(void*)0,"x2d_afc_track_get_xy_state");
    if(xysym)__atomic_store_n(&fn_track_get_xy_state,(int(*)(struct X2dAfXyState*))xysym,__ATOMIC_RELEASE);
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
        /* Rev 27: Export 2-second frame-by-frame blackbox CSV once when AF-C session finishes */
        if(__atomic_load_n(&g_trace_ring.dirty,__ATOMIC_ACQUIRE)&&!track_session_active()){
            uint64_t now_t=now_us();
            uint64_t last_t=__atomic_load_n(&g_trace_ring.last_ts_us,__ATOMIC_ACQUIRE);
            if(last_t!=0ULL&&now_t>=last_t&&(now_t-last_t)>=350000ULL){
                __atomic_store_n(&g_trace_ring.dirty,0u,__ATOMIC_RELEASE);
                dump_trace_csv();
            }
        }
        uint32_t sum=__atomic_load_n(&phase_state.suppressed_low_info,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_deadband,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_static_cdaf,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_contrast_hold,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_cooldown,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.suppressed_pdaf_bias,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_direct_promotions,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_fallback_low_conf,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_fallback_osc,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_scan_cmd_sanitized,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_backtrack_eliminated,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_spike_clamped,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_large_damped,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_oor_fast_jumps,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_inflight_retargets,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_silent_holds,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.contrast_blur_downweighted,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_indep_triggers,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_feedforward_applied,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.z_pursuit_triggers,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.z_lead_applied,__ATOMIC_RELAXED)+
                     __atomic_load_n(&g_af_fps_centi,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_fv_passes,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.pdaf_fv_rejects,__ATOMIC_RELAXED)+
                     __atomic_load_n(&ae_state.boost_frames,__ATOMIC_RELAXED)+
                     __atomic_load_n(&ae_state.clamped_noise_frames,__ATOMIC_RELAXED)+
                     __atomic_load_n(&ae_hook_seen,__ATOMIC_RELAXED)+
                     (uint32_t)__atomic_load_n(&ae_hook_diag,__ATOMIC_RELAXED)+
                     (uint32_t)__atomic_load_n(&ae_state.last_hw_min_agc_idx,__ATOMIC_RELAXED)+
                     __atomic_load_n(&g_pdaf_roi_expanded,__ATOMIC_RELAXED)+
                     __atomic_load_n(&g_bus_roi_overrides,__ATOMIC_RELAXED)+
                     __atomic_load_n(&g_bus_roi_stat_pushes,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.true_z_motion_bypasses,__ATOMIC_RELAXED)+
                     __atomic_load_n(&g_trace_ring.dumps_written,__ATOMIC_RELAXED)+
                     __atomic_load_n(&phase_state.cdaf_range_firewall_blocks,__ATOMIC_RELAXED)+
                     __atomic_load_n(&dfd_state.pairs_total,__ATOMIC_RELAXED)+
                     __atomic_load_n(&dfd_state.calib_samples,__ATOMIC_RELAXED)+
                     __atomic_load_n(&dfd_state.assist_jumps,__ATOMIC_RELAXED)+
                     __atomic_load_n(&dfd_state.assist_inflight,__ATOMIC_RELAXED)+
                     __atomic_load_n(&g_mz_appends,__ATOMIC_RELAXED)+
                     __atomic_load_n(&g_mz_weighted_fusions,__ATOMIC_RELAXED)+
                     __atomic_load_n(&g_mz_center_relays,__ATOMIC_RELAXED);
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
