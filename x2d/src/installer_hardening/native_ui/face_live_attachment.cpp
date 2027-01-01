#include "face_live_attachment.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
namespace x2dui {namespace {
void release_array(const MenuProfile&p,AbiArray&a,size_t size){if(a.owner){auto*r=static_cast<int*>(a.owner);if(__atomic_load_n(r,__ATOMIC_RELAXED)>=0&&__atomic_sub_fetch(r,1,__ATOMIC_ACQ_REL)==0)p.deallocate(a.owner,size,8);}}
bool name_eq(const AbiArray&a,const char16_t*s){size_t n=0;while(s[n])++n;return a.size==std::ptrdiff_t(n)&&a.data&&!std::memcmp(a.data,s,n*2);}
bool is_native(const AbiArray&a){return a.size>=9&&a.data&&!std::memcmp(a.data,u"X2dNative",18);}
bool seen_insert(void**table,size_t mask,void*node){
 size_t slot=size_t((reinterpret_cast<uintptr_t>(node)>>4)*11400714819323198485ULL)&mask;
 for(size_t step=0;step<=mask;++step){
  void*cur=table[slot];
  if(!cur){table[slot]=node;return true;}
  if(cur==node)return false;
  slot=(slot+1)&mask;
 }
 return false;
}
bool number(const StockProfile&s,const MenuProfile&m,void*o,const char*n,double&v){if(!o||!stock_has(s,o,n))return false;auto a=m.property(o,n);bool ok=false;v=m.number(&a,&ok);m.variant_destroy(&a);return ok&&std::isfinite(v);}
}
FaceLiveAttachment::FaceLiveAttachment(ViewApi a,AbiViewProfile*abi,StockProfile s,MenuProfile m,BindingProfile b,SignalProfile g,FaceLiveProfile f,ScreenKeyProfile k,KeyMapProfile map,X2dFaceIo*io,double drag):api_(a),abi_(abi),stock_(s),menu_(m),binding_(b),signals_(g),profile_(f),keys_(k),map_(map),session_(f.factory.modes,{this,apply},io),io_(io),keyLease_(k,g),dragDistance_(drag){if(!std::isfinite(drag)||drag<0||drag>1024){closed_=true;if(io_)x2d_face_io_stop(io_);}}
void FaceLiveAttachment::blocked_died(void*p){static_cast<FaceLiveAttachment*>(p)->blocked_=nullptr;}
void FaceLiveAttachment::block(){if(!indicator_||blocked_==indicator_)return;signal_unwatch(blockedDeath_);blocked_=indicator_;blockedDeath_=signal_watch(signals_,blocked_,blocked_,"destroyed(QObject*)",blocked_died,this,release);}
FaceLiveAttachment::~FaceLiveAttachment(){close();/* owner must drain before destruction; never join GUI thread */}
bool FaceLiveAttachment::named(void*o,const char16_t*s)const{auto a=menu_.name(o);size_t n=0;while(s[n])++n;bool ok=a.size==std::ptrdiff_t(n)&&a.data&&!std::memcmp(a.data,s,n*2);release_array(menu_,a,2);return ok;}
void FaceLiveAttachment::died(void*p){auto*l=static_cast<Life*>(p);if(l->target)*l->target=nullptr;l->owner->lost_=true;}
bool FaceLiveAttachment::apply(void*p,const FaceAction&a){auto*s=static_cast<FaceLiveAttachment*>(p);if(s->resetting_){if(a.kind!=FaceActionKind::FaceTarget||(a.value!=0x40010000&&a.value!=0x40020004))return false;return face_live_apply(s->profile_,s->stock_,nullptr,nullptr,a);}
 if(s->closed_||s->lost_||!s->scene_||!s->indicator_||!s->vm_||stock_get_object(s->stock_,s->indicator_,"viewModel")!=s->vm_||!face_live_route_current(s->stock_,s->menu_,{s->scene_,s->indicator_,s->vm_,s->face_,s->originalPad_,s->overlay_}))return false;
 FaceSnapshot current;FaceModeSnapshot mode;double w=0,h=0;if(!number(s->stock_,s->menu_,s->indicator_,"width",w)||!number(s->stock_,s->menu_,s->indicator_,"height",h)||!face_live_snapshot(s->profile_,s->stock_,s->menu_,s->vm_,w,h,current,mode))return false;
 bool cleanup=a.kind==FaceActionKind::FaceTarget&&(a.value==0x40010000||a.value==0x40020004);bool eye=a.kind==FaceActionKind::FaceTarget&&a.value>=0x40020000&&a.value<=0x40020005;
 if(!cleanup&&((eye&&(!current.eyeMode||!current.selectionActive))||(!eye&&(!current.faceMode||!current.idle))))return false;
 if(a.kind==FaceActionKind::FaceTarget&&!eye&&!cleanup&&(current.paused||current.afRunning))return false;
 return face_live_apply(s->profile_,s->stock_,s->vm_,s->indicator_,a);
}
bool FaceLiveAttachment::observe_fresh(){if(closed_||lost_||!scene_||!indicator_||!vm_||stock_get_object(stock_,indicator_,"viewModel")!=vm_)return false;if(!face_live_route_current(stock_,menu_,{scene_,indicator_,vm_,face_,originalPad_,overlay_})){++routeFailures_;return false;}double w=0,h=0;FaceSnapshot current;FaceModeSnapshot mode;if(!number(stock_,menu_,indicator_,"width",w)||!number(stock_,menu_,indicator_,"height",h)||!face_live_snapshot(profile_,stock_,menu_,vm_,w,h,current,mode))return false;return session_.update(current,mode,now_)&&!closed_&&!lost_;}
bool FaceLiveAttachment::geometry(void*&o,double x,double y,double w,double h){const char*names[]={"x","y","width","height"};double values[]={x,y,w,h};for(unsigned i=0;i<4;i++){if(!o||lost_||closed_||!std::isfinite(values[i])||std::abs(values[i])>65536)return false;if(!stock_set_number(stock_,o,names[i],values[i])||!o||lost_||closed_)return false;}return true;}
bool FaceLiveAttachment::discover(){stage_=1;foundMask_=0;static constexpr unsigned MaxNodes=8192;static constexpr size_t HashSize=16384;void*qnode[MaxNodes];uint8_t qdepth[MaxNodes];void*seen[HashSize]{};unsigned count=1,n=0;qnode[0]=scene_;qdepth[0]=0;void*found[4]{};const char16_t*names[]={u"AfIndicator_root",u"FaceIndicator_root",u"LiveViewTouchpad_root",u"LiveViewOverlay_root"};
 while(count){void*p=qnode[--count];unsigned d=qdepth[count];if(!p||d>64||n==MaxNodes)return false;if(!seen_insert(seen,HashSize-1,p))return false;++n;
  auto nm=menu_.name(p);bool skip=is_native(nm);
  if(!skip){for(unsigned k=0;k<4;k++)if(name_eq(nm,names[k])){if(found[k]){release_array(menu_,nm,2);return false;}found[k]=p;foundMask_|=1u<<k;}}
  release_array(menu_,nm,2);if(skip)continue;
  auto a=menu_.children(p);bool ok=a.size>=0&&a.size<=std::ptrdiff_t(MaxNodes-count)&&(a.data||!a.size);if(ok){auto**v=static_cast<void**>(a.data);for(std::ptrdiff_t i=0;i<a.size;i++){qnode[count]=v[i];qdepth[count]=uint8_t(d+1);++count;}}release_array(menu_,a,8);if(!ok)return false;
 }
 for(void*p:found)if(!p)return true;if(found[0]==blocked_)return true;signal_unwatch(blockedDeath_);blockedDeath_=nullptr;blocked_=nullptr;indicator_=found[0];face_=found[1];originalPad_=found[2];overlay_=found[3];vm_=stock_get_object(stock_,indicator_,"viewModel");return vm_&&attach();}
bool FaceLiveAttachment::attach(){stage_=2;if(!abi_||!keys_.parent_item||!keys_.window||!keys_.active)return false;void*parent=keys_.parent_item(indicator_);void*padParent=keys_.parent_item(originalPad_);if(!parent||!padParent)return false;void**observed[]={&scene_,&indicator_,&vm_,&face_,&originalPad_,&overlay_};for(unsigned i=0;i<6;i++){life_[i]={this,observed[i]};deaths_[i]=signal_watch(signals_,*observed[i],scene_,"destroyed(QObject*)",died,&life_[i],release);if(!deaths_[i])return false;}
 layer_=api_.create(api_.context,Kind::Item,parent);if(!layer_)return false;life_[6]={this,&layer_};deaths_[6]=signal_watch(signals_,layer_,scene_,"destroyed(QObject*)",died,&life_[6],release);if(!deaths_[6])return false;api_.name(api_.context,layer_,"X2dNativeFaceLayer");if(lost_||closed_||!layer_||!stock_set_number(stock_,layer_,"z",50)||lost_||closed_)return false;
 drawing_=FaceDrawPool::create(api_,stock_,{profile_.colorType,abi_->font_size},layer_);if(!drawing_||lost_||closed_)return false;mouse_=api_.create(api_.context,Kind::Mouse,layer_);if(!mouse_)return false;life_[8]={this,&mouse_};deaths_[8]=signal_watch(signals_,mouse_,scene_,"destroyed(QObject*)",died,&life_[8],release);if(!deaths_[8])return false;api_.name(api_.context,mouse_,"X2dNativeFaceDrag");if(lost_||closed_||!mouse_||!stock_set_number(stock_,mouse_,"z",80)||lost_||closed_||!stock_set_bool(stock_,mouse_,"preventStealing",true)||lost_||closed_)return false;
 mouseSignals_[0]=signal_watch_args(signals_,mouse_,scene_,"pressed(QQuickMouseEvent*)",pressed,this,release);mouseSignals_[1]=signal_watch_args(signals_,mouse_,scene_,"positionChanged(QQuickMouseEvent*)",moved,this,release);mouseSignals_[2]=signal_watch_args(signals_,mouse_,scene_,"released(QQuickMouseEvent*)",released,this,release);mouseSignals_[3]=signal_watch_args(signals_,mouse_,scene_,"clicked(QQuickMouseEvent*)",clicked,this,release);mouseSignals_[4]=signal_watch(signals_,mouse_,scene_,"canceled()",canceled,this,release);for(auto*w:mouseSignals_)if(!w)return false;
 pad_=stock_create(stock_,StockKind::Touchpad,originalPad_,padParent);if(!pad_)return false;life_[7]={this,&pad_};deaths_[7]=signal_watch(signals_,pad_,scene_,"destroyed(QObject*)",died,&life_[7],release);if(!deaths_[7])return false;api_.name(api_.context,pad_,"X2dNativeFaceEVFTouchpad");if(lost_||closed_||!pad_||!stock_set_number(stock_,pad_,"z",100)||lost_||closed_)return false;padSignal_=signal_watch_args(signals_,pad_,scene_,"posUpdated(bool,QPointF)",pad_move,this,release);if(!padSignal_)return false;
 receiver_=ScreenKeyReceiver::create(keys_,signals_,layer_,physical,this);return receiver_&&refresh();}
bool FaceLiveAttachment::leases(bool enable){if(!enable){bool ok=afVisible_.close();ok=afEnabled_.close()&&ok;ok=faceVisible_.close()&&ok;ok=faceSelect_.close()&&ok;ok=padEnabled_.close()&&ok;ok=vmPressed_.close()&&ok;leased_=false;subjAfHidden_=false;return ok;}
 if(!leased_){if(!afVisible_.acquire(stock_,binding_,signals_,indicator_,u"showAfIndicator")||!afEnabled_.acquire(stock_,binding_,signals_,indicator_,u"enabled")||!faceVisible_.acquire(stock_,binding_,signals_,face_,u"visible")||!faceSelect_.acquire(stock_,binding_,signals_,face_,u"selectionModeActive")||!padEnabled_.acquire(stock_,binding_,signals_,originalPad_,u"enabled"))return false;leased_=true;subjAfHidden_=false;}return true;}
void FaceLiveAttachment::poll_subjects(){
 if(subjMask_==0u||session_.point().snapshot().faceMode){
  std::memset(&subjBoxes_,0,sizeof(subjBoxes_));
  subjLastRx_=0;subjReqPending_=false;
  return;
 }
 if(!subjBoxIo_)subjBoxIo_=x2d_face_io_create();
 if(!subjBoxIo_)return;
 X2dFaceReply rep{};
 for(unsigned n=0;n<4&&x2d_face_io_poll(subjBoxIo_,&rep);++n){
  subjReqPending_=false;
  if(rep.status==200&&rep.endpoint==X2D_FACE_SUBJECT_BOXES&&rep.length==sizeof(X2dSubjectBoxesMsg)){
   X2dSubjectBoxesMsg tmp{};
   std::memcpy(&tmp,rep.body,sizeof(tmp));
   if(tmp.magic==X2D_SUBJ_BOXES_MAGIC&&tmp.version==X2D_SUBJ_BOXES_VER&&tmp.count<=X2D_SUBJ_MAX_BOXES){
    subjBoxes_=tmp;
    subjLastRx_=now_;
   }
  }
 }
 if(subjLastRx_&&now_>subjLastRx_&&now_-subjLastRx_>700){
  std::memset(&subjBoxes_,0,sizeof(subjBoxes_));
 }
 if(!subjReqPending_&&now_>=subjPollNext_&&now_<=UINT64_MAX-500){
  X2dFaceRequest q{++subjReqId_,now_+500,X2D_FACE_SUBJECT_BOXES};
  if(x2d_face_io_submit(subjBoxIo_,&q)){subjReqPending_=true;subjPollNext_=now_+50;}
 }
 if(subjCmdIo_){X2dPixelIoReply cr{};for(unsigned n=0;n<4&&x2d_pixel_io_poll(subjCmdIo_,&cr);++n){}}
}
void FaceLiveAttachment::send_subject_cmd(uint32_t cmd,uint32_t trackId){
 if(closed_)return;
 if(!subjCmdIo_)subjCmdIo_=x2d_pixel_io_create();
 if(!subjCmdIo_||now_>UINT64_MAX-2000)return;
 X2dPixelIoRequest q{};
 q.id=++subjCmdSeq_;q.endpoint=X2D_SUBJECT_CMD;q.write=1;q.deadline_ms=now_+2000;
 int n=std::snprintf(q.body,sizeof(q.body),"X2DSUBC1 %u %u %u\n",unsigned(q.id),unsigned(cmd),unsigned(trackId));
 if(n>0&&size_t(n)<sizeof(q.body)){q.length=size_t(n);x2d_pixel_io_submit(subjCmdIo_,&q);}
}
bool FaceLiveAttachment::subject_overlay_visible(const FaceSnapshot&s)const{
 if(subjMask_==0u||!s.present||!s.canShowAF||s.paused||s.faceMode)return false;
 return subjBoxes_.magic==X2D_SUBJ_BOXES_MAGIC&&!subjBoxes_.face_yielding&&subjBoxes_.count>0&&subjBoxes_.count<=X2D_SUBJ_MAX_BOXES;
}
uint32_t FaceLiveAttachment::subject_hit_at(const FaceSnapshot&s,double x,double y)const{
 if(!subject_overlay_visible(s)||s.width<=0||s.height<=0)return 0u;
 double nx=x/s.width*10000.0,ny=y/s.height*10000.0;
 uint32_t best=0u;double bestDist=1e18;
 for(uint32_t i=0;i<subjBoxes_.count;i++){
  const auto&b=subjBoxes_.boxes[i];
  double padX=std::max(180.0,(b.x2-b.x1)*0.12),padY=std::max(180.0,(b.y2-b.y1)*0.12);
  if(nx>=b.x1-padX&&nx<=b.x2+padX&&ny>=b.y1-padY&&ny<=b.y2+padY){
   double dx=nx-0.5*(b.x1+b.x2),dy=ny-0.5*(b.y1+b.y2),d=dx*dx+dy*dy;
   if(d<bestDist){bestDist=d;best=b.track_id;}
  }
 }
 return best;
}
uint32_t FaceLiveAttachment::subject_primary_id()const{
 for(uint32_t i=0;i<subjBoxes_.count&&i<X2D_SUBJ_MAX_BOXES;i++)if(subjBoxes_.boxes[i].is_primary)return subjBoxes_.boxes[i].track_id;
 return subjBoxes_.count>0?subjBoxes_.boxes[0].track_id:0u;
}
bool FaceLiveAttachment::refresh(){stage_=3;if(lost_||!indicator_||!vm_||!layer_||!drawing_||!pad_||stock_get_object(stock_,indicator_,"viewModel")!=vm_)return false;double w=0,h=0;if(!number(stock_,menu_,indicator_,"width",w)||!number(stock_,menu_,indicator_,"height",h))return false;FaceSnapshot snapshot;FaceModeSnapshot mode;stage_=4;if(!face_live_snapshot(profile_,stock_,menu_,vm_,w,h,snapshot,mode,&snapshotStage_))return false;stage_=5;if(!session_.update(snapshot,mode,now_)||lost_||closed_)return false;session_.tick(now_);if(lost_||closed_)return false;poll_subjects();const bool subjVis=subject_overlay_visible(snapshot);const bool subjLocked=subjVis&&subjBoxes_.locked_id!=0u;auto&point=session_.point();if(!geometry(layer_,0,0,w,h)||!geometry(mouse_,0,0,w,h))return false;bool canDrag=point.can_drag();if(!canDrag&&pressed_){pressed_=false;session_.dragging(false);}api_.enabled(api_.context,mouse_,canDrag);if(lost_||closed_)return false;
 if(snapshot.faceMode){
  if(!leases(true))return false;
  double mf=0,canBack=0,canFd=0;if(!number(stock_,menu_,keys_.parent_item(indicator_),"showMfAssist",mf)||!number(stock_,menu_,vm_,"canMoveFocusPointBackScreen",canBack)||!number(stock_,menu_,vm_,"canMoveFocusPointBackScreenFd",canFd))return false;
  const bool hideAfBox=point.selector_only()||point.state().personLocked||(snapshot.count>0&&(snapshot.afRunning||snapshot.inSession))||(subjVis&&(subjLocked||snapshot.afRunning||snapshot.inSession));
  if(!afVisible_.number(snapshot.canShowAF&&!mf&&!hideAfBox)||!afEnabled_.number(canBack||canFd)||!faceVisible_.number(0)||!faceSelect_.number(0)||!padEnabled_.number(snapshot.screenEVF&&(snapshot.zoomed||snapshot.evfMove)&&!point.owns_evf_touchpad())){if(++leaseFailures_>=10)block();return false;}
 }else{
  if(leased_&&!leases(false))return false;
  const bool wantHideAf=subjVis&&(subjLocked||snapshot.afRunning||snapshot.inSession);
  if(wantHideAf){
   if(!afVisible_.alive()&&!afVisible_.acquire(stock_,binding_,signals_,indicator_,u"showAfIndicator"))return false;
   if(!afVisible_.number(0)){if(++leaseFailures_>=10)block();return false;}
   subjAfHidden_=true;
  }else if(subjAfHidden_){
   afVisible_.close();subjAfHidden_=false;
  }
 }
 stage_=6;bool own=point.owns_evf_touchpad();api_.visible(api_.context,pad_,own);if(lost_||closed_||!pad_)return false;api_.enabled(api_.context,pad_,own&&snapshot.idle);if(lost_||closed_||!pad_)return false;double ph=0,pw=0,hdmi=0,position=0,sensitivity=0;if(!number(stock_,menu_,keys_.parent_item(originalPad_),"width",pw)||!number(stock_,menu_,keys_.parent_item(originalPad_),"height",ph)||!number(stock_,menu_,vm_,"screenHDMI",hdmi)||!number(stock_,menu_,vm_,"touchpadPosition",position)||!number(stock_,menu_,vm_,"touchpadSensitivity",sensitivity))return false;if(!geometry(pad_,0,0,pw,ph))return false;if(!stock_set_bool(stock_,pad_,"screenHDMI",hdmi)||lost_||closed_||!pad_||!stock_set_number(stock_,pad_,"touchpadPosition",position)||lost_||closed_||!pad_||!stock_set_number(stock_,pad_,"sensitivityMode",sensitivity)||lost_||closed_||!pad_||!stock_set_bool(stock_,pad_,"allowClick",false)||lost_||closed_||!pad_||!stock_set_bool(stock_,pad_,"allowDrag",own&&snapshot.idle)||lost_||closed_||!pad_)return false;
 if(own){if(!vmPressed_.alive()&&!vmPressed_.acquire(stock_,binding_,signals_,vm_,u"touchpadPressed"))return false;double tp=0;if(!number(stock_,menu_,pad_,"touchpadPressed",tp)||!vmPressed_.number(tp!=0)){if(++leaseFailures_>=10)block();return false;}}else if(!vmPressed_.close())return false;
 stage_=7;if(!face_frame(session_.point(),session_.main_eye(),session_.fallback_eye(),frame_)||!subject_overlay_append(snapshot,subjBoxes_,subjMask_,frame_)||!drawing_->update(frame_))return false;auto*window=keys_.window(scene_);auto*focus=window?keys_.active(window):nullptr;bool liveFocus=false;for(unsigned i=0;focus&&i<64;i++,focus=keys_.parent_item(focus))if(focus==overlay_){liveFocus=true;break;}bool ready=liveFocus?keyLease_.attach(overlay_,layer_):keyLease_.close();if(ready){stage_=8;leaseFailures_=0;}return ready;}
bool FaceLiveAttachment::mouse_point(void**args,double&x,double&y){if(!args||!args[1]||!abi_||!abi_->mouse_event)return false;void*event=*static_cast<void**>(args[1]);if(!event)return false;void*ax[]={&x};void*ay[]={&y};abi_->mouse_event(event,1,0,ax);abi_->mouse_event(event,1,1,ay);return std::isfinite(x)&&std::isfinite(y)&&std::abs(x)<=65536&&std::abs(y)<=65536;}
void FaceLiveAttachment::input(int kind,double x,double y){
 if(closed_||running_||lost_)return;
 if(kind==3)return; /* clicked is handled on release; skip redundant scene walk */
 running_=true;
 if(!observe_fresh()||!session_.point().can_drag()){
  if(kind==2&&pressed_){pressed_=false;session_.dragging(false);}
  running_=false;if(deferred_)shutdown();return;
 }
 if(kind==0){pressed_=true;moved_=false;pressX_=x;pressY_=y;session_.dragging(true);if(!session_.point().state().personLocked)session_.move(x,y,false);}
 else if(kind==1&&pressed_){if(!moved_&&std::abs(x-pressX_)+std::abs(y-pressY_)>dragDistance_){moved_=true;if(session_.point().state().personLocked)session_.unlock();if(subjBoxes_.locked_id!=0u)send_subject_cmd(X2D_SUBJ_CMD_UNLOCK,0u);}if(moved_||!session_.point().state().personLocked)session_.move(x,y,false);}
 else if(kind==2&&pressed_){pressed_=false;if(moved_){session_.move(x,y,true);session_.dragging(false);}else{if(!session_.lock_at(x,y)){uint32_t hit=subject_hit_at(session_.point().snapshot(),x,y);if(hit!=0u){if(session_.point().state().personLocked)session_.unlock();send_subject_cmd(X2D_SUBJ_CMD_LOCK,hit);}else{if(session_.point().state().personLocked)session_.unlock();if(subjBoxes_.locked_id!=0u)send_subject_cmd(X2D_SUBJ_CMD_UNLOCK,0u);session_.move(x,y,true);}}else if(subjBoxes_.locked_id!=0u){send_subject_cmd(X2D_SUBJ_CMD_UNLOCK,0u);}session_.dragging(false);}}
 running_=false;if(deferred_)shutdown();
}
void FaceLiveAttachment::pressed(void*p,void**a){auto*s=static_cast<FaceLiveAttachment*>(p);double x=0,y=0;if(s->mouse_point(a,x,y))s->input(0,x,y);}
void FaceLiveAttachment::moved(void*p,void**a){auto*s=static_cast<FaceLiveAttachment*>(p);double x=0,y=0;if(s->mouse_point(a,x,y))s->input(1,x,y);}
void FaceLiveAttachment::released(void*p,void**a){auto*s=static_cast<FaceLiveAttachment*>(p);double x=0,y=0;if(s->mouse_point(a,x,y))s->input(2,x,y);}
void FaceLiveAttachment::clicked(void*p,void**a){auto*s=static_cast<FaceLiveAttachment*>(p);double x=0,y=0;if(s->mouse_point(a,x,y))s->input(3,x,y);}
void FaceLiveAttachment::canceled(void*p){auto*s=static_cast<FaceLiveAttachment*>(p);if(s->closed_||s->running_||s->lost_)return;s->running_=true;bool fresh=s->observe_fresh();s->pressed_=false;s->session_.dragging(false);if(fresh)apply(s,{FaceActionKind::UpdateAfPos});s->running_=false;if(s->deferred_)s->shutdown();}
void FaceLiveAttachment::pad_move(void*p,void**a){auto*s=static_cast<FaceLiveAttachment*>(p);if(s->closed_||s->running_||s->lost_||!a||!a[1]||!a[2]||!s->session_.point().owns_evf_touchpad())return;bool active=*static_cast<bool*>(a[1]);auto d=*static_cast<AbiPoint*>(a[2]);if(!std::isfinite(d.x)||!std::isfinite(d.y)||std::abs(d.x)>65536||std::abs(d.y)>65536)return;s->running_=true;if(!s->observe_fresh()||!s->session_.point().owns_evf_touchpad()||!s->session_.point().snapshot().idle){s->running_=false;if(s->deferred_)s->shutdown();return;}if(active&&(std::abs(d.x)+std::abs(d.y)>0.5)&&s->session_.point().state().personLocked)s->session_.unlock();auto&pt=s->session_.point().state();auto&sn=s->session_.point().snapshot();s->session_.move(pt.pointX*sn.width+(active?d.x:0),pt.pointY*sn.height+(active?d.y:0),!active);s->running_=false;if(s->deferred_)s->shutdown();}
bool FaceLiveAttachment::physical(void*p,const KeyInput&k,bool up){auto*s=static_cast<FaceLiveAttachment*>(p);if(up||s->closed_||s->running_||s->lost_||(s->map_.unblockable&&key_unblockable(s->map_,k)))return false;auto&sn=s->session_.point().snapshot();const bool subjVis=s->subject_overlay_visible(sn);if((!sn.faceMode&&!subjVis)||!sn.idle)return false;auto*o=key_instance(s->map_);if(!o)return false;bool lock=s->map_.is_fn(o,k.key,unsigned(k.modifiers),3)||s->map_.is_fn(o,k.key,unsigned(k.modifiers),74),unlock=s->map_.is_fn(o,k.key,unsigned(k.modifiers),2);if(!lock&&!unlock)return false;if(k.repeat)return true;s->running_=true;bool fresh=s->observe_fresh()&&s->session_.point().snapshot().idle;bool handled=false;if(fresh){auto&fsn=s->session_.point().snapshot();const bool fSubjVis=s->subject_overlay_visible(fsn);if(fsn.faceMode&&!fSubjVis){if(lock){s->session_.lock_nearest();handled=true;}else if(s->session_.point().state().personLocked){s->session_.unlock();handled=true;}else if(fsn.canShowAF){handled=s->session_.reset_focus_point();}}else if(fSubjVis){if(lock){uint32_t pid=s->subject_primary_id();if(pid!=0u){s->send_subject_cmd(X2D_SUBJ_CMD_LOCK,pid);handled=true;}}else if(s->subjBoxes_.locked_id!=0u){s->send_subject_cmd(X2D_SUBJ_CMD_UNLOCK,0u);handled=true;}else if(fsn.faceMode&&fsn.canShowAF){handled=s->session_.reset_focus_point();}}}s->running_=false;if(s->deferred_)s->shutdown();return handled;}
void FaceLiveAttachment::detach(){resetting_=true;session_.detach();resetting_=false;keyLease_.close();if(receiver_){receiver_->close();receiver_=nullptr;}for(auto*&w:mouseSignals_){signal_unwatch(w);w=nullptr;}signal_unwatch(padSignal_);padSignal_=nullptr;leases(false);for(auto*&w:deaths_){signal_unwatch(w);w=nullptr;}if(drawing_){drawing_->close();drawing_=nullptr;}if(pad_)api_.destroy(api_.context,pad_);if(layer_)api_.destroy(api_.context,layer_);layer_=mouse_=pad_=nullptr;indicator_=vm_=face_=originalPad_=overlay_=nullptr;leased_=pressed_=false;}
int FaceLiveAttachment::tick(void*scene,uint64_t now){if(closed_||running_)return 1;if(!scene||now<now_)return 2;running_=true;now_=now;int rc=0;if(scene_!=scene||lost_){detach();scene_=scene;lost_=false;attempts_=0;nextSearch_=0;}if(!indicator_&&now>=nextSearch_){if(attempts_<80)++attempts_;const uint64_t delay=attempts_<80?250:1000;nextSearch_=now>UINT64_MAX-delay?UINT64_MAX:now+delay;if(!discover())rc=3;}if(!rc&&indicator_&&!refresh())rc=4;if(rc){++failures_;detach();}lastRc_=rc;running_=false;if(deferred_)shutdown();return rc;}
void FaceLiveAttachment::shutdown(){deferred_=false;detach();signal_unwatch(blockedDeath_);blockedDeath_=nullptr;blocked_=nullptr;scene_=nullptr;if(io_)x2d_face_io_stop(io_);if(subjBoxIo_)x2d_face_io_stop(subjBoxIo_);if(subjCmdIo_)x2d_pixel_io_stop(subjCmdIo_);}
void FaceLiveAttachment::close(){if(closed_)return;closed_=true;deferred_=true;if(!dispatching())shutdown();}
bool FaceLiveAttachment::drain(){if(!closed_||dispatching())return false;if(deferred_)shutdown();bool ok=true;if(io_){if(!x2d_face_io_release(io_))ok=false;else io_=nullptr;}if(subjBoxIo_){if(!x2d_face_io_release(subjBoxIo_))ok=false;else subjBoxIo_=nullptr;}if(subjCmdIo_){if(!x2d_pixel_io_release(subjCmdIo_))ok=false;else subjCmdIo_=nullptr;}return ok;}
}
