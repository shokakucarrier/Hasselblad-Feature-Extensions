#include "face_live_route.hpp"
#include <cstdint>
#include <cstring>
namespace x2dui {namespace {
void release(const MenuProfile&m,AbiArray&a,unsigned size){if(a.owner){auto*r=static_cast<int*>(a.owner);if(__atomic_load_n(r,__ATOMIC_RELAXED)>=0&&__atomic_sub_fetch(r,1,__ATOMIC_ACQ_REL)==0)m.deallocate(a.owner,size,8);}}
bool name_eq(const AbiArray&a,const char16_t*n){size_t len=0;while(n[len])++len;return a.size==std::ptrdiff_t(len)&&a.data&&!std::memcmp(a.data,n,len*2);}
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
}
bool face_live_route_current(const StockProfile&s,const MenuProfile&m,const FaceLiveRoute&r){
 if(!r.scene||!r.indicator||!r.viewModel||!r.face||!r.touchpad||!r.overlay||!m.name||!m.children||!m.deallocate)return false;
 static constexpr unsigned MaxNodes=8192;
 static constexpr size_t HashSize=16384;
 const char16_t*names[]={u"AfIndicator_root",u"FaceIndicator_root",u"LiveViewTouchpad_root",u"LiveViewOverlay_root"};
 void*expected[]={r.indicator,r.face,r.touchpad,r.overlay};bool found[4]{};
 void*qnode[MaxNodes];uint8_t qdepth[MaxNodes];void*seen[HashSize]{};
 unsigned count=1,visited=0;qnode[0]=r.scene;qdepth[0]=0;
 while(count){
  void*node=qnode[--count];unsigned depth=qdepth[count];
  if(!node||depth>64||visited==MaxNodes)return false;
  if(!seen_insert(seen,HashSize-1,node))return false;
  ++visited;
  auto nm=m.name(node);
  bool skip=is_native(nm);
  if(!skip){
   for(unsigned i=0;i<4;i++)if(name_eq(nm,names[i])){if(found[i]||node!=expected[i]){release(m,nm,2);return false;}found[i]=true;}
  }
  release(m,nm,2);
  if(skip)continue;
  auto a=m.children(node);bool ok=a.size>=0&&a.size<=std::ptrdiff_t(MaxNodes-count)&&(a.data||!a.size);
  if(ok)for(std::ptrdiff_t i=0;i<a.size;i++){qnode[count]=static_cast<void**>(a.data)[i];qdepth[count]=uint8_t(depth+1);++count;}
  release(m,a,sizeof(void*));if(!ok)return false;
 }
 for(bool exists:found)if(!exists)return false;
 return stock_get_object(s,r.indicator,"viewModel")==r.viewModel;
}
}
