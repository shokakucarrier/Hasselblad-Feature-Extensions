#pragma once
#include "pixel_file_io.h"
#include <cstring>
#include <cstdio>
namespace x2dui {
// GUI侧异步读写开关文件（/blackbox/x2d-pet-detect.txt 或 /blackbox/x2d-vehicle-detect.txt）；保存后读回确认。
class SubjectTogglePreferences {
 X2dPixelIo* io_=nullptr;uint64_t sequence_=0,pending_=0,deadline_=0;
 int endpoint_=X2D_PET_DETECT;const char* prefix_="X2DPET1 ";
 int phase_=0,enabled_=0,wanted_=0;bool started_=false,ready_=false,error_=false,stopping_=false;
 bool submit(bool write,uint64_t now){
  if(!io_||now>UINT64_MAX-3000||sequence_==UINT64_MAX)return false;
  X2dPixelIoRequest q{};q.id=++sequence_;q.endpoint=endpoint_;q.write=write;q.deadline_ms=now+3000;
  if(write){int n=std::snprintf(q.body,sizeof q.body,"%s%d\n",prefix_,wanted_);if(n<=0||size_t(n)>=sizeof q.body)return false;q.length=size_t(n);}
  if(!x2d_pixel_io_submit(io_,&q))return false;pending_=q.id;deadline_=q.deadline_ms;return true;
 }
 void fail(){if(io_&&pending_)x2d_pixel_io_cancel(io_,pending_);pending_=0;phase_=0;ready_=false;error_=true;}
public:
 SubjectTogglePreferences(int endpoint,const char* prefix):endpoint_(endpoint),prefix_(prefix){}
 static bool valid_value(int v){return v==0||v==1;}
 bool parse(const char*data,size_t length,int&v)const{
  for(int n=0;n<=1;++n){char text[32];int size=std::snprintf(text,sizeof text,"%s%d\n",prefix_,n);if(size>0&&length==size_t(size)&&!std::memcmp(data,text,length)){v=n;return true;}}
  return false;
 }
 void tick(uint64_t now){
  if(stopping_)return;
  if(!started_){started_=true;io_=x2d_pixel_io_create();phase_=1;if(!submit(false,now)){fail();return;}}
  X2dPixelIoReply r{};
  for(unsigned n=0;io_&&n<8&&x2d_pixel_io_poll(io_,&r);++n){
   if(!pending_||r.id!=pending_)continue;
   if(now>=deadline_){fail();continue;}
   pending_=0;
   if(phase_==2){if(r.status!=200){fail();continue;}phase_=3;if(!submit(false,now))fail();continue;}
   int value=0;bool valid=r.status==200&&parse(r.body,r.length,value);
   if(phase_==1&&r.status==404){value=0;valid=true;}
   if(!valid||(phase_==3&&value!=wanted_)){fail();continue;}
   enabled_=value;ready_=true;error_=false;phase_=0;
  }
  if(pending_&&now>=deadline_)fail();
 }
 bool save(int v,uint64_t now){if(stopping_||phase_||!io_||!valid_value(v))return false;wanted_=v;phase_=2;ready_=false;error_=false;if(!submit(true,now)){fail();return false;}return true;}
 bool ready()const{return ready_;}bool saving()const{return phase_==2||phase_==3;}bool error()const{return error_;}
 int enabled()const{return ready_?enabled_:0;}
 void stop(){stopping_=true;ready_=false;if(io_)x2d_pixel_io_stop(io_);}
 bool drain(){if(!stopping_)return false;if(io_&&!x2d_pixel_io_release(io_))return false;io_=nullptr;return true;}
};
}
