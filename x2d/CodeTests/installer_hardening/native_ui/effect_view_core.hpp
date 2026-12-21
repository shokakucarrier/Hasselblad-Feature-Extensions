#pragma once
#include <cstdint>
#include "local_heap.hpp"
// Scalar bridge: implementations use an existing Qt runtime. No QML/JS.
namespace x2dui {
enum class Kind {Item,Rectangle,Text,Mouse};
enum class Event {Click,Press,Move,Release,Destroy,Resize,Hidden};
using Handler=void(*)(void*,Event,double);
struct ViewApi {
 void*context;
 void*(*create)(void*,Kind,void*);
 void(*destroy)(void*,void*);
 void(*rect)(void*,void*,double,double,double,double);
 void(*color)(void*,void*,unsigned,bool);
 void(*text)(void*,void*,const char16_t*,double,int);
 void(*visible)(void*,void*,bool);
 void(*enabled)(void*,void*,bool);
 void(*opacity)(void*,void*,double);
 void(*name)(void*,void*,const char*);
 void(*layer)(void*,void*,double,bool);
 bool(*listen)(void*,void*,Event,Handler,void*,void(*)(void*));
};
}
