#include "factory_translation.hpp"
namespace x2dui {
UiText factory_liveview_title(unsigned language){
 // HblmTypes::E_Language，第一代官方4.2.0元对象核对。
 static const char16_t*titles[]={u"Live view timeout",u"Tiempo de vista en vivo",u"Délai de visée",u"Live-View-Zeitlimit",u"Tempo Live View",u"Tidsgräns för direktvisning",u"Время визирования",u"ライブビュー時間",u"取景超时",u"取景逾時",u"라이브 뷰 시간 제한"};
 return UiText(titles[language<11?language:0]);
}
UiText factory_liveview_choice(const TranslationProfile&p,unsigned index){
 static const char*values[]={"Never","10 s","20 s","30 s","1 m","2 m","5 m"};UiText result;
 if(index>=7||!p.translate||!p.deallocate){result.invalidate();return result;}
 auto a=p.translate("IdleTimeout",values[index],nullptr,-1);
 if(a.size<=0||a.size>127||!a.data)result.invalidate();else{auto*t=static_cast<const char16_t*>(a.data);bool valid=true;for(std::ptrdiff_t i=0;i<a.size;i++)if(!t[i])valid=false;if(valid)result=UiText(t,size_t(a.size));else result.invalidate();}
 if(a.owner){auto*r=static_cast<int*>(a.owner);if(__atomic_load_n(r,__ATOMIC_RELAXED)>=0&&__atomic_sub_fetch(r,1,__ATOMIC_ACQ_REL)==0)p.deallocate(a.owner,2,8);}return result;
}
UiText factory_screen_notice(const TranslationProfile&p){
 UiText result;
 if(!p.translate||!p.deallocate){result.invalidate();return result;}
 auto a=p.translate("TimeoutText","Live View in EVF Only",nullptr,-1);
 if(a.size<=0||a.size>511||!a.data)result.invalidate();
 else {auto*t=static_cast<const char16_t*>(a.data);bool valid=true;for(std::ptrdiff_t i=0;i<a.size;i++)if(!t[i])valid=false;if(valid)result=UiText(t,size_t(a.size));else result.invalidate();}
 if(a.owner){auto*r=static_cast<int*>(a.owner);if(__atomic_load_n(r,__ATOMIC_RELAXED)>=0&&__atomic_sub_fetch(r,1,__ATOMIC_ACQ_REL)==0)p.deallocate(a.owner,2,8);}
 return result;
}
UiText factory_afc_title(unsigned language){
 // HblmTypes::E_Language，与 factory_liveview_title 一致。
 static const char16_t*titles[]={u"AF-C Response",u"Respuesta AF-C",u"Réponse AF-C",u"AF-C-Reaktion",u"Risposta AF-C",u"AF-C-respons",u"Отклик AF-C",u"AF-C応答",u"连续对焦响应",u"連續對焦響應",u"연속 AF 반응"};
 return UiText(titles[language<11?language:0]);
}
UiText factory_afc_choice(unsigned language,unsigned index){
 static const char16_t*choices[11][3]={
  {u"Fast",u"Medium",u"Steady"},
  {u"Rápida",u"Media",u"Estable"},
  {u"Rapide",u"Moyenne",u"Stable"},
  {u"Schnell",u"Mittel",u"Stabil"},
  {u"Rapida",u"Media",u"Stabile"},
  {u"Snabb",u"Medel",u"Stabil"},
  {u"Быстрый",u"Средний",u"Стабильный"},
  {u"高速",u"標準",u"安定"},
  {u"快速",u"中等",u"稳健"},
  {u"快速",u"中等",u"穩健"},
  {u"빠르게",u"보통",u"안정적"}
 };
 if(index>=3){UiText r;r.invalidate();return r;}
 return UiText(choices[language<11?language:0][index]);
}
UiText factory_afc_tracking_title(unsigned language){
 static const char16_t*titles[]={u"3D Tracking AF",u"Seguimiento 3D",u"Suivi 3D AF",u"3D-Tracking-AF",u"Tracking 3D AF",u"3D-spårning AF",u"3D-слежение AF",u"3DトラッキングAF",u"3D 追踪对焦",u"3D 追蹤對焦",u"3D 트래킹 AF"};
 return UiText(titles[language<11?language:0]);
}
UiText factory_afc_tracking_choice(unsigned language,unsigned index){
 static const char16_t*choices[11][2]={
  {u"Off",u"On"},
  {u"Desact.",u"Activ."},
  {u"Non",u"Oui"},
  {u"Aus",u"Ein"},
  {u"Off",u"On"},
  {u"Av",u"På"},
  {u"Выкл.",u"Вкл."},
  {u"オフ",u"オン"},
  {u"关闭",u"开启"},
  {u"關閉",u"開啟"},
  {u"끄기",u"켜기"}
 };
 if(index>=2){UiText r;r.invalidate();return r;}
 return UiText(choices[language<11?language:0][index]);
}
UiText factory_pet_detect_title(unsigned language){
 static const char16_t*titles[]={u"Pet Detection",u"Detección de mascotas",u"Détection d'animaux",u"Tiererkennung",u"Rilevamento animali",u"Djurigenkänning",u"Распозн. животных",u"動物検出",u"宠物识别",u"寵物識別",u"반려동물 인식"};
 return UiText(titles[language<11?language:0]);
}
UiText factory_vehicle_detect_title(unsigned language){
 static const char16_t*titles[]={u"Vehicle Detection",u"Detección de vehículos",u"Détection de véhicules",u"Fahrzeugerkennung",u"Rilevamento veicoli",u"Fordonsigenkänning",u"Распозн. транспорта",u"乗り物検出",u"交通工具识别",u"交通工具識別",u"탈것 인식"};
 return UiText(titles[language<11?language:0]);
}
}
