#pragma once
#include "abi_view_api.hpp"
#include "factory_proxy.hpp"
#include "key_mapping.hpp"
#include "menu_discovery.hpp"
#include "mta_share_client.h"
#include "processing_host.hpp"
#include "signal_bridge.hpp"
#include "stock_factory.hpp"
#include "stock_metrics.hpp"
#include <cstdint>

namespace x2dui {

class ShareAttachment {
 static constexpr unsigned kMaxTiles = X2D_MTA_IPC_MAX_PEERS;
 static constexpr unsigned kVisibleTiles = 4;
 struct Binding : LocalHeap {
  ShareAttachment* self;
  int id;
  Binding(ShareAttachment* s, int i) : self(s), id(i) {}
 };

 ViewApi api_;
 AbiViewProfile* abi_ = nullptr;
 StockProfile stock_;
 MenuProfile menu_;
 SignalProfile signals_;
 FactoryProxyProfile factory_;
 KeyProfile keyProfile_{};
 KeyMapProfile keyMap_{};
 FocusProfile focus_{};
 bool keysConfigured_ = false;
 NativeKeyFilter* keyFilter_ = nullptr;
 void* returnFocus_ = nullptr;
 SignalWatch* returnWatch_ = nullptr;

 void* scene_ = nullptr;
 void* browseList_ = nullptr;

 // Top-bar Share icon button (attached inside BrowseListView_root above FlickablePreview)
 void* btnHost_ = nullptr;
 void* btnIcon_ = nullptr;
 void* btnMouse_ = nullptr;

 // Full-screen "分享" page (attached to scene root at z=1600)
 void* pageRoot_ = nullptr;
 void* pageEatMouse_ = nullptr;
 void* pageHeader_ = nullptr;
 void* pageTitle_ = nullptr;
 SignalWatch* backWatch_ = nullptr;

 // Protocol rows (stock StockKind::TextValueRow) & stock-style right-extending dividers
 void* rowMta_ = nullptr;
 void* rowMtaMouse_ = nullptr;

 // Expanded device shelf (shared by 互传联盟 & AirDrop, supports horizontal scroll)
 void* shelfRoot_ = nullptr;
 void* shelfEmptyText_ = nullptr;
 void* shelfMouse_ = nullptr;
 void* shelfScrollTrack_ = nullptr;
 void* shelfScrollThumb_ = nullptr;
 struct TileUi {
  void* root = nullptr;
  void* progTrack = nullptr;
  void* progFill = nullptr;
  void* icon = nullptr;
  void* label = nullptr;
  uint8_t bda[6]{};
  uint8_t kind = 255;
  bool valid = false;
 } tiles_[kMaxTiles];
 double shelfScrollX_ = 0.0;
 double shelfMaxScroll_ = 0.0;
 double shelfPressX_ = 0.0;
 double shelfPressScrollX_ = 0.0;
 double shelfTileW_ = 0.0;
 double shelfRowW_ = 0.0;
 double shelfH_ = 0.0;
 double shelfSx_ = 1.0;
 double shelfSy_ = 1.0;
 unsigned shelfPeerCount_ = 0;
 bool shelfPressed_ = false;
 bool shelfDragging_ = false;

 void* div1_ = nullptr;
 void* rowAirDrop_ = nullptr;
 void* rowAirDropMouse_ = nullptr;
 void* div2_ = nullptr;
 void* rowQuickShare_ = nullptr;
 void* div3_ = nullptr;
 void* rowRaw_ = nullptr;
 void* rowRawMouse_ = nullptr;
 void* rawNoteText_ = nullptr;
 void* rawNoteText2_ = nullptr;

 // State (strictly mutually exclusive accordion: at most one protocol expanded)
 enum class ExpandedProto : uint8_t {
  None    = X2D_SHARE_PROTO_NONE,
  Mta     = X2D_SHARE_PROTO_MTA,
  AirDrop = X2D_SHARE_PROTO_AIRDROP,
 };
 bool pageOpen_ = false;
 ExpandedProto expanded_ = ExpandedProto::None;
 bool sendRaw_ = false;
 bool wifiWasOn_ = false;
 bool wifiTurnedOnByUs_ = false;
 bool wifiPendingOff_ = false;
 uint64_t wifiOffDueMs_ = 0;
 uint64_t nowMs_ = 0;
 char currentPhotoRef_[256]{};

 // Track devices completed in this Share page session per protocol so their progress bar stays green
 struct DoneRecord {
  uint8_t proto;
  uint8_t bda[6];
 };
 DoneRecord doneList_[12]{};
 unsigned doneCount_ = 0;

 X2dMtaClient client_{};

 bool bind(void* obj, Event ev, int id);
 static void onEvent(void* p, Event ev, double y);
 static void onReleased(void* p);
 static void onBack(void* p);
 static void onBackReleased(void*) {}
 static void onFocusDestroyed(void* p);
 static bool onKey(void* p, const KeyInput& k);

 void destroyButton();
 void destroyPage();
 void ensureButton(void* browseList, void* root);
 bool ensurePage(void* root);
 void openPage(void* root);
 void closePage();
 void toggleProtoExpand(ExpandedProto proto);
 void toggleSendRaw();
 void clickDeviceTile(unsigned idx);
 void applyShelfScroll();
 void resetShelfScroll();
 void markPeerDone(uint8_t proto, const uint8_t bda[6]);
 bool isPeerDone(uint8_t proto, const uint8_t bda[6]) const;
 void formatProtoStatus(ExpandedProto proto, char16_t out[48], unsigned& colorOut) const;
 void layoutShelf(const StockMetricsSnapshot& m, double leftM, double rowW, double y, double shelfH);
 void layoutPage(const StockMetricsSnapshot& m, double w, double h);
 void capturePhotoRef(void* browseView, void* browseList, const char* albumDir);
 double locateFilenameRightEdge(void* browseList, const char* nameUtf8, double fallbackX) const;
 bool readBoolProp(void* obj, const char* name, bool fallback = false) const;
 double readNumProp(void* obj, const char* name, double fallback = 0.0) const;
 bool readAsciiProp(void* obj, const char* name, char* out, size_t cap) const;

public:
 ShareAttachment(ViewApi api, AbiViewProfile* abi, StockProfile stock, MenuProfile menu,
                 SignalProfile signals, FactoryProxyProfile factory);
 ~ShareAttachment();
 bool configure_keys(KeyProfile kp, KeyMapProfile km, FocusProfile fp);
 void close();
 void tick(void* root, uint64_t now_ms, const StockMetricsSnapshot& m,
           double w, double h, bool touch, const char* albumDir);
 bool page_open() const { return pageOpen_; }
};

} // namespace x2dui
