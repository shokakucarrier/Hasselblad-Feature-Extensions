#include "share_attachment.hpp"
#include "processing_host.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>

namespace x2dui {

namespace {
constexpr unsigned kColorBg       = 0x000000u;
constexpr unsigned kColorWhite    = 0xFFFFFFu;
constexpr unsigned kColorDivider  = 0x646464u;
constexpr unsigned kColorOrange   = 0xDE4200u; // Official Hasselblad hblOrange
constexpr unsigned kColorGreen    = 0x32D74Bu; // Transfer complete green
constexpr unsigned kColorTrack    = 0x383838u;
constexpr unsigned kColorSubtle   = 0xA0A0A0u;
constexpr unsigned kColorError    = 0xE53935u;

void release_array(const MenuProfile& p, AbiArray& a, unsigned elemSize) {
 if (a.owner) {
  auto* r = static_cast<int*>(a.owner);
  if (__atomic_load_n(r, __ATOMIC_RELAXED) >= 0 &&
      __atomic_sub_fetch(r, 1, __ATOMIC_ACQ_REL) == 0) {
   p.deallocate(a.owner, elemSize, 8);
  }
 }
}

// Convert UTF-8 string into fixed UTF-16 buffer (supports ASCII + CJK BMP)
void utf8_to_utf16(const char* src, char16_t* dst, size_t cap) {
 if (!dst || cap == 0) return;
 size_t w = 0;
 const auto* s = reinterpret_cast<const uint8_t*>(src ? src : "");
 while (*s && w + 1 < cap) {
  uint32_t cp = 0;
  if (*s < 0x80u) {
   cp = *s++;
  } else if ((*s & 0xE0u) == 0xC0u && (s[1] & 0xC0u) == 0x80u) {
   cp = ((uint32_t)(s[0] & 0x1Fu) << 6) | (uint32_t)(s[1] & 0x3Fu);
   s += 2;
  } else if ((*s & 0xF0u) == 0xE0u && (s[1] & 0xC0u) == 0x80u && (s[2] & 0xC0u) == 0x80u) {
   cp = ((uint32_t)(s[0] & 0x0Fu) << 12) | ((uint32_t)(s[1] & 0x3Fu) << 6) | (uint32_t)(s[2] & 0x3Fu);
   s += 3;
  } else if ((*s & 0xF8u) == 0xF0u && s[1] && s[2] && s[3]) {
   cp = '?';
   s += 4;
  } else {
   cp = '?';
   ++s;
  }
  dst[w++] = (cp <= 0xFFFFu) ? static_cast<char16_t>(cp) : u'?';
 }
 dst[w] = u'\0';
}

const char16_t* icon_for_kind(uint8_t kind) {
 if (kind == X2D_MTA_DEV_TABLET) return u"file:///system/etc/x2d-pixel-overclock/ic_mta_tablet.svg";
 if (kind == X2D_MTA_DEV_LAPTOP) return u"file:///system/etc/x2d-pixel-overclock/ic_mta_laptop.svg";
 return u"file:///system/etc/x2d-pixel-overclock/ic_mta_phone.svg";
}

bool bda_equal(const uint8_t a[6], const uint8_t b[6]) {
 return std::memcmp(a, b, 6) == 0;
}

bool is_active_transfer(uint8_t st) {
 return st == X2D_MTA_ST_PREPARING || st == X2D_MTA_ST_CONNECTING ||
        st == X2D_MTA_ST_WAITING_ACCEPT || st == X2D_MTA_ST_TRANSFERRING;
}

void set_text_pixel_size(AbiViewProfile* a, void* o, double px) {
 if (!a || !o || !a->font_ctor || !a->font_size || !a->font_dtor || !a->text) return;
 alignas(8) unsigned char font[16];
 a->font_ctor(font);
 int status = -1, flags = 0;
 void* args[] = { font, nullptr, &status, &flags };
 a->text(o, 1, 1, args);
 a->font_size(font, int(px));
 a->text(o, 2, 1, args);
 a->font_dtor(font);
}
} // namespace

ShareAttachment::ShareAttachment(ViewApi api, AbiViewProfile* abi, StockProfile stock, MenuProfile menu,
                                 SignalProfile signals, FactoryProxyProfile factory)
    : api_(api), abi_(abi), stock_(stock), menu_(menu), signals_(signals), factory_(factory) {
 x2d_mta_client_init(&client_);
}

ShareAttachment::~ShareAttachment() {
 close();
}

bool ShareAttachment::configure_keys(KeyProfile kp, KeyMapProfile km, FocusProfile fp) {
 keyProfile_ = kp;
 keyMap_ = km;
 focus_ = fp;
 keysConfigured_ = true;
 return true;
}

bool ShareAttachment::bind(void* obj, Event ev, int id) {
 auto* b = new (std::nothrow) Binding(this, id);
 if (!b) return false;
 if (api_.listen(api_.context, obj, ev, onEvent, b, onReleased)) return true;
 delete b;
 return false;
}

void ShareAttachment::onReleased(void* p) {
 delete static_cast<Binding*>(p);
}

void ShareAttachment::onBack(void* p) {
 auto* s = static_cast<ShareAttachment*>(p);
 if (s && s->pageOpen_) s->closePage();
}

void ShareAttachment::onFocusDestroyed(void* p) {
 auto* s = static_cast<ShareAttachment*>(p);
 if (s) s->returnFocus_ = nullptr;
}

bool ShareAttachment::onKey(void* p, const KeyInput& k) {
 auto* s = static_cast<ShareAttachment*>(p);
 if (!s || !s->pageOpen_) return false;
 if (key_unblockable(s->keyMap_, k)) {
  s->closePage();
  return false;
 }
 if (key_matches(s->keyMap_, k, KeyFunction::Escape) ||
     key_matches(s->keyMap_, k, KeyFunction::JstkEscape) ||
     key_matches(s->keyMap_, k, KeyFunction::Abort) ||
     key_matches(s->keyMap_, k, KeyFunction::Menu) ||
     key_matches(s->keyMap_, k, KeyFunction::HalfPress)) {
  s->closePage();
  return true;
 }
 return true;
}

void ShareAttachment::onEvent(void* p, Event ev, double) {
 auto* b = static_cast<Binding*>(p);
 if (!b || !b->self) return;
 auto* s = b->self;
 if (ev == Event::Destroy) {
  if (b->id == -1) {
   s->btnHost_ = s->btnIcon_ = s->btnMouse_ = nullptr;
   s->browseList_ = nullptr;
  } else if (b->id == -2) {
   s->pageRoot_ = s->pageEatMouse_ = s->pageHeader_ = s->pageTitle_ = nullptr;
   s->rowMta_ = s->rowMtaMouse_ = nullptr;
   s->div1_ = s->div2_ = s->div3_ = nullptr;
   s->shelfRoot_ = s->shelfEmptyText_ = s->shelfMouse_ = nullptr;
   s->shelfScrollTrack_ = s->shelfScrollThumb_ = nullptr;
   s->rowAirDrop_ = s->rowAirDropMouse_ = s->rowQuickShare_ = s->rowRaw_ = s->rowRawMouse_ = nullptr;
   for (auto& t : s->tiles_) t = TileUi{};
   s->resetShelfScroll();
   s->pageOpen_ = false;
  }
  return;
 }
 // Horizontal swipe-to-scroll & tap-to-send handler on shelfMouse_
 if (b->id == 200) {
  if (!s->pageOpen_ || !s->shelfMouse_ || s->expanded_ == ExpandedProto::None) return;
  if (ev == Event::Press) {
   double mx = s->readNumProp(s->shelfMouse_, "mouseX", -1.0);
   if (mx >= 0.0) {
    s->shelfPressed_ = true;
    s->shelfDragging_ = false;
    s->shelfPressX_ = mx;
    s->shelfPressScrollX_ = s->shelfScrollX_;
   }
  } else if (ev == Event::Move) {
   if (!s->shelfPressed_) return;
   double mx = s->readNumProp(s->shelfMouse_, "mouseX", s->shelfPressX_);
   double dx = mx - s->shelfPressX_;
   double dragThresh = 14.0 * (s->shelfSx_ > 0.0 ? s->shelfSx_ : 1.0);
   if (!s->shelfDragging_ && std::fabs(dx) >= dragThresh) {
    s->shelfDragging_ = true;
   }
   if (s->shelfDragging_ && s->shelfMaxScroll_ > 0.0) {
    double next = s->shelfPressScrollX_ - dx;
    if (next < 0.0) next = 0.0;
    if (next > s->shelfMaxScroll_) next = s->shelfMaxScroll_;
    s->shelfScrollX_ = next;
    s->applyShelfScroll();
   }
  } else if (ev == Event::Release) {
   if (!s->shelfPressed_) return;
   bool wasDrag = s->shelfDragging_;
   s->shelfPressed_ = false;
   s->shelfDragging_ = false;
   if (!wasDrag && s->shelfTileW_ > 0.0 && s->shelfPeerCount_ > 0) {
    double mx = s->readNumProp(s->shelfMouse_, "mouseX", s->shelfPressX_);
    double contentX = mx + s->shelfScrollX_;
    if (contentX >= 0.0) {
     unsigned idx = static_cast<unsigned>(contentX / s->shelfTileW_);
     if (idx < s->shelfPeerCount_) s->clickDeviceTile(idx);
    }
   }
  }
  return;
 }
 if (ev != Event::Click) return;
 if (b->id == 1) {
  // Clicked Share icon in playback top bar
  if (s->scene_ && !s->pageOpen_) s->openPage(s->scene_);
 } else if (b->id == 10) {
  // Clicked "互传联盟" row
  if (s->pageOpen_) s->toggleProtoExpand(ExpandedProto::Mta);
 } else if (b->id == 12) {
  // Clicked "AirDrop" row
  if (s->pageOpen_) s->toggleProtoExpand(ExpandedProto::AirDrop);
 } else if (b->id == 11) {
  // Clicked "传输RAW" toggle switch row
  if (s->pageOpen_) s->toggleSendRaw();
 }
}

void ShareAttachment::destroyButton() {
 if (btnHost_) {
  void* p = btnHost_;
  btnHost_ = btnIcon_ = btnMouse_ = nullptr;
  api_.destroy(api_.context, p);
 }
 browseList_ = nullptr;
}

void ShareAttachment::destroyPage() {
 if (keyFilter_) {
  keyFilter_->close();
  keyFilter_ = nullptr;
 }
 signal_unwatch(returnWatch_);
 returnWatch_ = nullptr;
 returnFocus_ = nullptr;
 signal_unwatch(backWatch_);
 backWatch_ = nullptr;
 if (pageRoot_) {
  void* p = pageRoot_;
  pageRoot_ = pageEatMouse_ = pageHeader_ = pageTitle_ = nullptr;
  rowMta_ = rowMtaMouse_ = nullptr;
  div1_ = div2_ = div3_ = nullptr;
  shelfRoot_ = shelfEmptyText_ = shelfMouse_ = nullptr;
  shelfScrollTrack_ = shelfScrollThumb_ = nullptr;
  rowAirDrop_ = rowAirDropMouse_ = rowQuickShare_ = rowRaw_ = rowRawMouse_ = rawNoteText_ = rawNoteText2_ = nullptr;
  for (auto& t : tiles_) t = TileUi{};
  resetShelfScroll();
  api_.destroy(api_.context, p);
 }
}

void ShareAttachment::close() {
 if (pageOpen_) closePage();
 if (wifiPendingOff_) {
  wifiPendingOff_ = false;
  if (wifiTurnedOnByUs_) {
   factory_write(factory_, FactoryField::WifiPower, 0);
   wifiTurnedOnByUs_ = false;
  }
 }
 x2d_mta_client_close(&client_);
 destroyPage();
 destroyButton();
 scene_ = nullptr;
}

bool ShareAttachment::readBoolProp(void* obj, const char* name, bool fallback) const {
 if (!obj) return fallback;
 auto v = menu_.property(obj, name);
 bool ok = false;
 double x = menu_.number(&v, &ok);
 menu_.variant_destroy(&v);
 return ok ? (x != 0.0) : fallback;
}

double ShareAttachment::readNumProp(void* obj, const char* name, double fallback) const {
 if (!obj) return fallback;
 auto v = menu_.property(obj, name);
 bool ok = false;
 double x = menu_.number(&v, &ok);
 menu_.variant_destroy(&v);
 return (ok && std::isfinite(x)) ? x : fallback;
}

bool ShareAttachment::readAsciiProp(void* obj, const char* name, char* out, size_t cap) const {
 if (!obj || !out || cap == 0) return false;
 out[0] = '\0';
 auto v = menu_.property(obj, name);
 auto s = menu_.string(&v);
 bool ok = (s.size > 0 && s.size < (std::ptrdiff_t)cap && s.data != nullptr);
 if (ok) {
  auto* u = static_cast<const char16_t*>(s.data);
  for (std::ptrdiff_t i = 0; i < s.size; ++i) {
   out[i] = (u[i] <= 127) ? static_cast<char>(u[i]) : '?';
  }
  out[s.size] = '\0';
 }
 release_array(menu_, s, 2);
 menu_.variant_destroy(&v);
 return ok;
}

double ShareAttachment::locateFilenameRightEdge(void* browseList, const char* nameUtf8,
                                                double fallbackX) const {
 if (!browseList || !nameUtf8 || !nameUtf8[0]) return fallbackX;
 void* curItem = stock_get_object(stock_, browseList, "currentItem");
 if (!curItem) return fallbackX;
 // Shallow BFS inside currentItem for a visible Text item whose text matches nameUtf8
 struct Entry { void* obj; unsigned depth; };
 Entry q[512];
 unsigned qh = 0, qt = 0;
 q[qt++] = { curItem, 0 };
 char buf[128];
 while (qh < qt && qt < 512) {
  auto e = q[qh++];
  if (!e.obj || e.depth > 8) continue;
  if (stock_has(stock_, e.obj, "text") && stock_has(stock_, e.obj, "contentWidth") &&
      readBoolProp(e.obj, "visible", false)) {
   if (readAsciiProp(e.obj, "text", buf, sizeof(buf)) && std::strcmp(buf, nameUtf8) == 0) {
    double ix = readNumProp(e.obj, "x", -1.0);
    double iw = readNumProp(e.obj, "contentWidth", -1.0);
    if (iw <= 0.0) iw = readNumProp(e.obj, "width", -1.0);
    if (ix >= 0.0 && iw > 10.0) return ix + iw;
   }
  }
  auto ch = menu_.children(e.obj);
  if (ch.size > 0 && ch.data) {
   auto** items = static_cast<void**>(ch.data);
   for (std::ptrdiff_t i = 0; i < ch.size && qt < 512; ++i) {
    q[qt++] = { items[i], e.depth + 1 };
   }
  }
  release_array(menu_, ch, 8);
 }
 return fallbackX;
}

void ShareAttachment::capturePhotoRef(void* browseView, void* browseList, const char* albumDir) {
 currentPhotoRef_[0] = '\0';
 auto usable = [](const char* s) {
  return s && s[0] && std::strncmp(s, "qrc:", 4) != 0;
 };
 // 1. Best source: loaded delegate inside Loader (currentItem.item.source)
 if (browseList) {
  void* curLoader = stock_get_object(stock_, browseList, "currentItem");
  void* delegateItem = curLoader ? stock_get_object(stock_, curLoader, "item") : nullptr;
  if (delegateItem && readAsciiProp(delegateItem, "source", currentPhotoRef_, sizeof(currentPhotoRef_)) &&
      usable(currentPhotoRef_)) {
   return;
  }
  // 2. Fallback: BrowseListView_root.currentItemModel.image
  void* cim = stock_get_object(stock_, browseList, "currentItemModel");
  if (cim && readAsciiProp(cim, "image", currentPhotoRef_, sizeof(currentPhotoRef_)) &&
      usable(currentPhotoRef_)) {
   return;
  }
 }
 // 3. Fallback: BrowseView_root.viewModel.currentItemModel.image
 void* vm = browseView ? stock_get_object(stock_, browseView, "viewModel") : nullptr;
 if (vm) {
  void* cim = stock_get_object(stock_, vm, "currentItemModel");
  if (cim && readAsciiProp(cim, "image", currentPhotoRef_, sizeof(currentPhotoRef_)) &&
      usable(currentPhotoRef_)) {
   return;
  }
 }
 // 4. Reliable fallback: [ssd/|cfe/] + currentDir + "/" + currentItemName
 char itemName[96] = "";
 if (browseList) readAsciiProp(browseList, "currentItemName", itemName, sizeof(itemName));
 if (!itemName[0] && vm) {
  void* cim = stock_get_object(stock_, vm, "currentItemModel");
  if (cim) readAsciiProp(cim, "display", itemName, sizeof(itemName));
 }
 char curDir[160] = "";
 if (vm) readAsciiProp(vm, "currentDir", curDir, sizeof(curDir));
 if (!curDir[0] && albumDir && albumDir[0]) {
  std::snprintf(curDir, sizeof(curDir), "%s", albumDir);
 }
 char devName[48] = "";
 if (vm) readAsciiProp(vm, "browsedDeviceName", devName, sizeof(devName));
 bool isCfe = (std::strstr(devName, "CF") != nullptr || std::strstr(devName, "cf") != nullptr ||
               std::strstr(devName, "Card") != nullptr);
 if (itemName[0]) {
  if (curDir[0]) {
   if (curDir[0] == '/' && (std::strncmp(curDir, "/mnt/", 5) == 0 ||
                            std::strncmp(curDir, "/ssd/", 5) == 0 ||
                            std::strncmp(curDir, "/cfe/", 5) == 0)) {
    std::snprintf(currentPhotoRef_, sizeof(currentPhotoRef_), "%s/%s", curDir, itemName);
   } else {
    const char* d = (curDir[0] == '/') ? (curDir + 1) : curDir;
    std::snprintf(currentPhotoRef_, sizeof(currentPhotoRef_), "%s/%s/%s",
                  isCfe ? "cfe" : "ssd", d, itemName);
   }
  } else {
   std::snprintf(currentPhotoRef_, sizeof(currentPhotoRef_), "%s/%s",
                 isCfe ? "cfe" : "ssd", itemName);
  }
 }
}

void ShareAttachment::ensureButton(void* browseList, void* root) {
 if (btnHost_ && browseList_ == browseList) return;
 destroyButton();
 if (!browseList || !root) return;
 auto c = api_.context;
 btnHost_ = api_.create(c, Kind::Item, browseList);
 if (!btnHost_) return;
 if (!bind(btnHost_, Event::Destroy, -1)) {
  api_.destroy(c, btnHost_);
  btnHost_ = nullptr;
  return;
 }
 api_.name(c, btnHost_, "X2dPlaybackShareBtn");
 api_.layer(c, btnHost_, 600, false);

 btnIcon_ = stock_create(stock_, StockKind::ScaledImage, root, btnHost_);
 btnMouse_ = api_.create(c, Kind::Mouse, btnHost_);
 if (!btnIcon_ || !btnMouse_ || !bind(btnMouse_, Event::Click, 1)) {
  destroyButton();
  return;
 }
 stock_set_text(stock_, btnIcon_, "source", u"file:///system/etc/x2d-pixel-overclock/ic_mta_share.svg");
 stock_set_number(stock_, btnIcon_, "fillMode", 1); // Image.PreserveAspectFit
 api_.visible(c, btnHost_, false);
 browseList_ = browseList;
}

bool ShareAttachment::ensurePage(void* root) {
 if (pageRoot_) return true;
 if (!root) return false;
 auto c = api_.context;
 pageRoot_ = api_.create(c, Kind::Rectangle, root);
 if (!pageRoot_) return false;
 if (!bind(pageRoot_, Event::Destroy, -2)) {
  api_.destroy(c, pageRoot_);
  pageRoot_ = nullptr;
  return false;
 }
 api_.name(c, pageRoot_, "X2dPlaybackSharePage");
 api_.layer(c, pageRoot_, 1600, false);
 api_.color(c, pageRoot_, kColorBg, false);

 // Background mouse eater so taps on empty space don't pass through to Playback
 pageEatMouse_ = api_.create(c, Kind::Mouse, pageRoot_);
 pageHeader_ = stock_create(stock_, StockKind::MenuHeader, root, pageRoot_);
 pageTitle_ = api_.create(c, Kind::Text, pageRoot_);
 if (!pageEatMouse_ || !pageHeader_ || !pageTitle_) {
  destroyPage();
  return false;
 }
 stock_set_bool(stock_, pageHeader_, "externalMenu", false);
 stock_set_bool(stock_, pageHeader_, "showBackArrow", true);
 // Match SettingsGeneric.qml: header separator is hidden at top of list (!list.atYBeginning)
 stock_set_bool(stock_, pageHeader_, "showSeparator", false);
 stock_set_text(stock_, pageHeader_, "text", u"");
 backWatch_ = signal_watch(signals_, pageHeader_, pageRoot_, "close()", onBack, this, onBackReleased);
 if (!backWatch_) {
  destroyPage();
  return false;
 }

 // Protocol list using stock StockKind::TextValueRow (identical to MultishotSettingsView / SettingsGeneric)
 rowMta_ = stock_create(stock_, StockKind::TextValueRow, root, pageRoot_);
 rowMtaMouse_ = api_.create(c, Kind::Mouse, pageRoot_);

 shelfRoot_ = api_.create(c, Kind::Item, pageRoot_);
 shelfEmptyText_ = shelfRoot_ ? api_.create(c, Kind::Text, shelfRoot_) : nullptr;

 div1_ = api_.create(c, Kind::Rectangle, pageRoot_);
 rowAirDrop_ = stock_create(stock_, StockKind::TextValueRow, root, pageRoot_);
 rowAirDropMouse_ = api_.create(c, Kind::Mouse, pageRoot_);
 div2_ = api_.create(c, Kind::Rectangle, pageRoot_);
 rowQuickShare_ = stock_create(stock_, StockKind::TextValueRow, root, pageRoot_);
 div3_ = api_.create(c, Kind::Rectangle, pageRoot_);
 rowRaw_ = stock_create(stock_, StockKind::MenuBoolSelector, root, pageRoot_);
 rowRawMouse_ = api_.create(c, Kind::Mouse, pageRoot_);
 rawNoteText_ = api_.create(c, Kind::Text, pageRoot_);
 rawNoteText2_ = api_.create(c, Kind::Text, pageRoot_);

 if (!rowMta_ || !rowMtaMouse_ || !shelfRoot_ || !shelfEmptyText_ ||
     !div1_ || !rowAirDrop_ || !rowAirDropMouse_ || !div2_ || !rowQuickShare_ ||
     !div3_ || !rowRaw_ || !rowRawMouse_ || !rawNoteText_ || !rawNoteText2_ ||
     !bind(rowMtaMouse_, Event::Click, 10) || !bind(rowRawMouse_, Event::Click, 11) ||
     !bind(rowAirDropMouse_, Event::Click, 12)) {
  destroyPage();
  return false;
 }

 api_.color(c, div1_, kColorDivider, false);
 api_.color(c, div2_, kColorDivider, false);
 api_.color(c, div3_, kColorDivider, false);
 api_.layer(c, shelfRoot_, 0, true);
 api_.enabled(c, rowMta_, true);
 api_.enabled(c, rowAirDrop_, true);
 api_.enabled(c, rowQuickShare_, false);
 api_.enabled(c, rowRaw_, true);

 // Pre-create kMaxTiles flat device tiles inside shelfRoot_ (shared by MTA & AirDrop)
 for (unsigned i = 0; i < kMaxTiles; ++i) {
  auto& t = tiles_[i];
  t.root = api_.create(c, Kind::Item, shelfRoot_);
  if (!t.root) { destroyPage(); return false; }
  api_.layer(c, t.root, 0, true);
  t.progTrack = api_.create(c, Kind::Rectangle, t.root);
  t.progFill = api_.create(c, Kind::Rectangle, t.root);
  t.icon = stock_create(stock_, StockKind::ScaledImage, root, t.root);
  t.label = api_.create(c, Kind::Text, t.root);
  if (!t.progTrack || !t.progFill || !t.icon || !t.label) {
   destroyPage();
   return false;
  }
  api_.color(c, t.progTrack, kColorTrack, false);
  api_.color(c, t.progFill, kColorOrange, false);
  stock_set_number(stock_, t.icon, "fillMode", 1);
  api_.color(c, t.label, kColorWhite, true);
  api_.layer(c, t.label, 0, true);
  api_.visible(c, t.root, false);
 }

 // Subtle horizontal scroll indicator bar at bottom of shelf (visible when > kVisibleTiles peers)
 shelfScrollTrack_ = api_.create(c, Kind::Rectangle, shelfRoot_);
 shelfScrollThumb_ = api_.create(c, Kind::Rectangle, shelfRoot_);
 // Unified touch overlay over shelfRoot_ for horizontal swipe scrolling & tap-to-send
 shelfMouse_ = api_.create(c, Kind::Mouse, shelfRoot_);
 if (!shelfScrollTrack_ || !shelfScrollThumb_ || !shelfMouse_ ||
     !bind(shelfMouse_, Event::Press, 200) ||
     !bind(shelfMouse_, Event::Move, 200) ||
     !bind(shelfMouse_, Event::Release, 200)) {
  destroyPage();
  return false;
 }
 api_.color(c, shelfScrollTrack_, kColorTrack, false);
 api_.color(c, shelfScrollThumb_, kColorSubtle, false);
 api_.layer(c, shelfScrollTrack_, 5, false);
 api_.layer(c, shelfScrollThumb_, 6, false);
 api_.layer(c, shelfMouse_, 10, false);
 api_.visible(c, shelfScrollTrack_, false);
 api_.visible(c, shelfScrollThumb_, false);

 api_.visible(c, pageRoot_, false);
 return true;
}

void ShareAttachment::markPeerDone(uint8_t proto, const uint8_t bda[6]) {
 if (proto == X2D_SHARE_PROTO_NONE || isPeerDone(proto, bda) || doneCount_ >= 12) return;
 doneList_[doneCount_].proto = proto;
 std::memcpy(doneList_[doneCount_].bda, bda, 6);
 ++doneCount_;
}

bool ShareAttachment::isPeerDone(uint8_t proto, const uint8_t bda[6]) const {
 for (unsigned i = 0; i < doneCount_; ++i) {
  if (doneList_[i].proto == proto && bda_equal(doneList_[i].bda, bda)) return true;
 }
 return false;
}

void ShareAttachment::openPage(void* root) {
 if (!ensurePage(root)) return;
 // Cancel any deferred Wi-Fi turn-off from a just-closed Share page
 bool resumedBeforeWifiOff = wifiPendingOff_ && wifiTurnedOnByUs_;
 wifiPendingOff_ = false;
 doneCount_ = 0;
 expanded_ = ExpandedProto::None;
 resetShelfScroll();
 sendRaw_ = false;
 pageOpen_ = true;

 // Snapshot stock Wi-Fi power state so exiting restores it accurately
 if (resumedBeforeWifiOff) {
  wifiWasOn_ = false;
  wifiTurnedOnByUs_ = true;
 } else {
  int64_t wp = 0;
  if (factory_read(factory_, FactoryField::WifiPower, wp)) {
   wifiWasOn_ = (wp != 0);
  } else {
   wifiWasOn_ = false;
  }
  wifiTurnedOnByUs_ = false;
 }

 if (keysConfigured_ && pageRoot_) {
  if (!keyFilter_) {
   keyFilter_ = NativeKeyFilter::create(keyProfile_, signals_, pageRoot_, onKey, this);
  }
  void* win = focus_.window ? focus_.window(root) : nullptr;
  void* old = (win && focus_.active) ? focus_.active(win) : nullptr;
  signal_unwatch(returnWatch_);
  returnWatch_ = nullptr;
  returnFocus_ = nullptr;
  if (old && menu_contains(menu_, root, old)) {
   returnFocus_ = old;
   returnWatch_ = signal_watch(signals_, old, pageRoot_, "destroyed(QObject*)",
                               onFocusDestroyed, this, onBackReleased);
  }
  if (focus_.focus) focus_.focus(pageRoot_, 7);
 }
 api_.visible(api_.context, pageRoot_, true);
 if (btnHost_) api_.visible(api_.context, btnHost_, false);
}

void ShareAttachment::closePage() {
 if (!pageOpen_) return;
 pageOpen_ = false;
 expanded_ = ExpandedProto::None;
 resetShelfScroll();
 if (keyFilter_) {
  keyFilter_->close();
  keyFilter_ = nullptr;
 }
 void* restore = returnFocus_;
 signal_unwatch(returnWatch_);
 returnWatch_ = nullptr;
 returnFocus_ = nullptr;
 if (pageRoot_) api_.visible(api_.context, pageRoot_, false);
 if (restore && scene_ && focus_.focus && menu_contains(menu_, scene_, restore)) {
  focus_.focus(restore, 7);
 }

 // Stop daemon scanning/transfer; tell daemon whether to restore stock AP or leave Wi-Fi off
 x2d_mta_client_stop(&client_, wifiWasOn_ ? 1 : 0, nowMs_);
 if (wifiTurnedOnByUs_) {
  // Defer System.wifi_power = false by 1200ms so daemon finishes tearing down AWDL/hostapd cleanly
  wifiPendingOff_ = true;
  wifiOffDueMs_ = nowMs_ + 1200ULL;
 }
}

void ShareAttachment::toggleProtoExpand(ExpandedProto proto) {
 if (proto == ExpandedProto::None) return;
 // Never allow collapsing or switching protocol while a transfer is actively running
 if (expanded_ != ExpandedProto::None && is_active_transfer(client_.resp.transfer_state)) {
  return;
 }
 if (expanded_ == proto) {
  // Collapse currently expanded protocol and cleanly stop radio/scan
  expanded_ = ExpandedProto::None;
  resetShelfScroll();
  x2d_mta_client_stop(&client_, wifiWasOn_ ? 1 : 0, nowMs_);
  return;
 }
 // Strictly mutually exclusive switch: expanding one automatically collapses the other,
 // and instructs the unified share daemon to switch radio/BLE mode cleanly.
 expanded_ = proto;
 resetShelfScroll();
 if (!wifiWasOn_ && !wifiTurnedOnByUs_) {
  if (factory_write(factory_, FactoryField::WifiPower, 1)) {
   wifiTurnedOnByUs_ = true;
  }
 }
 x2d_mta_client_start_scan(&client_, static_cast<uint8_t>(proto), currentPhotoRef_, nowMs_);
}

void ShareAttachment::toggleSendRaw() {
 if (expanded_ != ExpandedProto::None && is_active_transfer(client_.resp.transfer_state)) return;
 sendRaw_ = !sendRaw_;
}

void ShareAttachment::clickDeviceTile(unsigned idx) {
 if (expanded_ == ExpandedProto::None || idx >= kMaxTiles || !tiles_[idx].valid) return;
 // Single-shot single-device guard: ignore taps while a transfer is in progress
 if (is_active_transfer(client_.resp.transfer_state)) return;
 // Ensure Wi-Fi is enabled
 if (!wifiWasOn_ && !wifiTurnedOnByUs_) {
  if (factory_write(factory_, FactoryField::WifiPower, 1)) {
   wifiTurnedOnByUs_ = true;
  }
 }
 x2d_mta_client_send(&client_, static_cast<uint8_t>(expanded_), tiles_[idx].bda,
                     currentPhotoRef_, sendRaw_ ? 1 : 0, nowMs_);
}

void ShareAttachment::formatProtoStatus(ExpandedProto proto, char16_t out[48], unsigned& colorOut) const {
 out[0] = u'\0';
 colorOut = kColorSubtle;
 if (expanded_ != proto) return;

 const auto& r = client_.resp;
 if (!client_.connected) {
  std::memcpy(out, u"连接服务中…", sizeof(u"连接服务中…"));
  return;
 }
 if (r.active_proto != static_cast<uint8_t>(proto)) {
  std::memcpy(out, u"切换模式中…", sizeof(u"切换模式中…"));
  colorOut = kColorOrange;
  return;
 }
 if (r.transfer_state == X2D_MTA_ST_PREPARING) {
  if (proto == ExpandedProto::AirDrop) {
   std::memcpy(out, u"准备 AirDrop…", sizeof(u"准备 AirDrop…"));
  } else {
   std::memcpy(out, u"准备 Wi-Fi…", sizeof(u"准备 Wi-Fi…"));
  }
  colorOut = kColorOrange;
 } else if (r.transfer_state == X2D_MTA_ST_CONNECTING) {
  std::memcpy(out, u"正在连接…", sizeof(u"正在连接…"));
  colorOut = kColorOrange;
 } else if (r.transfer_state == X2D_MTA_ST_WAITING_ACCEPT) {
  std::memcpy(out, u"请在设备端接收", sizeof(u"请在设备端接收"));
  colorOut = kColorOrange;
 } else if (r.transfer_state == X2D_MTA_ST_TRANSFERRING) {
  char tmp[32];
  std::snprintf(tmp, sizeof(tmp), "传输中 %u%%", unsigned(r.progress_pct));
  utf8_to_utf16(tmp, out, 48);
  colorOut = kColorOrange;
 } else if (r.transfer_state == X2D_MTA_ST_DONE) {
  std::memcpy(out, u"传输完成", sizeof(u"传输完成"));
  colorOut = kColorGreen;
 } else if (r.transfer_state == X2D_MTA_ST_ERROR) {
  if (r.last_err == X2D_SHARE_ERR_NO_PHOTO) std::memcpy(out, u"未找到照片", sizeof(u"未找到照片"));
  else if (r.last_err == X2D_SHARE_ERR_NO_RAW) std::memcpy(out, u"无 3FR 文件", sizeof(u"无 3FR 文件"));
  else if (r.last_err == X2D_SHARE_ERR_WIFI_NOT_READY) std::memcpy(out, u"Wi-Fi 未就绪", sizeof(u"Wi-Fi 未就绪"));
  else if (r.last_err == X2D_SHARE_ERR_RADIO_SWITCH) std::memcpy(out, u"无线模式切换失败", sizeof(u"无线模式切换失败"));
  else if (r.last_err == X2D_SHARE_ERR_HANDSHAKE) {
   if (proto == ExpandedProto::AirDrop) std::memcpy(out, u"连接设备失败", sizeof(u"连接设备失败"));
   else std::memcpy(out, u"蓝牙握手失败", sizeof(u"蓝牙握手失败"));
  } else if (r.last_err == X2D_SHARE_ERR_REJECTED) std::memcpy(out, u"对方已拒绝", sizeof(u"对方已拒绝"));
  else std::memcpy(out, u"传输失败", sizeof(u"传输失败"));
  colorOut = kColorError;
 } else {
  std::memcpy(out, u"搜索中…", sizeof(u"搜索中…"));
 }
}

void ShareAttachment::resetShelfScroll() {
 shelfScrollX_ = 0.0;
 shelfMaxScroll_ = 0.0;
 shelfPressed_ = false;
 shelfDragging_ = false;
 shelfPeerCount_ = 0;
}

void ShareAttachment::applyShelfScroll() {
 if (!shelfRoot_) return;
 auto c = api_.context;
 if (shelfScrollX_ < 0.0) shelfScrollX_ = 0.0;
 if (shelfScrollX_ > shelfMaxScroll_) shelfScrollX_ = shelfMaxScroll_;
 for (unsigned i = 0; i < shelfPeerCount_ && i < kMaxTiles; ++i) {
  double tx = double(i) * shelfTileW_ - shelfScrollX_;
  api_.rect(c, tiles_[i].root, tx, 0.0, shelfTileW_, shelfH_);
 }
 bool showBar = (shelfMaxScroll_ > 1.0 && shelfRowW_ > 0.0);
 api_.visible(c, shelfScrollTrack_, showBar);
 api_.visible(c, shelfScrollThumb_, showBar);
 if (showBar) {
  double indH = 4.0 * shelfSy_;
  if (indH < 2.0) indH = 2.0;
  double indY = shelfH_ - indH - 4.0 * shelfSy_;
  double trackW = shelfRowW_ * 0.42;
  double trackX = (shelfRowW_ - trackW) * 0.5;
  double contentW = double(shelfPeerCount_) * shelfTileW_;
  double ratio = (contentW > 0.0) ? (shelfRowW_ / contentW) : 1.0;
  if (ratio < 0.22) ratio = 0.22;
  if (ratio > 0.85) ratio = 0.85;
  double thumbW = trackW * ratio;
  double frac = (shelfMaxScroll_ > 0.0) ? (shelfScrollX_ / shelfMaxScroll_) : 0.0;
  double thumbX = trackX + (trackW - thumbW) * frac;
  api_.rect(c, shelfScrollTrack_, trackX, indY, trackW, indH);
  api_.rect(c, shelfScrollThumb_, thumbX, indY, thumbW, indH);
 }
}

void ShareAttachment::layoutShelf(const StockMetricsSnapshot& m, double leftM, double rowW,
                                  double y, double shelfH) {
 auto c = api_.context;
 double sc = m.scale > 0 ? m.scale : 1.0;
 double sx = m.scaleX > 0 ? m.scaleX : 1.0;
 double sy = m.scaleY > 0 ? m.scaleY : 1.0;

 api_.rect(c, shelfRoot_, leftM, y, rowW, shelfH);
 const auto& r = client_.resp;
 const uint8_t curProto = static_cast<uint8_t>(expanded_);
 bool protoMatched = client_.connected && (r.active_proto == curProto);
 unsigned count = protoMatched ? r.peer_count : 0u;
 if (count > kMaxTiles) count = kMaxTiles;

 api_.visible(c, shelfEmptyText_, count == 0);
 if (count == 0) {
  api_.rect(c, shelfEmptyText_, 0, 0, rowW, shelfH);
  const char16_t* emptyMsg = u"正在启动分享服务…";
  if (client_.connected) {
   if (!protoMatched) {
    emptyMsg = (expanded_ == ExpandedProto::AirDrop) ? u"正在切换至 AirDrop…" : u"正在切换至互传联盟…";
   } else if (expanded_ == ExpandedProto::AirDrop) {
    emptyMsg = u"正在唤醒并搜索附近 Apple 设备…";
   } else {
    emptyMsg = u"正在搜索附近互传设备…";
   }
  }
  api_.text(c, shelfEmptyText_, emptyMsg, 28.0 * sc, 1);
  api_.color(c, shelfEmptyText_, kColorSubtle, true);
 }

 // Show 4 spacious tiles cleanly; when >4 clients exist, peek the 5th tile at the right edge
 // and enable smooth horizontal swipe scrolling.
 double visibleSlots = (count > kVisibleTiles) ? 4.25 : double(kVisibleTiles);
 double tileW = rowW / visibleSlots;
 double contentW = double(count) * tileW;
 shelfTileW_ = tileW;
 shelfRowW_ = rowW;
 shelfH_ = shelfH;
 shelfSx_ = sx;
 shelfSy_ = sy;
 shelfPeerCount_ = count;
 shelfMaxScroll_ = (contentW > rowW) ? (contentW - rowW) : 0.0;
 if (shelfScrollX_ > shelfMaxScroll_) shelfScrollX_ = shelfMaxScroll_;
 if (shelfScrollX_ < 0.0) shelfScrollX_ = 0.0;

 double barW = tileW * 0.58;
 double barH = 5.0 * sy;
 if (barH < 3.0) barH = 3.0;
 double iconSz = 74.0 * sc;
 double namePx = 22.0 * sc;
 double padX = 10.0 * sx;

 for (unsigned i = 0; i < kMaxTiles; ++i) {
  auto& t = tiles_[i];
  if (i >= count) {
   t.valid = false;
   api_.visible(c, t.root, false);
   continue;
  }
  const auto& peer = r.peers[i];
  t.valid = true;
  std::memcpy(t.bda, peer.bd_addr, 6);
  api_.visible(c, t.root, true);

  // Progress bar above icon: Hasselblad orange while transferring, green when done, red on error
  bool isActive = is_active_transfer(r.transfer_state) && bda_equal(peer.bd_addr, r.active_bda);
  bool isDone = (r.transfer_state == X2D_MTA_ST_DONE && bda_equal(peer.bd_addr, r.active_bda)) ||
                isPeerDone(curProto, peer.bd_addr);
  bool isErr = (r.transfer_state == X2D_MTA_ST_ERROR && bda_equal(peer.bd_addr, r.active_bda));
  bool showBar = isActive || isDone || isErr;

  api_.visible(c, t.progTrack, showBar);
  api_.visible(c, t.progFill, showBar);
  if (showBar) {
   double bx = (tileW - barW) * 0.5;
   double by = 16.0 * sy;
   api_.rect(c, t.progTrack, bx, by, barW, barH);
   double frac = 0.0;
   unsigned fillCol = kColorOrange;
   if (isDone) {
    frac = 1.0;
    fillCol = kColorGreen;
   } else if (isErr) {
    frac = 1.0;
    fillCol = kColorError;
   } else if (r.transfer_state == X2D_MTA_ST_TRANSFERRING) {
    frac = double(r.progress_pct) / 100.0;
    if (frac < 0.08) frac = 0.08;
    if (frac > 1.0) frac = 1.0;
    fillCol = kColorOrange;
   } else {
    // Preparing / Connecting / Waiting accept: subtle animated bar in Hasselblad orange
    double phase = double((nowMs_ / 120ULL) % 10ULL) / 10.0;
    frac = 0.18 + 0.14 * phase;
    fillCol = kColorOrange;
   }
   api_.color(c, t.progFill, fillCol, false);
   api_.rect(c, t.progFill, bx, by, barW * frac, barH);
  }

  // Device icon (shared SVG assets for phone / tablet / laptop)
  if (t.kind != peer.device_kind) {
   t.kind = peer.device_kind;
   stock_set_text(stock_, t.icon, "source", icon_for_kind(t.kind));
  }
  api_.rect(c, t.icon, (tileW - iconSz) * 0.5, 34.0 * sy, iconSz, iconSz);

  // Device name below icon: 2-line wrap + Text.ElideRight (1) + hard clip so names never overlap
  char16_t name16[64];
  utf8_to_utf16(peer.name[0] ? peer.name : "设备", name16, 64);
  double labelW = tileW - padX * 2.0;
  if (labelW < 20.0) labelW = 20.0;
  api_.rect(c, t.label, padX, 118.0 * sy, labelW, 60.0 * sy);
  api_.text(c, t.label, name16, namePx, 1);
  stock_set_number(stock_, t.label, "verticalAlignment", 32); // Text.AlignTop
  stock_set_number(stock_, t.label, "wrapMode", 3);           // Text.WrapAtWordBoundaryOrAnywhere
  stock_set_number(stock_, t.label, "maximumLineCount", 2);
  stock_set_number(stock_, t.label, "elide", 1);              // Text.ElideRight (Qt::ElideRight == 1)
 }

 applyShelfScroll();
 api_.rect(c, shelfMouse_, 0.0, 0.0, rowW, shelfH);
 api_.visible(c, shelfMouse_, count > 0);
 api_.enabled(c, shelfMouse_, count > 0);
}

void ShareAttachment::layoutPage(const StockMetricsSnapshot& m, double w, double h) {
 if (!pageRoot_ || w <= 0 || h <= 0) return;
 auto c = api_.context;
 double sc = m.scale > 0 ? m.scale : 1.0;
 double sx = m.scaleX > 0 ? m.scaleX : 1.0;
 double sy = m.scaleY > 0 ? m.scaleY : 1.0;

 double headerH = m.settings.headerHeight > 0 ? m.settings.headerHeight : 115.0 * sy;
 double leftM = m.settings.leftMargin > 0 ? m.settings.leftMargin : 51.2 * sx;
 double rightM = m.settings.rightMargin > 0 ? m.settings.rightMargin : 51.2 * sx;
 double rowH = m.settings.rowHeight > 0 ? m.settings.rowHeight : 102.4 * sy;
 double divH = 1.6 * sy;
 if (divH < 1.0) divH = 1.0;
 double rowW = w - leftM - rightM;
 // Stock SettingsGeneric divider starts at leftMargin and extends all the way to right edge
 double divW = w - leftM;
 double labelPx = m.settings.labelFont > 0 ? m.settings.labelFont : 51.2 * sc;
 double statusPx = 28.0 * sc;
 double headerPx = m.settings.headerFont > 0 ? m.settings.headerFont : 38.0 * sc;
 double shelfH = 196.0 * sy;

 api_.rect(c, pageRoot_, 0, 0, w, h);
 api_.rect(c, pageEatMouse_, 0, 0, w, h);
 api_.rect(c, pageHeader_, 0, 0, w, headerH);
 api_.rect(c, pageTitle_, w * 0.2, 0, w * 0.6, headerH);
 api_.text(c, pageTitle_, u"分享", headerPx, 1);
 api_.color(c, pageTitle_, kColorWhite, true);

 // Match SettingsGeneric.qml list header top spacing (16 * 1.6 * scaleY)
 double y = headerH + 25.6 * sy;
 bool busy = (expanded_ != ExpandedProto::None) && is_active_transfer(client_.resp.transfer_state);

 // Row 1: 互传联盟 (stock TextValueRow)
 char16_t mtaStatus[48];
 unsigned mtaCol = kColorSubtle;
 formatProtoStatus(ExpandedProto::Mta, mtaStatus, mtaCol);
 api_.rect(c, rowMta_, leftM, y, rowW, rowH);
 stock_set_text(stock_, rowMta_, "text", u"互传联盟");
 stock_set_text(stock_, rowMta_, "valueText", mtaStatus);
 stock_set_number(stock_, rowMta_, "pixelSize", labelPx);
 if (void* right = stock_get_object(stock_, rowMta_, "rightText")) {
  set_text_pixel_size(abi_, right, statusPx);
  api_.color(c, right, mtaCol, true);
 }
 api_.rect(c, rowMtaMouse_, 0, y, w, rowH);
 api_.enabled(c, rowMtaMouse_, !busy);
 y += rowH;

 // Mutually exclusive device shelf under 互传联盟
 api_.visible(c, shelfRoot_, expanded_ != ExpandedProto::None);
 if (expanded_ == ExpandedProto::Mta) {
  layoutShelf(m, leftM, rowW, y, shelfH);
  y += shelfH;
 }

 // Divider 1: between 互传联盟 (or its expanded shelf) and AirDrop, extending to right edge
 api_.rect(c, div1_, leftM, y, divW, divH);
 y += divH;

 // Row 2: AirDrop (stock TextValueRow, matching 互传联盟 interaction & status styling)
 char16_t adStatus[48];
 unsigned adCol = kColorSubtle;
 formatProtoStatus(ExpandedProto::AirDrop, adStatus, adCol);
 api_.rect(c, rowAirDrop_, leftM, y, rowW, rowH);
 stock_set_text(stock_, rowAirDrop_, "text", u"AirDrop");
 stock_set_text(stock_, rowAirDrop_, "valueText", adStatus);
 stock_set_number(stock_, rowAirDrop_, "pixelSize", labelPx);
 if (void* right = stock_get_object(stock_, rowAirDrop_, "rightText")) {
  set_text_pixel_size(abi_, right, statusPx);
  api_.color(c, right, adCol, true);
 }
 api_.rect(c, rowAirDropMouse_, 0, y, w, rowH);
 api_.enabled(c, rowAirDropMouse_, !busy);
 y += rowH;

 // Mutually exclusive device shelf under AirDrop
 if (expanded_ == ExpandedProto::AirDrop) {
  layoutShelf(m, leftM, rowW, y, shelfH);
  y += shelfH;
 }

 // Divider 2: between AirDrop (or its expanded shelf) and QuickShare, extending to right edge
 api_.rect(c, div2_, leftM, y, divW, divH);
 y += divH;

 // Row 3: QuickShare (stock TextValueRow, disabled placeholder)
 api_.rect(c, rowQuickShare_, leftM, y, rowW, rowH);
 stock_set_text(stock_, rowQuickShare_, "text", u"QuickShare");
 stock_set_text(stock_, rowQuickShare_, "valueText", u"");
 stock_set_number(stock_, rowQuickShare_, "pixelSize", labelPx);
 y += rowH;

 // Divider 3: between QuickShare and 传输RAW toggle switch, extending to right edge
 api_.rect(c, div3_, leftM, y, divW, divH);
 y += divH;

 // Row 4: 传输RAW (stock MenuBoolSelector switch; default OFF=JPG, ON=3FR)
 bool canToggleRaw = !busy;
 api_.rect(c, rowRaw_, leftM, y, rowW, rowH);
 stock_set_text(stock_, rowRaw_, "text", u"传输RAW");
 stock_set_bool(stock_, rowRaw_, "value", sendRaw_);
 stock_set_bool(stock_, rowRaw_, "itemEnabled", canToggleRaw);
 stock_set_bool(stock_, rowRaw_, "highlighted", false);
 stock_set_bool(stock_, rowRaw_, "showSwitch", true);
 stock_set_number(stock_, rowRaw_, "fontWeight", 500);
 api_.rect(c, rowRawMouse_, 0, y, w, rowH);
 api_.enabled(c, rowRawMouse_, canToggleRaw);
 y += rowH;

 // Footer description notes under 传输RAW (identical style to ScreenControlView / SettingsGeneric):
 // Line 1 sits snugly beneath the 传输RAW label; Line 2 sits below with a clean section gap.
 double descFont = 32.0 * m.scale;
 double note1Y = y - 18.0 * sy;
 double note1H = 44.0 * sy;
 api_.rect(c, rawNoteText_, leftM, note1Y, rowW, note1H);
 api_.text(c, rawNoteText_, u"仅有RAW时该选项不生效。", descFont, 0);
 stock_set_number(stock_, rawNoteText_, "wrapMode", 1);
 api_.color(c, rawNoteText_, kColorWhite, true);
 api_.opacity(c, rawNoteText_, 0.7);

 double note2Y = note1Y + note1H + 20.0 * sy;
 double note2H = (h - note2Y > 44.0 * sy) ? (h - note2Y - 10.0 * sy) : (48.0 * sy);
 api_.rect(c, rawNoteText2_, leftM, note2Y, rowW, note2H);
 api_.text(c, rawNoteText2_, u"开启分享后，蓝牙和Wi-Fi将自动启用。", descFont, 0);
 stock_set_number(stock_, rawNoteText2_, "wrapMode", 1);
 api_.color(c, rawNoteText2_, kColorWhite, true);
 api_.opacity(c, rawNoteText2_, 0.7);
}

void ShareAttachment::tick(void* root, uint64_t now_ms, const StockMetricsSnapshot& m,
                           double w, double h, bool touch, const char* albumDir) {
 nowMs_ = now_ms;

 // Complete deferred Wi-Fi turn-off cleanly after exiting Share page
 if (wifiPendingOff_ && now_ms >= wifiOffDueMs_) {
  wifiPendingOff_ = false;
  if (wifiTurnedOnByUs_) {
   factory_write(factory_, FactoryField::WifiPower, 0);
   wifiTurnedOnByUs_ = false;
  }
 }

 if (!root || w <= 0 || h <= 0) {
  close();
  return;
 }
 if (scene_ != root) {
  close();
  scene_ = root;
 }

 void* browseView = find_named_item(menu_, root, u"BrowseView_root");
 void* browseList = browseView ? find_named_item(menu_, browseView, u"BrowseView_media_list") : nullptr;
 if (!browseList && browseView) browseList = find_named_item(menu_, browseView, u"BrowseListView_root");
 void* vm = browseView ? stock_get_object(stock_, browseView, "viewModel") : nullptr;

 bool browseActive = vm && readBoolProp(vm, "browseViewActive", false);
 bool zoomed = vm && readBoolProp(vm, "zoomed", false);
 bool exposing = vm && readBoolProp(vm, "exposing", false);
 bool fileSelectMode = vm && readBoolProp(vm, "fileSelectMode", false);
 bool listVisible = browseList && readBoolProp(browseList, "visible", false);
 bool listMoving = browseList && (readBoolProp(browseList, "moving", false) ||
                                  readBoolProp(browseList, "flicking", false));
 bool showingMeta = browseList && readBoolProp(browseList, "showingMetadata", false);
 bool metaVisible = vm && readBoolProp(vm, "metadataVisibleState", true);

 // If user left playback (or started exposing) while Share page was open, close cleanly
 if (pageOpen_ && (!browseActive || exposing)) {
  closePage();
 }

 if (pageOpen_) {
  if (expanded_ != ExpandedProto::None) {
   x2d_mta_client_poll(&client_, now_ms);
   if (client_.resp.active_proto == static_cast<uint8_t>(expanded_) &&
       client_.resp.transfer_state == X2D_MTA_ST_DONE) {
    markPeerDone(client_.resp.active_proto, client_.resp.active_bda);
   }
  }
  layoutPage(m, w, h);
  return;
 }

 // Playback top bar Share icon button
 bool showBtn = browseActive && listVisible && showingMeta && metaVisible &&
                !zoomed && !listMoving && !fileSelectMode && !exposing && touch;

 if (!browseList) {
  destroyButton();
  return;
 }
 ensureButton(browseList, root);
 if (!btnHost_) return;

 if (showBtn) {
  capturePhotoRef(browseView, browseList, albumDir);
  char itemName[96] = "";
  readAsciiProp(browseList, "currentItemName", itemName, sizeof(itemName));

  double sc = m.scale > 0 ? m.scale : 1.0;
  double sx = m.scaleX > 0 ? m.scaleX : 1.0;
  double sy = m.scaleY > 0 ? m.scaleY : 1.0;
  double topH = 46.0 * 1.6 * sy; // Constants.topMetaHeight
  double fallbackRight = 25.6 * sx + 52.0 * sx + 12.8 * sx + double(std::strlen(itemName)) * 22.0 * sc;
  if (fallbackRight < 220.0 * sx) fallbackRight = 250.0 * sx;
  double nameRight = locateFilenameRightEdge(browseList, itemName, fallbackRight);
  // Keep icon cleanly to the left of centered imgDate (~0.40 * w)
  double iconSz = 32.0 * sc;
  double touchW = 68.0 * sx;
  double maxX = w * 0.41 - iconSz;
  double iconX = nameRight + 16.0 * sx;
  if (iconX > maxX) iconX = maxX;
  double hostX = iconX - (touchW - iconSz) * 0.5;
  if (hostX < 0.0) hostX = 0.0;

  auto c = api_.context;
  api_.rect(c, btnHost_, hostX, 0.0, touchW, topH);
  api_.rect(c, btnIcon_, (touchW - iconSz) * 0.5, (topH - iconSz) * 0.5, iconSz, iconSz);
  api_.rect(c, btnMouse_, 0.0, 0.0, touchW, topH);
  api_.enabled(c, btnMouse_, true);
  api_.visible(c, btnHost_, true);
 } else {
  api_.visible(api_.context, btnHost_, false);
 }
}

} // namespace x2dui
