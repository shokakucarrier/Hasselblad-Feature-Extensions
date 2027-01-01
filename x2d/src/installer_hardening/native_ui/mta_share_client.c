#include "mta_share_client.h"
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

void x2d_mta_client_init(X2dMtaClient* c) {
 if (!c) return;
 memset(c, 0, sizeof(*c));
 c->fd = -1;
}

void x2d_mta_client_close(X2dMtaClient* c) {
 if (!c) return;
 if (c->fd >= 0) close(c->fd);
 c->fd = -1;
 c->active = 0;
 c->connected = 0;
 c->desired_proto = X2D_SHARE_PROTO_NONE;
}

static int ensure_sock(X2dMtaClient* c) {
 if (c->fd >= 0) return 0;
 int fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
 if (fd < 0) return -1;
 struct sockaddr_in sa;
 memset(&sa, 0, sizeof(sa));
 sa.sin_family = AF_INET;
 sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
 sa.sin_port = htons(X2D_MTA_IPC_PORT);
 if (connect(fd, (struct sockaddr*)&sa, sizeof(sa)) < 0) {
  close(fd);
  return -1;
 }
 c->fd = fd;
 return 0;
}

static int send_req(X2dMtaClient* c, uint32_t cmd, uint32_t flags, uint8_t proto,
                    const uint8_t bda[6], const char* photo_ref, uint64_t now_ms) {
 if (!c || ensure_sock(c) != 0) return 0;
 struct X2dMtaIpcReq req;
 memset(&req, 0, sizeof(req));
 req.magic = X2D_MTA_IPC_MAGIC;
 req.seq = ++c->seq;
 req.cmd = cmd;
 req.flags = flags;
 req.proto = proto;
 if (bda) memcpy(req.target_bda, bda, 6);
 if (photo_ref && photo_ref[0]) {
  size_t n = strlen(photo_ref);
  if (n >= sizeof(req.photo_ref)) n = sizeof(req.photo_ref) - 1;
  memcpy(req.photo_ref, photo_ref, n);
  req.photo_ref[n] = '\0';
 }
 ssize_t w = send(c->fd, &req, sizeof(req), MSG_NOSIGNAL | MSG_DONTWAIT);
 if (w != (ssize_t)sizeof(req)) {
  if (errno != EAGAIN && errno != EWOULDBLOCK) {
   close(c->fd);
   c->fd = -1;
   c->connected = 0;
  }
  return 0;
 }
 c->last_send_ms = now_ms;
 return 1;
}

int x2d_mta_client_start_scan(X2dMtaClient* c, uint8_t proto, const char* photo_ref, uint64_t now_ms) {
 if (!c) return 0;
 if (c->desired_proto != proto) {
  /* Clear cached peers/state immediately on protocol switch so UI shows "切换模式中…" cleanly */
  memset(&c->resp, 0, sizeof(c->resp));
  c->resp.active_proto = X2D_SHARE_PROTO_NONE;
 }
 c->desired_proto = proto;
 c->active = 1;
 return send_req(c, X2D_MTA_CMD_START_SCAN, 0u, proto, NULL, photo_ref, now_ms);
}

int x2d_mta_client_send(X2dMtaClient* c, uint8_t proto, const uint8_t bda[6], const char* photo_ref,
                        int prefer_raw, uint64_t now_ms) {
 if (!c || !bda) return 0;
 c->desired_proto = proto;
 c->active = 1;
 return send_req(c, X2D_MTA_CMD_SEND, prefer_raw ? X2D_MTA_SEND_PREFER_RAW : 0u, proto, bda, photo_ref, now_ms);
}

int x2d_mta_client_stop(X2dMtaClient* c, int restore_ap, uint64_t now_ms) {
 if (!c) return 0;
 c->active = 0;
 c->desired_proto = X2D_SHARE_PROTO_NONE;
 int ok = send_req(c, X2D_MTA_CMD_STOP, restore_ap ? X2D_MTA_STOP_RESTORE_AP : 0u,
                   X2D_SHARE_PROTO_NONE, NULL, NULL, now_ms);
 memset(&c->resp, 0, sizeof(c->resp));
 return ok;
}

void x2d_mta_client_poll(X2dMtaClient* c, uint64_t now_ms) {
 if (!c || !c->active) return;
 if (c->fd >= 0) {
  for (int i = 0; i < 8; ++i) {
   struct X2dMtaIpcResp r;
   ssize_t n = recv(c->fd, &r, sizeof(r), MSG_DONTWAIT);
   if (n == (ssize_t)sizeof(r) && r.magic == X2D_MTA_IPC_MAGIC) {
    c->connected = 1;
    c->last_rx_ms = now_ms;
    /* Ignore stale in-flight packets belonging to the previous protocol during a switch */
    if (c->desired_proto == X2D_SHARE_PROTO_NONE || r.active_proto == c->desired_proto) {
     c->resp = r;
    }
   } else {
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
     close(c->fd);
     c->fd = -1;
     c->connected = 0;
    }
    break;
   }
  }
 }
 if (now_ms >= c->last_send_ms + 250ULL) {
  send_req(c, X2D_MTA_CMD_STATUS, 0u, c->desired_proto, NULL, NULL, now_ms);
 }
 if (c->connected && now_ms > c->last_rx_ms + 3000ULL) {
  c->connected = 0;
 }
}
