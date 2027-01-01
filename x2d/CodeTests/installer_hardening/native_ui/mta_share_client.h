#pragma once
#include <stdint.h>
#include "x2d_mta_ipc.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
 int fd;
 uint32_t seq;
 uint64_t last_send_ms;
 uint64_t last_rx_ms;
 int active;
 int connected;
 uint8_t desired_proto;
 struct X2dMtaIpcResp resp;
} X2dMtaClient;

void x2d_mta_client_init(X2dMtaClient* c);
void x2d_mta_client_close(X2dMtaClient* c);
int  x2d_mta_client_start_scan(X2dMtaClient* c, uint8_t proto, const char* photo_ref, uint64_t now_ms);
int  x2d_mta_client_send(X2dMtaClient* c, uint8_t proto, const uint8_t bda[6], const char* photo_ref, int prefer_raw, uint64_t now_ms);
int  x2d_mta_client_stop(X2dMtaClient* c, int restore_ap, uint64_t now_ms);
void x2d_mta_client_poll(X2dMtaClient* c, uint64_t now_ms);
#ifdef __cplusplus
}
#endif
