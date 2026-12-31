/* X2D 100C: Standalone AirDrop Share CLI & Daemon Prototype (x2d-airdrop).
 *
 * Subcommands:
 *   x2d-airdrop ble-wake [--duration <sec>] [--nearby] [--sock <path>]
 *   x2d-airdrop discover [--iface <ifname>] [--timeout <ms>]
 *   x2d-airdrop send --host <ip6_or_ip4> [--port <8770>] [--iface <ifname>]
 *                    [--name <sender_name>] [--plain] <file1> [file2 ...]
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "x2d_airdrop_ble.h"
#include "x2d_airdrop_bplist.h"
#include "x2d_airdrop_client.h"
#include "x2d_airdrop_dvzip.h"
#include "x2d_airdrop_mdns.h"

static volatile sig_atomic_t g_stop = 0;

static void on_sigint(int sig) {
    (void)sig;
    g_stop = 1;
}

static void print_usage(const char *prog) {
    fprintf(stderr,
            "Usage:\n"
            "  %s ble-wake [--duration <sec>] [--nearby] [--sock <path>]\n"
            "  %s discover [--iface <ifname>] [--timeout <ms>]\n"
            "  %s send --host <ip> [--port <8770>] [--iface <ifname>] [--name <sender>] [--plain] <files...>\n",
            prog, prog, prog);
}

static int cmd_ble_wake(int argc, char **argv) {
    int duration = 10;
    int use_nearby = 0;
    const char *sock = X2D_AIRDROP_BSA_SOCKET_PATH;
    const char *log_path = NULL;

    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            duration = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--nearby") == 0) {
            use_nearby = 1;
        } else if (strcmp(argv[i], "--sock") == 0 && i + 1 < argc) {
            sock = argv[++i];
        } else if (strcmp(argv[i], "--log") == 0 && i + 1 < argc) {
            log_path = argv[++i];
        }
    }
    if (log_path) {
        FILE *lf = fopen(log_path, "w");
        if (lf) {
            dup2(fileno(lf), STDOUT_FILENO);
            dup2(fileno(lf), STDERR_FILENO);
            fclose(lf);
            setvbuf(stdout, NULL, _IOLBF, 0);
            setvbuf(stderr, NULL, _IOLBF, 0);
        }
    }
    if (duration < 1) duration = 1;
    if (duration > 300) duration = 300;

    printf("[x2d-airdrop] Starting Apple %s BLE wake beacon via %s (%ds)...\n",
           use_nearby ? "NearbyInfo (0x10)" : "AirDrop (0x05)", sock, duration);
    int rc = x2d_airdrop_ble_start_wake(sock, use_nearby);
    if (rc != 0) {
        fprintf(stderr, "[x2d-airdrop] ble-wake start failed: rc=%d errno=%d\n", rc, errno);
        return 1;
    }
    printf("[x2d-airdrop] BSA_DM_SET_CONFIG confirmed (status=0). Advertising...\n");

    for (int s = 0; s < duration && !g_stop; ++s) {
        sleep(1);
    }

    int stop_rc = x2d_airdrop_ble_stop_wake(sock);
    printf("[x2d-airdrop] Stopped BLE wake beacon (status=%d).\n", stop_rc);
    return 0;
}

static int cmd_discover(int argc, char **argv) {
    const char *ifname = "awdl0";
    int timeout_ms = 3000;

    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--iface") == 0 && i + 1 < argc) {
            ifname = argv[++i];
        } else if (strcmp(argv[i], "--timeout") == 0 && i + 1 < argc) {
            timeout_ms = atoi(argv[++i]);
        }
    }

    struct X2dAirDropPeer peers[16];
    int n = x2d_airdrop_mdns_discover_ipv6(ifname, timeout_ms, peers, 16u);
    if (n < 0) {
        fprintf(stderr, "[x2d-airdrop] mDNS discover failed on %s: rc=%d\n", ifname, n);
        return 1;
    }
    printf("[x2d-airdrop] Discovered %d AirDrop peer(s) on %s:\n", n, ifname);
    for (int i = 0; i < n; ++i) {
        char ip6[INET6_ADDRSTRLEN] = "none";
        if (peers[i].has_ipv6) inet_ntop(AF_INET6, peers[i].ipv6, ip6, sizeof(ip6));
        printf("  [%d] %s -> %s:%u (ip6=%s, flags=%u)\n",
               i + 1, peers[i].instance, peers[i].target,
               (unsigned)peers[i].port, ip6, (unsigned)peers[i].flags);
    }
    return 0;
}

static int cmd_send(int argc, char **argv) {
    const char *host = NULL;
    const char *ifname = NULL;
    const char *sender_name = "Hasselblad X2D 100C";
    uint16_t port = 8770u;
    int use_tls = 1;
    const char *files[32];
    size_t nfiles = 0;

    for (int i = 2; i < argc; ++i) {
        if (strcmp(argv[i], "--host") == 0 && i + 1 < argc) {
            host = argv[++i];
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = (uint16_t)atoi(argv[++i]);
        } else if (strcmp(argv[i], "--iface") == 0 && i + 1 < argc) {
            ifname = argv[++i];
        } else if (strcmp(argv[i], "--name") == 0 && i + 1 < argc) {
            sender_name = argv[++i];
        } else if (strcmp(argv[i], "--plain") == 0) {
            use_tls = 0;
        } else if (argv[i][0] != '-' && nfiles < 32u) {
            files[nfiles++] = argv[i];
        }
    }
    if (!host || nfiles == 0u) {
        print_usage(argv[0]);
        return 2;
    }

    printf("[x2d-airdrop] Sending %zu file(s) to %s:%u (%s)...\n",
           nfiles, host, (unsigned)port, use_tls ? "TLS" : "PLAIN");
    struct X2dAirDropSendResult res;
    int rc = x2d_airdrop_send_files(host, port, ifname, sender_name, files, nfiles, use_tls, &res);
    printf("[x2d-airdrop] Result rc=%d | Discover=%d (%s / %s) | Ask=%d | Upload=%d (%llu B wire)\n",
           rc, res.discover_http,
           res.receiver_name[0] ? res.receiver_name : "-",
           res.receiver_model[0] ? res.receiver_model : "-",
           res.ask_http, res.upload_http,
           (unsigned long long)res.uploaded_wire_bytes);
    return rc == 0 ? 0 : 1;
}

int main(int argc, char **argv) {
    signal(SIGINT, on_sigint);
    signal(SIGTERM, on_sigint);
    if (argc < 2) {
        print_usage(argv[0]);
        return 2;
    }
    if (strcmp(argv[1], "ble-wake") == 0) return cmd_ble_wake(argc, argv);
    if (strcmp(argv[1], "discover") == 0) return cmd_discover(argc, argv);
    if (strcmp(argv[1], "send") == 0) return cmd_send(argc, argv);
    print_usage(argv[0]);
    return 2;
}
