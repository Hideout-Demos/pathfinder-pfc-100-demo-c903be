#include "hal.h"

#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

static int g_listen_fd = -1;
static int g_client_fd = -1;

uint64_t hal_mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

uint64_t hal_utc_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

void hal_sleep_us(uint64_t us) {
    struct timespec ts = { .tv_sec = (time_t)(us / 1000000ULL),
                           .tv_nsec = (long)((us % 1000000ULL) * 1000ULL) };
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) { }
}

static int set_nonblock(int fd) {
    int fl = fcntl(fd, F_GETFL, 0);
    return fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}

int hal_io_open(uint16_t port) {
    g_listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (g_listen_fd < 0) return -1;
    int one = 1;
    setsockopt(g_listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr = { .sin_family = AF_INET, .sin_port = htons(port) };
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(g_listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) return -1;
    if (listen(g_listen_fd, 1) < 0) return -1;
    set_nonblock(g_listen_fd);
    return 0;
}

void hal_io_close(void) {
    if (g_client_fd >= 0) close(g_client_fd);
    if (g_listen_fd >= 0) close(g_listen_fd);
    g_client_fd = g_listen_fd = -1;
}

static void accept_if_needed(void) {
    if (g_client_fd >= 0 || g_listen_fd < 0) return;
    int fd = accept(g_listen_fd, NULL, NULL);
    if (fd < 0) return;
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    set_nonblock(fd);
    g_client_fd = fd;
}

bool hal_io_connected(void) {
    accept_if_needed();
    return g_client_fd >= 0;
}

int hal_io_recv(uint8_t *buf, size_t cap, size_t *out_len) {
    accept_if_needed();
    *out_len = 0;
    if (g_client_fd < 0) return 0;
    ssize_t n = recv(g_client_fd, buf, cap, 0);
    if (n > 0) { *out_len = (size_t)n; return 0; }
    if (n == 0) { close(g_client_fd); g_client_fd = -1; return 0; }
    if (errno == EAGAIN || errno == EWOULDBLOCK) return 0;
    close(g_client_fd); g_client_fd = -1;
    return -1;
}

int hal_io_send(const uint8_t *buf, size_t len) {
    if (g_client_fd < 0) return -1;
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(g_client_fd, buf + sent, len - sent, 0);
        if (n > 0) { sent += (size_t)n; continue; }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) { hal_sleep_us(1000); continue; }
        close(g_client_fd); g_client_fd = -1;
        return -1;
    }
    return 0;
}
