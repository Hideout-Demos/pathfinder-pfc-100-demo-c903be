#include "command.h"

#include "config.h"
#include "frame.h"
#include "mode_manager.h"
#include "scheduler.h"
#include "sha256.h"
#include "../hal/hal.h"
#include "../subsystems/fcs.h"
#include "../subsystems/power.h"

#include <stdio.h>
#include <string.h>

#define DEFERRED_MAX 32
#define HDR_LEN       7
#define PAYLOAD_HDR  17

typedef struct {
    uint64_t exec_us;
    uint16_t seq;
    uint64_t counter;
    size_t   payload_len;
    uint8_t  payload[PFC_MAX_PAYLOAD];
} deferred_t;

static uint8_t    g_rx[PFC_RXBUF_SZ];
static size_t     g_rx_len = 0;
static uint64_t   g_last_counter = 0;
static uint32_t   g_fault_count = 0;
static uint64_t   g_diag_until_us = 0;
static uint16_t   g_ack_seq = 0;
static deferred_t g_deferred[DEFERRED_MAX];
static size_t     g_deferred_n = 0;

uint64_t cmd_last_counter(void) { return g_last_counter; }
uint32_t cmd_fault_count(void)  { return g_fault_count; }
bool     cmd_diag_active(uint64_t mono_us) { return mono_us < g_diag_until_us; }

void cmd_init(void) {
    g_rx_len = 0;
    g_last_counter = 0;
    g_fault_count = 0;
    g_diag_until_us = 0;
    g_ack_seq = 0;
    g_deferred_n = 0;
}

static uint16_t rd_u16(const uint8_t *p) { return ((uint16_t)p[0] << 8) | p[1]; }
static uint64_t rd_u64(const uint8_t *p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; i++) v = (v << 8) | p[i];
    return v;
}
static uint32_t rd_u32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

static void send_ack(uint16_t cmd_seq, uint64_t counter, uint8_t status) {
    uint8_t p[11];
    p[0] = (uint8_t)(cmd_seq >> 8);
    p[1] = (uint8_t)(cmd_seq & 0xff);
    for (int i = 7; i >= 0; i--) { p[2 + i] = (uint8_t)(counter & 0xff); counter >>= 8; }
    p[10] = status;
    frame_send(FRAME_TYPE_ACK, g_ack_seq++, p, sizeof(p));
}

static uint8_t execute(uint8_t cmd_id, const uint8_t *args, size_t args_len, uint64_t mono_us) {
    switch (cmd_id) {
        case CMD_NOP:
            return ACK_OK;
        case CMD_SET_MODE: {
            if (args_len < 1) return ACK_INVALID;
            if (!mode_request((pfc_mode_t)args[0], true)) return ACK_REJECTED;
            return ACK_OK;
        }
        case CMD_REQUEST_TLM:
            sched_request_tlm();
            return ACK_OK;
        case CMD_PWR_INJECT_OVERCURRENT: {
            if (args_len < 1) return ACK_INVALID;
            if (!pwr_inject_overcurrent(args[0], mono_us)) return ACK_INVALID;
            return ACK_OK;
        }
        case CMD_PWR_SET_SOC: {
            if (args_len < 1 || args[0] > 100) return ACK_INVALID;
            pwr_set_soc(args[0]);
            return ACK_OK;
        }
        case CMD_INJECT_FAULT:
            g_fault_count++;
            return ACK_OK;
        case CMD_SET_DIAG_MODE: {
            if (args_len < 5) return ACK_INVALID;
            uint8_t on = args[0];
            uint32_t timeout_s = rd_u32(args + 1);
            g_diag_until_us = on ? (mono_us + (uint64_t)timeout_s * 1000000ULL) : 0;
            return ACK_OK;
        }
        case CMD_EXIT_FAILSAFE:
            return mode_exit_failsafe() ? ACK_OK : ACK_REJECTED;
        case CMD_FCS_SET_RATE: {
            if (args_len < 4) return ACK_INVALID;
            int32_t mdps = (int32_t)rd_u32(args);
            fcs_inject_body_rate(mdps);
            return ACK_OK;
        }
        case CMD_FCS_REORIENT: {
            if (args_len < 4) return ACK_INVALID;
            int32_t mdeg = (int32_t)rd_u32(args);
            fcs_cmd_reorient(mdeg);
            return ACK_OK;
        }
        case CMD_FCS_SET_MOTOR: {
            if (args_len < 5) return ACK_INVALID;
            uint8_t motor = args[0];
            int32_t mnms = (int32_t)rd_u32(args + 1);
            return fcs_inject_motor(motor, mnms) ? ACK_OK : ACK_INVALID;
        }
        case CMD_FCS_HOLD:
            fcs_cmd_hold();
            return ACK_OK;
        default:
            return ACK_INVALID;
    }
}

static void insert_deferred(const deferred_t *d) {
    if (g_deferred_n >= DEFERRED_MAX) return;
    size_t i = g_deferred_n;
    while (i > 0 && g_deferred[i - 1].exec_us > d->exec_us) {
        g_deferred[i] = g_deferred[i - 1];
        i--;
    }
    g_deferred[i] = *d;
    g_deferred_n++;
}

void cmd_dispatch_due(uint64_t utc_us) {
    uint64_t mono_us = hal_mono_us();
    while (g_deferred_n > 0 && g_deferred[0].exec_us <= utc_us) {
        deferred_t d = g_deferred[0];
        for (size_t i = 1; i < g_deferred_n; i++) g_deferred[i - 1] = g_deferred[i];
        g_deferred_n--;
        const uint8_t *args = d.payload + PAYLOAD_HDR;
        size_t args_len = d.payload_len - PAYLOAD_HDR;
        uint8_t cmd_id = d.payload[0];
        uint8_t status = execute(cmd_id, args, args_len, mono_us);
        send_ack(d.seq, d.counter, status);
    }
}

static void handle_frame(uint16_t seq, const uint8_t *pkt, size_t pkt_len) {
    size_t payload_len = pkt_len - PFC_HMAC_LEN - HDR_LEN;
    const uint8_t *payload = pkt + HDR_LEN;
    const uint8_t *mac     = pkt + HDR_LEN + payload_len;

    uint8_t expect[SHA256_DIGEST_SIZE];
    hmac_sha256(PFC_HMAC_KEY, sizeof(PFC_HMAC_KEY),
                pkt, HDR_LEN + payload_len, expect);
    int diff = 0;
    for (int i = 0; i < SHA256_DIGEST_SIZE; i++) diff |= expect[i] ^ mac[i];
    if (diff != 0) { send_ack(seq, 0, ACK_AUTH_FAIL); return; }

    if (payload_len < PAYLOAD_HDR) { send_ack(seq, 0, ACK_INVALID); return; }
    uint8_t  cmd_id  = payload[0];
    uint64_t counter = rd_u64(payload + 1);
    uint64_t exec_us = rd_u64(payload + 9);

    if (counter <= g_last_counter) { send_ack(seq, counter, ACK_REPLAY); return; }
    g_last_counter = counter;

    if (!mode_commandable() && cmd_id != CMD_NOP && cmd_id != CMD_REQUEST_TLM) {
        send_ack(seq, counter, ACK_REJECTED);
        return;
    }

    uint64_t utc_now = hal_utc_us();
    if (exec_us != 0 && exec_us > utc_now) {
        deferred_t d = { .exec_us = exec_us, .seq = seq, .counter = counter,
                         .payload_len = payload_len };
        memcpy(d.payload, payload, payload_len);
        insert_deferred(&d);
        send_ack(seq, counter, ACK_OK);
        return;
    }

    uint8_t status = execute(cmd_id, payload + PAYLOAD_HDR, payload_len - PAYLOAD_HDR,
                             hal_mono_us());
    send_ack(seq, counter, status);
}

void cmd_ingest(const uint8_t *bytes, size_t len) {
    if (g_rx_len + len > sizeof(g_rx)) { g_rx_len = 0; return; }
    memcpy(g_rx + g_rx_len, bytes, len);
    g_rx_len += len;

    size_t off = 0;
    while (off + HDR_LEN <= g_rx_len) {
        if (g_rx[off] != PFC_FRAME_MAGIC0 || g_rx[off + 1] != PFC_FRAME_MAGIC1) {
            off++;
            continue;
        }
        uint8_t  type = g_rx[off + 2];
        uint16_t seq  = rd_u16(g_rx + off + 3);
        uint16_t plen = rd_u16(g_rx + off + 5);
        if (plen > PFC_MAX_PAYLOAD) { off++; continue; }
        size_t need = HDR_LEN + plen + (type == FRAME_TYPE_CMD ? PFC_HMAC_LEN : 0);
        if (off + need > g_rx_len) break;
        if (type == FRAME_TYPE_CMD) {
            handle_frame(seq, g_rx + off, need);
        }
        off += need;
    }
    if (off > 0) {
        memmove(g_rx, g_rx + off, g_rx_len - off);
        g_rx_len -= off;
    }
}
