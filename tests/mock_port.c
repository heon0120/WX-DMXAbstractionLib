/* SPDX-License-Identifier: GPL-3.0-only */
#include "mock_port.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

struct hal_port { int id; };
hal_mutex_t *mock_lock;
static int fail_write, fail_open;
ev_t g_ev[200000];
int g_nev, g_opens, g_closes;
uint8_t g_last_frame[513];
size_t g_last_len;

void mock_fail(int write_error, int open_error)
{
    hal_mutex_lock(mock_lock);
    fail_write = write_error;
    fail_open = open_error;
    hal_mutex_unlock(mock_lock);
}

/* Only the sender appends events. Tests inspect them after stop joins it. */
static void record_event(int kind)
{
    if (g_nev >= (int)(sizeof g_ev / sizeof *g_ev)) abort();
    g_ev[g_nev].kind = kind;
    g_ev[g_nev++].t = hal_now_us();
}

int hal_port_open(const char *name, int rts, hal_port_t **port, char *err, size_t len)
{
    (void)name;
    (void)rts;
    hal_mutex_lock(mock_lock);
    int fail = fail_open;
    hal_mutex_unlock(mock_lock);
    if (fail || !(*port = calloc(1, sizeof **port))) {
        snprintf(err, len, "mock open failure");
        return -1;
    }
    ++g_opens;
    return 0;
}

void hal_port_close(hal_port_t *port)
{
    if (port) {
        free(port);
        ++g_closes;
    }
}

int hal_port_send_break(hal_port_t *port, uint32_t b, uint32_t m, char *err, size_t len)
{
    (void)port;
    (void)err;
    (void)len;
    record_event(1);
    hal_delay_us(b + m);
    return 0;
}

int hal_port_write(hal_port_t *port, const uint8_t *data, size_t n, char *err, size_t len)
{
    (void)port;
    hal_mutex_lock(mock_lock);
    int fail = fail_write;
    hal_mutex_unlock(mock_lock);
    if (fail || n > sizeof g_last_frame) {
        snprintf(err, len, "mock write failure");
        return -1;
    }
    record_event(2);
    memcpy(g_last_frame, data, n);
    g_last_len = n;
    hal_delay_us((uint32_t)n * 44);
    return 0;
}

void hal_port_purge_tx(hal_port_t *port) { (void)port; }
uint32_t hal_tx_margin_us(void) { return 2000; }
