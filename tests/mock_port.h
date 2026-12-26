/* SPDX-License-Identifier: GPL-3.0-only */
#pragma once
#include "hal.h"

typedef struct { int kind; uint64_t t; } ev_t;
extern ev_t g_ev[200000];
extern int g_nev, g_opens, g_closes;
extern uint8_t g_last_frame[513];
extern size_t g_last_len;
extern hal_mutex_t *mock_lock;
void mock_fail(int write_error, int open_error);
