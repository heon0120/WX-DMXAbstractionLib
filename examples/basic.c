/* SPDX-License-Identifier: GPL-3.0-only */
#include "dmx_ft232.h"
#include <stdio.h>

int main(int argc, char **argv)
{
    if (argc != 2) {
        fprintf(stderr, "Usage: %s PORT\n", argv[0]);
        return 2;
    }
    dmx_context_t *ctx = dmx_create(argv[1], 512);
    int rc = ctx ? dmx_set_channel(ctx, 1, 32) : DMX_ERR_INVALID_ARG;
    if (rc == DMX_OK) rc = dmx_start(ctx);
    if (rc == DMX_OK) {
        puts("Transmitting. Press Enter to send blackout and stop.");
        (void)getchar();
        rc = dmx_stop_with_blackout(ctx, 3);
    }
    if (rc != DMX_OK) {
        char error[512];
        dmx_last_error(ctx, error, sizeof error);
        fprintf(stderr, "DMX error %d: %s\n", rc, error);
    }
    dmx_destroy(ctx);
    return rc == DMX_OK ? 0 : 1;
}
