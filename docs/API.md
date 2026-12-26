# API guide

Include `dmx_ft232.h` and link the CMake target `dmx_ft232`. The [header](../include/dmx_ft232.h) defines the full ABI. Python raises `DmxError` with a numeric `code` for native failures.

| C | Python | Use |
| --- | --- | --- |
| dmx_create | Dmx(port, channel_count) | Allocate 1–512 channels. Opening the port waits until start. |
| dmx_set_rts_mode | set_rts_mode(mode) | Set RTS before starting. 0 is low and 1 is high. |
| dmx_min_frame_interval_us | min_frame_interval_us() | Calculate the minimum period for a Break and MAB. |
| dmx_set_timing | set_timing(break_us, mab_us, frame_interval_us) | Request timing in microseconds. |
| dmx_start | start() | Open the port and start transmission. |
| dmx_set_channel | set_channel(ch, value) | Channels start at 1. Values range from 0 to 255. |
| dmx_set_channels | set_channels(start_ch, values) | Write a contiguous range. |
| dmx_set_paused | set_paused(paused) | Suspend or resume output. |
| dmx_blackout | blackout() | Clear the buffer. Transmission must be active to send it. |
| dmx_get_stats | stats() | Frames sent and transmit errors. |
| dmx_get_link_status | link_status() | State, reconnects and milliseconds since success. Python returns None for unknown age. |
| dmx_get_timing_stats | timing_stats() | Last period, minimum period and last Break + MAB call duration in µs. Python returns None for an unmeasured minimum. |
| dmx_stop_with_blackout | stop_with_blackout(frames=3) | Request zero frames before stopping. I/O failure can leave delivery unconfirmed. |
| dmx_stop | stop() | Stop without requesting blackout. |
| dmx_last_error | last_error() | Read diagnostic text. |
| dmx_version | version | Library version string. |
| dmx_destroy | close() | Stop and free the context. |

Use one owner for lifecycle operations. Finish concurrent calls before destroying the context. Python context management closes the handle on exit. Call start explicitly. Use stop_with_blackout before close when required.

Set `DMX_NO_BANNER=1` before the first context to suppress the one-time stderr notice.
