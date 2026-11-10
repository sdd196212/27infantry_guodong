#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "usb_jetson.h"
#include "fixtures.h"

int main(void)
{
    uint8_t tx[16], joined[42], bad[14];
    unsigned split, i;
    usb_jetson_init();
    /* Wrong CRC order or float offsets must fail the host fixture comparison. */
    usb_jetson_encode_feedback(tx, 1, 0.0f, 1.0f, -0.25f);
    assert(memcmp(tx, host_tx, sizeof(tx)) == 0);
    for (split = 1; split < sizeof(host_rx); ++split) {
        usb_jetson_init();
        usb_jetson_receive(host_rx, split, 10);
        assert(usb_jetson_debug.valid_frames == 0);
        usb_jetson_receive(host_rx + split, sizeof(host_rx) - split, 11);
        assert(usb_jetson_debug.valid_frames == 1);
        assert(usb_jetson_rx.online && usb_jetson_rx.last_rx_ms == 11);
        assert(usb_jetson_rx.flags == 0xc7 && usb_jetson_rx.tracking == 1);
        assert(usb_jetson_rx.id == 3 && usb_jetson_rx.armors_num == 4);
        assert(usb_jetson_rx.yaw == 1.0f && usb_jetson_rx.pitch == -0.25f);
    }
    usb_jetson_init();
    for (i = 0; i < 3; ++i) memcpy(joined + 14 * i, host_rx, 14);
    usb_jetson_receive(joined, sizeof(joined), 20);
    assert(usb_jetson_debug.valid_frames == 3);
    usb_jetson_receive(host_embedded, sizeof(host_embedded), 21);
    assert(usb_jetson_debug.valid_frames == 4);
    memcpy(bad, host_rx, 14); bad[12] ^= 1;
    usb_jetson_receive(bad, 14, 22);
    usb_jetson_receive(host_rx, 14, 23);
    assert(usb_jetson_debug.crc_errors == 1);
    assert(usb_jetson_debug.valid_frames == 5);
    memcpy(bad, host_rx, 14); bad[10] = 0;
    usb_jetson_receive(bad, 14, 24);
    usb_jetson_receive(host_rx, 14, 25);
    assert(usb_jetson_debug.tail_errors == 1);
    assert(usb_jetson_debug.valid_frames == 6);
    usb_jetson_receive(host_nan, 14, 26);
    assert(usb_jetson_debug.nonfinite_errors == 1);
    assert(usb_jetson_rx.last_rx_ms == 25 && usb_jetson_rx.yaw == 1.0f);
    /* A missing byte followed by a good frame must resynchronize. */
    usb_jetson_receive(host_rx, 13, 27);
    usb_jetson_receive(host_rx, 14, 28);
    assert(usb_jetson_debug.valid_frames == 7);
    usb_jetson_poll(28 + USB_JETSON_RX_TIMEOUT_MS);
    assert(!usb_jetson_rx.online);
    usb_jetson_receive(host_rx, 7, 200);
    usb_jetson_reset_stream();
    usb_jetson_receive(host_rx + 7, 7, 201);
    assert(usb_jetson_debug.valid_frames == 7);
    usb_jetson_receive(host_rx, 14, 202);
    assert(usb_jetson_rx.online && usb_jetson_debug.valid_frames == 8);
    usb_jetson_init();
    usb_jetson_receive(host_rx, 7, 1);
    usb_jetson_receive(host_rx + 7, 7, 1 + USB_JETSON_RX_TIMEOUT_MS);
    assert(usb_jetson_debug.valid_frames == 0);
    usb_jetson_receive(host_rx, 14, UINT32_MAX - 20);
    usb_jetson_poll(10);
    assert(usb_jetson_rx.online);
    usb_jetson_poll(USB_JETSON_RX_TIMEOUT_MS);
    assert(!usb_jetson_rx.online);
    puts("PASS: host fixtures, every split, coalescing, resync, markers, NaN, timeout, tick wrap");
    return 0;
}
