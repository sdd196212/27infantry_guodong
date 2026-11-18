#ifndef USB_JETSON_H
#define USB_JETSON_H

#include <stdint.h>

#define USB_JETSON_RX_SIZE        14U
#define USB_JETSON_TX_SIZE        16U
#define USB_JETSON_TX_PERIOD_MS   10U
#define USB_JETSON_RX_TIMEOUT_MS 150U

/* Host yaw/pitch are relative angular errors in radians, preserved here.
 * Gimbal control runs yaw / negated pitch errors through vision PIDs, then
 * adds their corrections to current absolute angles.
 * flags bit 7 is retained as raw data only; tracking is bit 0.
 * Single writer: USB task, which clears online before publishing and sets it
 * last. The higher-priority gimbal task reads only online, fresh tracked frames.
 * Other/lower-priority readers must provide their own snapshot synchronization. */
typedef struct {
    float yaw;
    float pitch;
    uint32_t last_rx_ms;
    uint32_t frame_seq; /* Increments on every valid frame, even within one ms. */
    uint8_t flags;
    uint8_t tracking;
    uint8_t id;
    uint8_t armors_num;
    uint8_t online;
} usb_jetson_rx_t;

typedef struct {
    uint32_t input_bytes;
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t tail_errors;
    uint32_t nonfinite_errors;
    uint32_t discarded_bytes;
    uint32_t stream_resets;
    uint32_t tx_frames;
    uint32_t tx_busy;
    uint32_t tx_unavailable;
    uint32_t text_suppressed;
} usb_jetson_debug_t;

extern volatile usb_jetson_rx_t usb_jetson_rx;
extern volatile usb_jetson_debug_t usb_jetson_debug;

void usb_jetson_init(void);
void usb_jetson_reset_stream(void);
void usb_jetson_receive(const uint8_t *data, uint32_t length, uint32_t now_ms);
void usb_jetson_poll(uint32_t now_ms);
void usb_jetson_encode_feedback(uint8_t out[USB_JETSON_TX_SIZE], uint8_t flags,
                               float speed, float yaw, float pitch);

#endif
