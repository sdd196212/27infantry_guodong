#ifndef USB_JETSON_H
#define USB_JETSON_H

#include <stdint.h>

#define USB_JETSON_RX_SIZE        22U
#define USB_JETSON_TX_SIZE        16U
#define USB_JETSON_TX_PERIOD_MS   10U
#define USB_JETSON_RX_TIMEOUT_MS 150U

/* 22-byte Jetson command: A5 flags yaw yaw_vel pitch pitch_vel 0D 0A CRC.
 * Float32 little endian; angles rad, rates rad/s, same coordinates as feedback.
 * CRC16-USB (A001, init/xorout FFFF), HIGH byte first as in host crc.cpp.
 * flags bit7 is retained only; this link does not authorize firing.
 * Single writer: USB task clears online before publishing, sets it last.
 * Higher-priority gimbal task can then consume all four floats coherently.
 * Other readers need their own snapshot synchronization. */
typedef struct {
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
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
    uint16_t rx_crc_received;
    uint16_t rx_crc_computed;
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
