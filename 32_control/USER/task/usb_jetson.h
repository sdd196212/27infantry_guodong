#ifndef USB_JETSON_H
#define USB_JETSON_H

#include <stdint.h>

#define USB_JETSON_RX_SIZE        22U
#define USB_JETSON_TX_SIZE        16U
#define USB_JETSON_TX_PERIOD_MS   10U
#define USB_JETSON_RX_TIMEOUT_MS 150U

/* 22-byte Jetson command: A5 flags yaw yaw_vel pitch pitch_vel 0D 0A CRC.
 * Float32 little endian; yaw/pitch are relative errors (left/nose-up positive).
 * Rates are rad/s with the same sign as their corresponding error angles.
 * CRC16-USB (A001, init/xorout FFFF). RX accepts either byte order like the
 * working driver; feedback TX remains HIGH byte first.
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
    uint32_t rx_crc_low_first_frames;
    uint8_t rx_crc_order; /* 0=no CRC match, 1=high first, 2=low first. */
    uint8_t rx_last_ok;   /* CRC, tail and all floats passed for last candidate. */
    uint8_t rx_last_frame[USB_JETSON_RX_SIZE];
    uint16_t tx_crc;
    uint8_t tx_last_frame[USB_JETSON_TX_SIZE]; /* Last encoded candidate, not completion. */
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
