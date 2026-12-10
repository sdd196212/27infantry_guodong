#include "usb_jetson.h"
#include <string.h>
#include <float.h>

typedef char usb_float_size_check[(sizeof(float) == 4 && FLT_RADIX == 2 &&
                                  FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128) ? 1 : -1];

volatile usb_jetson_rx_t usb_jetson_rx;
volatile usb_jetson_debug_t usb_jetson_debug;
static uint8_t frame[USB_JETSON_RX_SIZE];
static uint8_t used;
static uint32_t last_byte_ms;

/* Matches the supplied host crc.cpp: reflected 0x8005, init/xorout FFFF.
 * Feedback CRC bytes are HIGH first; RX accepts both orders like the working driver.
 * This is NOT the referee protocol's table-based CRC. */
static uint16_t crc16_usb(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xffffU;
    uint32_t i;
    uint8_t bit;
    for (i = 0; i < length; ++i) {
        crc ^= data[i];
        for (bit = 0; bit < 8; ++bit)
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0xa001U) : (uint16_t)(crc >> 1);
    }
    return (uint16_t)(crc ^ 0xffffU);
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void write_float_le(uint8_t *p, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, 4);
    p[0] = (uint8_t)bits;
    p[1] = (uint8_t)(bits >> 8);
    p[2] = (uint8_t)(bits >> 16);
    p[3] = (uint8_t)(bits >> 24);
}

void usb_jetson_init(void)
{
    const usb_jetson_rx_t empty_rx = {0};
    const usb_jetson_debug_t empty_debug = {0};
    usb_jetson_rx = empty_rx;
    usb_jetson_debug = empty_debug;
    used = 0;
    last_byte_ms = 0;
}

void usb_jetson_reset_stream(void)
{
    used = 0;
    usb_jetson_rx.online = 0;
    ++usb_jetson_debug.stream_resets;
}

void usb_jetson_poll(uint32_t now_ms)
{
    if ((uint32_t)(now_ms - usb_jetson_rx.last_rx_ms) >= USB_JETSON_RX_TIMEOUT_MS)
        usb_jetson_rx.online = 0;
    if (used && (uint32_t)(now_ms - last_byte_ms) >= USB_JETSON_RX_TIMEOUT_MS)
        used = 0;
}

void usb_jetson_receive(const uint8_t *data, uint32_t length, uint32_t now_ms)
{
    uint32_t i, yaw_bits, yaw_vel_bits, pitch_bits, pitch_vel_bits;
    uint16_t crc, crc_received_low;
    uint8_t j;
    float yaw, yaw_vel, pitch, pitch_vel;
    usb_jetson_poll(now_ms);
    if (data == 0) return;
    for (i = 0; i < length; ++i) {
        ++usb_jetson_debug.input_bytes;
        last_byte_ms = now_ms;
        if (!used && data[i] != 0xa5U) {
            ++usb_jetson_debug.discarded_bytes;
            continue;
        }
        frame[used++] = data[i];
        if (used < USB_JETSON_RX_SIZE) continue;
        crc = crc16_usb(frame, USB_JETSON_RX_SIZE - 2U);
        for (j = 0; j < USB_JETSON_RX_SIZE; ++j)
            usb_jetson_debug.rx_last_frame[j] = frame[j];
        usb_jetson_debug.rx_last_ok = 0U;
        usb_jetson_debug.rx_crc_order = 0U;
        usb_jetson_debug.rx_crc_computed = crc;
        usb_jetson_debug.rx_crc_received = (uint16_t)(((uint16_t)frame[20] << 8) | frame[21]);
        crc_received_low = (uint16_t)(((uint16_t)frame[21] << 8) | frame[20]);
        if (frame[18] != 0x0dU || frame[19] != 0x0aU) {
            ++usb_jetson_debug.tail_errors;
        } else if (crc != usb_jetson_debug.rx_crc_received && crc != crc_received_low) {
            ++usb_jetson_debug.crc_errors;
        } else {
            usb_jetson_debug.rx_crc_order = crc == usb_jetson_debug.rx_crc_received ? 1U : 2U;
            yaw_bits = read_u32_le(frame + 2);
            yaw_vel_bits = read_u32_le(frame + 6);
            pitch_bits = read_u32_le(frame + 10);
            pitch_vel_bits = read_u32_le(frame + 14);
            /* IEEE754 magnitude 0x49742400 is 1e6f. Match vision_float_ok
             * in the working driver: reject NaN, Inf and finite outliers. */
            if ((yaw_bits & 0x7fffffffU) >= 0x49742400U ||
                (yaw_vel_bits & 0x7fffffffU) >= 0x49742400U ||
                (pitch_bits & 0x7fffffffU) >= 0x49742400U ||
                (pitch_vel_bits & 0x7fffffffU) >= 0x49742400U) {
                ++usb_jetson_debug.nonfinite_errors;
            } else {
                memcpy(&yaw, &yaw_bits, 4);
                memcpy(&yaw_vel, &yaw_vel_bits, 4);
                memcpy(&pitch, &pitch_bits, 4);
                memcpy(&pitch_vel, &pitch_vel_bits, 4);
                /* Invalidate before publication: the higher-priority gimbal
                 * task must never consume angles from two different frames. */
                usb_jetson_rx.online = 0;
                usb_jetson_rx.yaw = yaw;
                usb_jetson_rx.yaw_vel = yaw_vel;
                usb_jetson_rx.pitch = pitch;
                usb_jetson_rx.pitch_vel = pitch_vel;
                usb_jetson_rx.flags = frame[1];
                usb_jetson_rx.tracking = frame[1] & 1U;
                usb_jetson_rx.id = (frame[1] >> 1) & 7U;
                usb_jetson_rx.armors_num = (frame[1] >> 4) & 7U;
                usb_jetson_rx.last_rx_ms = now_ms;
                ++usb_jetson_rx.frame_seq;
                usb_jetson_rx.online = 1;
                ++usb_jetson_debug.valid_frames;
                usb_jetson_debug.rx_last_ok = 1U;
                if (usb_jetson_debug.rx_crc_order == 2U)
                    ++usb_jetson_debug.rx_crc_low_first_frames;
            }
            used = 0;
            continue;
        }
        /* Bad candidate: retain the suffix beginning at the next header. */
        do {
            --used;
            memmove(frame, frame + 1, used);
            ++usb_jetson_debug.discarded_bytes;
        } while (used && frame[0] != 0xa5U);
    }
}

void usb_jetson_encode_feedback(uint8_t out[USB_JETSON_TX_SIZE], uint8_t flags,
                               float speed, float yaw, float pitch)
{
    uint16_t crc;
    uint8_t i;
    out[0] = 0x5aU;
    out[1] = flags & 3U;
    write_float_le(out + 2, speed);
    write_float_le(out + 6, yaw);
    write_float_le(out + 10, pitch);
    crc = crc16_usb(out, USB_JETSON_TX_SIZE - 2U);
    out[14] = (uint8_t)(crc >> 8);
    out[15] = (uint8_t)crc;
    usb_jetson_debug.tx_crc = crc;
    for (i = 0; i < USB_JETSON_TX_SIZE; ++i)
        usb_jetson_debug.tx_last_frame[i] = out[i];
}
