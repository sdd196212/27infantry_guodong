// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__PACKET_HPP_
#define RM_SERIAL_DRIVER__PACKET_HPP_

#include <algorithm>
#include <cstdint>
#include <vector>
#include <iostream>
#include <iomanip>

namespace rm_serial_driver
{
/*
 * 串口链路：115200 8N1，小端，无字符转义。
 * 所有角度单位为 rad，角速度单位为 rad/s，浮点数均为 IEEE754 float32。
 * 校验均为 CRC16（多项式 0xA001，初值 0xFFFF，结果取反），低字节在前。
 *
 * ============================ 下位机 -> 视觉 ============================
 * ReceivePacket，16 字节
 *   [0]      header        0x5A
 *   [1]      flags         bit0 detect_color(0=红 1=蓝)
 *                         bit1 reset_tracker
 *                         bit2~7 保留
 *   [2..5]   bullet_speed  float   m/s  弹速
 *   [6..9]   gimbal_yaw    float   rad  云台当前 yaw（与视觉 yaw 同向）
 *   [10..13] gimbal_pitch  float   rad  云台当前 pitch（抬头为正）
 *   [14..15] checksum      uint16  前 14 字节的 CRC16
 *
 * ============================ 视觉 -> 下位机 ============================
 * SendPacket，22 字节
 *   [0]      header        0xA5
 *   [1]      flags         bit0 tracking
 *                         bit1~3 id
 *                         bit4~6 armors_num
 *                         bit7   fire
 *   [2..5]   yaw            float   rad   目标瞄准角（角度环设定）
 *   [6..9]   yaw_vel        float   rad/s 云台 yaw 角速度前馈
 *   [10..13] pitch          float   rad   弹道解算后的 pitch（角度环设定）
 *   [14..17] pitch_vel      float   rad/s 云台 pitch 角速度前馈
 *   [18]     end            0x0D
 *   [19]     newline        0x0A
 *   [20..21] checksum       uint16  前 20 字节的 CRC16
 *
 * 角速度前馈使用说明（下位机）：
 *   yaw_vel / pitch_vel 是视觉解算出的瞄准点视线角速度，与 yaw / pitch 同向、
 *   同单位换算关系，可直接乘以前馈系数后叠加到速度环给定：
 *     yaw_target_rate   = yaw_pid_out   + k_ff_yaw   * yaw_vel
 *     pitch_target_rate = pitch_pid_out + k_ff_pitch * pitch_vel
 *   不使用时忽略这两个字段即可（角度环行为与旧协议一致）。
 */

struct ReceivePacket
{
  uint8_t header = 0x5A;
  uint8_t detect_color : 1;  // 0-red 1-blue
  bool reset_tracker : 1;
  uint8_t reserved : 6;
  float bullet_speed;  // m/s, measured by the control board
  float gimbal_yaw;    // rad, same convention as vision yaw
  float gimbal_pitch;  // rad, nose-up positive
  uint16_t checksum = 0;
} __attribute__((packed));

struct SendPacket
{
  uint8_t header = 0xA5;
  bool tracking : 1;
  uint8_t id : 3;          // 0-outpost 6-guard 7-base
  uint8_t armors_num : 3;  // 2-balance 3-outpost 4-normal
  bool fire : 1;
  float yaw;               // rad, aim yaw
  float yaw_vel;           // rad/s, yaw angular velocity feedforward
  float pitch;             // rad, aim pitch after ballistic solving
  float pitch_vel;         // rad/s, pitch angular velocity feedforward
  uint8_t end = 0x0D;
  uint8_t newline = 0x0A;
  uint16_t checksum = 0;
} __attribute__((packed));

static_assert(sizeof(ReceivePacket) == 16, "ReceivePacket protocol size changed");
static_assert(sizeof(SendPacket) == 22, "SendPacket protocol size changed");

inline ReceivePacket fromVector(const std::vector<uint8_t> & data)
{
  ReceivePacket packet;
  std::copy(data.begin(), data.end(), reinterpret_cast<uint8_t *>(&packet));
  return packet;
}

inline std::vector<uint8_t> toVector(const SendPacket & data)
{
  std::vector<uint8_t> packet(sizeof(SendPacket));
  std::copy(
    reinterpret_cast<const uint8_t *>(&data),
    reinterpret_cast<const uint8_t *>(&data) + sizeof(SendPacket), packet.begin());
  // 十六进制打印串口数据
  // for (auto byte : packet) {
  //   std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(byte) << " ";
  // }
  // std::cout << std::endl; // 在打印完所有字节后换行
  return packet;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__PACKET_HPP_
