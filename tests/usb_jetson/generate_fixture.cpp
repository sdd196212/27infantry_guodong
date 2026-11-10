#include <cstdio>
#include <cstring>
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/crc.hpp"
static void dump(const char *name,const void *v,size_t n) {
 const auto *b=static_cast<const unsigned char *>(v);
 std::printf("static const uint8_t %s[] = {",name);
 for(size_t i=0;i<n;++i) std::printf("0x%02X%s",b[i],i+1==n?"":",");
 std::puts("};");
}
int main() {
 rm_serial_driver::SendPacket rx{};
 rx.tracking=1; rx.id=3; rx.armors_num=4; rx.fire=1;
 rx.yaw=1.0f; rx.pitch=-0.25f;
 crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&rx),sizeof(rx));
 dump("host_rx",&rx,sizeof(rx));
 rm_serial_driver::ReceivePacket tx{};
 tx.detect_color=1; tx.reset_tracker=0;
 tx.bullet_speed=0.0f; tx.gimbal_yaw=1.0f; tx.gimbal_pitch=-0.25f;
 crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&tx),sizeof(tx));
 dump("host_tx",&tx,sizeof(tx));
 // Payload includes CR/LF and A5. They must not be treated as delimiters.
 uint32_t bits=0x3f0a0da5; std::memcpy(&rx.yaw,&bits,4);
 crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&rx),sizeof(rx));
 dump("host_embedded",&rx,sizeof(rx));
 bits=0x7fc00000; std::memcpy(&rx.yaw,&bits,4);
 crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&rx),sizeof(rx));
 dump("host_nan",&rx,sizeof(rx));
}
