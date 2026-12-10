// Real Jetson encoder/CRC against the firmware stream receiver.
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/crc.hpp"
extern "C" {
#include "usb_jetson.h"
}
static int failures;
#define CHECK(x,s) do { if(!(x)) { std::printf("FAIL: %s (%d)\n",s,__LINE__); ++failures; } } while(0)
static std::vector<uint8_t> command(float yaw=.4f, float yv=.8f, float pitch=-.2f, float pv=.3f) {
  rm_serial_driver::SendPacket p{};
  p.tracking=1; p.id=3; p.armors_num=4; p.fire=0;
  p.yaw=yaw; p.yaw_vel=yv; p.pitch=pitch; p.pitch_vel=pv;
  crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t*>(&p),sizeof p);
  return rm_serial_driver::toVector(p);
}
int main() {
  const uint8_t literal[]={0xA5,0x47,0xCD,0xCC,0xCC,0x3E,0xCD,0xCC,0x4C,0x3F,0xCD,0xCC,0x4C,0xBE,0x9A,0x99,0x99,0x3E,0x0D,0x0A,0x2D,0xFC};
  auto good=command();
  CHECK(good.size()==sizeof literal && !std::memcmp(good.data(),literal,sizeof literal),"Jetson command equals captured 22-byte vector");
  usb_jetson_init(); usb_jetson_receive(good.data(),good.size(),100);
  CHECK(usb_jetson_debug.valid_frames==1 && usb_jetson_rx.online,"firmware accepts real Jetson 22-byte command");
  CHECK(usb_jetson_rx.yaw==.4f && usb_jetson_rx.pitch==-.2f &&
        usb_jetson_rx.yaw_vel==.8f && usb_jetson_rx.pitch_vel==.3f,"all four float offsets decode correctly");
  CHECK(usb_jetson_debug.rx_crc_received==0x2DFC && usb_jetson_debug.rx_crc_computed==0x2DFC,"CRC diagnostics match the captured vector");
  for(size_t split=0;split<=good.size();++split) {
    usb_jetson_init(); usb_jetson_receive(good.data(),split,100);
    usb_jetson_receive(good.data()+split,good.size()-split,101);
    CHECK(usb_jetson_debug.valid_frames==1,"every frame split boundary works");
  }
  usb_jetson_init();
  std::vector<uint8_t> stream={0,0x5a,0xff};
  stream.insert(stream.end(),good.begin(),good.end()); stream.insert(stream.end(),good.begin(),good.end());
  usb_jetson_receive(stream.data(),stream.size(),100);
  CHECK(usb_jetson_debug.valid_frames==2,"noise and concatenated frames recover");
  for(size_t byte=0;byte<good.size();++byte) {
    auto bad=good; bad[byte]^=0x40;
    usb_jetson_init(); usb_jetson_receive(bad.data(),bad.size(),100);
    CHECK(!usb_jetson_rx.online,"single-byte corruption cannot publish frame");
    usb_jetson_receive(good.data(),good.size(),101);
    CHECK(usb_jetson_debug.valid_frames==1,"parser resynchronizes after corrupt frame");
  }
  auto swapped=good; std::swap(swapped[20],swapped[21]);
  usb_jetson_init(); usb_jetson_receive(swapped.data(),swapped.size(),100);
  CHECK(usb_jetson_debug.valid_frames==1 && usb_jetson_debug.crc_errors==0,"reference driver accepts both CRC byte orders");
  CHECK(usb_jetson_debug.rx_crc_received==0xFC2D && usb_jetson_debug.rx_crc_computed==0x2DFC,"CRC mismatch is visible in debugger");
  usb_jetson_init(); usb_jetson_receive(good.data(),10,100);
  usb_jetson_poll(250); usb_jetson_receive(good.data(),good.size(),251);
  CHECK(usb_jetson_debug.valid_frames==1,"expired partial frame cannot splice onto new frame");
  uint8_t legacy[]={0xA5,1,0,0,0,0,0,0,0,0,0x0D,0x0A,0,0};
  crc16::Append_CRC16_Check_Sum(legacy,sizeof legacy);
  usb_jetson_init(); usb_jetson_receive(legacy,sizeof legacy,100);
  CHECK(!usb_jetson_rx.online,"legacy 14-byte frame cannot publish stale protocol");
  usb_jetson_receive(good.data(),good.size(),101);
  CHECK(usb_jetson_debug.valid_frames==1,"new frame resynchronizes after legacy command");
  for(int field=0;field<4;++field) for(float invalid:{std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity(),-std::numeric_limits<float>::infinity()}) {
    float fields[]={.4f,.8f,-.2f,.3f}; fields[field]=invalid;
    auto data=command(fields[0],fields[1],fields[2],fields[3]);
    usb_jetson_init(); usb_jetson_receive(data.data(),data.size(),100);
    CHECK(!usb_jetson_rx.online && usb_jetson_debug.nonfinite_errors==1,"all angle/rate fields reject NaN and infinity");
  }
  for(int field=0;field<4;++field) for(float invalid:{1.0e6f,-1.0e6f,3.0e38f}) {
    float values[]={.4f,.8f,-.2f,.3f}; values[field]=invalid;
    auto data=command(values[0],values[1],values[2],values[3]);
    usb_jetson_init(); usb_jetson_receive(data.data(),data.size(),100);
    CHECK(!usb_jetson_rx.online && usb_jetson_debug.nonfinite_errors==1,"reference range guard rejects finite outliers in all four fields");
  }
  usb_jetson_init(); usb_jetson_receive(good.data(),good.size(),0xfffffff0U);
  usb_jetson_poll(0x20U); CHECK(usb_jetson_rx.online,"timeout handles tick wrap");
  usb_jetson_poll(0x86U); CHECK(!usb_jetson_rx.online,"150ms timeout invalidates frame");
  usb_jetson_receive(good.data(),good.size(),200); usb_jetson_reset_stream();
  CHECK(!usb_jetson_rx.online,"stream reset invalidates published frame");
  uint8_t feedback[16]; usb_jetson_encode_feedback(feedback,0xff,25,.4f,-.2f);
  CHECK(feedback[0]==0x5a && feedback[1]==3,"feedback masks reserved flag bits");
  CHECK(crc16::Verify_CRC16_Check_Sum(feedback,sizeof feedback),"actual Jetson CRC accepts firmware feedback");
  const uint8_t expected_fb[]={0x5A,0x03,0,0,0xC8,0x41,0xCD,0xCC,0xCC,0x3E,0xCD,0xCC,0x4C,0xBE};
  CHECK(!std::memcmp(feedback,expected_fb,14),"feedback float and flag layout");
  uint8_t check[]={'1','2','3','4','5','6','7','8','9',0,0};
  crc16::Append_CRC16_Check_Sum(check,sizeof check);
  CHECK(check[9]==0xB4 && check[10]==0xC8,"CRC16-USB known check, high byte first");
  std::printf("%s: Jetson wire/CRC interoperability\n",failures?"FAILED":"PASS");
  return failures?1:0;
}
