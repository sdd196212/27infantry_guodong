// Standalone checks for byte-stream parsing and complete writes, no ROS required.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>
#include "rm_serial_driver/serial_stream.hpp"

static int failures;
#define CHECK(x,s) do {if(!(x)){std::printf("FAIL: %s (%d)\n",s,__LINE__);++failures;}}while(0)
using rm_serial_driver::FeedbackStreamParser;
using rm_serial_driver::ReceivePacket;
using rm_serial_driver::sendPacketFully;
static unsigned feed(FeedbackStreamParser & parser,const std::vector<uint8_t> & bytes) {
  unsigned good=0;ReceivePacket packet;
  for(uint8_t byte:bytes) if(parser.push(byte,packet)) ++good;
  return good;
}
int main() {
  const std::vector<uint8_t> good={0x5A,0x01,0,0,0xC8,0x41,0xCD,0xCC,0xCC,0x3E,0xCD,0xCC,0x4C,0xBE,0x4F,0x07};
  FeedbackStreamParser parser;ReceivePacket packet;unsigned count=0;
  for(uint8_t b:good) if(parser.push(b,packet)) ++count;
  CHECK(count==1 && packet.bullet_speed==25 && packet.gimbal_yaw==.4f && packet.gimbal_pitch==-.2f,"literal feedback decodes correctly");
  CHECK(parser.stats().received_bytes==16 && parser.stats().valid_frames==1,"RX counters reflect only received bytes");
  for(size_t bit=0;bit<good.size()*8;++bit) {
    auto bad=good;bad[bit/8]^=1U<<(bit%8);
    FeedbackStreamParser check;
    CHECK(feed(check,bad)==0,"all single-bit corruptions rejected");
    CHECK(feed(check,good)==1,"valid frame recovers after every damaged candidate");
  }
  FeedbackStreamParser noisy;
  std::vector<uint8_t> noise={0,0x5a,0xff,0x5a,0x22};noise.insert(noise.end(),good.begin(),good.end());
  noise.insert(noise.end(),good.begin(),good.end());
  CHECK(feed(noisy,noise)==2,"false headers and back-to-back frames retain stream synchronization");
  CHECK(noisy.stats().crc_errors>0 && noisy.lastBadFrameHex().size()==47,"CRC mismatch exposes full candidate hex");
  FeedbackStreamParser reconnect;
  CHECK(feed(reconnect,{good.begin(),good.begin()+8})==0,"partial frame is not prematurely delivered");
  reconnect.reset();CHECK(feed(reconnect,good)==1,"reopen discards partial previous stream");
  auto invalid=good;float nan=std::numeric_limits<float>::quiet_NaN();std::memcpy(invalid.data()+6,&nan,4);
  crc16::Append_CRC16_Check_Sum(invalid.data(),invalid.size());
  FeedbackStreamParser finite;
  CHECK(feed(finite,invalid)==0 && finite.stats().invalid_float_frames==1,"valid CRC cannot publish nonfinite attitude");
  // Reference contract for a wire command is preserved regardless of write fragmentation.
  const std::vector<uint8_t> command={0xa5,0x47,0xcd,0xcc,0xcc,0x3e,0xcd,0xcc,0x4c,0x3f,0xcd,0xcc,0x4c,0xbe,0x9a,0x99,0x99,0x3e,13,10,0x2d,0xfc};
  for(size_t limit=1;limit<=command.size();++limit) {
    std::vector<uint8_t> wire;
    sendPacketFully(command,[&](const std::vector<uint8_t>& part) {
      const size_t n=std::min(limit,part.size());wire.insert(wire.end(),part.begin(),part.begin()+n);return n;
    });
    CHECK(wire==command,"complete command survives any short-write size without missing or repeated bytes");
  }
  bool failed=false;
  try {sendPacketFully(command,[](const std::vector<uint8_t>&){return size_t(0);});}catch(const std::runtime_error&){failed=true;}
  CHECK(failed,"zero-progress write raises port error rather than looping");
  failed=false;
  try {sendPacketFully(command,[](const std::vector<uint8_t>& part){return part.size()+1;});}catch(const std::runtime_error&){failed=true;}
  CHECK(failed,"invalid write count cannot skip bytes silently");
  std::printf("%s: Jetson stream parser and complete-write regression\n",failures?"FAILED":"PASS");
  return failures?1:0;
}
