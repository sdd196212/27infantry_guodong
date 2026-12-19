"""Exercise actual sendData serialization/write block against short writes."""
from pathlib import Path
import os
import subprocess
ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'work/serial-stream-test'
ENV=r'''
#include <algorithm>
#include <cstdio>
#include <vector>
#include <memory>
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/crc.hpp"
#if __has_include("rm_serial_driver/serial_stream.hpp")
#include "rm_serial_driver/serial_stream.hpp"
#endif
static std::vector<uint8_t> sent;
struct Port { size_t send(const std::vector<uint8_t>& data) {
  size_t n=std::min<size_t>(3,data.size());sent.insert(sent.end(),data.begin(),data.begin()+n);return n;
} };
struct Driver { Port value;Port* port() {return &value;} };
template<class... T> static void log_noop(T&&...) {}
#define RCLCPP_INFO_THROTTLE(...) log_noop(__VA_ARGS__)
namespace rm_serial_driver {
struct RMSerialDriver {
  std::unique_ptr<Driver> serial_driver_{new Driver};
  int clock=0;int get_logger(){return 0;}int* get_clock(){return &clock;}
  void sendFrame(SendPacket packet) {
'''
END=r'''
  }
};
}
int main() {
  rm_serial_driver::SendPacket p{};
  p.tracking=0;p.id=0;p.armors_num=0;p.fire=0;
  p.yaw=0;p.yaw_vel=0;p.pitch=0;p.pitch_vel=0;
  crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t*>(&p),sizeof p);
  auto expected=rm_serial_driver::toVector(p);
  rm_serial_driver::RMSerialDriver driver;driver.sendFrame(p);
  if(sent!=expected) {printf("FAIL: actual sendData dropped short-write tail: sent=%zu expected=%zu\n",sent.size(),expected.size());return 1;}
  printf("PASS: actual sendData completes short writes without duplication\n");
}
'''
if __name__=='__main__':
    BUILD.mkdir(parents=True,exist_ok=True)
    text=(ROOT/'src/rm_serial_driver.cpp').read_text(encoding='utf-8-sig')
    start=text.index('    // ---- serialize ----')
    end=text.index('    // =========================',start)
    source=BUILD/'send_completion.cpp';source.write_text(ENV+text[start:end]+END,encoding='utf-8')
    exe=BUILD/'send_completion.exe'
    subprocess.run([os.environ.get('CXX','g++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-unused-parameter',
                    '-I'+str(ROOT/'include'),str(source),str(ROOT/'src/crc.cpp'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)
