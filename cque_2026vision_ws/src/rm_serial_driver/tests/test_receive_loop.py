"""Compile the actual ROS receiveData body with a fragmented byte transport.
Only ROS and port I/O are replaced; the packet/CRC/parser remain production code.
Run with Python 3; CXX selects a host C++ compiler.
"""
from pathlib import Path
import os
import subprocess

ROOT=Path(__file__).resolve().parents[1]
BUILD=ROOT/'work/serial-stream-test'
ENV=r'''
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <sstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/crc.hpp"
#if __has_include("rm_serial_driver/serial_stream.hpp")
#include "rm_serial_driver/serial_stream.hpp"
#endif
static std::vector<uint8_t> wire;
static size_t offset, reads;
namespace rclcpp {
static bool ok() { return offset<wire.size(); }
struct Parameter { Parameter(const char*, int) {} };
}
namespace std_msgs { namespace msg { struct Float64 { double data; }; } }
template<class... T> static void log_noop(T&&...) {}
#define RCLCPP_ERROR(...) log_noop(__VA_ARGS__)
#define RCLCPP_ERROR_THROTTLE(...) log_noop(__VA_ARGS__)
#define RCLCPP_WARN_THROTTLE(...) log_noop(__VA_ARGS__)
#define RCLCPP_INFO_THROTTLE(...) log_noop(__VA_ARGS__)
struct Port {
  size_t receive(std::vector<uint8_t>& data) {
    const size_t sizes[]={1,2,1,4,3,1,5};
    const size_t n=std::min({data.size(),wire.size()-offset,sizes[reads++%7]});
    std::copy_n(wire.begin()+offset,n,data.begin()); offset+=n; return n;
  }
};
struct Driver { Port value; Port* port() { return &value; } };
struct Publisher { std::vector<double> values; void publish(const std_msgs::msg::Float64& msg) { values.push_back(msg.data); } };
namespace rm_serial_driver {
class RMSerialDriver {
public:
  std::unique_ptr<Driver> serial_driver_{new Driver};
  std::shared_ptr<Publisher> bullet_speed_pub_{new Publisher};
  std::mutex feedback_mutex_;
  bool feedback_received_=false, initial_set_param_=true;
  uint8_t previous_receive_color_=0;
  std::chrono::steady_clock::time_point feedback_time_;
  double feedback_bullet_speed_=0,feedback_gimbal_yaw_=0,feedback_gimbal_pitch_=0;
  int errors=0, clock=0;
  int get_logger() { return 0; }
  int* get_clock() { return &clock; }
  void setParam(const rclcpp::Parameter&) {}
  void resetTracker() {}
  void reopenPort() { ++errors; }
  void receiveData();
};
'''
CASES=r'''
}
static void feedback(float speed,float yaw,float pitch) {
  uint8_t b[16]={0x5a,0};
  std::memcpy(b+2,&speed,4);std::memcpy(b+6,&yaw,4);std::memcpy(b+10,&pitch,4);
  crc16::Append_CRC16_Check_Sum(b,16);
  wire.insert(wire.end(),b,b+16);
}
int main() {
  wire={0x11,0x5a,0x22,0x33}; // A false header before the real packet.
  feedback(25,.4f,-.2f);feedback(26,.5f,-.1f);
  rm_serial_driver::RMSerialDriver driver;
  driver.receiveData();
  if(driver.bullet_speed_pub_->values!=std::vector<double>({25,26}) || driver.errors) {
    printf("FAIL: actual receiveData lost fragmented feedback: delivered=%zu, reads=%zu, errors=%d\n",
           driver.bullet_speed_pub_->values.size(),reads,driver.errors);return 1;
  }
  printf("PASS: actual receiveData survives read_some fragments and false headers\n");
}
'''

def function(text):
    start=text.index('void RMSerialDriver::receiveData()')
    end=text.index('\nvoid RMSerialDriver::sendData',start)
    return text[start:end]

if __name__=='__main__':
    BUILD.mkdir(parents=True,exist_ok=True)
    source=BUILD/'receive_loop.cpp'
    body=function((ROOT/'src/rm_serial_driver.cpp').read_text(encoding='utf-8-sig'))
    source.write_text(ENV.replace('#include <cassert>','#include <cassert>\n#include <cstring>')+body+CASES,encoding='utf-8')
    exe=BUILD/'receive_loop.exe'
    subprocess.run([os.environ.get('CXX','g++'),'-std=c++17','-Wall','-Wextra','-Werror','-Wno-unused-parameter',
                    '-I'+str(ROOT/'include'),str(source),str(ROOT/'src/crc.cpp'),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=10)
