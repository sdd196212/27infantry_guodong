# Jetson 串口字节流修复

本修复针对 Jetson rm_serial_driver 的真实串口 I/O，不更改命令角度含义或 CRC 算法。

- SerialPort::receive 的实现调用 read_some，一次返回的字节数可能小于请求长度。
  原 receiveData 忽略返回值，将部分新数据与缓冲区旧字节拼成16字节反馈，造成伪 CRC 错误。
- SerialPort::send 的实现调用 write_some，一次可能短写。原 sendData 不检查返回值，可能丢掉22字节指令的尾部。
- 修复后接收使用256字节临时缓冲，只消费返回长度，逐字节拼帧；CRC失败后保留可能的下一个5A帧头。
- 发送循环补齐22字节；零进展或越界返回值抛出串口异常，避免虚报发送成功或死循环。
- 接收异常/重开口清掉半帧，保留诊断计数。CRC失败输出完整16字节候选。
- CMake 改用C++17：现有 std::clamp 代码本身需要该标准。

## 验证（已在主机完成）

```bash
python3 src/rm_serial_driver/tests/run_serial_stream_tests.py
```

测试实际提取 receiveData 函数体、sendData 的打包发送片段执行，只替代 ROS/串口设备。
修复前，分段读入两帧正确反馈交付0帧；短写用例只发3字节便返回。
修复后，流解析/损坏帧恢复、实际接收函数和实际发送片段3组测试均通过。
没有连接实际 Jetson，也未完成 ROS 全包编译；需在 Jetson 工作空间内重新编译运行。

## 部署到 Jetson

先将修复包中的 rm_serial_driver 内容合并到实际运行的工作空间 src/rm_serial_driver。
在该工作空间根目录执行：

```bash
colcon build --packages-select rm_serial_driver --cmake-clean-cache
source install/setup.bash
ros2 launch rm_serial_driver serial_driver.launch.py
```

启动日志应出现 `Serial stream v2: device=... RX=16 TX=22`，否则尚未运行新版本。
恢复整套视觉启动时只保留一个串口节点，避免两个进程读同一串口。

运行时确认：

```bash
ros2 param get /rm_serial_driver device_name
ros2 topic hz /tracker/target
```

源码默认实际启动配置为 `/dev/ttyACM0`；另一个 node_params.yaml 写着 ttyUSB0，当前 vision_bringup.launch.py 并未将它传给串口节点。
必须以 ros2 param get 的实际结果和物理接线为准。
该节点仅在 /tracker/target 回调内发送指令；该话题没有消息，STM32 自然收不到指令。

新日志每5秒报告 Serial RX（真实字节、有效帧、CRC失败、丢弃字节）及 Serial TX（完成发送字节数）。
CRC失败日志附原始候选，可对照 STM32 的 usb_jetson_debug.tx_last_frame。

## STM32 需要同时看的计数

- cdc_link_debug.rx_bytes：CDC回调收到的字节。
- usb_jetson_debug.input_bytes：USB任务实际交给解析器的字节。
- usb_jetson_debug.valid_frames：校验成功帧。
- usb_jetson_debug.crc_errors / tail_errors：两类拒绝原因。
- cdc_link_debug.tx_completed、usb_jetson_debug.tx_frames：回传情况。
- hUsbDeviceFS.dev_state：USB枚举状态，当前代码配置态为3。

online 是0/1状态，不是累计计数；没有valid_frames不能只靠online判断底层有没有字节。
本机补测了实际 CDC 回调→队列→USB任务→解析器整条代码路径，拆包、粘包、重连/溢出均通过。
这些测试不证明实机接线、枚举、运行端口或话题正常，实机层必须结合上述计数确认。
