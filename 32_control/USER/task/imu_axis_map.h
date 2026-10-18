#ifndef IMU_AXIS_MAP_H
#define IMU_AXIS_MAP_H

/*
 * 新安装方向下，BMI088 和 IST8310 的传感器坐标已经与机体坐标对齐。
 * 统一使用单位阵，避免在姿态解算和云台反馈中重复交换 pitch/roll 轴。
 */
#define IMU_BOARD_INSTALL_SPIN_MATRIX \
  {1.0f, 0.0f, 0.0f},               \
      {0.0f, 1.0f, 0.0f},            \
  {                                    \
    0.0f, 0.0f, 1.0f                   \
  }

/* 单位阵映射的纯函数，供主程序和主机回归测试共用。 */
static inline void imu_board_axis_map(const float raw[3], float mapped[3])
{
  mapped[0] = raw[0];
  mapped[1] = raw[1];
  mapped[2] = raw[2];
}

#endif
