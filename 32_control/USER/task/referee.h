#ifndef REFEREE_H
#define REFEREE_H

#include "main.h"

#include "protocol.h"

typedef enum
{
  RED_HERO = 1,
  RED_ENGINEER = 2,
  RED_STANDARD_1 = 3,
  RED_STANDARD_2 = 4,
  RED_STANDARD_3 = 5,
  RED_AERIAL = 6,
  RED_SENTRY = 7,
  BLUE_HERO = 101,
  BLUE_ENGINEER = 102,
  BLUE_STANDARD_1 = 103,
  BLUE_STANDARD_2 = 104,
  BLUE_STANDARD_3 = 105,
  BLUE_AERIAL = 106,
  BLUE_SENTRY = 107,
} robot_id_t;
typedef enum
{
  PROGRESS_UNSTART = 0,
  PROGRESS_PREPARE = 1,
  PROGRESS_SELFCHECK = 2,
  PROGRESS_5sCOUNTDOWN = 3,
  PROGRESS_BATTLE = 4,
  PROGRESS_CALCULATING = 5,
} game_progress_t;
typedef __packed struct // 0001
{
  uint8_t game_type : 4;						//比赛类型
  uint8_t game_progress : 4;				//当前比赛阶段
  uint16_t stage_remain_time;				//当前阶段剩余时间
	uint64_t SyncTimeStamp;					//UNIX 时间，当机器人正确连接到裁判系统的 NTP 服务器后生效
} ext_game_state_t;						

typedef __packed struct // 0002
{
  uint8_t winner;			//判断胜负（0：平局，1：红方胜利，2：蓝方胜利）
} ext_game_result_t;
typedef __packed struct
{
  uint16_t red_1_robot_HP;
  uint16_t red_2_robot_HP;
  uint16_t red_3_robot_HP;
  uint16_t red_4_robot_HP;
  uint16_t red_5_robot_HP;
  uint16_t red_7_robot_HP;
  uint16_t red_base_HP;
  uint16_t blue_1_robot_HP;
  uint16_t blue_2_robot_HP;
  uint16_t blue_3_robot_HP;
  uint16_t blue_4_robot_HP;
  uint16_t blue_5_robot_HP;
  uint16_t blue_7_robot_HP;
  uint16_t blue_base_HP;
} ext_game_robot_HP_t;
typedef __packed struct // 0101
{
  uint32_t event_type;
} ext_event_data_t;

typedef __packed struct // 0x0102
{
  uint8_t supply_projectile_id;
  uint8_t supply_robot_id;
  uint8_t supply_projectile_step;
  uint8_t supply_projectile_num;
} ext_supply_projectile_action_t;

typedef __packed struct // 0x0103
{
  uint8_t supply_projectile_id;
  uint8_t supply_robot_id;
  uint8_t supply_num;
} ext_supply_projectile_booking_t;

typedef __packed struct
{
  uint8_t level;
  uint8_t foul_robot_id;
} ext_referee_warning_t;
typedef __packed struct // 0x0201
{
  uint8_t robot_id; // 本机器人ID
  uint8_t robot_level;		// 机器人等级
  uint16_t current_HP;     // 机器人当前血量
  uint16_t maximum_HP;        // 机器人血条上限
  uint16_t shooter_barrel_cooling_value;  // 冷却值/s
  uint16_t shooter_barrel_heat_limit; // 热量上限
  uint16_t chassis_power_limit;		// 机器人底盘功率上限
  float bullet_speed_limit;           // 2026 V2.0.0：允许的初速度上限，m/s（非实测值）
  uint8_t power_management_gimbal_output : 1;		// 云台口电源输出情况(0:OFF,1:ON)
  uint8_t power_management_chassis_output : 1;	// 底盘口电源输出情况(0:OFF,1:ON)
  uint8_t power_management_shooter_output : 1;	// 发射口电源输出情况(0:OFF,1:ON)
} ext_game_robot_state_t;

typedef __packed struct // 0x0202
{
  uint8_t reserved[8];                 // 2026：保留，禁止按旧版电压/电流/功率解读
  uint16_t buffer_energy;              // 底盘缓冲能量，J；不是实时功率
  uint16_t shooter_17mm_barrel_heat;    // 17mm 发射机构热量
  uint16_t shooter_42mm_barrel_heat;    // 42mm 发射机构热量
} ext_power_heat_data_t;

typedef __packed struct // 0x0203
{
  float x;			// 本机器人位置X坐标，单位：M
  float y;			// 本机器人位置Y坐标，单位：M
  float yaw;		// 本机器人测速模块的朝向，单位：度。正北为 0 度
} ext_game_robot_pos_t;

typedef __packed struct // 0x0204
{
  uint8_t power_rune_buff;
} ext_buff_musk_t;

typedef __packed struct // 0x0205
{
  uint8_t energy_point;
  uint8_t attack_time;
} aerial_robot_energy_t;

typedef __packed struct // 0x0206
{
  uint8_t armor_type : 4;
  uint8_t hurt_type : 4;
} ext_robot_hurt_t;

typedef __packed struct // 0x0207
{
  uint8_t bullet_type;
  uint8_t shooter_number;              // 1：17mm；2：保留；3：42mm
  uint8_t launching_frequency;         // 发射频率，Hz
  float initial_speed;                // 本次弹丸实测初速度，m/s
} ext_shoot_data_t;
typedef __packed struct
{
  uint8_t bullet_remaining_num;
} ext_bullet_remaining_t;
typedef __packed struct // 0x0301
{
  uint16_t send_ID;
  uint16_t receiver_ID;
  uint16_t data_cmd_id;
  uint16_t data_len;
  uint8_t *data;
} ext_student_interactive_data_t;

typedef __packed struct
{
  float data1;
  float data2;
  float data3;
  uint8_t data4;
} custom_data_t;

typedef __packed struct
{
  uint8_t data[64];
} ext_up_stream_data_t;

typedef __packed struct
{
  uint8_t data[32];
} ext_download_stream_data_t;

extern void init_referee_struct_data(void);
extern void referee_data_solve(uint8_t *frame);

/* 由裁判任务串行调用；可分段输入，也可一次输入多帧，内部验证 CRC8/CRC16。 */
void referee_receive_bytes(const uint8_t *data, uint16_t length);

/* 解包任务独占写入，Keil Watch 只读。用于区分无字节、CRC 错和协议版本错。
 * last_cmd_id/last_payload_length 仅在整帧 CRC 通过后更新。
 * valid_frames 包括未使用的命令；三个 *_frames 仅计正确长度且已接受的数据。 */
typedef struct {
  uint32_t input_bytes;
  uint32_t valid_frames;
  uint32_t crc8_errors;
  uint32_t crc16_errors;
  uint32_t oversize_headers;
  uint32_t target_length_errors;
  uint32_t status_frames;
  uint32_t heat_frames;
  uint32_t shot_frames;
  uint16_t last_cmd_id;
  uint16_t last_payload_length;
} referee_parser_debug_t;
extern volatile referee_parser_debug_t referee_parser_debug;

#define REFEREE_STATUS_MAX_AGE_MS 1000U
#define REFEREE_HEAT_MAX_AGE_MS   500U

/*
 * 裁判遥测快照：所有数值及有效标志在同一临界区内读取。
 * status_valid 对应 0x0201；heat_valid 对应 0x0202（包含缓冲能量）。
 * shot_available 表示曾收到有效 0x0207，停射不会清零；用 shot_age_ms 判断时间。
 * 从未收到时 age_ms 为 UINT32_MAX。切换机器人 ID 后热量和测速缓存清空。
 * 2026 协议没有实时底盘功率：power_valid 恒为 0，chassis_power_w 为 NaN。
 */
typedef struct {
  uint32_t now_ms;
  uint32_t status_age_ms;
  uint32_t heat_age_ms;
  uint32_t shot_age_ms;
  uint8_t robot_id;
  uint8_t status_valid;
  uint8_t heat_valid;
  uint8_t shot_available;
  uint8_t power_valid;
  uint8_t bullet_type;
  uint8_t shooter_number;
  uint8_t launching_frequency_hz;
  uint16_t chassis_power_limit_w;
  uint16_t buffer_energy_j;
  uint16_t heat_17mm;
  uint16_t heat_42mm;
  uint16_t heat_limit;
  uint16_t cooling_per_second;
  float speed_limit_mps;
  float initial_speed_mps;
  float chassis_power_w;
} referee_telemetry_t;

void referee_get_telemetry(referee_telemetry_t *telemetry);

/* UI只读取经过有效协议帧更新的数据快照，不以任意串口字节作为在线依据。 */
struct ui_status;
void referee_get_ui_status(struct ui_status *status);

/* 兼容旧调用：power 返回 NaN；buffer 返回最近缓冲能量。新代码优先使用快照。 */
extern void get_chassis_power_and_buffer(fp32 *power, fp32 *buffer);

extern uint8_t get_robot_id(void);

extern void get_shoot_heat0_limit_and_heat0(uint16_t *heat0_limit, uint16_t *heat0);
extern void get_chassis_power_max(uint16_t *power);

extern ext_game_robot_state_t robot_state;		// 机器人当前等级，经验，功率上限，热量上限等数据

uint8_t get_robot_state_id(void);


#endif
