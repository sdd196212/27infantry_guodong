#include "referee.h"
#include "string.h"
#include "stdio.h"
#include "CRC8_CRC16.h"
#include "protocol.h"
#include "ui_app.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stddef.h>
#include <float.h>
#include <math.h>

/* ARMCC5 不支持 C11 _Static_assert，使用数组大小在编译期校验线缆布局。 */
typedef char referee_status_size_check[sizeof(ext_game_robot_state_t) == 17 ? 1 : -1];
typedef char referee_heat_size_check[sizeof(ext_power_heat_data_t) == 14 ? 1 : -1];
typedef char referee_shot_size_check[sizeof(ext_shoot_data_t) == 7 ? 1 : -1];
typedef char referee_speed_limit_offset_check[offsetof(ext_game_robot_state_t, bullet_speed_limit) == 12 ? 1 : -1];
typedef char referee_buffer_offset_check[offsetof(ext_power_heat_data_t, buffer_energy) == 8 ? 1 : -1];
typedef char referee_speed_offset_check[offsetof(ext_shoot_data_t, initial_speed) == 3 ? 1 : -1];

static uint32_t status_time, heat_time, shot_time;
static uint8_t status_seen, heat_seen, shot_seen;
static uint8_t receive_buffer[REF_PROTOCOL_FRAME_MAX_SIZE];
static uint16_t receive_count;
volatile referee_parser_debug_t referee_parser_debug;

frame_header_struct_t referee_receive_header;
frame_header_struct_t referee_send_header;

ext_game_state_t game_state;
ext_game_result_t game_result;       // 比赛结果数据
ext_game_robot_HP_t game_robot_HP_t; // 机器人血量数据

ext_event_data_t field_event;                              // 产地事件数据
ext_supply_projectile_action_t supply_projectile_action_t; // 补给站动作标识
ext_supply_projectile_booking_t supply_projectile_booking_t;
ext_referee_warning_t referee_warning_t; // 裁判警告信息

ext_game_robot_state_t robot_state;		// 机器人当前等级，经验，功率上限，热量上限等数据

ext_power_heat_data_t power_heat_data_t; // 2026：缓冲能量和热量，不包含实测功率

ext_game_robot_pos_t game_robot_pos_t;                     // 机器人位置
ext_buff_musk_t buff_musk_t;                               //
aerial_robot_energy_t robot_energy_t;                      // 空中机器人能量状态
ext_robot_hurt_t robot_hurt_t;                             // 伤害状态
ext_shoot_data_t shoot_data_t;                             // 实时射击信息
ext_bullet_remaining_t bullet_remaining_t;                 // 子弹剩余发射数
ext_student_interactive_data_t student_interactive_data_t; //

void init_referee_struct_data(void)
{
    status_seen = heat_seen = shot_seen = 0;
    status_time = heat_time = shot_time = 0;
    receive_count = 0;
    memset((void *)&referee_parser_debug, 0, sizeof(referee_parser_debug));
    memset(&referee_receive_header, 0, sizeof(frame_header_struct_t));
    memset(&referee_send_header, 0, sizeof(frame_header_struct_t));

    memset(&game_state, 0, sizeof(ext_game_state_t));
    memset(&game_result, 0, sizeof(ext_game_result_t));
    memset(&game_robot_HP_t, 0, sizeof(ext_game_robot_HP_t));

    memset(&field_event, 0, sizeof(ext_event_data_t));
    memset(&supply_projectile_action_t, 0, sizeof(ext_supply_projectile_action_t));
    memset(&supply_projectile_booking_t, 0, sizeof(ext_supply_projectile_booking_t));
    memset(&referee_warning_t, 0, sizeof(ext_referee_warning_t));

    memset(&robot_state, 0, sizeof(ext_game_robot_state_t));
    memset(&power_heat_data_t, 0, sizeof(ext_power_heat_data_t));
    memset(&game_robot_pos_t, 0, sizeof(ext_game_robot_pos_t));
    memset(&buff_musk_t, 0, sizeof(ext_buff_musk_t));
    memset(&robot_energy_t, 0, sizeof(aerial_robot_energy_t));
    memset(&robot_hurt_t, 0, sizeof(ext_robot_hurt_t));
    memset(&shoot_data_t, 0, sizeof(ext_shoot_data_t));
    memset(&bullet_remaining_t, 0, sizeof(ext_bullet_remaining_t));

    memset(&student_interactive_data_t, 0, sizeof(ext_student_interactive_data_t));
}

/*
 * 仅裁判接收任务调用。保留未收全的数据，CRC 失败时逐字节寻找下一个帧头。
 * 缓冲上限沿用原工程的 128 字节；本次三个目标帧最长为 26 字节。
 * 每次追加后均消费完整帧或移走无效前缀，不会向已满缓冲区继续写入。
 */
void referee_receive_bytes(const uint8_t *data, uint16_t length)
{
    uint16_t i;
    if (data == NULL) return;
    referee_parser_debug.input_bytes += length;
    for (i = 0; i < length; ++i)
    {
        receive_buffer[receive_count++] = data[i];
        while (receive_count != 0)
        {
            uint16_t payload_length;
            uint16_t frame_length;
            if (receive_buffer[0] != HEADER_SOF) goto discard_byte;
            if (receive_count < REF_PROTOCOL_HEADER_SIZE) break;
            if (!verify_CRC8_check_sum(receive_buffer, REF_PROTOCOL_HEADER_SIZE))
            {
                ++referee_parser_debug.crc8_errors;
                goto discard_byte;
            }
            payload_length = (uint16_t)(receive_buffer[1] | ((uint16_t)receive_buffer[2] << 8));
            if (payload_length > REF_PROTOCOL_FRAME_MAX_SIZE - REF_HEADER_CRC_CMDID_LEN)
            {
                ++referee_parser_debug.oversize_headers;
                goto discard_byte;
            }
            frame_length = (uint16_t)(payload_length + REF_HEADER_CRC_CMDID_LEN);
            if (receive_count < frame_length) break;
            if (!verify_CRC16_check_sum(receive_buffer, frame_length))
            {
                ++referee_parser_debug.crc16_errors;
                goto discard_byte;
            }
            ++referee_parser_debug.valid_frames;
            referee_parser_debug.last_cmd_id = (uint16_t)(receive_buffer[5] | ((uint16_t)receive_buffer[6] << 8));
            referee_parser_debug.last_payload_length = payload_length;
            referee_data_solve(receive_buffer);
            receive_count -= frame_length;
            memmove(receive_buffer, receive_buffer + frame_length, receive_count);
            continue;
discard_byte:
            --receive_count;
            memmove(receive_buffer, receive_buffer + 1, receive_count);
        }
    }
}

/* 入参必须是已完成帧长及 CRC 检查的完整帧，UART 字节流走上面的接口。 */
void referee_data_solve(uint8_t *frame)
{
    uint16_t cmd_id = 0;

    uint8_t index = 0;

    memcpy(&referee_receive_header, frame, sizeof(frame_header_struct_t));

    index += sizeof(frame_header_struct_t);

    memcpy(&cmd_id, frame + index, sizeof(uint16_t));
    index += sizeof(uint16_t);

    switch (cmd_id)
    {
    case GAME_STATE_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(ext_game_state_t)) return;
        memcpy(&game_state, frame + index, sizeof(ext_game_state_t));
    }
    break;
    case GAME_RESULT_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(game_result)) return;
        memcpy(&game_result, frame + index, sizeof(game_result));
    }
    break;
    case GAME_ROBOT_HP_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(ext_game_robot_HP_t)) return;
        memcpy(&game_robot_HP_t, frame + index, sizeof(ext_game_robot_HP_t));
    }
    break;

    case FIELD_EVENTS_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(field_event)) return;
        memcpy(&field_event, frame + index, sizeof(field_event));
    }
    break;
    case SUPPLY_PROJECTILE_ACTION_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(supply_projectile_action_t)) return;
        memcpy(&supply_projectile_action_t, frame + index, sizeof(supply_projectile_action_t));
    }
    break;
    case SUPPLY_PROJECTILE_BOOKING_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(supply_projectile_booking_t)) return;
        memcpy(&supply_projectile_booking_t, frame + index, sizeof(supply_projectile_booking_t));
    }
    break;
    case REFEREE_WARNING_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(ext_referee_warning_t)) return;
        memcpy(&referee_warning_t, frame + index, sizeof(ext_referee_warning_t));
    }
    break;

    case ROBOT_STATE_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(robot_state))
        {
            ++referee_parser_debug.target_length_errors;
            return;
        }
        ++referee_parser_debug.status_frames;
        taskENTER_CRITICAL();
        if (robot_state.robot_id != frame[index])
        {
            heat_seen = shot_seen = 0;
            memset(&power_heat_data_t, 0, sizeof(power_heat_data_t));
            memset(&shoot_data_t, 0, sizeof(shoot_data_t));
        }
        memcpy(&robot_state, frame + index, sizeof(robot_state));
        status_time = HAL_GetTick();
        status_seen = 1;
        taskEXIT_CRITICAL();
    }
    break;
    case POWER_HEAT_DATA_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(power_heat_data_t))
        {
            ++referee_parser_debug.target_length_errors;
            return;
        }
        ++referee_parser_debug.heat_frames;
        taskENTER_CRITICAL();
        memcpy(&power_heat_data_t, frame + index, sizeof(power_heat_data_t));
        heat_time = HAL_GetTick();
        heat_seen = 1;
        taskEXIT_CRITICAL();
    }
    break;
    case ROBOT_POS_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(game_robot_pos_t)) return;
        memcpy(&game_robot_pos_t, frame + index, sizeof(game_robot_pos_t));
    }
    break;
    case BUFF_MUSK_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(buff_musk_t)) return;
        memcpy(&buff_musk_t, frame + index, sizeof(buff_musk_t));
    }
    break;
    case AERIAL_ROBOT_ENERGY_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(robot_energy_t)) return;
        memcpy(&robot_energy_t, frame + index, sizeof(robot_energy_t));
    }
    break;
    case ROBOT_HURT_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(robot_hurt_t)) return;
        memcpy(&robot_hurt_t, frame + index, sizeof(robot_hurt_t));
    }
    break;
    case SHOOT_DATA_CMD_ID:
    {
        ext_shoot_data_t sample;
        if (referee_receive_header.data_length != sizeof(shoot_data_t))
        {
            ++referee_parser_debug.target_length_errors;
            return;
        }
        memcpy(&sample, frame + index, sizeof(sample));
        /* 排除保留机构号、异常浮点和负速度，不覆盖最近一次有效测速。 */
        if (sample.shooter_number != 1 && sample.shooter_number != 3) return;
        if (!(sample.initial_speed >= 0.0f && sample.initial_speed <= FLT_MAX)) return;
        ++referee_parser_debug.shot_frames;
        taskENTER_CRITICAL();
        shoot_data_t = sample;
        shot_time = HAL_GetTick();
        shot_seen = 1;
        taskEXIT_CRITICAL();
    }
    break;
    case BULLET_REMAINING_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(ext_bullet_remaining_t)) return;
        memcpy(&bullet_remaining_t, frame + index, sizeof(ext_bullet_remaining_t));
    }
    break;
    case STUDENT_INTERACTIVE_DATA_CMD_ID:
    {
        if (referee_receive_header.data_length != sizeof(student_interactive_data_t)) return;
        memcpy(&student_interactive_data_t, frame + index, sizeof(student_interactive_data_t));
    }
    break;
    default:
    {
        break;
    }
    }
}
/**
 * @brief 获取底盘功率和缓冲
 *
 * @param power
 * @param buffer
 */
void get_chassis_power_and_buffer(fp32 *power, fp32 *buffer)
{
    *power = NAN; /* 2026 协议未提供此测量，不能用缓冲能量或功率上限冒充。 */
    *buffer = power_heat_data_t.buffer_energy;
}
/**
 * @brief 获取机器人ID
 *
 * @return uint8_t
 */
uint8_t get_robot_id(void)
{
    return robot_state.robot_id;
}

void referee_get_telemetry(referee_telemetry_t *telemetry)
{
    if (telemetry == NULL) return;
    taskENTER_CRITICAL();
    memset(telemetry, 0, sizeof(*telemetry));
    telemetry->now_ms = HAL_GetTick();
    telemetry->status_age_ms = status_seen ? telemetry->now_ms - status_time : UINT32_MAX;
    telemetry->heat_age_ms = heat_seen ? telemetry->now_ms - heat_time : UINT32_MAX;
    telemetry->shot_age_ms = shot_seen ? telemetry->now_ms - shot_time : UINT32_MAX;
    telemetry->robot_id = robot_state.robot_id;
    telemetry->status_valid = status_seen && telemetry->status_age_ms <= REFEREE_STATUS_MAX_AGE_MS;
    telemetry->heat_valid = heat_seen && telemetry->heat_age_ms <= REFEREE_HEAT_MAX_AGE_MS;
    telemetry->shot_available = shot_seen;
    telemetry->chassis_power_limit_w = robot_state.chassis_power_limit;
    telemetry->buffer_energy_j = power_heat_data_t.buffer_energy;
    telemetry->heat_17mm = power_heat_data_t.shooter_17mm_barrel_heat;
    telemetry->heat_42mm = power_heat_data_t.shooter_42mm_barrel_heat;
    telemetry->heat_limit = robot_state.shooter_barrel_heat_limit;
    telemetry->cooling_per_second = robot_state.shooter_barrel_cooling_value;
    telemetry->speed_limit_mps = robot_state.bullet_speed_limit;
    telemetry->bullet_type = shoot_data_t.bullet_type;
    telemetry->shooter_number = shoot_data_t.shooter_number;
    telemetry->launching_frequency_hz = shoot_data_t.launching_frequency;
    telemetry->initial_speed_mps = shoot_data_t.initial_speed;
    telemetry->chassis_power_w = NAN;
    taskEXIT_CRITICAL();
}

void referee_get_ui_status(struct ui_status *status)
{
    referee_telemetry_t telemetry;
    if (status == NULL) return;
    referee_get_telemetry(&telemetry);
    memset(status, 0, sizeof(*status));
    status->now_ms = telemetry.now_ms;
    status->robot_id = telemetry.robot_id;
    status->status_valid = telemetry.status_valid;
    status->telemetry_valid = telemetry.heat_valid;
    status->heat_limit = telemetry.heat_limit;
    status->heat = telemetry.heat_17mm;
    status->power_limit = telemetry.chassis_power_limit_w;
    status->power = telemetry.chassis_power_w;
    status->power_valid = telemetry.power_valid;
}
/**
 * @brief Get the shoot heat0 limit and heat0 object
 *
 * @param heat0_limit 获取热量上限（不是射速限制）
 * @param heat0 热量
 */
void get_shoot_heat0_limit_and_heat0(uint16_t *heat0_limit, uint16_t *heat0)
{
    taskENTER_CRITICAL();
    *heat0_limit = robot_state.shooter_barrel_heat_limit;
    *heat0 = power_heat_data_t.shooter_17mm_barrel_heat;
    taskEXIT_CRITICAL();
}

/**
 * @brief 获取底盘功率上限
 *
 * @param power
 */
void get_chassis_power_max(uint16_t *power)
{
	*power = robot_state.chassis_power_limit;
}


/**
 * @brief 获取机器人ID
 *
 * @param id
 */
uint8_t get_robot_state_id(void)
{
	return robot_state.robot_id;
}
