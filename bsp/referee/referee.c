#include "referee.h"
#include "string.h"
#include "stdio.h"
#include "CRC8_CRC16.h"
#include "protocol.h"
#include "main_task.h"
#include "buzzer_detect.h"
frame_header_struct_t referee_receive_header;
frame_header_struct_t referee_send_header;

referee_data_t referee_data;

void init_referee_struct_data(void)
{
    memset(&referee_data, 0, sizeof(referee_data));
}

void referee_data_solve(uint8_t *frame)
{
    BUZZER_DETECT(REFEREE_LOSE);
    uint16_t cmd_id = 0;

    uint8_t index = 0;

    memcpy(&referee_receive_header, frame, sizeof(frame_header_struct_t));

    index += sizeof(frame_header_struct_t);

    memcpy(&cmd_id, frame + index, sizeof(uint16_t));
    index += sizeof(uint16_t);

    acv.init_state.device_online.referee_online = 1;
    switch (cmd_id)
    {
    case GAME_STATE_CMD_ID:
    {
        memcpy(&referee_data.game_status, frame + index, sizeof(referee_data.game_status));
    }
    break;
    case GAME_RESULT_CMD_ID:
    {
        memcpy(&referee_data.game_result, frame + index, sizeof(referee_data.game_result));
    }
    break;
    case GAME_ROBOT_HP_CMD_ID:
    {
        memcpy(&referee_data.game_robot_HP, frame + index, sizeof(referee_data.game_robot_HP));
    }
    break;

    case FIELD_EVENTS_CMD_ID:
    {
        memcpy(&referee_data.field_event, frame + index, sizeof(referee_data.field_event));
    }
    break;
    case SUPPLY_PROJECTILE_ACTION_CMD_ID:
    {
        memcpy(&referee_data.projectile, frame + index, sizeof(referee_data.projectile));
    }
    break;
    case REFEREE_WARNING_CMD_ID:
    {
        memcpy(&referee_data.referee_warning, frame + index, sizeof(referee_data.referee_warning));
    }
    break;

    case ROBOT_STATE_CMD_ID:
    {
        memcpy(&referee_data.robot_status, frame + index, sizeof(referee_data.robot_status));
    }
    break;
    case POWER_HEAT_DATA_CMD_ID:
    {
        memcpy(&referee_data.power_heat, frame + index, sizeof(referee_data.power_heat));
    }
    break;
    case ROBOT_POS_CMD_ID:
    {
        memcpy(&referee_data.robot_pos, frame + index, sizeof(referee_data.robot_pos));
    }
    break;
    case BUFF_MUSK_CMD_ID:
    {
        memcpy(&referee_data.buff, frame + index, sizeof(referee_data.buff));
    }
    break;
    case ROBOT_HURT_CMD_ID:
    {
        memcpy(&referee_data.hurt, frame + index, sizeof(referee_data.hurt));
    }
    break;
    case SHOOT_DATA_CMD_ID:
    {
        memcpy(&referee_data.shoot, frame + index, sizeof(referee_data.shoot));
    }
    break;
    case BULLET_REMAINING_CMD_ID:
    {
        memcpy(&referee_data.allowance, frame + index, sizeof(referee_data.allowance));
    }
    break;
    case STUDENT_INTERACTIVE_DATA_CMD_ID:
    {
        memcpy(&referee_data.robot_interaction, frame + index, sizeof(referee_data.robot_interaction));
    }
    break;
    case ROBOT_RFID_CMD_ID:
    {
        memcpy(&referee_data.rfid, frame + index, sizeof(referee_data.rfid));
    }
    break;
    case SENTRY_MATE_POS_CMD_ID:
    {
        memcpy(&referee_data.ground_robot_position, frame + index, sizeof(referee_data.ground_robot_position));
    }
    break;
    case SENTRY_SELF_DECISION_CMD_ID:
    {
        memcpy(&referee_data.sentry_info, frame + index, sizeof(referee_data.sentry_info));
    }
    break;
    case TINY_MAP_RECEIVE_SENTRY_CMD_ID:
    {
        memcpy(&referee_data.map, frame + index, sizeof(referee_data.map));
    }
    break;
    default:
    {
        break;
    }
    }
}

void get_chassis_power_and_buffer(fp32 *buffer)
{
    *buffer = referee_data.power_heat.buffer_energy;
}

uint8_t get_robot_id(void)
{
    return referee_data.robot_status.robot_id;
}

void get_shoot_heat0_limit_and_heat0(uint16_t *heat0_limit, uint16_t *heat0)
{
    *heat0_limit = referee_data.robot_status.shooter_barrel_heat_limit;
    *heat0 = referee_data.power_heat.shooter_17mm_1_barrel_heat;
}

void get_shoot_heat1_limit_and_heat1(uint16_t *heat1_limit, uint16_t *heat1)
{
    *heat1_limit = referee_data.robot_status.shooter_barrel_heat_limit;
    *heat1 = referee_data.power_heat.shooter_17mm_2_barrel_heat;
}
