#include "protocol_port.h"

#include <stddef.h>
#include <string.h>

/*
 * [横9] 极简 8 字节 MIT CAN 协议适配器：
 * - 零硬件/板级/FOC 头文件依赖，只通过 DriveService 交互；
 * - 控制帧（CAN ID = base_id + axis）：8 字节直打包 [pos16, vel12, kp12, kd12, tau12]；
 * - 特殊指令帧（前 7 字节 0xFF）：0xFC 进运行 / 0xFD 关波 / 0xFB 清错 / 0xFA 读 64B 黑匣子。
 */

static uint8_t s_base_node_id = 1U;
static uint32_t s_cmd_seq = 0U;

static float uint_to_float(uint32_t raw, float vmin, float vmax, uint8_t bits)
{
    float span = vmax - vmin;
    float max_code = (float)((1U << bits) - 1U);
    return vmin + ((float)raw * span) / max_code;
}

static uint32_t float_to_uint(float val, float vmin, float vmax, uint8_t bits)
{
    if (val < vmin)
    {
        val = vmin;
    }
    else if (val > vmax)
    {
        val = vmax;
    }
    float span = vmax - vmin;
    float max_code = (float)((1U << bits) - 1U);
    return (uint32_t)(((val - vmin) * max_code) / span + 0.5f);
}

static void
send_feedback_frame(const DriveService *service, const ProtocolBusLink *link, uint8_t axis)
{
    AxisTelemetry tel;
    service->read_telemetry(service->user_ctx, axis, &tel);

    uint32_t p_int = float_to_uint(tel.joint_pos_rad, -12.5f, 12.5f, 16U);
    uint32_t v_int = float_to_uint(tel.joint_vel_rad_s, -45.0f, 45.0f, 12U);
    uint32_t t_int = float_to_uint(tel.torque_est_nm, -25.0f, 25.0f, 12U);

    CanFrame tx;
    memset(&tx, 0, sizeof(tx));
    tx.id = 0x100U + (uint32_t)s_base_node_id + (uint32_t)axis;
    tx.dlc = 8U;
    tx.data[0] = (uint8_t)((s_base_node_id + axis) & 0xFFU);
    tx.data[1] = (uint8_t)(p_int >> 8U);
    tx.data[2] = (uint8_t)(p_int & 0xFFU);
    tx.data[3] = (uint8_t)(v_int >> 4U);
    tx.data[4] = (uint8_t)(((v_int & 0x0FU) << 4U) | ((t_int >> 8U) & 0x0FU));
    tx.data[5] = (uint8_t)(t_int & 0xFFU);
    tx.data[6] = (uint8_t)(((uint8_t)tel.state << 4U) | ((uint8_t)tel.active_mode & 0x0FU));
    tx.data[7] = (uint8_t)(tel.fault_bits != 0U ? 1U : 0U);
    (void)link->push_tx(link->bus_index, &tx);
}

PlatformStatus
Protocol_Init(const DriveService *service, const ProtocolBusLink *link, uint8_t node_id)
{
    if (service == NULL || link == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    s_base_node_id = node_id;
    s_cmd_seq = 0U;
    return PLAT_OK;
}

void Protocol_Poll(const DriveService *service, const ProtocolBusLink *link, uint32_t now_ms)
{
    CanFrame rx;
    while (link->pop_rx(link->bus_index, &rx))
    {
        if (rx.id < (uint32_t)s_base_node_id ||
            rx.id >= (uint32_t)s_base_node_id + (uint32_t)service->axis_count || rx.dlc < 8U)
        {
            continue;
        }
        uint8_t axis = (uint8_t)(rx.id - (uint32_t)s_base_node_id);
        bool is_special = true;
        for (unsigned i = 0U; i < 7U; ++i)
        {
            if (rx.data[i] != 0xFFU)
            {
                is_special = false;
                break;
            }
        }

        AxisCommand cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.cmd_seq = ++s_cmd_seq;
        cmd.timestamp_ms = now_ms;

        if (is_special)
        {
            if (rx.data[7] == 0xFDU)
            {
                cmd.op = CMD_OP_DISABLE;
                (void)service->post_command(service->user_ctx, axis, &cmd);
            }
            else if (rx.data[7] == 0xFBU)
            {
                cmd.op = CMD_OP_CLEAR_FAULT;
                (void)service->post_command(service->user_ctx, axis, &cmd);
            }
            else if (rx.data[7] == 0xFAU)
            {
                /* 回传 64 字节故障黑匣子（CAN-FD 单帧直出） */
                FaultFreezeFrame freeze;
                if (service->read_freeze_frame(service->user_ctx, axis, &freeze))
                {
                    CanFrame tx;
                    memset(&tx, 0, sizeof(tx));
                    tx.id = 0x200U + (uint32_t)s_base_node_id + (uint32_t)axis;
                    tx.dlc = 64U;
                    tx.flags = CAN_FRAME_FLAG_FDF;
                    memcpy(tx.data, &freeze, sizeof(freeze));
                    (void)link->push_tx(link->bus_index, &tx);
                }
                continue;
            }
        }
        else
        {
            uint32_t p_raw = ((uint32_t)rx.data[0] << 8U) | (uint32_t)rx.data[1];
            uint32_t v_raw = ((uint32_t)rx.data[2] << 4U) | ((uint32_t)rx.data[3] >> 4U);
            uint32_t kp_raw = (((uint32_t)rx.data[3] & 0x0FU) << 8U) | (uint32_t)rx.data[4];
            uint32_t kd_raw = ((uint32_t)rx.data[5] << 4U) | ((uint32_t)rx.data[6] >> 4U);
            uint32_t t_raw = (((uint32_t)rx.data[6] & 0x0FU) << 8U) | (uint32_t)rx.data[7];

            cmd.op = CMD_OP_SET_TARGET;
            cmd.mode = CTRL_MODE_MIT_IMPEDANCE;
            cmd.payload.mit.pos_rad = uint_to_float(p_raw, -12.5f, 12.5f, 16U);
            cmd.payload.mit.vel_rad_s = uint_to_float(v_raw, -45.0f, 45.0f, 12U);
            cmd.payload.mit.kp = uint_to_float(kp_raw, 0.0f, 500.0f, 12U);
            cmd.payload.mit.kd = uint_to_float(kd_raw, 0.0f, 10.0f, 12U);
            cmd.payload.mit.torque_ff_nm = uint_to_float(t_raw, -25.0f, 25.0f, 12U);
            (void)service->post_command(service->user_ctx, axis, &cmd);
        }

        send_feedback_frame(service, link, axis);
    }
}
