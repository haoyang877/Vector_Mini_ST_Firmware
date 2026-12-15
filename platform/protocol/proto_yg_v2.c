#include "protocol_port.h"

#include <stddef.h>
#include <string.h>

/*
 * [横9] YG v2 精简指令/参数/遥测协议适配器（同样零硬件与 FOC 依赖）：
 * - 帧格式：[0]=cmd_type, [1]=axis, [2..3]=param_id/sub_cmd, [4..7]=u32/f32 payload
 *   0x01: 设目标 (sub=ControlMode, payload=f32)
 *   0x02: 关波停机 / 清错 (sub=0 关波, 1 清错, 2 启动自辨识)
 *   0x10: 读参数 / 0x11: 写参数 / 0x12: 保存用户参数 / 0x13: 恢复默认
 *   0x20: 读 64B 故障黑匣子
 */

static uint8_t s_node_id = 1U;
static uint32_t s_seq = 0U;

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8U);
}

static uint32_t read_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) | ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static void write_u32_le(uint8_t *p, uint32_t val)
{
    p[0] = (uint8_t)(val & 0xFFU);
    p[1] = (uint8_t)((val >> 8U) & 0xFFU);
    p[2] = (uint8_t)((val >> 16U) & 0xFFU);
    p[3] = (uint8_t)((val >> 24U) & 0xFFU);
}

PlatformStatus
Protocol_Init(const DriveService *service, const ProtocolBusLink *link, uint8_t node_id)
{
    if (service == NULL || link == NULL)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    s_node_id = node_id;
    s_seq = 0U;
    return PLAT_OK;
}

void Protocol_Poll(const DriveService *service, const ProtocolBusLink *link, uint32_t now_ms)
{
    CanFrame rx;
    while (link->pop_rx(link->bus_index, &rx))
    {
        if (rx.id != (0x300U + (uint32_t)s_node_id) || rx.dlc < 8U)
        {
            continue;
        }
        uint8_t op = rx.data[0];
        uint8_t axis = rx.data[1];
        uint16_t sub = read_u16_le(&rx.data[2]);
        uint32_t payload = read_u32_le(&rx.data[4]);

        if (axis >= service->axis_count)
        {
            continue;
        }

        CanFrame tx;
        memset(&tx, 0, sizeof(tx));
        tx.id = 0x380U + (uint32_t)s_node_id;
        tx.dlc = 8U;
        tx.data[0] = op;
        tx.data[1] = axis;

        if (op == 0x01U)
        {
            AxisCommand cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.cmd_seq = ++s_seq;
            cmd.timestamp_ms = now_ms;
            cmd.op = CMD_OP_SET_TARGET;
            cmd.mode = (ControlMode)sub;
            float val_f = 0.0f;
            memcpy(&val_f, &payload, sizeof(val_f));
            if (cmd.mode == CTRL_MODE_TORQUE)
            {
                cmd.payload.torque.torque_nm = val_f;
            }
            else if (cmd.mode == CTRL_MODE_SPEED)
            {
                cmd.payload.speed.speed_rad_s = val_f;
            }
            else
            {
                cmd.payload.position.pos_rad = val_f;
            }
            bool ok = service->post_command(service->user_ctx, axis, &cmd);
            tx.data[2] = ok ? (uint8_t)PLAT_OK : (uint8_t)PLAT_ERR_BUSY;
            AxisTelemetry tel;
            service->read_telemetry(service->user_ctx, axis, &tel);
            uint32_t pos_bits = 0U;
            memcpy(&pos_bits, &tel.joint_pos_rad, 4U);
            write_u32_le(&tx.data[4], pos_bits);
            (void)link->push_tx(link->bus_index, &tx);
        }
        else if (op == 0x02U)
        {
            AxisCommand cmd;
            memset(&cmd, 0, sizeof(cmd));
            cmd.cmd_seq = ++s_seq;
            cmd.timestamp_ms = now_ms;
            if (sub == 0U)
            {
                cmd.op = CMD_OP_DISABLE;
            }
            else if (sub == 1U)
            {
                cmd.op = CMD_OP_CLEAR_FAULT;
            }
            else
            {
                cmd.op = CMD_OP_START_COMMISSIONING;
                cmd.payload.commissioning.task_id = (uint8_t)payload;
            }
            (void)service->post_command(service->user_ctx, axis, &cmd);
            tx.data[2] = (uint8_t)PLAT_OK;
            (void)link->push_tx(link->bus_index, &tx);
        }
        else if (op == 0x10U)
        {
            ParamType ptype = PARAM_TYPE_U32;
            uint32_t raw = 0U;
            PlatformStatus st = service->read_param(service->user_ctx, axis, sub, &ptype, &raw);
            tx.data[2] = (uint8_t)st;
            tx.data[3] = (uint8_t)ptype;
            write_u32_le(&tx.data[4], raw);
            (void)link->push_tx(link->bus_index, &tx);
        }
        else if (op == 0x11U)
        {
            ParamType ptype = (ParamType)(rx.data[3] & 0x03U);
            uint16_t pid = (uint16_t)rx.data[2] | ((uint16_t)(rx.data[3] >> 2U) << 8U);
            PlatformStatus st = service->write_param(service->user_ctx, axis, pid, ptype, payload);
            tx.data[2] = (uint8_t)st;
            (void)link->push_tx(link->bus_index, &tx);
        }
        else if (op == 0x12U)
        {
            tx.data[2] = (uint8_t)service->save_user_params(service->user_ctx, axis);
            (void)link->push_tx(link->bus_index, &tx);
        }
        else if (op == 0x13U)
        {
            tx.data[2] = (uint8_t)service->restore_defaults(service->user_ctx, axis);
            (void)link->push_tx(link->bus_index, &tx);
        }
        else if (op == 0x20U)
        {
            FaultFreezeFrame freeze;
            if (service->read_freeze_frame(service->user_ctx, axis, &freeze))
            {
                tx.dlc = 64U;
                tx.flags = CAN_FRAME_FLAG_FDF;
                memcpy(tx.data, &freeze, sizeof(freeze));
                (void)link->push_tx(link->bus_index, &tx);
            }
        }
    }
}
