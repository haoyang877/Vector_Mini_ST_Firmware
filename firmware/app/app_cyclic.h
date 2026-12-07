#ifndef APP_CYCLIC_H
#define APP_CYCLIC_H

#include "motor_state_machine.h"
#include "yg_protocol.h"

/**
 * @brief 仅在节点和已生效产品角色对应时安装周期位置服务。
 * @param endpoint 启动时尚未开放接收的协议端点。
 * @param machine 拥有该轴运动准入和外环的状态机，寿命覆盖端点。
 */
void AppCyclic_Init(ProtocolEndpoint *endpoint, MotorStateMachine *machine);
#endif
