#ifndef PROTOCOL_TEST_BINDINGS_H
#define PROTOCOL_TEST_BINDINGS_H

/* 每个测试场景重新绑定精简单点；业务处理器经 app_handler 挂载。 */
static ProtocolEndpoint endpoint;

static inline bool test_reset_protocol(uint8_t node_id)
{
    endpoint = (ProtocolEndpoint){0};
    endpoint.device_status.role = PROTOCOL_DEVICE_ROLE_APP;
    return Protocol_Init(&endpoint, node_id) && Protocol_Start(&endpoint);
}
#endif
