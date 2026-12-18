#ifndef PROTO_YG_CYCLIC_H
#define PROTO_YG_CYCLIC_H

#include "proto_yg_ext_internal.h"

#ifndef CFG_ENABLE_CYCLIC_STREAM
#define CFG_ENABLE_CYCLIC_STREAM 0
#endif

#if CFG_ENABLE_CYCLIC_STREAM
bool YgCyclic_CapsEnabled(const DriveService *svc);
void YgCyclic_HandleBroadcast(const DriveService *svc, const yg_protocol_frame_view_t *req);
uint32_t YgCyclic_HandleControl(const DriveService *svc,
                                const yg_protocol_frame_view_t *req,
                                uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE]);
void YgCyclic_PollFeedback(const DriveService *svc, const ProtocolBusLink *link);
#else
static inline bool YgCyclic_CapsEnabled(const DriveService *svc)
{
    (void)svc;
    return false;
}

static inline void YgCyclic_HandleBroadcast(const DriveService *svc,
                                            const yg_protocol_frame_view_t *req)
{
    (void)svc;
    (void)req;
}

static inline uint32_t YgCyclic_HandleControl(const DriveService *svc,
                                              const yg_protocol_frame_view_t *req,
                                              uint8_t rep[YG_PROTOCOL_MAX_PAYLOAD_SIZE])
{
    (void)svc;
    (void)req;
    YgProtocol_WriteU16Le(rep, YG_RES_UNSUPPORTED);
    return 4U;
}

static inline void YgCyclic_PollFeedback(const DriveService *svc, const ProtocolBusLink *link)
{
    (void)svc;
    (void)link;
}
#endif

#endif /* PROTO_YG_CYCLIC_H */
