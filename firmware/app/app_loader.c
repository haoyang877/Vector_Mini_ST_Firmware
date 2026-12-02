#include "app_loader.h"
#include "application_config.h"
#include "boot_hw.h"
#include "bsp_system.h"

#define BOOT_ENTRY_TIMEOUT_MS 1000U
#define BOOT_HEALTH_INTERVAL_MS 100U
#define BOOT_REQUIRED_HEALTHY_INTERVALS 11U

#if defined(YG_APP_LOADER_IMAGE) && YG_APP_LOADER_IMAGE
/* 56负责停机交接；57仅在持续健康且关相时持久确认当前试运行镜像。 */
/**
 * @brief 处理镜像确认请求，复核连续健康记录、当前健康状态、通信及数字关相。
 * @param context 初始化时绑定的 Loader 实例。
 * @param version 主机核对的当前镜像版本。
 * @param crc32 主机核对的当前镜像CRC32。
 * @return 全部条件满足且底层确认成功时返回true，否则返回false。
 * @note 前台回调；禁止与进入Loader事务并行。无论成功与否都刷新身份页。
 */
static bool try_confirm_trial_image(void *context, uint32_t version, uint32_t crc32)
{
    AppLoader *loader = context;
    uint32_t supervisor_ticks;
    bool confirmed = false;
    if (loader->supported && loader->request.boot_epoch == 0U &&
        loader->healthy_intervals >= BOOT_REQUIRED_HEALTHY_INTERVALS &&
        MotorStateMachine_ReadBootHealth(loader->state_machine, &supervisor_ticks) &&
        *loader->communication_ready && Protocol_IsReady(loader->endpoint) &&
        MotorStateMachine_ArePhasesDisabled(loader->state_machine))
    {
        confirmed = BootHw_Confirm(version, crc32);
    }
    loader->publish_identity(loader->identity_context);
    return confirmed;
}

/**
 * @brief 比较两次Loader请求是否属于同一事务，供重发查询复用已登记的结果。
 * @param left 第一个有效请求，非NULL。
 * @param right 第二个有效请求，非NULL。
 * @return 随机事务标识、来源节点和序号全部一致时返回true。
 * @note 纯比较；boot_epoch是主机生成的事务标识，不是设备持久启动次数。
 */
static bool matches_loader_entry_transaction(const BootEntryRequest *left,
                                             const BootEntryRequest *right)
{
    return left->boot_epoch == right->boot_epoch && left->source_node == right->source_node &&
           left->sequence == right->sequence;
}

/**
 * @brief 根据交接截止时间和实际停机状态推进已登记的Loader请求。
 * @param now_ms 当前单调毫秒计数，允许32位自然回绕。
 * @note 前台调用；仅推进PENDING/READY，超时优先判定，拒绝或失败终态不再恢复。
 *       READY仅表示可回复交接票据，不执行复位。
 */
static void update_loader_entry_readiness(AppLoader *loader, uint32_t now_ms)
{
    if (loader->result != BOOT_ENTRY_PENDING && loader->result != BOOT_ENTRY_READY)
    {
        return;
    }
    if ((uint32_t)(now_ms - loader->entry_started_ms) >= BOOT_ENTRY_TIMEOUT_MS)
    {
        loader->result = BOOT_ENTRY_FAILED;
    }
    else if (MotorStateMachine_IsStopped(loader->state_machine))
    {
        loader->result = BOOT_ENTRY_READY;
    }
    else
    {
        loader->result = BOOT_ENTRY_PENDING;
    }
}

/**
 * @brief 登记或查询进入Loader事务，并返回当前结果及可用的交接票据。
 * @param context 初始化时绑定的 Loader 实例。
 * @param request 借用的请求；NULL、零事务标识或无效来源返回UNAVAILABLE。
 * @param reply 调用方持有的结果；NULL时不处理请求。
 * @note 前台回调；首次有效请求复制身份并请求锁定停机，相同请求可查询，其他事务被拒绝。
 *       停机请求受理不代表已关相，票据必须等poll_entry确认READY后才给出。
 */
static void register_or_query_loader_entry(void *context,
                                           const BootEntryRequest *request,
                                           BootEntryReply *reply)
{
    AppLoader *loader = context;
    uint32_t now_ms;
    if (reply == NULL)
    {
        return;
    }
    *reply = (BootEntryReply){.result = BOOT_ENTRY_UNAVAILABLE};
    if (!loader->supported || request == NULL || request->boot_epoch == 0U ||
        request->source_node == UINT8_MAX)
    {
        return;
    }
    if (loader->request.boot_epoch != 0U &&
        !matches_loader_entry_transaction(request, &loader->request))
    {
        reply->result = BOOT_ENTRY_DENIED;
        return;
    }
    now_ms = BspSystem_TimeMs();
    if (loader->request.boot_epoch == 0U)
    {
        loader->request = *request;
        loader->entry_started_ms = now_ms;
        loader->result = MotorStateMachine_LockStartsAndRequestStop(loader->state_machine)
                             ? BOOT_ENTRY_PENDING
                             : BOOT_ENTRY_DENIED;
    }
    update_loader_entry_readiness(loader, now_ms);
    reply->result = loader->result;
    reply->ack_ticket = loader->result == BOOT_ENTRY_READY ? loader->request.boot_epoch : 0U;
}

/**
 * @brief 在交接回复物理发送完成后，复核票据、时限和停机状态并尝试复位进Loader。
 * @param context 初始化时绑定的 Loader 实例。
 * @param ticket 通信层返回的64位交接票据，必须匹配当前READY事务。
 * @param success 对应回复帧是否物理发送成功；仅入队不能视为成功。
 * @note 前台回调；同一端点前台串行消费票据，已登记的停机锁禁止再次启动。
 *       发送或复位失败均不恢复票据，防止重复消费旧发送结果。
 */
static void try_enter_loader_after_ack_sent(void *context, uint64_t ticket, bool success)
{
    AppLoader *loader = context;
    if (ticket == 0U || ticket != loader->request.boot_epoch || loader->result != BOOT_ENTRY_READY)
    {
        return;
    }
    loader->result = BOOT_ENTRY_FAILED;
    if (success &&
        (uint32_t)(BspSystem_TimeMs() - loader->entry_started_ms) < BOOT_ENTRY_TIMEOUT_MS &&
        MotorStateMachine_IsStopped(loader->state_machine))
    {
        (void)BootHw_EnterLoader(*loader->node_id, loader->entry_started_ms, BOOT_ENTRY_TIMEOUT_MS);
    }
}

/** @brief 记录本次运行时读取的 Loader 可用状态，并刷新身份信息。 */
void AppLoader_Init(AppLoader *loader)
{
    loader->endpoint->loader = (BootEntryService){loader,
                                                  register_or_query_loader_entry,
                                                  try_enter_loader_after_ack_sent,
                                                  try_confirm_trial_image};
    loader->supported = BootHw_IsAvailable();
    loader->publish_identity(loader->identity_context);
}
/**
 * @brief 推进Loader停机事务，分别检查运行期喂狗与镜像确认所需健康。
 * @param loader 本实例的事务。
 * @param now_ms 通信服务执行之后读取的当前毫秒计数，允许32位自然回绕。
 * @note 每100 ms确认监督进展、通信就绪及运行健康；AT32已确认镜像允许采样与外环告警。
 *       试运行继续检查快环和外环进展、有效采样及无故障，连续11次健康才满足确认门槛。
 */
void AppLoader_Process(AppLoader *loader, uint32_t now_ms)
{
    update_loader_entry_readiness(loader, now_ms);
    if ((uint32_t)(now_ms - loader->health_checked_ms) < BOOT_HEALTH_INTERVAL_MS)
    {
        return;
    }
    loader->health_checked_ms = now_ms;
    MotorRuntimeProgress progress;
    bool runtime_healthy = MotorStateMachine_ReadRuntimeHealth(loader->state_machine, &progress);
    bool fast_and_outer_advanced = progress.fast_ticks != loader->observed_progress.fast_ticks &&
                                   progress.outer_ticks != loader->observed_progress.outer_ticks;
    runtime_healthy = runtime_healthy &&
                      (MOTOR_FIVE_PROTECTIONS_ENABLED || fast_and_outer_advanced) &&
                      progress.supervisor_ticks != loader->observed_progress.supervisor_ticks &&
                      *loader->communication_ready && Protocol_IsReady(loader->endpoint);
    loader->observed_progress = progress;
    uint32_t supervisor_ticks;
    bool boot_healthy = MotorStateMachine_ReadBootHealth(loader->state_machine, &supervisor_ticks);
    boot_healthy = boot_healthy && runtime_healthy && fast_and_outer_advanced;
    if (!boot_healthy)
    {
        loader->healthy_intervals = 0U;
    }
    else if (loader->healthy_intervals < BOOT_REQUIRED_HEALTHY_INTERVALS)
    {
        ++loader->healthy_intervals;
    }
    bool confirmed = BootHw_IsConfirmed();
    BootHw_Watchdog(confirmed ? runtime_healthy : boot_healthy);
}
#endif
