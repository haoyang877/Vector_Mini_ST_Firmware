# 架构边界

核对日期：2026-12-14。本文件定义稳定职责、依赖、数据所有权与运行边界。
编程决策与命名统一见 [STYLE.md](STYLE.md)，执行与验证入口见 [AGENTS.md](AGENTS.md)。
当前实现详图见[软件架构](docs/architecture/software_architecture.md)，
文件归属见[代码框架](docs/architecture/software_architecture.md#产品及依赖)；历史方案不覆盖当前边界。

## 产品边界

| 目录 | 职责 |
| --- | --- |
| firmware | STM32G4 / AT32F456 共用的单轴电机 APP |
| platform / products / sim | 5D 正交通用电机驱动平台、声明式产品装配与离线物理仿真（见[5D 平台架构](docs/architecture/motor_platform_v5.md)） |
| loader | 独立升级和启动产品，不链接进 APP |
| host_app | 独立主机应用，包含 Rust GUI 候选与 Qt6 CAN FD 工具 |
| shared | 真实跨产品共享的协议、CRC、镜像、邮箱、身份和目标布局契约 |
| projects | 板级 main、Keil、启动汇编、scatter 和 CubeMX 输入 |
| tests / tools | 离线验证、构建及显式台架操作 |
| outputs | 忽略的生成证据，不是源码或当前验收结论 |

APP、Loader、主机应用保持独立可构建。shared 不依赖 APP、硬件实现或 GUI；
仅把真实共用的稳定数据契约放入 shared，不共享产品运行状态。

## 固件职责与依赖

| 层/模块 | 拥有的职责 | 不拥有的职责 |
| --- | --- | --- |
| projects/main | 板级入口、中断连接、调用启动和主循环 | 寄存器操作与领域算法 |
| app 的 app、app_loader、app_rtt | 顶层组装、主循环调度、RTT 输出与 Loader 交接 | 底层算法与 MCU 寄存器 |
| app/protocol（app_protocol） | 统一精简协议（v2 Lean）编解码与轴服务分发 | 底层算法、产测与 MCU 寄存器 |
| app/diagnostics（app_hardware_check、hardware_check_state） | 可选产线硬件检测，经对齐存储复用轴维护区 | 修改轴控制核心或依赖协议适配 |
| app/axis（motor_axis、motor_axis_parameters、motor_state_machine、motor_calibration） | 独立轴数据、快慢环调度、五态机与功率许可、标定发布与前台参数维护 | 协议层、产测与厂商驱动 |
| motor | 控制、测量、反馈、标定、保护等领域功能 | APP 调度实现和具体厂商依赖 |
| communication | 接收、解包、通过约定接口交付业务、打包回复 | 直接访问 APP 运行私有对象或 Watch 入口 |
| parameters / config | 参数默认值、验证、存储转换及板型/电机配置 | 在线控制状态或重复的活动参数所有权 |
| BSP | 外设、硬件读写、物理换算和平台差异 | 协议策略、运行准入和领域生命周期 |

依赖方向：板级入口 → APP 组装/运行时 → 领域模块和 BSP 公共接口。
APP 连接 communication、parameters 与领域服务；communication 使用 shared 契约。
motor 和 parameters 不依赖 APP 实现。纯数学/PI 等计算模块不依赖 BSP。
领域模块只有确需采样或输出时才使用 BSP API，不把全部算法串成硬件调用链。

- 跨边界使用所属模块的明确接口，层内不增加没有语义的转发层。
- 相邻源码与头按职责组织；不为未来功能建空目录、devices 包装、工厂或注册表。
- BSP 公共头只暴露项目类型、能力、单位和时序，不暴露 HAL/SDK 类型、句柄、引脚或寄存器。
- 各 MCU 直接实现同一 BSP 接口，硬件差异集中在板级资源、firmware/config 能力宏与对应 BSP 实现，
  不将裸板型 #ifdef 散布到可移植层。
- 配置集中于 firmware/config；目标布局契约位于 shared/targets；
  不在多个层重复定义同一配置事实。
- CubeMX 生成区手改限 USER CODE，资源变更核对 .ioc 与生成入口。
- 当前 BSP 的初始化、采样、PWM、编码器、CAN 和 Flash 语义由
  [BSP 职责约定](docs/architecture/bsp_design_rules.md) 唯一维护。
  main 对 interrupt_map.h 的有限引用也按该契约，不能扩展为直接硬件访问权限。

## 数据所有权与调试

- MotorAxis 持有单轴活动配置、控制状态、FOC 和反馈对象；
  每轴 MotorStateMachine 持有运行状态。[电机状态机](firmware/app/axis/motor_state_machine.c) 在事件发生的上下文判断启相、关相、标定完成和故障恢复条件，并提交主状态。
  具体字段归属见[参数所有权](docs/architecture/parameter_ownership_v1.md)。
- 配置、命令、运行状态和存储记录分别建模；同一有效事实有一个维护者。
  小对象可在同一结构体中分组，不为分类增加状态副本或机械拆分。
- 算法可接受调用方持有的显式状态对象；调用方负责生命周期和串行访问，
  算法不再维护隐藏的第二份状态。PI 控制器为此模式的生产样例。
- 跨模块交换明确命令、只读视图或必要快照；快照注明产生者、有效期及一致性，
  缓存注明更新条件，不让消费者回写所有者内部状态。
- 需要 Keil Watch 时可公开所属模块的 g_ 对象；调试与正常业务共用实际状态，
  不另建一套持续同步的镜像。观察只读，控制使用已定义的命令字段与处理入口。
- 调试写入须遵守对象的执行上下文与同步契约；全局可见不等于任意时刻可以写入。
  不允许调试入口绕过既有准入、故障和实际关相确认。
- 静态存储满足当前单轴需求，固件不引入堆分配；不为未来多实例需求添加上下文管理框架。

## 运行时边界

- main 按 Bsp_Init → App_Init → Bsp_Start → App_Start 连接；主循环调用 App_Process。
  初始化和开始执行的具体副作用服从 BSP/APP 契约，调用次序显式可读。
- 快中断展示采样 → 反馈/控制或标定 → 计数等实际顺序；硬件确认和清标志仍由 BSP 完成。
  快慢环周期取自现行配置，架构文档不重复硬编码易变化的频率。
- 算法计算、业务调度和硬件操作分离；ISR 工作量有界，前台负责协议和关相后的 Flash 操作。
- 配置只在约定边界发布，运行中不能观察到半更新对象；功率资格由其业务所有者维护。
- 临界区仅覆盖真实共享状态的一致性要求，不把整个业务流程包在关中断中。
  删除或缩短既有临界区前必须保留已验证的并发修复与中断优先级语义。
- 普通运行及台架命令不得暂缓 ADC 中断。前台直接写本轴目标，外环在提交时直接更新本轴控制字段。ADC 在两次字段写入之间抢占时可以看到新旧值的组合。启相仍由 ADC 复核。
  关相后的 Flash 事务可屏蔽中断，恢复时还原进入前的屏蔽状态。
- STOP 受理不等于功率已关断；故障和过期会话结果不得恢复旧输出。
- 增加实时诊断时明确工作量和调度位置，不把无界 I/O 或持久化混入控制快环。

具体线上能力见[协议入口](docs/protocols/README.md#implementation)，
板卡与配置限制见[配置说明](firmware/config/README.md)。
功能启停状态留在所属当前契约，不在本页重复维护易失效的能力清单。

## 验证边界

工程路径、架构依赖、可构建性、行为与硬件时序分别验证，不能相互替代。
源文件对照和模块编译支持各自范围内的结论，不证明完整镜像或实机已通过。
验证级别、默认命令不接触硬件的约束与交付流程统一见 AGENTS.md；
重构比较、命名和拆分判定统一见 STYLE.md。
