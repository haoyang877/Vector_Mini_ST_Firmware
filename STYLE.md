# 编程规范

核对日期：2026-12-18。本文件是 5D 通用电机驱动平台仓库自有代码的唯一编程规则来源。
职责、依赖和状态所有权见 [ARCHITECTURE.md](ARCHITECTURE.md)，执行流程见 [AGENTS.md](AGENTS.md)。

## 决策顺序与适用范围

按顺序判断：明确的当前需求与接口契约；正确性、实时性和硬件约束；职责与数据归属；
可读性与实现简洁；最后是命名和排版。需求与约束不兼容时先说明冲突，不静默改变功能。
精简实现不等于授权裁剪功能。具体例外写明对象、理由、适用范围和唯一来源；
局部约定不能无说明地成为全仓规则，历史报告不能覆盖当前契约。

以下原则用于每次新增与修改：主流程直接可读；模块职责明确；可变数据有明确维护者；
优先删除重复逻辑；接口服务真实需求；重构保持约定行为。
新代码直接遵循本规范，已有代码在触及时整理；大范围重构单独计划，不夹带全仓改名。

- 适用于 `platform/`、`compat/`、`products/`、`shared/`、`sim/`、`tests/` 和 `tools/` 中的自有代码。
- `vendor/` 下的厂商 CMSIS 与外设 SDK 保持原样，不统一格式也不改写上游源码。
- 根目录 `.editorconfig`、`.clang-format` 和 `pyproject.toml`（Ruff）是格式来源，不新增模块级竞争规则。

## 设计判定表

| 决策 | 采用条件 | 不采用的理由 |
| --- | --- | --- |
| 提取函数 | 独立可理解的职责、真实复用、模块边界或复杂算法验证需要 | 一次简单取字段或纯转发；仅为了降低行数 |
| 拆分文件 | 职责、依赖或生命周期不同，能够形成清楚接口 | 文件较长但业务不可分；为每个函数建文件 |
| 使用结构体 | 同一业务对象、相近生命周期的数据需要共同传递或维护 | 仅为少几个参数混入无关对象；重复存一份状态 |
| 公开全局对象 | 有真实跨文件共享或调试需求，明确拥有者、读写者和同步方式 | 省去接口而允许任意模块修改内部状态 |
| 增加检查 | 外部输入、硬件结果或接口契约要求，失败有明确处理 | 已由同一信任边界验证且未变化的数据逐层重复检查 |
| 提取共用逻辑 | 多个真实调用者的单位、时序、所有权和错误语义一致 | 仅语法相似，靠模式开关或回调拼接不同业务 |
| 增加单实现接口 | 真实硬件边界、必要测试边界或稳定 ABI | 假设将来可能有第二种实现 |

优先顺序：删除已确认不需要的行为 → 复用现有实现 → 使用已有标准/平台能力 →
新增最小直接实现 → 有真实需求时提取共用模块。函数长度只是提示，不是拆分指标。
简单重复与复杂通用框架之间优先选择前者，不创建 utils/helpers 杂物模块。

## C/C++ 命名

| 对象 | 唯一写法 | 示例 |
| --- | --- | --- |
| 文件 | snake_case，名称表达职责 | pi_controller.c / pi_controller.h |
| 公共函数 | Module_ActionObject，一个模块一个前缀 | PiController_TrackOutput |
| 私有函数 | static + snake_case | clamp_output |
| 类型 | PascalCase，不添加冗余 _TypeDef | PiController |
| 局部变量、参数、成员 | snake_case，无存储前缀 | sample_period_s |
| 文件私有对象 | static + s_ + snake_case | s_motor_state |
| 对外可变对象 | g_ + 所属模块 + 业务名，只定义一次 | g_motor_context |
| 宏和枚举常量 | UPPER_SNAKE_CASE | MOTOR_MAX_CURRENT_A |

文件私有 const 对象同样使用 s_，不因 const 再建立一套命名；局部 const 使用普通变量规则。
外部全局必须在所属模块头中声明，调用方不自行复制 extern。
同一概念保持同名，不混用 Motor/MotorCtrl/Mc；成员不重复结构体已经表达的完整上下文。

| 动词 | 固定语义 |
| --- | --- |
| Init | 建立初始状态；说明重复调用和失败时状态 |
| Configure | 应用配置；说明是否保留运行状态 |
| Start / Stop | 请求或执行开始/停止；明确返回是否代表动作完成 |
| Reset | 按约定重置运行状态；明确保留哪些配置 |
| Run / Step / Update | 一次计算、状态推进或数据更新，说明调用节拍；不为统一动词批量改旧接口 |
| Sample / Read | 获取测量或外部数据，可有硬件读取副作用 |
| Get / Is / Has / Can | 只读查询，不暗中推进状态或执行硬件动作 |
| Set / Validate / Publish / Cancel | 分别表示赋值、检查、发布和取消，说明具体副作用 |

缩写固定为 Elec、Mech、Vel、Pos、Config、Param；不混用 Ele、Mec 或含糊的 Cal。
Current、Voltage、Temperature、Calibration 写全。领域缩写使用 Foc、Pi、Pwm、Adc、Lut、
Mcu、Svm、Id、Iq、Vd、Vq、Q15；宏中大写、变量中小写。外部协议/SDK/ABI 的规范名称保留。

物理值带单位或表示后缀：_a、_v、_rad、_rad_s、_rad_s2、_s、_ms、_us、_counts、_q15。
ticks 仅指节拍数，不能替换会话代次。目标、测量、滤波和实际施加量分别使用
target、measured、filtered、applied；标志使用 requested、active、valid 等确切事实。
复用算法的输入/输出单位随调用者变化时，可用 reference、feedback、output，
但必须在接口中写清单位关系，不能误标为某一种物理量。单位换算放在边界。

## 表达、数据和接口

- 四空格、无 Tab、Allman 大括号，所有 if/else/for/while/do 语句体使用大括号。
  目标 100 列；中文注释人工适当换行。超过四层嵌套时优先整理流程。
- **严禁使用 `goto` 语句**：自有 C/C++ 代码（`platform/`、`compat/`、`products/`、`shared/`、`sim/`）禁止出现任何 `goto` 跳转或标签式流程跳转；多分支失败收敛使用早返回或静态辅助函数，循环与窗口控制使用结构化布尔状态变量，由 `tools/verify.py` Gate 1 全仓静态拦截。
- 有副作用的步骤按执行顺序展开，不把多个初始化/业务调用串在 &&、|| 或逗号表达式中。
  纯条件判断可使用短路表达式；失败流程明确保留原调用顺序。
- 能在编译期确定的数据使用静态初始化；需要运行信息时才增加初始化步骤。
  Init、Configure、Reset 不互相代替，不机械增加 initialized/ready 标志。
- 配置、命令、运行状态和存储记录区分语义；无需为了分类强制新增嵌套结构或复制字段。
  能推导的状态不重复缓存；确需快照/缓存时按架构所有权规则说明一致性。
- 检查集中在负责该契约的边界；可信内部计算可依赖有文档的前置条件。
  新增边界须明确非空、有限值、长度/范围、失败状态及其责任方。
  不因简化删除既有保护或改变错误语义；具体 BSP 行为以其现行契约为准。
- 确实可能失败且调用方需要处理时返回 bool 或必要的错误码；无失败语义时返回 void。
  不机械要求所有接口使用错误枚举，不隐藏失败或臆造成功状态。
- 公共头自包含，只公开调用方需要的类型与接口；内部辅助函数先用 static。
  仅多个内部调用者不足以成为公共 API，跨模块共享还须满足设计判定表。
- 协议/存储使用明确位宽和必要的尺寸、偏移检查，不依赖内存布局直接替代协议编解码。
  重命名须检查所有调用方、工程输入、测试和文档；冻结 ABI 变更需独立版本迁移。
- **魔法数字与跨层常量四级治理**（零 Flash/RAM 额外成本）：
  1. 跨层枚举、状态机码与位掩码（如 `CyclicCtrlResult`、`ObserverGeomMode`、`DirectDriveHoldPhase`、`CommSaveKind`、`CommJobResult`、`AXIS_OUT_FLAG_*`、`PARAM_STS_FLAG_*`、`BOOT_REQUEST_MAGIC`）统一归口 [platform_types.h](platform/base/platform_types.h)，严禁在 Layer 2/3 运行层返回或硬编码协议线结果码（如 `5U`/`6U`/`11U`），须由协议层显式映射；
  2. 参数 ID 一律由单一数据源 [params.def](platform/runtime/params.def) 自动派生为 `ParamId` 枚举（`PARAM_ID_<field>`），`runtime/` 与 `compat/` 禁止手写 `0x0202U` 类裸十六进制参数号（协议层保持不引入 `param_store.h` 时使用局部具名宏）；
  3. 协议线状态/模式/有效位/哨兵值统一收口于协议内部头（如 [proto_yg_ext_internal.h](platform/protocol/proto_yg_ext_internal.h)），跨语言字节流契约同步沉淀于 [golden_vectors.json](shared/protocol/golden_vectors.json)；
  4. 单模块物理门限与定时参数（如死区、窗口、缺流超时）使用带单位后缀的模块局部 `#define`（如 `CYCLIC_POS_WINDOW_STD_RAD`、`DD_HOLD_SETTLE_TIME_S`），禁止裸浮点/整数散落算法分支。
- ISR/快环工作量有界，不分配、不阻塞、不执行 Flash/存储、CRC 批处理或无界日志。
  时序、临界区及硬件边界遵循 ARCHITECTURE.md。

## 注释与契约

仓库自有注释/docstring 使用简洁中文，解释用途、单位、所有权、约束和非直观设计原因，
不逐句翻译代码。私有简单函数无需重复注释，复杂算法在决策点解释原因。
公共 C/C++ 声明必须有中文 Doxygen：@brief、每个具名参数的 @param、非 void 的 @return。
调用环境、硬件副作用、阻塞、串行访问或安全前提使用 @note；失败描述必须符合实现。

## Python 与工具

- 使用锁定版本的 Ruff；公共辅助函数和非简单数据结构有类型注解。
- 使用 pathlib.Path，明确 subprocess 返回码；命令失败说明原因和修复方式。
- 可执行行为放 main，导入无设备访问或其他执行副作用；路径、环境和会话显式传入。
- 不用 assert 处理硬件安全前提、输入验证、STOP 或关断确认；离线测试断言可用。
- 业务辅助逻辑留在所属工具模块（`tools/`）；共用工具遵守同一设计判定表，不为共享加入产品特例分支。

## 检查与重构验收

| 内容 | 执行方式 |
| --- | --- |
| 架构依赖边界、26 头严格警告 DAG、零 `goto` 检查、目标契约与 `.uvprojx` 双向同步 | `python tools/verify.py`（Gate 1~2） |
| 闭环物理仿真（含 UBSan/ASan 零 UB）、体积/栈审计与双 MCU 声明式预算链接 + OTA 校验 | `python tools/verify.py`（Gate 3~6） |
| 单元测试（含共享黄金向量）、CLI 离线仿真、Ruff 检查与文档卫生 | `python tools/verify.py`（Gate 7~9） |
| 干净工作树发布清单生成与相对基线增量审计 | `python tools/release.py` |
| 职责、命名词义、拆分、所有权 | 人工评审；自动检查器不代表全部规则已自动覆盖 |
| 实机行为、功率热安全与时序 | 显式授权台架场景下通过 `tools/commission_cli.py` 验证 |

格式化时指定本次文件，避免改动别人的工作；不新增相互竞争的模块规则。
共享实现要有针对性测试；已有测试覆盖且仅整理命名/格式/注释时，优先复用，
不要新增只复述实现的测试。执行级别统一见 AGENTS.md。

显著重构先记录目标、不变行为、调用者、基线、验收和回退，再分阶段实施。
结构调整与功能、参数、协议或保护策略改变分开；不保留无清理期限的双运行路径。
根据影响比较 ABI、状态/故障、控制输出、执行次序、时序、栈及 ROM/RAM。
生成日志和二进制归 outputs，旧结果不作为当前证据。
未解释的输出、ABI、资源或镜像变化必须查明；源码位置/调试信息变化引起的差异也应说明。
已有失败和未测范围单独记录，不把局部通过表述为整仓或硬件通过。

## 标准样例

生产样例：[drive_foc.h](platform/kernel/drive_foc.h) / [drive_foc.c](platform/kernel/drive_foc.c) 与 [axis_runtime.h](platform/runtime/axis_runtime.h)。
阅读顺序为结构体契约 → Init / Configure → StepFast / StepCtrl → Reset。

| 规范决策 | 5D 内核样例体现 |
| --- | --- |
| 真实模块边界 | 算法零 `#if MCU/BOARD` 条件编译，不依赖 MCU 寄存器或协议帧格式 |
| 状态所有权 | 上层 `AxisRuntime` 持有并按上下文边界串行访问，无隐藏全局可变状态 |
| 数据聚合 | 配置与运行态边界清晰，热路径只读快照零拷贝、零动态分配 |
| 检查边界 | 边界入口做三重硬钳位，20 kHz 快环可依赖前置契约做到 O(1) 零除法 |
| 命名与单位 | 物理量固定 SI 单位后缀（`_a`/`_v`/`_rad`/`_rad_s`/`_nm`/`_s`） |

该样例只适合可信输入的确定性计算，不能把“不逐拍校验”照搬到协议、Flash 或硬件入口。
新增维度驱动（功率板、MCU、电机、传感器、负载）时直接参考同层已有实现，保持接口正交，不复制产品限值。
