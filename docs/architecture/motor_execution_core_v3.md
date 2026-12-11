# 电机控制算法设计

适用：STM32G431与AT32F456共用APP。本文描述实际计算、单位、状态所有权与约束，
不记录调参过程。参数数值以当前活动配置及所属源码为准。

## 控制链与执行环境

```mermaid
flowchart LR
    C[同模式目标] --> O[速度外环或位置OTG与串级]
    O --> I[d/q电流参考]
    S[三相电流与转子角] --> F[Clarke/Park]
    I --> P[d/q PI]
    F --> P
    P --> V[电压矢量限幅]
    V --> R[预测角度逆Park]
    R --> M[SVPWM]
    M --> W[PWM比较值]
    V --> T[输出跟踪]
    T --> P
```

MotorAxis拥有配置、FOC、编码器及外环对象。主状态机决定准入、运行代际和功率启停；
算法只计算，不自行启相、迁移主状态或写Flash。
20kHz快拍执行采样和FOC；AT32外环标称4kHz，STM32外环标称2kHz，均以配置分频为准。
位置段表在前台构造，外环只采样并在约定拍交接。调用顺序和硬件延迟见[采样设计](sampling_chain_v1.md)。

| 模式 | 参考与角度 | 实际控制律 |
| --- | --- | --- |
| CURRENT | d/q电流参考；编码器或获准的磁链观测器角度 | d/q电流PI |
| SPEED | 速度目标→外环；编码器电角度 | 速度PI产生Iq，Id为0，快环执行电流PI |
| POSITION | OTG位置/速度→位置串级；编码器电角度 | 位置PD和速度PI产生Iq，快环执行电流PI |
| VQ | 目标Vq，编码器电角度 | d轴电流PI保持Id=0，q轴直接给电压；不等于两轴完全开环 |
| OPEN_CURRENT | 频率积分得到电角度，给定d/q电流 | 角度开环、电流闭环 |
| OPEN_VOLTAGE | 频率积分得到电角度，给定d/q电压 | 电压开环，仍执行实测电流限额检查 |

实现入口：[MotorControl_Step](../../firmware/motor/control/motor_control.c)、
[Foc_Step](../../firmware/motor/control/foc_output.c)。

## 单位和电机模型

算法内部使用SI浮点量：角度rad、速度rad/s、电流A、电压V、电阻Ω、电感H、磁链Wb。
机械量与电角量通过极对数p换算：`θe=pθm+零位修正`、`ωe=pωm`。
编码器历史命名q15在此表示65536 counts/圈，不是32768 counts/圈。
`rpm=ωm×60/(2π)`，输出轴速度为电机机械速度除减速比。
通信整数缩放只在[协议边界](../protocols/README.md)处理，不能混入控制器。

Id=0的永磁同步电机转矩模型为 `Te=1.5 p ψ Iq`，因此 `Kt=1.5 p ψ`。
Kt为电机轴转矩/Iq幅值，不是母线电流或相电流RMS口径。
转子惯量属于电机轴；不能因输出轴减速比再次缩放已给定的电机参数。
当前速度前馈使用显式配置的A/(rad/s²)增益，不自动由惯量构造。

## 电流变换和FOC

按源码相序：

```text
iα = ia
iβ = (ib - ic) / √3
id = iα cosθ + iβ sinθ
iq = -iα sinθ + iβ cosθ
```

电流闭环先将d/q参考按向量等比缩放到活动电流限额；标定模式还受标定电流预算约束。
STM32G431 电压模式另检查实测 d/q 电流平方和，越限报告过流。
AT32F456 所有模式使用独立的三相与母线实测电流驻留保护，详见[故障保护策略](fault_protection.md)。
电流PI分别产生Vd/Vq；代码未在该路径叠加独立的交叉耦合解耦或反电势前馈。

母线为滤波后的Vdc。最大调制幅值 `mmax=0.95×√3/2`，单轴PI电压限幅为
`Vmax=mmax×Vdc/1.5`。随后以 `mdq=1.5×Vdq/Vdc` 得到调制矢量；
若矢量幅值超过mmax，按同一比例缩小d/q，保持方向。
AT32F456 母线或相电流无效时，轴入口跳过控制计算，保留上拍 PWM 和电流 PI；
只有母线电流无效不影响控制计算。STM32G431 沿用母线无效时清调制并复位电流 PI 的行为。

逆Park使用预测角 `θ+ωe×1.5Ts`，再按扇区计算三相SVPWM占空比。
Foc_Step只提交一次PWM，随后执行输出跟踪；提交比较值不代表功率已经获准或同时更新。
`voltage_dq_v` 是限幅后的命令电压估计，不是相电压传感器测量。
原理与实现见[foc.c](../../firmware/motor/control/foc.c)，硬件装载见[PWM时序](at32f456_pwm_adc_driver.md)。

## PI离散化与抗饱和

对误差 `e=r-y`，比例项 `P=Kp e`，积分候选 `I*=I+Ki e Ts`。
只有 `P+I*` 在输出范围内，或误差方向能使饱和输出回落时，才接受积分候选。
最终输出 `u=clamp(P+I, umin, umax)`。
执行器或下级再次限幅后，`TrackOutput(u_applied)` 令
`I←clamp(I+u_applied-u, umin, umax)` 并记录实际命令。
Configure只修改增益、周期和限值，不清积分；Reset清动态值而保留配置。
每个PI由调用方持有，调用必须串行。见[PI实现](../../firmware/motor/control/pi_controller.c)。

FOC的Kp单位为V/A、Ki单位为V/(A·s)。常用连续RL模型起点为
`Kpd=Ld ωc`、`Kpq=Lq ωc`、`Kid=Kiq=R ωc`；Ki在参数中不预乘Ts。
该式是设计起点，不证明实际闭环带宽：采样保持、计算/PWM延迟、母线限制及电机运动都会改变闭环。
应分别验证离散稳定性、电流矢量饱和、幅相与工作点，不能把ωc直接称作已达成带宽。

## 速度环与可选前馈

默认速度环先推进参考斜坡。数值上升使用加速度配置、下降使用减速度配置；
只有两者均大于0才启用，否则直接采用目标。每步最多推进对应限制乘Ts，并截在目标处。
速度PI的输出是归一化值，乘配置电流上限Icfg得到Iq。
因此该增益口径下改变Icfg会改变以安培计的等效环路增益，不只是改变饱和上限。

启用SpeedFeedforward时，从初始实测速度建立状态，以限jerk、限加速度整形目标：

```text
ωn = min(100, jerk_limit / (2 acceleration_limit))
j = clamp(ωn² (vtarget-v) - 2ωn a, ±jerk_limit)
a_next = clamp(a+j Ts, ±acceleration_limit)
v_next = v+a_next Ts
Iff = clamp(Kff a_next, ±min(configured_ff_limit, 0.5 Iavailable))
```

前馈占用同一电流预算：归一化PI范围为
`[(-Iavailable-Iff)/Icfg, (Iavailable-Iff)/Icfg]`。
最终Iq按总额度限幅，再将实际PI份额回送TrackOutput。无效配置返回失败；
可用电流为0时清参考和PI。该路径不因前馈存在而取消状态机或快环保护。
实现见[speed_control.c](../../firmware/motor/control/speed_control.c)和[speed_feedforward.c](../../firmware/motor/control/speed_feedforward.c)。

## 位置OTG与位置/速度串级

PositionOtg以最多七段恒jerk多项式生成位置、速度、加速度连续的参考，终点速度和加速度为0。
短行程可省略恒加速度或巡航段；目标落在制动距离内或反向时，先制动再折返。
规划速度取位置配置与轴记录上限的较小值，加速度取加/减速度的较小值，
jerk由 `Amax/POSITION_OTG_ACCEL_RISE_TIME_S` 得到。
当重规划目标与预测制动终点的位移差落在单精度舍入范围内，先完成制动，再从静止用对称恒 jerk 段补足可分辨的剩余位移，仍遵守相同速度、加速度与 jerk 限制。

目标改变时，前台预测交接点的 p/v/a 并建表。旧轨迹继续采样，外环在指定拍按代际接收新表。
过期会话不发布。截止时未得到可用表会保留目标、积分、就绪状态和轨迹时钟，
取得同代有效表后继续；两板均不因单纯延期锁存或关相，非法表仍走参数故障。
AT32F456 保留外环延期当前告警，详见[故障与告警设计](fault_protection.md)。
这是有界前台工作与快环实时性的分工，不允许把求解迭代放入ADC中断。

位置串级计算：

```text
ep = preference - pmeasured
vcommand = clamp(vreference + Kp_pos ep - Kd_pos vfiltered,
                 ±min(1.5 vmax_plan, speed_limit))
Iq = PI_speed(vcommand - vfiltered)
```

速度反馈可选一阶滤波，`α=(2π fc Ts)/(1+2π fc Ts)`。
位置串级速度PI按 `speed_kp×Icfg`、`speed_ki×Icfg` 直接输出安培，再受可用电流限幅及跟踪。
最终到位要求OTG已结束、目标一致、位置误差在窗口内且速度足够低；不是仅看规划时间结束。
位置目标、反馈、轨迹与限位使用同一坐标系。显式不限位主机会话只改变该会话的行程资格，
不更改Flash配置、电流限制或其他故障保护。
实现见[position_control.c](../../firmware/motor/control/position_control.c)、[position_otg.h](../../firmware/motor/control/position_otg.h)。

### AT32F456 Roll/Pitch/Yaw 位置整形

AT32F456 根据已校验的轴预设选择整形。Roll 使用 0、48、96 ms 三抽头 ZVD，
权重为 0.259513158、0.499822364、0.240664478，直接读取 4 kHz 外环历史。
Yaw 使用 0、116、232 ms 三抽头，Pitch 卷积半周期为 182 ms 和 67 ms 的两组
三抽头，两种基本三抽头权重均为 1/4、1/2、1/4。Pitch 和 Yaw 按 1 kHz 记录，
在 4 kHz 外环插值。一个电调实例只服务一个轴，两种历史互斥使用同一空间。
三轴的 p/v/a 均使用对应的同一组抽头。重发或切换目标时保留历史，从非零速度接管时
先沿原 OTG 走到静止，再建立历史。到位须等待 Roll 96 ms、Yaw 232 ms、Pitch 498 ms
对应的整形尾段结束并满足原位置和速度窗口。左右轮沿用普通速度控制和位置保持。

外环按本拍限值校验整形后的参考位置、速度、加速度和加加速度。释放、切换模式和故障
继续走原状态机；复位立即作废历史。整形系数属于固件轴预设，协议和参数布局不变。
频率来自 5 号样机单轴停转波形，跨机构复用前需用屏幕 IMU 复验。

### Roll 位置跟踪和终点保持

外环按已校验的 Roll 轴预设启用 1.5 N·m 标称阻尼补偿，以
`τ/(1.5 × 极对数 × 磁链)` 计算，21 极对、0.0175025 Wb 时约为 2.72 A。
巡航沿规划方向补偿，超速时退坡。巡航追赶余量至规划上限的 1.30 倍，并受配置速度限制。
两板的前馈和 PI 共用配置电流额度，PI 跟踪扣除前馈后的电流区间。
运行增益和旧记录迁移见[参数所有权](parameter_ownership_v1.md#roll-运行增益默认迁移)。

低速反馈每毫秒取一个线性化编码器码，按 40 ms 的有符号模差计算速度。
计数不变时窗口测速为零。2°/s 以下对该量作 10 Hz 低通，
2–6°/s 平滑过渡到连续 PLL 和 35 Hz 低通。窗口随位置外环复位。
Roll 规划交接提前 12 ms，请求和前台建表采用同一提前量。其他轴仍用 4 ms。

AT32F456 Roll 的 jerk 额外受 `Vmax/(0.20 s)²` 约束，达到满速和从满速停下各至少
需要 0.40 s，短行程按距离求可行峰值速度。Roll 的位置误差微分使用整形速度与
滤波速度之差，惯量前馈以 0.57/0.55 A/(rad/s²) 乘整形加速度，到位后保持比例修正，
50 ms 后冻结积分并保留支撑量。HOLD 退出使用配置窗口的 1.5 倍或 0.08 rad/s。
STM32G431 Roll 原末段距离制动与停车逻辑继续使用。Yaw、Pitch 及其他轴沿用普通位置 PD 和速度 PI。

STM32G431 的 Roll 位置模式保留任一相绝对值大于 7 A 持续 5 秒的附加保护。
AT32F456 的 Roll 与其他轴共用[五项物理量保护](fault_protection.md)。

AT32F456 LoaderApp 对 `motor_control.c`、`position_control.c`、前台协议和升级服务
以及设备身份模块使用空间优先编译。故障策略接入后，轴调度、状态机、标定调度、电流采样、故障窗口和速度外环
也使用空间优先编译以满足原 96 KiB 应用分区；控制数学和观测器优化保持不变。
硬件检测在快环采集函数之后使用局部空间优化。
参数、配置和反馈编码共用 `ScaledInteger_Round` 的单一实现，沿用各自的线路有效位和端点规则。

## 编码器与磁链观测

转子采样经方向、LUT和零位修正后进入控制。20kHz二阶PLL估计机械速度，
环形误差取最短角差；首帧或重启按当前角重建并清速度，不把旧估计带入新会话。
基础PLL用于电角预测，配置的独立速度PLL可用于速度/位置环；二者状态不能互相覆盖。
慢路径负责多圈位置及消费速度，不重新建立另一份竞争的快PLL速度所有权。
PLL频率是估计器参数，不是已验证的机械闭环带宽。

磁链观测器只接收电机模型和αβ电流、电压值；输入电压由上拍调制与本拍滤波母线估算。
无感角只在获准的模式/启动路径使用。输出Hall用于关节初始定位及输出位置跟踪，
当前常规限位和串级反馈仍使用电机编码器；不能把输出遥测等同于独立输出轴闭环。
对主机的108/124位置与速度反馈在输出坐标v2能力下使用输出轴连续跟踪位置及方向/减速比
换算后的机械速度，参考量也使用相同输出原点。机械零位命令只配置输出零位；
位置/速度目标也按相同原点反算到内部电机坐标，内部电机编码器位置原点保持。无效/过期及旧设备兼容规则见[协议](../protocols/README.md#输出坐标反馈-v2)。
外环在发布输出跟踪样本时写入 `OutputEncoder.speed_rad_s`，与角度一同进入反馈快照。
Keil 可通过 `g_app.axis.output_encoder.speed_rad_s` 读取该值，单位为 rad/s。
算法见[编码器反馈](../../firmware/motor/feedback/encoder_feedback.c)、[磁链观测](../../firmware/motor/feedback/flux_observer.c)。

### 速度PLL离散式

`e=wrap(θmeasured-θestimated, -π, π)`，`ωn=2πf`，按以下顺序推进：

```text
θnext = θestimated + Ts ωestimated + 2ζ ωn Ts e
ωnext = clamp(ωestimated + ωn² Ts e, ±ωmax)
```

随后将角度回绕到单圈。ζ由实现固定，f和速度限额以对应配置为准。
小速度死区只用于规定的输出语义，不等于删除PLL内部连续状态。
基础PLL与独立测速PLL从同一实测角输入，允许不同带宽，但不互相回写积分状态。

### 非线性磁链观测

采用平均电感 `L=(Ld+Lq)/2`，每拍以旧积分状态计算
`η=x-Li`、`ε=ψ²-|η|²`，然后更新
`xnext=x+Ts(v-Ri+γeff η ε)`。
`γeff=min(γ, 0.2/(Ts ψ²))` 限制单拍修正尺度；模型磁链不足或状态非有限时重置。
以更新后的 `xnext-Li` 方向求atan2电角度，解绕后差分并滤波得到电角速度。
这一路依赖参数模型和命令电压估计，不能等同于直接测得转子绝对位置。

## 复位、失败和验证契约

切模式、STOP、故障或代际变更按[状态机设计](motor_state_machine_v1.md)重建或取消运行状态；
单纯更新目标不应任意清除积分。有限值、配置和限额在所属输入边界验证，
下级失败报告给状态所有者，不自行恢复功率或重放旧命令。

算法修改至少验证单位、稳态与动态参考、饱和回退、反向和短距离轨迹、连续改目标、
旧代拒绝以及不同实例交错；实时预算和带载稳定性需要匹配硬件另行验证。
测试入口见[tests](../../tests/README.md)，参数来源见[参数设计](parameter_ownership_v1.md)。
