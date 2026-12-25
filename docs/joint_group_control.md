# 指定关节角度变化测试

本功能新增在 `feature/arm-joint-trajectory` 分支。原有 `speed`、`position`、
`position_sine` 的控制计算和执行函数保持不变。新增执行器在外层调用原有
`console_control_torque()`，为每个成员分别保存反馈、积分和限幅状态。

## 配置与坐标

`config/joint_groups.csv` 放在 `motor_console.yaml` 同目录。
每一行是一个关节，组内行顺序就是命令参数顺序，行数决定关节数量。
可增加任意命名的组或只选部分关节；轨迹和执行层没有固定七关节假设。
同一个组内不得重复电机 index，index 的 bus/id/type 仍使用原有拓扑配置。
如果只配置部分关节，组外关节不会由新执行器保持，完整单臂测试应选完整组。

默认两组：

| 组 | index 顺序 | 关节顺序 |
|---|---|---|
| `left_arm` | 15,16,17,18,19,20,21 | 肩 Y、肩 X、肩 Z、肘 Y、腕 X、腕 Y、腕 Z |
| `right_arm` | 22,23,24,25,26,27,28 | 肩 Y、肩 X、肩 Z、肘 Y、腕 X、腕 Y、腕 Z |

角度单位为 rad，速度 rad/s，加速度 rad/s²，力矩 N·m。
默认位置限位来自 ELF3 URDF，要求编码器零位和正方向与 URDF 一致。
若电机在其他姿态设过零，必须先调整 CSV 中实际反馈坐标下的限位。
关节限位不包含自碰撞、环境碰撞检查，也不保证当前 PID/力矩足以支撑重力。
默认参考速度上限 0.5 rad/s、参考加速度上限 1 rad/s²。
跟踪误差以各机器的 CSV 为准：46 号机左臂为 1 rad、右臂为 0.35 rad；
同步回 113 号机时保留其已有配置，左右臂均为 1 rad。
这些值可逐关节配置，原有型号配置中的力矩上限继续生效。

## 命令

```text
joint_move <group> <duration_ms> <delta_rad...>
joint_cycle <group> <index00> <first_rad> <second_rad> <leg_ms>
joint_status
joint_stop
```

组内所有关节必须已经在线、已使能，且开始动作时实际速度不超过 0.1 rad/s。
新命令不自动上电、使能或重设零位。
当前实现同时执行一个组；如要协调更多关节，可配置一个更大的组。

例如，在完成支撑、使能及零位/方向检查后，只让左肘正向改变 0.05 rad：

```text
joint_move left_arm 4000 0 0 0 0.05 0 0 0
joint_status
```

这不是绝对角度命令。程序先获取每台电机的新鲜 MIT 反馈作为 qA，再计算
`qB[i] = qA[i] + delta[i]`。其他六个关节参考角度保持 qA，控制环持续执行。
正向究竟是弯曲还是伸展，应按真机零位及方向确认。
参考轨迹到时表示进入保持阶段，不代表实际关节已经收敛；用 `joint_status`
检查实际角度、速度和误差。

到位后不会发送零力矩，后台继续执行同一位置/速度控制器保持 qB，终端仍可用。
状态为 `holding` 且实际运动接近静止后，可再次执行 `joint_move`。
每次相对变化都基于当时的新鲜实际角度，因此正向/反向增量并不保证精确回到
第一次的 qA（存在跟踪误差）。要精确回到一个已记录姿态，应由绝对目标接口提交。
保持阶段被拒绝的新目标不会改变旧轨迹或旧保持目标。

结束测试：

```text
joint_stop
```

`joint_stop` 会向选中关节发送零力矩和失能帧，机构需要支撑。
程序先停止整组，再等待 50 ms 排空控制回包。随后最多进行 16 轮失能查询，
每轮按发送时间、总线、CAN ID 和电机 ID 核对本轮 MIT 回复。
AUX 模式以有效的 0x7 状态帧使能位为准。旧版 NTC 没有使能位和指令回显，
只有在两轮独立失能查询均收到有效回复后，软件才将其推断为失能。
这一推断不能替代物理状态确认，测试时需独占控制总线并保持独立支撑。
若关节未确认，终端列出索引、总线、ID，`motor_list` 的 en 列显示 `?`。
此时示教和运动均被阻止。支撑好手臂，检查通信，并对异常关节重试
`mit_disable_single <index>`，确认回复及实际状态后再操作。
单个成员反馈超过 50 ms 未更新、无效/失能反馈、位置/跟踪误差越界或发送失败，
会停止整组，并对所有成员发送收尾帧。Ctrl+C 仍遵循原终端的退出及总电源下电流程，
退出前会先等待组工作线程收尾。下电、全部失能、退出命令也会先停止组执行器。
组运行期间拒绝其他可能发送控制指令、消费反馈环或改配置的命令。

`joint_status` 显示 qA、qB、当前目标/实际位置、轨迹速度/加速度、位置环输出的
目标速度、实际速度、力矩指令/反馈、跟踪误差 RMS/最大值及反馈年龄。
RMS/最大值从本次组执行器启动起累计，含运动和保持阶段。
overruns 为未赶上下一周期的次数，调度目标为 1 ms，普通 Linux 不保证硬实时。
运行中关闭逐帧终端打印以避免影响调度，停止后恢复原显示设置。
`feedback_start <index>` 可录制一台电机的实际反馈。整组记录使用 `feedback_start <group>`，
例如 `feedback_start left_arm`。完整字段和加速度后处理方式见下方“反馈记录与离线加速度”。

## ELF3 左臂电子秤测试

使用整机 URDF，左臂为 15～21，其他关节保持静止。重力和雅可比随实测关节角更新。
确保机身固定，模型基坐标系的 −Z 与实际下压方向一致，秤面固定，腕部末端的
TCP 偏移与实际装配相符。普通电子秤的读数未接入控制器，程序不能检测接触或保证实际压力。

1. 独立支撑手臂，在左臂失能时将末端放在秤面上。`joint_scale_teach left_arm 10`
   记录示教位置并求解上方 10 mm 的接近点。省略高度时默认 30 mm。
2. 使能左臂后，`joint_scale_approach left_arm 3000` 运行五次多项式轨迹。
   等待 `joint_status` 显示 `holding`，核对实际姿态和间隙。
3. `joint_scale_force left_arm 5` 中的 5 表示目标向下力 5 N。
   `contact` 阶段先用 1 s 位置轨迹返回示教点。阶段名只代表轨迹，不确认物理接触。
   轨迹被拒绝时保留接近点保持，不会开始施力。
4. `force` 阶段在 0.5 s 内平滑加力，正常情况下持续到主动停止。
   `joint_status` 中 `target_N` 为目标值，`command_N` 为当前斜坡指令，两者均为开环量。
5. `joint_scale_force_stop` 或 `joint_scale_stop` 在 0.25 s 内卸力。
   在下降中执行会取消下降。必要时先在当前姿态制动，静止后从实测关节角重新规划回退，
   回到接近点保持。可再次执行施力命令。`joint_stop` 会撤去支撑力矩并失能，使用前需先支撑手臂。

施力及卸力期间，位置环和速度 PI 均停用，积分清零，MIT 的 Kp、Kd 均为零。
电机仍使用底层电流环。输出力矩为

```text
tau = G(q) + Jv(q)^T [0, 0, -command_N]^T - D dq
D = diag(2.5, 2, 2, 2.5, 1, 1, 1)  N·m·s/rad
```

独立粘性阻尼的初值参考现有左臂回零阻尼，未做实机整定。静止时阻尼为零。
此时位置参考只用于监测和保护。接近、下降、制动、回退及位置保持仍使用位置与速度控制。
施力及卸力期间，TCP 水平偏移不会触发撤力。测试前应检查侧向净空和秤面接触范围，
避免末端滑出秤面后继续下压。
若模型 TCP 相对示教点下沉超过 10 mm、上移超过 15 mm，
或任一关节速度超过 0.5 rad/s 与 CSV 限值中的较低值，程序立即撤去施力项，
切换到实测姿态位置保持（`guard_hold`）。检查 `joint_status` 的原因和回退空间，
确认安全后执行 `joint_scale_force_stop`。阈值是保护触发条件，实际制动仍需要距离。
施力总力矩超过型号控制上限或 MIT 量程、反馈超时及关节硬保护会触发整组停机失能。
这些初始阈值未经过实机验证。运行电子秤任务期间不能用其他轨迹指令覆盖该任务。

## 函数分层与后续扩展

1. `joint_target_from_delta(count, start, delta, target)`：纯数学目标生成，
   与硬件、左右臂、电机型号及 PID 无关。
2. `joint_trajectory_init(... count, start, target, duration_s, limits, ...)`：
   接收绝对目标角度，检查起终位置和五次曲线的速度/加速度峰值。
   `joint_trajectory_sample()` 产生同一时刻的目标位置、速度和加速度数组。
   起终点静止，超出运动时间后采样得到 qB、零速度和零加速度。
3. `console_joint_submit(state, config_path, name, count, values, duration_ms, relative)`：
   通用执行入口。`relative=true` 表示角度增量；`false` 表示绝对 qB，
   后续 IK 的关节目标可以直接使用后者。
4. `console_joint_prepare_trajectory()`：从新鲜反馈生成 qA、构建并检查新轨迹；
   验证通过才替换旧轨迹。
5. `console_joint_worker()`：一个循环内采集全组反馈，逐关节调用原有控制计算，
   再向每个成员发送 MIT 力矩帧。每个关节按实际反馈时间差积分，旧反馈不会重复积分。

固定目标姿态的 IK 可直接提交绝对 qB；连续笛卡尔轨迹将来需要增加逐周期参考
生成器，不能通过重复提交从静止到静止的点到点命令替代连续轨迹。

五次曲线为 `sigma(s)=10s^3-15s^4+6s^5`，`s=t/T`。
所有成员共享同一进度和时长，故同步起止；增量为零的关节持续保持。
参考最大速度为 `1.875*abs(delta)/T`，最大加速度为
`(10/sqrt(3))*abs(delta)/T²`。违反配置时拒绝，不自动改变用户指定时长。

## 不连接硬件的验证

```bash
cmake -S . -B build
cmake --build build -j4
ctest --test-dir build --output-on-failure
./build/motor_console --check-config
```

`test_joint_trajectory` 覆盖不同关节数量、边界值、数值导数、保持关节和限位拒绝。
`test_joint_group` 将真实组执行器连接到模拟 CAN，不链接 PCI 驱动，
覆盖不同数量、相对/绝对目标、保持/再次运动、无效目标不破坏旧保持状态、
掉线、发送错误、失能反馈、停止及 SIGINT 收尾。任何硬件初始化或电源调用都会使测试失败。
这些测试验证软件行为，不代表真机 PID 已调好或已完成负载测试。

## 单关节持续往复

新增 `joint_cycle` 使用两个**绝对角度端点**，与 `joint_move` 的相对增量不同。
组名、运动关节 index 和端点都由参数指定，不固定为左臂、肘部或七个关节。

```text
joint_cycle left_arm 18 -0.5 1.5 10000
```

上例表示：先从动作开始时的新鲜实际姿态，用 10 秒平滑到左肘 -0.5 rad；
然后 -0.5 -> 1.5 用 10 秒，1.5 -> -0.5 再用 10 秒，持续重复，
直到 `joint_stop` 或保护条件触发。首次靠近第一个端点的时间另计，
随后一个完整往返周期是 20 秒。每段都使用起终速度、加速度为零的五次曲线。
其他成员保持命令开始时的参考角度，控制状态和积分在换向时连续保留。
每次换向使用固定端点，不重新以实际位置加增量，因此不会累计目标漂移。

启动前检查当前姿态到第一个端点，以及两个端点之间的速度和加速度峰值。
位置限位、力矩限幅、反馈超时、跟踪误差检查继续生效；端点相同或参数无效时拒绝。
按当前速度上限 0.5 rad/s，-0.5 到 1.5 的每程至少需要 7.5 秒，
还须满足实际起点到第一个端点的约束；命令不会自动改变所给时间。

可以从已有、接近静止的同组 `holding` 状态提交往复请求；进入往复后
`phase` 持续为 `moving`，不自动进入最终保持。运行中用 `joint_stop` 停止，
再开始其他动作；直接提交新运动会返回 busy。

`joint_status` 额外显示：

- `index`、`first`、`second`、`leg_s`：往复关节、绝对端点和每程秒数。
- `stage=approach_first`：从实际起点靠近第一个端点。
- `stage=to_second` / `to_first`：正在前往第二个 / 第一个端点。
- `completed_cycles`：首次靠近结束后，完成 first -> second -> first 的次数。

往复关节那一行的 `qA_rad` / `qB_rad` 显示**当前这一程的参考起终点**；
首次靠近时 qA 来自实际反馈，之后换向时 qA 为上一程的目标端点。
`target_rad`、`trajectory_vel`、`trajectory_acc` 继续显示当前时刻的轨迹参考。
`rms_error` 和 `max_error` 沿用已有累计规则，不在每次换向时清零。

纯轨迹函数 `joint_cycle_init()/sample()` 与 CAN/PID 无关，不分配线程或内存；
执行层复用既有控制线程和 `console_control_torque()`。
`test_joint_cycle` 校验不同成员数量、绝对端点、导数、换向连续性、计数及限位；
模拟 CAN 测试覆盖直接启动、从保持切入、持续运行、停止和掉线收尾。
编写本命令时没有在机器人上实际执行往复或运动指令。

## 不同固件的 MIT 回复首字节

MIT 回复的 CAN ID 必须是 `0x10 | motor_id`。固件不同，payload byte0 可能是
`motor_id`（如 id1 返回 `01`），也可能是 `master_id`（同一台返回 `11`）。
接收识别兼容这两种精确对应格式；不接受任意低四位相同的数据，寄存器/boot 帧
也不会作为 MIT 反馈。低层解包保留线上的原始 byte0，初始力矩缓存匹配同样兼容两种格式。

46 号机的七条左臂实测回复保存在 `tests/fixtures/elf3_46_left_arm_mit.csv`。
离线回放覆盖接收回调、运行时位置缓存和整组反馈收集，回放不发送 CAN 帧。
按当前配置量程，记录中的肘关节约为 1.56424 rad，增加 1.5 rad 会超过
1.6581 rad 的上限；记录姿态增加 0.02 rad 的轨迹能通过运动学限制检查，
这不等于已验证真机零位、力矩量程或 PID 跟踪效果。

## 有限傅里叶轨迹

```text
joint_fourier <group> <period_ms> <ramp_ms> <repetitions> <csv_path>
joint_status
joint_stop
```

`period_ms` 是基波周期，`ramp_ms` 是开始和结束时各自的平滑过渡时间。
两种时间参数均接受 1 到 600000 毫秒。`repetitions` 是完整周期的重复次数，
设为 0 时持续运行，直到执行 `joint_stop` 或保护条件触发。
有限次数运行的总时间是 `2*ramp_ms + repetitions*period_ms`，
结束后保持傅里叶相位零点的角度 `offset_rad + sum(bk_rad)`。

命令从与 `motor_console.yaml` 同目录的 `joint_groups.csv` 读取组成员和限制。
`csv_path` 相对程序启动时的工作目录解析，也可以使用绝对路径。
CSV 表头决定谐波阶数，支持 1 到 32 阶。

```csv
index,offset_rad,a1_rad,b1_rad,a2_rad,b2_rad,a3_rad,b3_rad
18,0.5,0,-0.18,0,0,0,-0.02
```

每行使用十进制电机 index 指定一个关节，行顺序任意。中心角度 `offset_rad`
和所有系数的单位都是 rad，位置采用电机反馈的绝对坐标。
需要多关节同时运动时，为各关节添加相应行。组中省略的关节保持启动时采集的角度。
重复 index、组外 index、缺列、非有限数值和无效表头会被拒绝。

周期段中，第 i 个关节的参考是

```text
w = 2*pi / period_s
qF_i(tau) = offset_i + sum_k(a_ik*sin(k*w*tau) + b_ik*cos(k*w*tau))
dqF_i(tau) = sum_k(k*w*(a_ik*cos(k*w*tau) - b_ik*sin(k*w*tau)))
ddqF_i(tau) = -sum_k((k*w)^2*(a_ik*sin(k*w*tau) + b_ik*cos(k*w*tau)))
tau = elapsed_s - ramp_s
```

开始过渡使用 `sigma(s)=10*s^3-15*s^4+6*s^5`，以
`q_d = q_initial + sigma*(qF-q_initial)` 从采集到的实际位置逐渐进入运动。
开始过渡结束时 `tau=0`，随后运行指定数量的完整周期。
结束过渡使用 `q_d = qF(0) + (1-sigma)*(qF-qF(0))`，平滑进入保持。
速度和加速度包含权重函数的导数，任意正弦和余弦系数在衔接处都保持位置、
速度、加速度连续。过渡段参与约束检查。

初始化对各关节计算保守解析包络，其中 `R_k=hypot(a_k,b_k)`。
周期段位置范围按 `offset ± sum(R_k)` 检查，
速度上界是 `sum(k*w*R_k)`，加速度上界是 `sum((k*w)^2*R_k)`。
过渡段的上界还包含 `sigma` 的一阶、二阶导数和起始角度到傅里叶曲线的距离。
因此部分实际曲线可能满足限制，仍被包络检查拒绝。命令按输入的系数和时间验证，
不会自动缩小幅值或延长周期。

`config/joint_fourier_example.csv` 提供了左肘三阶配置，周期段为
`qF=0.5-0.18*cos(w*tau)-0.02*cos(3*w*tau)`，其范围是 `[0.3,0.7] rad`。
下面的命令表示开始过渡 15 秒、周期 20 秒、运行 3 个完整周期、结束过渡 15 秒。
此配置和命令已经过离线检查，真机动作需要结合当前姿态和实际控制效果确认。

```text
joint_fourier left_arm 20000 15000 3 config/joint_fourier_example.csv
```

执行层在同一个控制循环内为所有成员生成位置、速度、加速度，再调用现有位置环和
速度环计算力矩。有限次数结束后可从同组 `holding` 状态提交新的动作。
`joint_stop` 沿用整组零力矩和失能流程，重新运动前需要使能组内各电机。

`joint_status` 新增傅里叶阶数、周期、过渡时间、阶段、相位时间和已完成周期数。
阶段包括 `ramp_in`、`periodic`、`ramp_out`、`holding`，周期计数仅统计完整周期段。
傅里叶运行时 `qA_rad` 是启动时采集的位置，`qB_rad` 是相位零点角度，
`target_rad` 是当前时刻实际使用的参考位置。
状态数据分成位置、速度与加速度、力矩与跟踪误差三张固定列宽的表。
各关节命令遇到参数错误时打印对应的完整用法，`joint_status`、`joint_stop` 接受零个参数。

离线测试包括 1、3、7、11 个关节，不同相位和阶次，数值导数、过渡连续性、周期计数、
位置和速度/加速度包络、CSV 格式与索引，以及模拟 CAN 下的保持、重规划、故障和停止。

## 反馈记录与离线加速度

```text
feedback_start <index00|group>
feedback_stop
```

`feedback_start 18` 按收到的 MIT 反馈记录单个电机，CSV 初始包含
`monotonic_us,velocity_rad_s,torque_nm,position_rad`。

`feedback_start left_arm` 按配置记录该关节组，可以在运动前或同组运动期间启动。
`joint_move`、`joint_cycle`、`joint_fourier` 的工作线程每个控制周期提交一组完整快照，
后台线程负责写入文件。目标周期为 1 ms。关节数量来自组配置。
录制期间执行 `feedback_stop`，等待队列写完后打印文件路径、完整快照数、CSV 行数和丢弃快照数。
`feedback_stop` 结束数据记录，关节运动仍由关节组控制命令管理。

单电机与整组录制共用这个命令入口，同时只能开启一种录制。
整组录制只接受同名关节组工作线程的快照，开始记录后如尚未运行该组，文件先只有表头。
停止关节运动后仍可执行 `feedback_stop` 保存文件。

整组 CSV 使用长表，每个控制快照包含 `count` 行，各行由 `index,bus,id` 标识关节。
文件名形如 `feedback/group_left_arm_日期_时间_纳秒.csv`。

| 字段 | 含义 |
| --- | --- |
| `monotonic_us` | 这一行实际反馈的主机接收时间，CLOCK_MONOTONIC 微秒 |
| `control_us` | 计算轨迹参考时的主机时间，同一快照内相同 |
| `control_cycle,trajectory_id,elapsed_us` | 控制循环编号、轨迹请求编号、轨迹内经过时间 |
| `mode,phase,stage,completed_cycles` | 点到点/往复/傅里叶模式、运行阶段、轨迹阶段和完整周期数 |
| `position_rad,velocity_rad_s,torque_nm` | 实际反馈位置、速度和力矩 |
| `qA_rad,qB_rad,target_rad` | 轨迹起终点和当前参考位置，沿用 joint_status 的定义 |
| `trajectory_vel_rad_s,trajectory_acc_rad_s2` | 参考速度与参考加速度 |
| `target_vel_rad_s,torque_cmd_nm,integral_nm` | 位置环速度指令、计划下发的力矩、速度 PI 积分项 |
| `torque_limit_nm,velocity_limit_rad_s` | 当前控制器输出上限 |
| `torque_saturated,velocity_saturated` | 对应输出到达上限附近的标记 |
| `feedback_fresh,control_updated` | 相对上次已入队快照有新反馈、本轮重新计算了控制输出 |
| `feedback_age_us,control_dt_us` | 反馈年龄、本轮控制积分使用的反馈时间差 |
| `loop_dt_us,overruns` | 主机控制循环间隔、累计调度超期次数 |
| `send_status` | 1 为本轮发送成功，-1 为发送失败，0 为未尝试 |
| `valid,reason` | 正常有效快照标记、保护退出原因。故障时额外记录一组 valid=0 快照 |
| `logger_dropped_frames` | 文件写入时观察到的累计丢弃完整快照数 |

记录器只向预分配队列复制快照，控制线程不做磁盘写入。队列满或锁忙时丢弃整组快照，
并累计丢弃次数。控制循环编号和时间戳也可用于检查缺口。
同一实际反馈可能被多个控制周期复用，此时保留原时间戳，并用 `feedback_fresh` 标识。
不同关节的原始反馈时间不同，后续整臂辨识需要按实际时间戳对齐。

开始整组录制时，会保存同名的 `.meta.txt`、`.motor_console.yaml` 和 `.joint_groups.csv`
伴随文件。它们记录电机排列、PID 参数、量程和配置快照。末端负载在元信息中初始标为
`unspecified`，实验时应补充实际负载和安装情况。

### 在原 CSV 中补充实际加速度

结束记录后，在工程目录执行，并将下面路径替换为 `feedback_stop` 输出的 CSV 路径。

```bash
python3 tools/feedback_acceleration.py feedback/你的文件.csv
```

脚本在 `velocity_rad_s` 后插入 `acceleration_rad_s2`，并原子替换原 CSV。
重复运行时更新同一列。原有测量值、行顺序和其他列保留。
它使用实际反馈速度对时间的局部三次多项式拟合求一阶导数，默认窗口为 101 ms。
各电机和各次轨迹分别处理，同一反馈时间戳的重复行共用计算结果。
拟合不跨越默认 20 ms 的数据缺口。无效行或样本不足的短片段，加速度字段为空。

可以调整窗口和最大缺口，也可以从实际位置拟合二阶导数。

```bash
python3 tools/feedback_acceleration.py feedback/你的文件.csv --window-ms 151 --max-gap-ms 20
python3 tools/feedback_acceleration.py feedback/你的文件.csv --source position
```

记录器持有 CSV 的文件锁。后处理脚本检测到仍在写入的文件时会拒绝修改，避免与录制冲突。
计算期间发生异常时保留原文件。脚本需要 NumPy，113 号机系统 Python 和
`~/bxi_ws/elf3_dynamics/.venv/bin/python` 均已具备该依赖。

原单电机 EKF/RLS 的 CSV 读取器支持插入加速度列后的文件，继续使用原有输入量。
整组 CSV 的电机选择、时间对齐及整臂动力学辨识应由后续整臂分析程序完成。

## Pinocchio 重力前馈（ELF3 左臂）

工程已接入 Pinocchio 的 ELF3 整机理论 URDF 模型，用于计算整机姿态下左臂七个关节的重力力矩。
该功能默认关闭，不设置环境变量时，现有位置环和速度环行为不变。

在 113 号机上启用重力前馈：

```bash
export BXI_PINOCCHIO_GRAVITY=1
```

默认加载工程内的 `models/elf3.urdf` 整机模型。也可以显式指定同样包含整机关节的 URDF：

```bash
export BXI_PINOCCHIO_URDF=/absolute/path/to/elf3.urdf
```

当前仅接受七关节组 `left_arm`，关节顺序由工程中的左臂关节映射固定。每个控制周期读取整机 29 个
关节的最新反馈，调用 Pinocchio 的 `computeGeneralizedGravity`，再提取左臂七个关节的重力力矩，
叠加到原有位置/速度环力矩，并在电机力矩限制内饱和。若整机反馈不完整，重力前馈会安全退出。
电子秤测试模式已接入雅可比开环施力，详见本页“ELF3 左臂电子秤测试”；尚未加入摩擦补偿。

组位置保持的静止零速处理、条件积分和总力矩限幅见 [保持控制说明](holding_control.md)。

启用前应确认 URDF 的基座方向、关节顺序、零位定义与实机一致。建议先在下电或安全限幅条件下
验证，并通过反馈 CSV 检查 `torque_cmd_nm` 与姿态变化。
