# Heavy_Robot
`
```bash
sudo modprobe igc
sudo systemctl start ethercat
sudo ./build/heavy_robot -c 600 #常用
sudo ./build/heavy_robot -c 1000 -a 2 -p 80 -w 8080
```


本工程用于 AGV 运载小车。发射机构仅用于运送货物，通过向货物施力使其移动。拨盘用于筛选货物。

基于 `Master/` 的 **C++17 重构版 IgH EtherCAT 主站**。核心的 PDO 收发、从站配置、
控制台命令、状态打印和 CAN 间隔统计已经迁移；Web 遥测保留 `/api/state`、
`/api/events` 接口和一个最小仪表盘。

> 与 `Master/` 的分工：`Master/` 是旧的 C 语言参考实现，PDO 仍是 256 字节的
> 结构化命令/反馈块。现在的从站（`dust-adapter`）只转发原始 CAN 帧，因此本工程
> 改用 **272 B Rx / 384 B Tx** 的帧槽格式，并新增 `gateway/`、`sensors/`、
> `estimation/` 三层，在主站侧完成原来固件里的拆包与姿态解算。

## 目录结构

```
Heavy_Robot/
├── CMakeLists.txt
├── build.sh
├── README.md
├── app/
│   └── main.cpp                 # 入口：解析参数，启动 Application
├── include/heavy_robot/         # 公共接口（头文件）
│   ├── process_data.h           # 与从站固件共享的 PDO 线格式（272/384 字节）
│   ├── profile.h                # 产品描述与 PDO 映射对象
│   ├── topology.h               # 现场拓扑：名称、角色、绑定的 CAN 布局
│   ├── config.h                 # 命令行参数与限幅
│   ├── can_timing.h             # 单电机 CAN 间隔统计
│   ├── snapshot.h               # 主站/从站快照
│   ├── shared_state.h           # 跨线程共享状态
│   ├── command.h                # 控制台命令解析与状态格式化
│   ├── ethercat_master.h        # IgH 主站封装
│   ├── can_capture.h            # CAN 间隔分位数采集
│   ├── cyclic_worker.h          # 实时周期线程
│   ├── print_worker.h           # 状态打印线程
│   ├── telemetry.h              # 只读 HTTP/SSE 遥测
│   ├── application.h            # 应用编排
│   ├── model/                   # 与总线无关的数据模型（JointState 等）
│   ├── gateway/                 # ★ 主站侧拆包/组包：只有这里懂 CAN
│   │   ├── board_layout.h       #   电机 ↔ CAN 通道/ID 的接线表
│   │   ├── frame.h              #   16 字节 CAN 帧槽的编解码
│   │   ├── gateway_link.h       #   快照序号 / ack / 命令序号的握手
│   │   ├── motor_bus.h          #   DM / CubeMars / C620 协议
│   │   └── slave_channel.h      #   单块板 = 握手 + 电机 + 传感器
│   ├── sensors/                 # ★ 主站侧拆包：原始字节 → 物理量
│   │   ├── dr16.h               #   18 字节 DR16 帧
│   │   ├── remote.h             #   DR16 → RemoteState（摇杆/拨杆映射）
│   │   └── imu.h                #   14 字节 IMU 采样 → 加速度/角速度
│   ├── estimation/              # ★ 主站侧计算：姿态解算
│   │   └── attitude.h           #   四元数 ESKF（移植自固件）
│   ├── algorithm/               # 与机器人无关的数学（PID、麦轮）
│   ├── module/                  # 机构层：底盘、云台、拨弹、抬升
│   ├── task/                    # 任务层：遥控指令 → 机构目标
│   └── control/                 # 控制层：每块板一个 BoardControl
└── src/                         # 实现，目录与 include 一一对应
    ├── gateway/                 #   frame / gateway_link / motor_bus /
    │                            #   slave_channel
    ├── sensors/                 #   dr16 / remote / imu
    ├── estimation/              #   attitude
    ├── algorithm/  module/  task/  control/
    ├── profile.cpp  config.cpp  command.cpp
    ├── ethercat_master.cpp  can_capture.cpp
    ├── cyclic_worker.cpp  print_worker.cpp  telemetry.cpp
    └── application.cpp
```

## 分层

```
┌──────────────────────────────────────────────────────────────┐
│ 编排层        application.cpp / main.cpp                     │
│               启停顺序、信号、控制台、线程装配                 │
├──────────────────────────────────────────────────────────────┤
│ 消费层        command.cpp（控制台）                           │
│               print_worker.cpp（状态打印 + 分位数）           │
│               telemetry.cpp（HTTP/SSE）                      │
├──────────────────────────────────────────────────────────────┤
│ 实时层        cyclic_worker.cpp                              │
│               receive/process/解码/控制/组包/queue/send       │
├──────────────────────────────────────────────────────────────┤
│ 语义层        task/ → module/ → control/                     │
│               遥控指令、机构目标、每块板的槽命令              │
├──────────────────────────────────────────────────────────────┤
│ 拆包层        gateway/ + sensors/ + estimation/              │
│               CAN 帧 ↔ 电机，DR16/IMU 字节 → 物理量，ESKF     │
├──────────────────────────────────────────────────────────────┤
│ 数据层        profile.cpp / can_timing.h / snapshot.h         │
│               process_data.h（线格式契约）                    │
├──────────────────────────────────────────────────────────────┤
│ 主站层        ethercat_master.cpp                            │
│               IgH 配置、PDO 注册、activate、偏移              │
└──────────────────────────────────────────────────────────────┘
```

关键约束与 `Master/` 相同：

- 实时线程**不阻塞、不分配、不打印**，共享状态只用 `try_lock`。
- 传输层只搬 272 字节 Rx / 384 字节 Tx 原始镜像；CAN 帧的含义只在
  `gateway/`、`sensors/` 中解释。
- 控制台命令在副本上解析，最后一次加锁提交。
- 从站未到 OP 或收到停机信号时，自动下发零力矩/零电流命令。

## 与 Master 的模块对应

| Master | Heavy_Robot |
| --- | --- |
| `src/igh_master.c` 的 IgH 配置 | `src/ethercat_master.cpp` |
| `src/igh_master.c` 的周期线程 | `src/cyclic_worker.cpp` |
| `src/igh_master.c` 的打印线程 | `src/print_worker.cpp` |
| `src/igh_master.c` 的 main/控制台 | `src/application.cpp` + `app/main.cpp` |
| `src/slave_profile.c` | `src/profile.cpp` |
| `src/master_comman.c` | `src/command.cpp` |
| `src/web_telemetry.c` | `src/telemetry.cpp` |
| `include/Ecat_Data_Process.h` | `include/heavy_robot/process_data.h` |
| `include/can_timing.h` | `include/heavy_robot/can_timing.h` |
| 固件 `Device/Motor/*` 的 CAN 协议 | `include/heavy_robot/gateway/motor_bus.h` |
| 固件 `Device/DR16/decode_dr16.c` | `include/heavy_robot/sensors/dr16.h` |
| 固件 `src/robot_task.c` 的遥控映射 | `include/heavy_robot/sensors/remote.h` |
| 固件 `Algorithm/Attitude/attitude_eskf.c` | `include/heavy_robot/estimation/attitude.h` |

## 主站侧拆包与网关握手

从站（`dust-adapter`）现在只做 EtherCAT ↔ CAN 的搬运，不再解析电机协议或传感器。
主站每周期与它交换两个固定长度的过程映像：

| 方向 | 长度 | 内容 |
| --- | ---: | --- |
| Rx（主站 → 从站） | 272 B | `seq`、`ack_seq`、每路 CAN 帧数、ack 有效位、UART2 转发区、`4×4` 个 16 B CAN 帧槽 |
| Tx（从站 → 主站） | 384 B | 快照序号、CAN 计数/丢弃计数、`4×4` 帧槽、DR16 与 IMU 原始样本 |

握手由 `gateway/gateway_link.*` 实现：

1. 主站读到新的 `Tx.seq` 才算一份新快照，同一序号不会重复解码。
2. 下一份 Rx 必须带上该快照序号并置 `ack_valid=1`；固件收到确认后才发布下一份。
3. Rx 的 `seq` **每个周期都要递增**，重复序号会被固件忽略；空批次也是合法批次。

因此 `cyclic_worker` 每个周期都调用 `SlaveChannel::Frame()`，即使本周期不发命令，
也会推进命令序号并回 ack。为避免 1 Mbit/s 的 CAN3 过载，实际命令批次按
`kCommandDivider` 每两周期发一次，但握手仍每周期进行。

拆包代码的目录分工：

| 目录 | 负责 |
| --- | --- |
| `gateway/frame.*` | 16 字节 CAN 帧槽 ↔ `CanFrame` |
| `gateway/gateway_link.*` | 快照/ack/命令序号握手 |
| `gateway/motor_bus.*` | DM4310/DM3507（MIT）、CubeMars（MIT）、C620 的反馈解码与命令编码，含多圈展开 |
| `gateway/board_layout.h` | 电机 ↔ CAN 通道/控制 ID/反馈 ID 的接线表（改接线只改这一处） |
| `gateway/slave_channel.*` | 把一块板组合成：握手 + 电机总线 + 传感器解码 |
| `sensors/dr16.*` | 18 字节 DR16 原始帧 ↔ 通道/拨杆/鼠标/按键 |
| `sensors/remote.*` | DR16 → `RemoteState`（死区、符号、楼梯/急停拨杆，100 ms 超时） |
| `sensors/imu.*` | 14 字节 IMU 采样 → 加速度 (g)、角速度 (dps)、温度 |
| `estimation/attitude.*` | 四元数 ESKF，输出 ZYX roll/pitch/yaw |

> 电机布局与固件一致：下板 16 路（触发、云台 yaw、两个锁止、两个后抬升、
> 四个底盘轮、四个龙门架、两个前抬升），上板 3 路（发射俯仰 + 两个摩擦轮）。
> 具体通道/ID 见 `gateway/board_layout.h`。
>
> 当前布局：下板槽 0 的 CAN2 DM4310（0x02）是云台 yaw，槽 1 的 DM4310（0x03）
> 是拨弹，槽 4/5 的两个 CubeMars 是后抬升。改接线时同步 `topology.h` 的角色表
> 和 `gateway/board_layout.h` 的通道/ID 即可。

## 构建

依赖：CMake ≥ 3.16、GCC（C++17）、IgH（`ecrt.h` + `libethercat`）、pthread。

```bash
./build.sh
```

IgH 不在默认路径时：

```bash
cmake -S . -B build -DECRT_INCLUDE_DIR=/path/include -DETHERCAT_LIBRARY=/path/libethercat.so
cmake --build build -j
```

## 运行

需要 root（或 `CAP_NET_RAW`），并先启动 IgH 服务（`/dev/EtherCAT0` 存在）：

参数与 `Master/` 基本一致：

| 参数 | 含义 | 默认 |
| --- | --- | --- |
| `-c` | PDO 周期（us） | 800 |
| `-n` | 每个从站启用的电机数 | 18（受拓扑限制：上板 3、下板 16，即全部接线电机） |
| `-P` | 状态打印周期（ms） | 500 |
| `-L` | 周期状态和 CAN 统计的日志路径，追加写入 | 启动终端 |
| `-t` | 允许的最大力矩（N·m） | 2.0 |
| `-A` | 允许的最大 C620 电流（A） | 20.0 |
| `-a` | 周期线程绑核 | 不绑核 |
| `-p` | 周期线程 SCHED_FIFO 优先级 | 80 |
| `-d` | 打印/遥测显示的从站数，0 为全部 | 0 |
| `-w` | HTTP 遥测端口（仅 127.0.0.1），0 关闭 | 8080 |
| `-W` | 遥测推送周期（ms） | 10（100 Hz） |
| `-s` | CAN 间隔统计窗口（秒），0 关闭 | 120 |

> `-n` 是**全局**上限，不是“每个板随便取几个”。上板会被拓扑截成 3；下板的
> 触发、yaw、锁止、抬升、底盘、龙门架分别在槽 0–15，所以完整控制要 16。
> `-n` 设得太小时，被隐藏的槽对控制环来说就是“无反馈”，对应电机命令会保持 0，
> 启动时会打印 `WARNING: ... control for hidden slots stays zero`。

控制台命令：

| 命令 | 作用 |
| --- | --- |
| `t <slave> <motor> <value>` | 手动给 MIT 槽力矩（N·m）或 C620 槽电流（A）；单从站时可省略 `<slave>` |
| `z [<slave>]` | 清零全部电机，或某一块板 |
| `ctl on\|off` | 打开/关闭上层控制环（启动时默认 on）；关闭后由控制台手动命令接管 |
| `p on\|off` | 打开/关闭周期状态打印 |
| `h` | 帮助 |
| `q` | 清零后退出 |

### 用两个 Bash 查看控制台和周期状态

在第一个 Bash 启动主站。这个终端继续接收命令，并显示 `gantry status` 的回复、命令拒绝信息和 `All slaves operational`。

```bash
touch "$HOME/heavy_robot-status.log"
sudo ./build/heavy_robot -L "$HOME/heavy_robot-status.log"
```

在第二个 Bash 查看从站、电机和控制状态。

```bash
tail -n 40 -F "$HOME/heavy_robot-status.log"
```

`p on` 和 `p off` 控制周期状态是否写入所选输出。CAN 统计也写入 `-L` 指定的日志。

### DR16 侧拨轮控制底盘旋转

侧拨轮原值 364、1024、1684 分别对应 Chassis Z 的 −1、0、+1，中位死区为半程的 5%。启动、急停解除、遥控恢复或拨轮数据越界后，拨轮须先回中才能手动旋转。监控页可查看侧拨轮原值和 Chassis Z。

拨轮偏离中位时优先手动旋转，回中后按原有加速度限制减速。若已开启云台跟随，回中后恢复跟随。下楼自动控制期间屏蔽拨轮。

### 上板装头确认和电源保活

上板 CAN1 用于装头握手，CAN2 用于两台摩擦轮（控制 `0x200`，反馈 `0x201`、`0x202`），CAN3 用于 DM4340 俯仰（控制 `0x02`，反馈 `0x12`）。模式选择检查 CAN2 就绪状态，握手检查 CAN1 就绪状态。

正常控制下，上板 CAN1 收到标准数据帧 ID `0x000`、DLC 8、数据 `A5 A5 A5 A5 A5 A5 A5 A5` 后，主站记住一次装头确认。进入 Slide 后，S2 必须在确认后先处于中档，再拨至上档。提前保持上档不会自动启动。

触发后，主站每个 EtherCAT 周期都在上板 RxPDO 偏移 13～15 写入 `A5 A5 A5`，包括不发电机指令的周期。保活未启动或已取消时该区为零。UART2 实际发送频率取决于上板固件，遥测仅统计主站写入的 PDO 次数。首次写入满 2 秒后，CAN1 开始按 1 ms 周期追加标准帧 ID `0x001`、DLC 8、数据为 8 个 `A5`。在 600 μs 主循环下，正常调度时相邻应答写入间隔为 0.6 或 1.2 ms，平均 1 ms。延时只针对装头应答，不影响正常电机报文。偏移 12 仍是确认标志，CAN 区仍从偏移 16 开始。

上板遥测的“装头握手”显示 CAN1 ID `0x000` 有效心跳累计数、距上一帧时间、在线状态和实测接收频率（预期约 100 Hz）。频率每约 0.5 秒更新，连续 100 ms 未收到有效帧显示超时。心跳超时本身不会撤销已锁存的确认或停止保活。

S2 回中后继续保活。摩擦轮上线后，S1、S2 和左摇杆回中才会切入 Gimbal，切换期间及切换后持续保活。进入 Gimbal 后 S2 上档用于拨弹。急停、遥控失联、上板掉线或 CAN1 不可用、关闭控制和退出程序均取消保活及确认记录。恢复后不会自行续发，需在 Slide 模式重新确认和触发。`-J` 点动不参与握手。

### 摩擦轮速度控制

Gimbal 模式下 S1 上档时，两轮从首个有效控制周期起分别按设定方向以 5000 rpm 为目标运行速度 PID，默认每台限流 10 A。关闭开关后保留制动。参数见 `FrictionConfig`。

### 视觉拨弹许可

Gimbal 模式下，只有遥控器左拨杆 S2 在上档时才允许拨弹。离开上档会在当前控制周期清零拨弹指令并复位拨弹状态机，不影响视觉云台控制。开关开启且视觉指令有效时，模式 0 停止、1 预填充、2 执行拨弹。视觉指令超过 1 秒未更新时恢复手动控制，若 S2 仍在上档则会手动拨弹。

### HeadSlide 双侧同步遥控

进入 Slide 且遥控使能后，云台会自动运动。请先确认车尾方向的旋转路径、线束余量和俯仰间隙。Yaw 沿较短路径转到编码器 −1.120 rad，底盘正前方基准为该值加 π（约 2.021593 rad）。Pitch 保持编码器 −0.280 rad。两轴使用 Slide 专用的 `pickup_encoder_rad`，不改变普通云台零点。两轴目标分别按 1 和 0.4 rad/s 渐变，各自要求对应 DM 电机反馈已使能且不超过 10 ms。左摇杆仍只控制滑轨。进入 Waiting 时停止保持，切换到 Gimbal 时恢复正常云台控制。

临时测试可加 `-U`（与 `-J` 互斥）。两侧按各自方向跟随同一速度目标，仍记录零点和偏差，关闭偏差修正、降速与偏差停机。遥控回中、急停、电流限幅及反馈保护保持有效。其他机构仍按常规模式运行。退出后不带 `-U` 启动即可恢复同步。

正常启动（不加 `-J`）进入 Slide 模式后，左摇杆上下控制 Y 轴 M10/M11，左右控制 X 轴 M12/M13。两组方向均为 `{+1, -1}`。上板检测到摩擦轮反馈后会选择 Gimbal 模式，滑轨不响应遥控。

启动前先机械对齐两侧。程序启动后，四台电机首次同时反馈有效且静止时，各自记录当前位置为相对行程零点，无需打开遥控。用 `gantry status` 查看 `pickup slide` 的 `zeroed`。回中、模式切换和反馈恢复均不会重设零点。两轴可同时动作，Y 轴满杆转速 210 rad/s、加速度 540 rad/s²，X 轴满杆转速 135 rad/s、加速度 450 rad/s²。回中后对应轴电流清零。Y 轴每台限幅 ±5 A，X 轴每台限幅 ±10 A，同时受 `-A` 限制。

四台电机均须有 10 ms 内的有效反馈。任一台反馈异常则两轴停机，恢复后须摇杆回中且电机静止。按电机轴相对行程计算同步误差，超过各轴死区（Y 轴 0.10 rad，X 轴 0.05 rad）时按超出量的 12 倍修正速度（每侧最多 20 rad/s），Y 轴达到 30 rad、X 轴达到 6 rad 时对应轴速度上限减半。Y 轴达到 70 rad 或 X 轴达到 15 rad 时两轴停机并锁定故障。

每次主站程序启动后，各达妙电机在对应 CAN 就绪且允许使能时最多发送一次使能帧。已使能则跳过。若使能帧丢失或电机随后失能，恢复反馈、切换模式或重新回中均不会重发。请先排除故障，再重新启动主站程序。

### Head 双侧锁扣

正常 Slide 模式下，下板 CAN3 的 M2（DM3507-0，ID 2）和 M3（DM3507-1，ID 3）同步执行力矩指令。单圈位置只供遥测，不参与动作方向、结束或到位判断。参数见 [LatchConfig](include/heavy_robot/module/head_latch.h)。

S2 保持中档，左摇杆和 S1 回中，等待两台电机均反馈已使能。S1 从中档拨到上档触发一次，动作中回中会继续执行，下档急停。启动、急停恢复、重新进入 Slide 或反馈恢复后首次拨上只请求上锁。每次完整执行后，重新回中再拨上，切换至相反方向。

两台电机上锁均给正力矩，松开均给负力矩。每台从 0.05 N·m 开始，每 10 ms 增加 0.05 N·m，限幅 2 N·m，同时受 `-t` 限制。从首次达到力矩限幅开始计时，保持 2 s 后两侧同时撤力。保持拨杆上档不会重复触发。正常结束发送零力矩帧，保持使能，不报故障。遥测中 `idle` 表示待机，`ready_to_close` 和 `ready_to_open` 表示下一次拨上将上锁或松开，均不代表机械到位。

正常 Slide 模式开始上锁时，已归零且无故障的龙门架四轴各自在保持目标上增加 `GantryConfig::latch_raise_mm`（默认 10 mm）。开始松开时回到各轴上锁前的目标。重复上锁不会累加。楼梯动作或重新归零会替换联动目标，`-J` 点动不联动。

**锁扣没有角度越界保护。** 动作中反馈超过 10 ms、失能、驱动异常或总时长达到 4 s，两侧均撤力。退出 Slide 时停止锁扣控制。可用 `gantry status` 查看锁扣状态和故障。

### Head 单电机点动

仅用于独立支撑的台架。此模式下其他电机指令全部归零，包括龙门架支撑力矩。先核对驱动器 MIT 量程与程序一致，并确认两侧可以独立运动。

启动参数四选一，`-J M11`（C610-Y-1）、`-J M13`（C620-X-1）、`-J M2`（DM3507-0）、`-J M3`（DM3507-1）。滑轨点动不执行双侧同步，请先确认机构允许单侧运动。不加该参数时使用正常控制。测试期间不运行常规控制器，控制台手动电机命令也不生效。

1. 两拨杆置中，左摇杆回中。M2、M3 测试仅向所选电机请求使能（首次无反馈或收到失能反馈时，每次程序启动最多一次）。保持回中，等监控页显示“已使能”且 ID 与所选电机一致，再操作 S1。失能或反馈超时立即撤销力矩并要求重新回中。若驱动报告故障或 ID 不符，程序不自动清故障。排除原因并恢复正常反馈后，将 S1 置下档，再回中。
2. 保持 S2 中档，S1 从中档拨到上档，再轻推左摇杆上下点动。电机方向依机构安装而定。
3. M2、M3 闭锁点动指令限幅 ±2.00 N·m（同时受 `-t` 限制），不按角度、转速或持续时间自动停止。2.00 N·m 超过 DM-J3507-2EC 的额定力矩，仅用于短时点动。遇阻时立即松杆，力矩指令限幅不检测堵转。M11、M13 滑轨点动限幅 ±0.30 A（同时受 `-A` 限制），达到 200 ms、偏移 0.10 rad 或速度 1 rad/s 时切断。所有点动模式在反馈超过 10 ms 或遥控失效时取消输出。
4. 闭锁电机正常点动时 S1 可保持上档，左摇杆回中停稳后再反向推杆。直接反向会停止输出，须先回中。触发保护、急停或滑轨点动结束后，须将 S1 和左摇杆回中后重新使能。观察所选电机的 `total`、`vel`、`tor`，出现 NO RX 时先排查通信。

### 龙门架上下台阶

启动前将机构置于已知零姿态。主站收到四个升降轴的新鲜反馈，且四轴速度的绝对值连续 0.2 s 都在 10 mm/s 以内后，将当前位置记为零点。确认零点后龙门架会自动将四轴抬升至 `GantryConfig::zero_raise_mm`（默认 30 mm）并保持；若确认零点时遥控或运动许可尚未使能（例如 DR16 未连接、S1 处于停止档或自动控制关闭），零点会保留，等待许可恢复后自动开始抬升。速度阈值、稳定时间和各动作的绝对目标高度由 [GantryConfig](include/heavy_robot/module/gantry.h) 设置，四个升降轴各使用独立的 `speed_gains` 速度环。

遥控掉线会立即切断升降输出，机构可能因自重下落。遥控重新连接并使能后，若零点仍有效、无故障且四轴反馈连续稳定 0.2 s，龙门架会从实测高度自动抬至原零点以上 30 mm。重连不会重新标零或续跑中断的楼梯动作。若任一轴高于目标加到位容差（默认共 31.5 mm）、超出行程或同组偏差达到停机阈值，本次自动抬升取消。仅切换急停拨杆不会触发重连抬升。

在自动控制和遥控使能状态下，将 DR16 左拨杆 S2 从其他档拨入下档触发一次。第一次上楼，完成后再次触发下楼。保持下档或在流程中重复拨动都不会排队。上电或遥控恢复时若已经处于下档，需先离开下档再触发。

| 流程 | 动作顺序 | 底盘四轮 |
| --- | --- | --- |
| 上楼 | RaiseAll → RaiseFront → RaiseRear | RaiseAll 运动期间四轮为 0 A，RaiseAll 保持及 RaiseFront 运动期间 C-2 输出 +3 A、C-3 输出 -3 A。前腿收完后保持 3 s，仅后轮按 0.1 m/s 前进，每台限流 5 A，进入 RaiseRear 当周期归零 |
| 下楼 | 后腿悬空确认 → LowerRear → 前腿悬空确认 → LowerFront → 慢退卸载 → LowerAll | 自动接管四轮，沿车体纵向慢退，放腿期间目标轮速为零 |

上楼前两步到位后各保持 3 s。RaiseAll 伸至 207 mm，RaiseFront 将前腿收至 0 mm，RaiseRear 将双后腿收至 4 mm。

下楼指令生效且两台后腿电机反馈更新后，CubeMars-0 原始力矩不超过 +0.50 N·m 时底盘以 0.05 m/s 主动慢退。超过 +0.50 N·m 时立即给出停车指令，连续 5 个新样本达标且四轮轮缘速度均不超过 0.01 m/s 后同时下放两条后腿。确认期间力矩回落至阈值或以下会重新计数并恢复慢退。CubeMars-1 仅检查反馈有效性和新鲜度。重复读取同一帧不计数。后腿到位后继续慢退，前腿按 C620-L-0 高于 +0.20 A、C620-L-1 低于 −0.20 A 双侧各连续确认 5 个新样本并停车，双腿一起放下。前腿到位后保持 3 s，前 0.5 s 以 0.05 m/s 慢退卸载（名义 25 mm，实际距离受加速和打滑影响），随后停车。保持期满且四轮轮缘速度均不超过 0.01 m/s 后 LowerAll 回到 13 mm。完成后底盘恢复遥控。

[DescentConfig](include/heavy_robot/control/robot_control.h) 中的速度、阈值、确认次数及每组 15 s 搜索超时均为待实车标定的初值。力矩符号只用于推断卸载，无法直接测量离地间隙。搜索超时或轮速反馈异常时停车，遥测“下楼”显示原因，排查后重新触发 S2。升降反馈失效沿用龙门架故障处理。

控制台仅保留 `gantry status` 查看配置、零点、阶段、故障和各轴反馈。遥控失能会中止楼梯流程并切断升降输出。反馈丢失导致零点失效时，应在已知零姿态重启后重新标零。

### 遥测页面

页面源码在 [web/telemetry.html](web/telemetry.html)。编辑后重新构建，CMake 会把它嵌入主站。实时数据通过主站的 HTTP 接口提供。

运行后打开 `http://127.0.0.1:8080/`（仅本机回环，可用 SSH 端口转发访问）：

- **HPM5E31-0**：3 个电机（Pitch + 2 个摩擦轮），以及 REMOTE 的云台 yaw、底盘 x/y/z、
  DR16 左拨杆（UP / DOWN / MIDDLE / N/A）和 IMU 的 roll / pitch / yaw（面板同时给出
  角度与姿态指示器）。
- **HPM5E31-1**：16 个电机（拨弹、yaw、锁止、抬升、底盘、龙门架、前抬升），
  每个电机显示位置、速度、本周期下发命令（`cmd`）与反馈力矩（MIT 槽，N·m）
  或电流（C620 槽，A）、累计位置、RX 计数与 CAN 周期；`rx=0` 的槽会标红并显示
  `NO RX`。
- 每个从站顶部显示 AL 状态、链路、工作计数器、命令有效 / 机器人使能 / IMU 有效
  标志，以及 jitter、overrun、TX/RX 序号和从站运行时间。
- 主站控制环的闸门也直接显示：`ARMED`（任务层已解锁）、`OUTPUT ON`
  （`MotorOutput::enable`，非零命令才会下发）、`REMOTE VALID`。它们和电机卡片里的
  `cmd` 一起，能区分“没解锁”和“解锁了但该槽没有控制器/反馈失效”。
- **遥测示波器**：在右侧选择数值通道，把电机、CAN、遥控、IMU 和控制信号叠加到同一张图。每条曲线有独立颜色，同单位共用纵轴。选择纵轴单位后，可使用自动范围或手动设置上下限。速度可在 `rad/s` 和 `rpm` 之间切换。
- 示波器在当前网页内循环保存至多 5 分钟或 12,000 个快照，包含尚未勾选的通道。`停止采集` 冻结历史。设置时间跨度或使用滚轮缩放，通过历史滑块或拖动图面回看，点击 `跟随最新` 返回最近的采样。电机反馈失效或暂停造成的采样间隔用断线表示。
- 页面通过 `/api/events`（SSE，默认 10 ms，即 100 Hz）实时刷新；SSE 断开时自动退回
  `/api/state` 轮询。原始 JSON 放在页面底部的 `Raw JSON` 折叠区，便于排查。

### 启动门禁（与 Master 的刻意差异）

IgH 本身允许在总线上没有从站时完成 activate 和周期收发。机器人主站不应该这样"空跑"，因此：

1. **activate 之前**先检查扫描结果：响应的从站数量少于拓扑表条目数时，直接
   `refusing to activate`，不会下发任何过程数据。
2. **activate 之后**等待拓扑表中的每个从站都进入 OP，最多 5 秒：
   - 全部进入 OP：打印 `All slaves operational`，继续启动控制台和遥测。
   - 超时（链路未接、从站固件未运行、alias/position 或 VID/PID 不匹配、PDO 配置被拒）：
     打印每个从站的 `valid / link_up / slaves / al_state`，关闭线程并以 `EXIT_FAILURE` 退出。
3. **启动完成后再掉出 OP**：继续运行并自动下发零 MIT 命令，方便恢复和观察；
   如果希望"掉出 OP 立即退出"，可以在 `Application` 的周期监控里加一条 fail-stop 策略。

## 数据流（一个周期）

```
ecrt_master_receive / ecrt_domain_process
        │
        ├─► domain_data + tx_offset ──memcpy──► wire::Tx
        │        └─► SlaveChannel::Update
        │              ├─ GatewayLink::Observe（新快照序号）
        │              ├─ MotorBus::Update（4×4 CAN 帧 → JointState）
        │              └─ RemoteDecoder / ImuDecoder → ESKF → ImuState
        │
        ├─► task/ → module/ → control/ 或控制台 manual → MotorOutput
        │
        └─► SlaveChannel::Frame
               ├─ GatewayLink::Fill（命令序号递增、回 ack）
               └─ MotorBus::Encode（MotorOutput → 每路 CAN 帧）
                     └──memcpy──► domain_data + rx_offset
        │
ecrt_domain_queue / ecrt_master_send
        │
shared.snapshots ◄── 发布 state/output/gateway/link/原始镜像/timing
        ├──► print_worker（终端）
        └──► telemetry（/api/state、/api/events）
```

## 首版范围与后续

已完成：

- IgH 主站申请、SM/PDO 配置、domain 注册、activate。
- 周期线程（绝对时间唤醒、抖动/超时统计、OP 丢失清零、停机零命令）。
- 从站网关的 272 B / 384 B PDO、快照 ack 握手、命令序号递增。
- 主站侧拆包：DM / CubeMars / C620 电机，DR16 遥控，IMU，姿态 ESKF。
- `t/z/p/ctl/h/q` 命令解析、限幅校验、单从站简写。
- 状态打印、CAN 间隔统计、P50/P90/P99/P99.9/max 分位数。
- 只读遥测：`/`（16+3 电机、REMOTE、IMU 的实时面板、可选电机的实时曲线）、`/api/state`、`/api/events`。
- 启动门禁：所有配置从站必须在 5 秒内进入 OP，否则拒绝运行。

后续可扩展：

- 多从站/多产品 profile 的配置表。
- 采集进度提示、`capture never started` 等诊断信息。
- 机器人上层控制/轨迹接口。
