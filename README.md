# Heavy_Robot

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
| Rx（主站 → 从站） | 272 B | `seq`、`ack_seq`、每路 CAN 帧数、ack 有效位、`4×4` 个 16 B CAN 帧槽 |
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
| `sensors/remote.*` | DR16 → `RemoteState`（死区、符号、小陀螺/急停拨杆，100 ms 超时） |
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

```bash
sudo systemctl start ethercat
sudo ./build/heavy_robot
sudo ./build/heavy_robot -c 1000 -a 2 -p 80 -w 8080
```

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
| `-W` | 遥测推送周期（ms） | 50 |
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

### 龙门架上下台阶

龙门架参数在 [GantryConfig](include/heavy_robot/module/gantry.h) 中初始化。填入实测参数和各动作目标位后，将 `enabled` 设为 `true` 并重新构建。默认关闭动作，标定或角色表无效时可用 `gantry status` 查看原因。

`RobotControl` 启动时扫描下板角色表。前组匹配两路 `LiftFront`（当前是槽位 14、15 的 C620），后组匹配两路 `LiftRear`（当前是槽位 4、5 的 CubeMars）。每组按槽位在角色表中的顺序对应左、右，实车调试前需确认接线与此顺序一致。前组输出单位为 A，后组为 N·m，受 `-A` 和 `-t` 上限约束。

- `direction` 为 `+1` 或 `-1`，把反馈及出力方向换算到机构坐标。 `reduction` 为反馈轴每转动多少圈，机构输出轴转一圈。若驱动器反馈已经是减速器输出轴角度，标定时从该轴起算。 `mm_per_turn` 是机构输出轴每转的行程，代码按线性传动换算。两组用同一正方向，且左右两侧在已知零姿态对齐。
- 外环增益将毫米误差转换为 mm/s，速度单位为 mm/s，加速度为 mm/s²。速度 PI 使用反馈轴 rad/s，输出单位随电机类型。 `support_bias` 为机构正方向的承载前馈，可填 0。减速阈值应小于停机阈值，停机阈值应给制动期间可能继续增加的偏斜留余量。
- `targets_mm` 按源码注释填写每个动作的前、后组目标位。双电机动作保持另一组的位置目标，表中该组的 `0` 为占位。每次只执行请求的动作，位置、速度和同步误差都在容差内且维持指定时间后进入 `holding`。 `retreat` 是现场验证过的回撤目标，由 `gantry retreat` 显式请求。

命令从现有控制台标准输入读取。启动时可以用 Bash FIFO 给同一个进程发送命令。

```bash
gantry_dir=$(mktemp -d)
mkfifo "$gantry_dir/commands"
exec 3<>"$gantry_dir/commands"
sudo -v
sudo ./build/heavy_robot <&3 &
# 等待 All slaves operational。
printf '%s\n' 'gantry status' >&3
# 在已知零姿态并确认卸载后，先提交卸载许可，再记录零点。
printf '%s\n' 'gantry support 128' >&3
printf '%s\n' 'gantry zero' >&3
# 确认 state=idle 且 zeroed=1 后，按实际需要发一个动作命令。
printf '%s\n' 'gantry raise_all' >&3
```

| 命令 | 动作 |
| --- | --- |
| `gantry raise_all` | 四轮同步升 |
| `gantry lower_all` | 四轮同步降 |
| `gantry raise_front` | 前两轮同步升（回收） |
| `gantry lower_front` | 前两轮同步降（下放） |
| `gantry raise_rear` | 后两轮同步升（回收） |
| `gantry lower_rear` | 后两轮同步降（下放） |

操作员确认现场支撑后逐条发送命令。六条升降命令本身代表人工许可，从 `Idle` 接管时仍要求四轴停稳。上台阶可依次发送 `raise_all`、`raise_front`、`raise_rear`，下台阶可依次发送 `lower_rear`、`lower_front`、`lower_all`。每次动作完成后，先从 `gantry status` 确认 `state=holding`、`fault=-`，再判断现场支撑是否允许发送下一条。正在运动时发送新的升降命令会被拒绝。

DR16 的整车允许运动条件继续参与判断。龙门架在 Moving 和 Stopping 期间暂停下板其他电机的自动控制。进入 Holding 后，底盘等模块按各自的使能条件恢复，四个升降轴仍由龙门架管理。上板按自己的条件独立输出。 `gantry stop` 请求受控停止并保持，`gantry retreat` 请求受控回撤。独立支撑确认卸载且机构静止后，用 `gantry release` 交还控制，再使用 `ctl off` 或 `q`。

上位机当前没有车轮承载输入。`gantry support <十进制掩码>` 用于标零、释放和回撤。在 `support_ms` 内未收到新值即失效，回撤过程中需保持许可有效。

| 掩码位 | 允许的动作或已确认条件 |
| --- | --- |
| 64 | 回撤路径可用，回撤途中能保持支撑 |
| 128 | 车重由独立支撑承载，龙门架可记录零点、释放或从空闲状态接管回撤 |

DR16 拨到停机位或遥控数据失效时，上位机在检测到的当周期将龙门架电流、力矩命令清零，包括保持补偿。失能也屏蔽龙门架手动命令。此前已接管的升降轴进入 `disarmed`；重新使能后，需停稳并重新发动作命令。手动模式下也需要重新发送电机命令。撤掉保持力矩时，承重机构需要独立支撑或机械制动。

运动中出现同步误差超限、越限或动作超时，且遥控仍使能时，执行受控停止并保持。回撤许可失效也会中断回撤。EtherCAT、驱动反馈或供电失效时，软件保持无法保证承载。实车带载前需要验证独立制动、自锁或其他防坠承载手段。反馈失效后，恢复通信也需要在独立支撑下解除故障并重新标定，状态机才允许再次启动。

`gantry status` 显示 `idle`、`moving`、`stopping`、`holding` 或 `disarmed`。配置、零点和故障分别由 `configured`、`zeroed`、`fault` 字段表示。反馈失效时，`holding` 表示仍保留控制权，同时 `output_allowed=0` 表示上位机已停止给龙门架发闭环指令。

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
- 页面通过 `/api/events`（SSE，默认 50 ms）实时刷新；SSE 断开时自动退回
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
