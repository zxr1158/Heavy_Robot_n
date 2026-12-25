# Heavy_Robot

RoboMaster 比赛用车的 C++17 IgH EtherCAT 主站。发射机构仅用于比赛。

```bash
./build.sh
sudo systemctl start ethercat
sudo ./build-simple/heavy_robot
```

程序按编译时配置启动，不读取标准输入。终端只保留 **Ctrl+C** 退出。收到停机信号后，周期线程继续发送 100 个周期的零命令，再结束运行。

## 目录结构

根目录的 CMakeLists.txt 负责全局编译选项和子目录入口。各目录自行列出源文件，模块通过 `target_sources` 加入 `heavy_robot_core`。头文件按相同用途放在 `include/heavy_robot/` 下。

| 目录 | 用途 |
| --- | --- |
| `app/` | 主程序入口 |
| `src/config/` | 默认参数校验 |
| `src/runtime/` | 程序启停、实时周期和共享快照 |
| `src/ethercat/` | IgH 主站、从站配置、拓扑和 PDO 格式 |
| `src/gateway/` | 网关握手、CAN 帧和电机协议 |
| `src/sensors/`、`src/estimation/` | 传感器解码和姿态估计 |
| `src/algorithm/`、`src/module/` | 通用算法和各机构控制 |
| `src/task/`、`src/control/` | 遥控任务和板级控制 |
| `src/diagnostics/` | 状态打印、CAN 统计和遥测服务 |
| `web/` | 遥测页面和嵌入模板 |
| `ipc/` | 视觉共享内存和独立测试 |
| `tests/` | 主站离线测试 |

## 分层

```
┌──────────────────────────────────────────────────────────────┐
│ 编排层        application.cpp / main.cpp                     │
│               启停顺序、信号、线程装配                         │
├──────────────────────────────────────────────────────────────┤
│ 消费层        status.cpp（状态格式化）                           │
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

关键约束：

- 实时线程**不阻塞、不分配、不打印**，共享状态只用 `try_lock`。
- 传输层只搬 272 字节 Rx / 384 字节 Tx 原始镜像；CAN 帧的含义只在
  `gateway/`、`sensors/` 中解释。
- 从站未到 OP 或收到停机信号时，自动下发零力矩/零电流命令。

## 主站侧拆包与网关握手

从站网关只做 EtherCAT ↔ CAN 的搬运，不再解析电机协议或传感器。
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
cmake -S . -B build-simple -DECRT_INCLUDE_DIR=/path/include -DETHERCAT_LIBRARY=/path/libethercat.so
cmake --build build-simple -j
```

## 默认参数

修改 [config.h](include/heavy_robot/config/config.h) 中的 `Options` 和 `Limits` 后重新执行 `./build.sh`。启动时带任何额外参数都会报错退出。检查配置时可运行 `ctest --test-dir build-simple --output-on-failure`。

| 字段 | 含义 | 默认 |
| --- | --- | --- |
| `cycle_us` | PDO 周期（微秒） | 600 |
| `motor_count` | 每个从站的电机槽数上限 | 全部接线槽 |
| `cpu`、`priority` | 实时线程绑核、优先级 | -1（不绑核）、80 |
| `print_enabled`、`print_ms` | 周期状态输出开关、间隔（毫秒） | true、500 |
| `status_log_path` | 状态和 CAN 统计的追加日志路径 | 空，输出到终端 |
| `display_slaves` | 打印和遥测显示的从站数 | 0，显示全部 |
| `web_port`、`web_period_ms` | 遥测端口和推送周期（毫秒） | 8080、10 |
| `capture_s` | CAN 统计窗口（秒） | 120 |
| `limits.torque_nm`、`limits.current_a` | 力矩和电流上限 | 20 N·m、20 A |

`web_port` 或 `capture_s` 设为 0 可分别关闭遥测或统计。降低 `motor_count` 会使超出范围的电机失去反馈。限幅沿用原有规则，底盘和摩擦轮仅在 `current_limit_set` 为真且电流值为正时覆盖模块默认值，云台和俯仰对应 `torque_limit_set`。

### DR16 侧拨轮控制底盘旋转

侧拨轮原值 364、1024、1684 分别对应 Chassis Z 的 −1、0、+1，中位死区为半程的 5%。启动、急停解除、遥控恢复或拨轮数据越界后，拨轮须先回中才能手动旋转。监控页可查看侧拨轮原值和 Chassis Z。

拨轮偏离中位时优先手动旋转，回中后按原有加速度限制减速。若已开启云台跟随，回中后恢复跟随。下楼自动控制期间屏蔽拨轮。

### HeadSlide 双侧同步遥控

进入 Slide 且遥控使能后，云台会自动运动。请先确认车尾方向的旋转路径、线束余量和俯仰间隙。Yaw 沿较短路径转到编码器 −1.093 rad，Pitch 保持编码器 −0.193 rad。两轴使用 Slide 专用的 `pickup_encoder_rad`，不改变普通云台零点。两轴目标分别按 1 和 0.4 rad/s 渐变，各自要求对应 DM 电机反馈已使能且不超过 10 ms。左摇杆仍只控制滑轨。进入 Waiting 时停止保持，切换到 Gimbal 时恢复正常云台控制。

临时测试可设 `unsynced_slide = true`（要求 `head_test_slot = 0`）。两侧按各自方向跟随同一速度目标，仍记录零点和偏差，关闭偏差修正、降速与偏差停机。遥控回中、急停、电流限幅及反馈保护保持有效。其他机构仍按常规模式运行。设回 false 并重新编译即可恢复同步。

正常启动（`head_test_slot = 0`）进入 Slide 模式后，左摇杆上下控制 Y 轴 M10/M11，左右控制 X 轴 M12/M13。两组方向均为 `{+1, -1}`。上板检测到摩擦轮反馈后会选择 Gimbal 模式，滑轨不响应遥控。

启动前先机械对齐两侧。程序启动后，四台电机首次同时反馈有效且静止时，各自记录当前位置为相对行程零点，无需打开遥控。回中、模式切换和反馈恢复均不会重设零点。两轴可同时动作，Y 轴满杆转速 150 rad/s，X 轴满杆转速 135 rad/s，加速度 450 rad/s²。回中后对应轴电流清零。Y 轴每台限幅 ±5 A，X 轴每台限幅 ±10 A，同时受 `limits.current_a` 限制。

四台电机均须有 10 ms 内的有效反馈。任一台反馈异常则两轴停机，恢复后须摇杆回中且电机静止。按电机轴相对行程计算同步误差，超过各轴死区（Y 轴 0.10 rad，X 轴 0.05 rad）时按超出量的 12 倍修正速度（每侧最多 20 rad/s），Y 轴达到 30 rad、X 轴达到 6 rad 时对应轴速度上限减半。Y 轴达到 70 rad 或 X 轴达到 15 rad 时两轴停机并锁定故障。

### Head 单侧锁扣

正常启动进入 Slide 后，HeadLatch 仅使用下板 M3（DM3507-1，CAN3 ID 3），M2 无需在线。S2 保持中档，左摇杆回中，S1 回中等待 M3 反馈已使能。S1 从中档拨到上档触发一次，动作中回中会继续执行，S1 下档急停。到位后重新回中再拨上，切换到另一端。启动、急停恢复、重新进入 Slide 或 M3 反馈恢复后，首次拨上只请求上锁。即使启动时已超过上锁阈值，触发后仍会执行完整力矩周期。确认后再回中拨上才会松开。

按单圈位置 `pos` 判断，松开要求 `pos < -0.900 rad`，上锁要求 `pos > 0.050 rad`，等于阈值时均未到位。低于 −1.310 rad 仍触发行程保护。上锁为正、松开为负，从 0.05 N·m 开始，每 10 ms 增加 0.05 N·m，达到指令限幅（2 N·m，同时受 `limits.torque_nm` 限制）后保持 2 s，然后撤力并用新的反馈判断位置。未到位报 contact，不自动重试。动作中反馈超过 10 ms、驱动失能或异常、越界或总时长达到 4 s 都会停机。退出 Slide 时停止锁扣控制。

### Head 单电机点动

仅用于独立支撑的台架。此模式下其他电机指令全部归零，包括龙门架支撑力矩。先核对驱动器 MIT 量程与程序一致，并确认两侧可以独立运动。

在 `head_test_slot` 中选择 11、13、2 或 3，对应 M11、M13、M2、M3。滑轨点动不执行双侧同步，请先确认机构允许单侧运动。测试期间不运行常规控制器。恢复正常控制时设回 0 并重新编译。

1. 两拨杆置中，左摇杆回中。M2、M3 测试仅向所选电机请求使能（首次无反馈或收到失能反馈时，最多每 50 ms 一次）。保持回中，等监控页显示“已使能”且 ID 与所选电机一致，再操作 S1。失能或反馈超时立即撤销力矩并要求重新回中。若驱动报告故障或 ID 不符，程序不自动清故障。排除原因并恢复正常反馈后，将 S1 置下档，再回中。
2. 保持 S2 中档，S1 从中档拨到上档，再轻推左摇杆上下点动。电机方向依机构安装而定。
3. M2、M3 闭锁点动指令限幅 ±2.00 N·m（同时受 `limits.torque_nm` 限制），不按角度、转速或持续时间自动停止。2.00 N·m 超过 DM-J3507-2EC 的额定力矩，仅用于短时点动。遇阻时立即松杆，力矩指令限幅不检测堵转。M11、M13 滑轨点动限幅 ±0.30 A（同时受 `limits.current_a` 限制），达到 200 ms、偏移 0.10 rad 或速度 1 rad/s 时切断。所有点动模式在反馈超过 10 ms 或遥控失效时取消输出。
4. 闭锁电机正常点动时 S1 可保持上档，左摇杆回中停稳后再反向推杆。直接反向会停止输出，须先回中。触发保护、急停或滑轨点动结束后，须将 S1 和左摇杆回中后重新使能。观察所选电机的 `total`、`vel`、`tor`，出现 NO RX 时先排查通信。

### 龙门架上下台阶

启动前将机构置于已知零姿态。主站收到四个升降轴的新鲜反馈，且四轴速度的绝对值连续 0.2 s 都在 10 mm/s 以内后，将当前位置记为零点。确认零点后龙门架会自动将四轴抬升至 `GantryConfig::zero_raise_mm`（默认 20 mm）并保持；若确认零点时遥控或运动许可尚未使能（例如 DR16 未连接、S1 处于停止档），零点会保留，等待许可恢复后自动开始抬升。速度阈值、稳定时间和各动作的绝对目标高度由 [GantryConfig](include/heavy_robot/module/gantry.h) 设置，四个升降轴各使用独立的 `speed_gains` 速度环。

遥控掉线会立即切断升降输出，机构可能因自重下落。遥控重新连接并使能后，若零点仍有效、无故障且四轴反馈连续稳定 0.2 s，龙门架会从实测高度自动抬至原零点以上 20 mm。重连不会重新标零或续跑中断的楼梯动作。若任一轴高于目标加到位容差（默认共 21.5 mm）、超出行程或同组偏差达到停机阈值，本次自动抬升取消。仅切换急停拨杆不会触发重连抬升。

在自动控制和遥控使能状态下，将 DR16 左拨杆 S2 从其他档拨入下档触发一次。第一次上楼，完成后再次触发下楼。保持下档或在流程中重复拨动都不会排队。上电或遥控恢复时若已经处于下档，需先离开下档再触发。

| 流程 | 动作顺序 | 底盘四轮 |
| --- | --- | --- |
| 上楼 | RaiseAll → RaiseFront → RaiseRear | RaiseAll 运动期间四轮为 0 A，从 RaiseAll 进入 Holding 当周期起 C-2 输出 +3 A、C-3 输出 -3 A，进入 RaiseRear 当周期归零 |
| 下楼 | 后腿悬空确认 → LowerRear → 前腿悬空确认 → LowerFront → 慢退卸载 → LowerAll | 自动接管四轮，沿车体纵向慢退，放腿期间目标轮速为零 |

上楼前两步到位后各保持 3 s。RaiseAll 伸至 207 mm，RaiseFront 将前腿收至 0 mm，RaiseRear 将双后腿收至 4 mm。

下楼指令生效且两台后腿电机反馈更新后，CubeMars-0 原始力矩不超过 +0.50 N·m 时底盘以 0.05 m/s 主动慢退。超过 +0.50 N·m 时立即给出停车指令，连续 5 个新样本达标且四轮轮缘速度均不超过 0.01 m/s 后同时下放两条后腿。确认期间力矩回落至阈值或以下会重新计数并恢复慢退。CubeMars-1 仅检查反馈有效性和新鲜度。重复读取同一帧不计数。后腿到位后继续慢退，前腿按 C620-L-0 高于 +0.20 A、C620-L-1 低于 −0.20 A 双侧各连续确认 5 个新样本并停车，双腿一起放下。前腿到位后保持 3 s，前 0.5 s 以 0.05 m/s 慢退卸载（名义 25 mm，实际距离受加速和打滑影响），随后停车。保持期满且四轮轮缘速度均不超过 0.01 m/s 后 LowerAll 回到 13 mm。完成后底盘恢复遥控。

[DescentConfig](include/heavy_robot/control/robot_control.h) 中的速度、阈值、确认次数及每组 15 s 搜索超时均为待实车标定的初值。力矩符号只用于推断卸载，无法直接测量离地间隙。搜索超时或轮速反馈异常时停车，遥测“下楼”显示原因，排查后重新触发 S2。升降反馈失效沿用龙门架故障处理。

遥控失能会中止楼梯流程并切断升降输出。反馈丢失导致零点失效时，应在已知零姿态重启后重新标零。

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
   - 全部进入 OP：打印 `All slaves operational`，继续启动遥测。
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
        ├─► task/ → module/ → control/ → MotorOutput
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
- 状态打印、CAN 间隔统计、P50/P90/P99/P99.9/max 分位数。
- 只读遥测：`/`（16+3 电机、REMOTE、IMU 的实时面板、可选电机的实时曲线）、`/api/state`、`/api/events`。
- 启动门禁：所有配置从站必须在 5 秒内进入 OP，否则拒绝运行。

后续可扩展：

- 多从站/多产品 profile 的配置表。
- 采集进度提示、`capture never started` 等诊断信息。
- 机器人上层控制/轨迹接口。
