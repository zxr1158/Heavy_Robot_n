# Linux POSIX 共享内存（机器人 ↔ 视觉）

同一用户的两个进程分别打开同一个 POSIX 对象（默认名称 `/heavy_robot_vision`，见
`protocol::shm_name`）。owner 是本工程，先创建并初始化；peer 是视觉进程，使用相同
名称打开，owner 启动前打开会得到 `ENOENT`。

## 业务数据

`mailbox_protocol.h` 是两端唯一的布局契约（只依赖 C++17 标准库），布局变化时必须
同步更新 `protocol::version` 和两端的头文件。当前版本 `0x48520001`，固定 128 字节。

机器人 → 视觉（每个控制周期发布一次，`RobotToVision`）：

- `timestamp_ns`：发布时的 `CLOCK_MONOTONIC` 纳秒时间戳
- `yaw`：yaw 电机状态 `pos_rad` / `pos_total_rad` / `vel_rad_s` / `torque_nm` / `valid`
- `pitch`：pitch 电机状态，字段同上
- `imu_quat`：IMU 四元数（body-to-world，`w, x, y, z`）/ `valid`

视觉 → 机器人（目标变化时发布，`VisionCommand`）：

- `yaw_rad` / `yaw_valid`：yaw 目标角（rad）。单位与坐标系跟随云台当前模式：
  Encoder 模式下为 yaw 电机多圈角度（与发布的 `yaw.pos_total_rad` 同坐标系）；
  Cascade 模式下为 IMU yaw（`-pi..pi`）
- `pitch_rad` / `pitch_valid`：pitch 目标机构角（rad），即 pitch 编码器读数减去
  `PitchConfig::offset_rad`，机器人会限幅到 `[min_rad, max_rad]`
- `timestamp_ns`：视觉端发送时刻（同主机单调时钟，可填 0）

目标不需要一直发送：机器人侧有超时（默认 0.2 s），超时后 yaw/pitch 自动交回遥控器。

## 同步方式

两个方向各有一个 seqlock 槽位，不需要互斥锁，也不适合用 `flock`（实时循环不能阻塞）：

- 写者：`seq` 置奇 → 拷贝数据 → `seq` 置偶（release）
- 读者：读 `seq`（acquire）为偶数且非 0 → 拷贝数据 → 复查 `seq` 不变
- 读者最多重试 4 次，遇到写者正在拷贝或崩溃在写一半时本次返回 false，不读取半成品

`ipc::Mailbox` 提供两端读写接口：`PublishState` / `ReadState`、
`PublishCommand` / `ReadCommand`。`ReadCommand` 返回的 `sequence` 每次新发布都会变化，
实时循环据此只在新目标到来时刷新超时计时。

`region` 头部有 `version`，映射前先校验对象大小和版本。owner 析构时移除名称；owner
异常退出可能留下同名对象，下次启动会重新清零初始化，peer 重新打开即可。

## 独立验证

在仓库根目录执行，无需 EtherCAT 硬件：

```sh
cmake -S ipc -B build/ipc-standalone
cmake --build build/ipc-standalone
ctest --test-dir build/ipc-standalone --output-on-failure
```

## 跨工程复用

视觉工程只需包含 `mailbox_protocol.h`，按同样的 POSIX 名称 `shm_open`，映射前核对
对象大小等于 `sizeof(ipc::protocol::Region)` 且 `version` 匹配，再按 seqlock 规则读写
对应槽位。也可以直接复用 `mailbox.h` / `mailbox.cpp`，用 `Role::peer` 打开。
