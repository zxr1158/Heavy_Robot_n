# Linux POSIX 共享内存（机器人 ↔ 视觉）

同一用户的两个进程分别打开同一个 POSIX 对象（默认名称 `/heavy_robot_vision`，见
`protocol::shm_name`）。owner 是本工程，先创建并初始化；peer 是视觉进程，使用相同
名称打开，owner 启动前打开会得到 `ENOENT`。

## 业务数据

`mailbox_protocol.h` 是两端唯一的布局契约（只依赖 C++17 标准库），布局变化时必须
同步更新 `protocol::version` 和两端的头文件。当前版本 `0x48520003`，固定 88 字节。

机器人 → 视觉（每个控制周期发布一次，`RobotToVision`，布局由视觉端指定，32 字节）：

- `q[4]`：IMU 四元数（body-to-world，`w, x, y, z` 顺序）
- `yaw_vel` / `pitch_vel`：yaw / pitch 均优先取 IMU 对应欧拉角速度（IMU 无效时回退对应电机角速度，rad/s）
- `bullet_speed`：最近一次实际弹速（m/s），暂时保留，当前固定为 0
- `bullet_count`：当前 17 mm 允许发弹量，暂时保留，当前固定为 0
- `enemy_color`：0 未知 / 1 红方 / 2 蓝方，暂时保留，当前固定为 0

视觉 → 机器人（每次新目标发布一次，`VisionCommand`，相对增量，28 字节）：

- `mode`：0 不控制（交回遥控器），1 控制云台但不开火，2 控制云台且开火
  （驱动拨弹盘使能；模式随云台视觉超时一起失效）
- `yaw`：yaw 相对增量（rad）。每个新序列按下发时刻的当前实测角应用一次
  （当前角 + 增量），不在上一次目标上累加。坐标系跟随云台当前模式：Encoder
  模式下为 yaw 电机多圈角度（与 `yaw.pos_total_rad` 同坐标系）；Cascade 模式下
  为 IMU yaw（`-pi..pi`）
- `pitch`：pitch 相对增量（rad），机构角坐标系（pitch 编码器读数减去
  `PitchConfig::offset_rad`）；机器人把增量加在当前机构角上并限幅到
  `[min_rad, max_rad]`
- `yaw_vel` / `yaw_acc` / `pitch_vel` / `pitch_acc`：暂时忽略
- 视觉端需持续刷新目标：机器人侧有超时（Gimbal / Pitch 默认 1.0 s），超时后
  对应轴以及 `mode` 的拨弹盘接管自动交回遥控器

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
