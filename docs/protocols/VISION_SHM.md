# 视觉同机共享内存协议（Mailbox v3）

本文档约定 `dust-control`（Owner）与 `Dust_infantry_vision`（Peer）在同一台 NUC 上通过 POSIX 共享内存交互的二进制线协议。双端各自维护面向自身业务的封装接口，底层严格按本协议对齐：

- **`dust-control` 侧封装**：`src/gimbal/gimbal_interfaces.hpp`（`GimbalVisionPort` 抽象）+ `src/gimbal/vision_shm_port.hpp/.cpp`（`ShmVisionPort` 实现）。
- **`Dust_infantry_vision` 侧封装**：`io/ethercat/mailbox_protocol.hpp` + `io/ethercat/mailbox.hpp/.cpp` + `io/gimbal/gimbal.cpp`（`gimbal_transport: "ethercat"`）。

## 1. 生命周期与共享内存名称

- 默认共享内存名：`/dust_control_vision`（在 `config/dust_control.yaml` 的 `modules.gimbal.vision_shm_name` 与视觉 YAML 的 `ethercat.shm_name` 配置，置空或 `null` 时禁用）。
- **Owner（`dust-control`）**：启动时以 `O_RDWR | O_CREAT`（默认权限 `0666`）创建并初始化 88 字节 `Region`，写入版本号 `0x48520003U`；退出时执行 `shm_unlink`。
- **Peer（`Dust_infantry_vision`）**：以 `O_RDWR` 打开并校验大小（88 字节）与版本号（`0x48520003U`），未就绪或断流超时自动重连。
- 两端需以同一用户运行（例如均通过 `sudo -E` / `root`）。

## 2. 内存布局（小端，88 字节，双向无锁 Seqlock）

| 偏移 | 大小 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0` | `4` | `version` | `0x48520003U`（`"HR"` layout 3），不匹配必须拒绝连接 |
| `4` | `4` | `reserved` | 写 `0`，读忽略 |
| `8` | `40` | `robot_to_vision` | `Slot<RobotToVision>`：8 字节头（`seq`, `reserved`）+ 32 字节数据 |
| `48` | `40` | `vision_to_robot` | `Slot<VisionCommand>`：8 字节头（`seq`, `reserved`）+ 28 字节数据 + 4 字节尾对齐 |

Seqlock 规则：`seq == 0` 表示从未写入；写入前原子置为奇数（`seq + 1`），`memcpy` 载荷后以 `RELEASE` 置为偶数（`seq + 2`，回绕 `0 -> 2`）。

### `RobotToVision`（32 字节，控制端 1 kHz 写入）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0` | `float[4]` | `q` | 云台 body-to-world 单位四元数（`w, x, y, z`），已映射至 `zyx_neg_x`（`-X` 前、`+Y` 右、`+Z` 上） |
| `16` | `float` | `yaw_vel` | 云台偏航角速度（`rad/s`，左转为正） |
| `20` | `float` | `pitch_vel` | 云台俯仰角速度（`rad/s`，抬头为正） |
| `24` | `float` | `bullet_speed` | 实际弹速（`m/s`）；`0` 时视觉回退 YAML `default_bullet_speed` |
| `28` | `uint16_t` | `bullet_count` | 允许发弹量（预留） |
| `30` | `uint8_t` | `enemy_color` | `0` 未知（回退 YAML），`1` 红方，`2` 蓝方 |
| `31` | `uint8_t` | `reserved` | 写 `0` |

### `VisionCommand`（28 字节，视觉端 500 Hz 写入）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0` | `uint8_t` | `mode` | `0`: 释放不控，`1`: 仅控云台，`2`: 控云台并请求拨弹开火 |
| `1` | `uint8_t[3]` | `reserved` | 写 `0` |
| `4` | `float` | `yaw` | 相对当前云台角的偏航增量（`rad`） |
| `8` | `float` | `yaw_vel` | 目标偏航角速度前馈（`rad/s`） |
| `12` | `float` | `yaw_acc` | 目标偏航角加速度前馈（`rad/s²`） |
| `16` | `float` | `pitch` | 相对当前云台角的俯仰增量（`rad`） |
| `20` | `float` | `pitch_vel` | 目标俯仰角速度前馈（`rad/s`） |
| `24` | `float` | `pitch_acc` | 目标俯仰角加速度前馈（`rad/s²`） |

## 3. 坐标系与安全语义

1. **HI91 四元数映射**：云台串口 HI91 输出 `Z-X-Y`（`+Y` 前、`+X` 右、`+Z` 上，抬头 pitch 为正）原生四元数（82 字节帧偏移 `66..81`）；`Hi91ImuToVisionQuaternionWxyz` 通过 `q_Rz(+π/2) * q * q_Rz(-π/2) = (w, -y, x, z)` 映射为视觉 `zyx_neg_x`，使 `yaw/pitch` 及其角速度与 `dust-control` 内部完全同号等值。
2. **相对增量锁存**：控制端仅在检测到**新的 `sequence`** 时按 `target = imu_angle + delta` 锁存一次绝对目标，避免 1 kHz 周期重复累加。
3. **安全门控**：
   - 控制端在 `enable_output=false` 时仍持续发布姿态反馈，便于视觉侧运行只读 `gimbal_test` 与 `capture` 标定；
   - 仅当遥控新鲜使能、`remote.auto_aim == true`、非软回正状态、视觉命令在 `100 ms` 内有新序号且 `mode >= 1` 时，云台才切入 `GimbalLqiController::UpdateTarget`；
   - 视觉拨弹要求同时满足 `mode == 2`、遥控 `auth_shoot`（或 `pc_shoot_control`）为真且摩擦轮已开启。
