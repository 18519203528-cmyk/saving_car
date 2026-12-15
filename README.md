# BMI088 陀螺仪变量速查与上板测试

适用于本工程的 STM32F407 小车。手动转动车身，检查 BMI088 的静止零偏、航向漂移、转角误差和角速度响应。

**查变量**　[常用变量表](#常用变量表) · [采样与校准](#采样与校准) · [传感器读数](#传感器读数) · [转向控制](#转向控制) · [控制参数](#控制参数) · [预留字段](#预留字段)

**做测试**　[快速复测](#快速复测) · [观察变量](#观察变量) · [静止测试](#静止测试) · [转角测试](#转角测试) · [角速度测试](#角速度测试) · [结果判断](#结果判断) · [常见问题](#常见问题)

## 常用变量表

最常看两个量。**车身转了多少度**看 `yaw_deg`，**此刻转得多快**看 `imu_snapshot.angular_rate_rad_s.z`。车头转过 90° 后停住，前者会保持在相对起点约 ±90° 的位置，后者会回到 0 附近。

| 变量名（可复制到 Watch） | 单位 | 作用 | 测试时怎么看 |
| --- | --- | --- | --- |
| `imu_status` | 无量纲，状态码 | 保存 `BMI088_init()` 的初始化结果。 | 初始化结束后，`0x00` 表示成功，`0xFF` 表示传感器识别失败。 |
| `imu_snapshot.angular_rate_rad_s.x` | rad/s | 绕传感器 X 轴的角速度，直接取自 `gyro[0]`。 | 绕 X 轴转动时观察响应。本工程只校正 Z 轴零偏。 |
| `imu_snapshot.angular_rate_rad_s.y` | rad/s | 绕传感器 Y 轴的角速度，直接取自 `gyro[1]`。 | 绕 Y 轴转动时观察响应，用于核对安装方向。 |
| `imu_snapshot.angular_rate_rad_s.z` | rad/s | 绕传感器 Z 轴的实测角速度，已扣除开机零偏。 | 平放静止时接近 0，水平反向转动时符号反转。 |
| `g_imu_state.gyro_z_offset_rad_s` | rad/s | 开机静止采集 200 次得到的 Z 轴角速度平均值。 | 校准后保持固定。在 [imu.c 第 60 行](Core/Src/imu.c#L60) 暂停查看。 |
| `imu_snapshot.attitude_rad.z` | rad | 校正后的 Z 轴角速度随时间累加，得到相对开机方向的航向角。 | 转过四分之一圈，读数变化量的绝对值约为 1.571 rad。 |
| `yaw_deg` | ° | 将同一航向角换算成度，方便与桌面刻度对照。 | 看转动前后的差值。累计读数可以超过 360°。 |
| `imu_snapshot.angular_rate_rad_s.sequence` | 次 | 软件更新角速度快照的累计次数。 | 连续运行时应递增，配合时间戳计算更新频率。 |
| `imu_snapshot.angular_rate_rad_s.timestamp_us` | μs | 本次角速度快照的时间戳，由毫秒计数乘 1000 得到。 | 两次相减得到时间间隔，分辨率为 1 ms。 |
| `target_w` | rad/s | 航向控制器希望车身达到的角速度。 | 车身静止但目标未到时也可以非零。 |
| `w` | rad/s | 主循环实际传给 `CountSpeed()` 的车身角速度指令。 | 初值为 0。当前主循环调用 `AngleControl()` 后未把返回值赋给 `w`。 |

**单位换算**　1 rad ≈ 57.296°，1 rad/s ≈ 57.296°/s，1 s = 1000 ms = 1 000 000 μs。X、Y、Z 以传感器安装方向为准，建议用手转一次并记录从车顶看顺时针时的符号。

数据来源见 [主循环](Core/Src/main.c#L55)、[角速度校正与积分](Core/Src/imu.c#L83) 和 [角度与控制输出](Core/Src/car_motion.c#L92)。

## 快速复测

**先断开电机动力电源，只给主控板和传感器供电。** 当前程序启动时会依次使能三个电机，测试过程中用手转动车身。[查看主程序](Core/Src/main.c#L47)

1. 把车平放，车头对齐桌面上的起始线。连接调试器，复位后保持静止至少 2 秒，等开机校准完成。
2. 确认 `imu_status` 为 0，采样序号持续增加。记下 `yaw_deg`，静置 60 秒后再读一次，两次读数之差就是这一分钟的漂移。
3. 记下转动前的角度。用约 2 秒将车头水平转到与起始线垂直的方向，停稳后再读角度。两次读数之差的绝对值应接近 90°。
4. 反向转回起始线，检查角度能否回到转动前的读数附近。转动过程中观察 Z 轴角速度，正反转时符号应相反。

## 观察变量

首次使用时，在 VS Code 中运行任务 `STM32: Build Debug`，用调试器将生成的 `build/Debug/carprative2.0.elf` 下载到板上并启动调试。复测时使用与板上固件匹配的调试符号。

在调试器的实时观察窗口（Live Watch 或 Live Expressions）中逐行添加以下表达式。

```text
imu_status
imu_snapshot.angular_rate_rad_s.x
imu_snapshot.angular_rate_rad_s.y
imu_snapshot.angular_rate_rad_s.z
imu_snapshot.attitude_rad.z
yaw_deg
imu_snapshot.angular_rate_rad_s.sequence
imu_snapshot.angular_rate_rad_s.timestamp_us
```

如果普通 Watch 只在暂停时刷新，先让程序连续运行，车身停稳后再暂停读数。继续运行后再开始下一次动作。测量过程中保持程序运行，尤其是手转车身时。

**查看开机零偏**

在 [imu.c 第 60 行](Core/Src/imu.c#L60) 设置一次性断点，复位并保持车身静止。程序停在该行时，查看 `g_imu_state.gyro_z_offset_rad_s`，记录后清除断点并继续运行。程序取 200 次 Z 轴读数的平均值作为零偏，每次采样后延时 5 ms。静止测试看的是扣除该值后的残余误差。  

## 静止测试

每次测试复制一份下表。记录期间保持车身水平、静止，避免碰动调试线。

测试日期 ______　固件版本 ______　开机零偏 ______ rad/s　车头起始方向 ______

| 经过时间 | 航向角（°） | Z 轴角速度（rad/s） | 采样序号 | 时间戳（μs） |
| --- | --- | --- | --- | --- |
| 0 秒 | | | | |
| 10 秒 | | | | |
| 30 秒 | | | | |
| 60 秒 | | | | |
| 120 秒（可选） | | | | |
| 300 秒（可选） | | | | |

用同一轮测量的起点和终点计算。选取时间戳连续递增的一段数据，中途复位或计数回绕后重新取起点。

```text
测量时长 T（s）         = (结束时间戳 − 起始时间戳) / 1 000 000
角度变化 Δθ（°）        = 结束航向角 − 起始航向角
每分钟漂移（°/min）     = Δθ × 60 / T
静止平均残余角速度（rad/s）= Δθ × π / (180 × T)
软件更新频率（Hz）       = (结束采样序号 − 起始采样序号) / T
```

例如，60 秒内从 0.3° 变到 1.1°，漂移为 +0.8°/min。观察漂移方向时保留符号，和目标值比较时取绝对值。单次角速度读数容易受噪声影响，判断静止偏差时优先看整段平均值。

## 转角测试

在桌面画两条互相垂直的线，45° 可用量角器标记。每次让车头对齐起始线，记下起始读数 A，水平转到目标线，停稳后记下 B，再沿反方向转回原位，记下 C。

- 用 `B − A` 的符号确定转向。记录从车顶往下看，顺时针旋转时读数增加还是减小。
- 转角绝对误差为 `abs(abs(B − A) − 目标转角大小)`。例如 A 为 1°、B 为 −88°，实际转过 89°，与 90° 相差 1°。
- 回零误差为 `C − A`。每次用本次的 A 作基准，避免把之前的漂移带入结果。

每个方向重复 3 次。下表可按轮次复制，优先完成两组 90° 测试。

| 方向与目标 | 起始 A（°） | 停稳 B（°） | 回原位 C（°） | 转角绝对误差（°） | 回零误差（°） |
| --- | --- | --- | --- | --- | --- |
| 顺时针 90° | | | | | |
| 逆时针 90° | | | | | |
| 顺时针 45° | | | | | |
| 顺时针 180° | | | | | |
| 顺时针 360° | | | | | |

## 角速度测试

用秒表计时，尽量匀速转动车身。转动时观察 `imu_snapshot.angular_rate_rad_s.z`，停稳后读数应回到 0 附近。手转时速度会变化，用整段平均值与下表比较。

| 动作 | 理论平均角速度大小（°/s） | 理论平均角速度大小（rad/s） |
| --- | ---: | ---: |
| 2 秒转 90° | 45 | 0.785 |
| 1 秒转 90° | 90 | 1.571 |
| 1 秒转 180° | 180 | 3.142 |
| 2 秒转 360° | 180 | 3.142 |

实测平均角速度大小为 `abs(B − A) × π / (180 × 实际转动秒数)`。计时从车身开始转动到停止，排除读数和等待时间。若调试器只支持暂停查看，可用这个方法检查平均值。

## 结果判断

下表是小车初次调试的参考目标，适合对比不同次测试。手动对线和计时也会引入误差，保留三次结果便于判断重复性。

| 项目 | 初步目标 | 本次结果 |
| --- | --- | --- |
| 初始化及更新 | 状态为 0，序号递增，手转有响应 | |
| 静止平均残余角速度绝对值 | ≤ 0.001 rad/s | |
| 每分钟漂移绝对值 | ≤ 1°/min | |
| 90° 转角绝对误差 | ≤ 2° | |
| 360° 转角绝对误差 | ≤ 5° | |
| 回零误差绝对值 | ≤ 2° | |

在当前 Z 轴积分算法中，1°/min 对应约 0.000291 rad/s 的平均残余角速度。评估航向保持能力时，优先看每分钟漂移。

## 常见问题

| 现象 | 先检查什么 |
| --- | --- |
| 初始化返回非零值 | 记录十六进制错误码，对照 [驱动错误码](Core/Inc/BMI088driver.h#L68)。若为 `0xFF`，先检查供电、SPI1 和两个片选引脚。 |
| 序号一直不变 | 确认程序已继续运行，调试窗口支持实时刷新，主循环已进入 [AngleControl()](Core/Src/main.c#L55)。 |
| 序号增加，手转时 Z 轴无响应 | 同时观察 `imu_snapshot.angular_rate_rad_s.x` 和 `imu_snapshot.angular_rate_rad_s.y`，核对安装方向。三轴都无响应时检查 [芯片 ID 判断](Core/Src/BMI088driver.c#L211)。 |
| 车静止时角度持续变化 | 复位后保持静止重新校准，在相同条件下再测 60 秒，比较两次漂移。 |
| 主循环写着 90°，读数却从 0° 开始 | 90° 是控制目标，`yaw_deg` 是从开机方向开始累计的实测角度。手转测试看 `yaw_deg` 和 Z 轴角速度。 |

进一步查看 [陀螺仪学习笔记](陀螺仪学习.md)、[零偏校准与航向积分](Core/Src/imu.c#L29) 和 [航向角换算](Core/Src/car_motion.c#L95)。

## 采样与校准

`g_imu_state` 是 [imu.c](Core/Src/imu.c#L17) 内部保存的状态，`imu_snapshot` 是 [AngleControl()](Core/Src/car_motion.c#L53) 每次取出的副本。若调试器无法直接识别文件内的静态变量，可以在对应源文件内暂停后查看。

| 变量或常量 | 单位 | 作用 | 查看位置或当前值 |
| --- | --- | --- | --- |
| `BSP_IMU_CALIBRATION_COUNT` | 次 | 指定开机校准的采样次数。 | 宏常量，200。 |
| `BSP_IMU_CALIBRATION_DELAY_MS` | ms | 指定每次校准采样后的等待时间。 | 宏常量，5。 |
| `index` | 次，从 0 计数 | 标记当前是第几次校准采样。 | [校准循环](Core/Src/imu.c#L36)中从 0 到 199。 |
| `sum` | rad/s | 累加各次 Z 轴角速度，除以采样次数得到零偏。 | [校准函数](Core/Src/imu.c#L42)内的局部变量。 |
| `g_imu_state.last_sample_ms` | ms | 保存上次更新的毫秒时刻，用于计算积分周期。 | [计算周期](Core/Src/imu.c#L78)时读取，随后更新为本次时刻。 |
| `now_ms` | ms | 本次读数完成时的系统毫秒计数。 | `BSP_InternalImuService()` 内的局部变量。 |
| `dt_s`（`imu.c`） | s | 两次 IMU 更新之间的实际时间差，用于角速度积分。 | 在 [imu.c 第 80 行](Core/Src/imu.c#L80) 暂停，10 ms 对应 0.010 s。 |
| `g_imu_state.snapshot` | 结构体，各字段分别计量 | 保存 IMU 模块最新的读数，供外部复制。 | [获取快照](Core/Src/imu.c#L109)时复制给调用方。 |
| `imu_snapshot.angular_rate_rad_s.valid` | 布尔值 | 标记软件已执行角速度更新。 | 更新后为 `true`。 |
| `imu_snapshot.attitude_rad.valid` | 布尔值 | 标记软件已执行航向积分。 | 更新后为 `true`。 |
| `imu_snapshot.attitude_rad.sequence` | 次 | 软件更新航向角的累计次数。 | 当前每轮与角速度序号同步递增。 |
| `imu_snapshot.attitude_rad.timestamp_us` | μs | 航向角更新时间，供转向控制器计算周期。 | 当前与角速度时间戳相同。 |

`valid` 和 `sequence` 由软件每轮写入。即使芯片 ID 校验失败，这些字段也会更新。确认传感器有响应时，还要看手转车身后角速度是否变化。[驱动读数判断](Core/Src/BMI088driver.c#L211) · [快照更新](Core/Src/imu.c#L93)

## 传感器读数

在 [imu.c 第 77 行](Core/Src/imu.c#L77) 暂停时，`BMI088_read()` 刚返回，可在当前函数中查看 `gyro`、`accel` 和 `temperature`。查看后清除断点再做连续计时测试。

| 变量 | 单位 | 作用 |
| --- | --- | --- |
| `gyro[0]` | rad/s | X 轴角速度，已乘灵敏度系数。 |
| `gyro[1]` | rad/s | Y 轴角速度，已乘灵敏度系数。 |
| `gyro[2]` | rad/s | Z 轴角速度，已换算为物理量，尚未扣除开机零偏。 |
| `accel[0]` | m/s² | X 轴加速度读数，包含重力在该轴上的分量。 |
| `accel[1]` | m/s² | Y 轴加速度读数，包含重力在该轴上的分量。 |
| `accel[2]` | m/s² | Z 轴加速度读数。该轴竖直且传感器静止时，绝对值通常接近 9.8 m/s²。 |
| `temperature` | °C | 芯片温度，可用于对比不同温度下的静止漂移。 |
| `BMI088_GYRO_SEN` | (rad/s)/LSB | 将陀螺仪原始计数换算为角速度。当前 ±2000°/s 档约为 0.00106526。 |
| `BMI088_ACCEL_SEN` | (m/s²)/LSB | 将加速度计原始计数换算为加速度。当前 ±3g 档约为 0.00089744。 |
| `buf` | 字节数组 | [驱动读取函数](Core/Src/BMI088driver.c#L196)重复使用的收发缓冲区。在第 211 行查看时，`buf[0]` 是陀螺仪 ID，期望为 `0x0F`。 |
| `bmi088_raw_temp` | 原始计数（LSB） | 驱动用于拼接原始数据的临时整数，依次存放各轴数据和温度码，含义随所在代码行变化。 |

以 Z 轴为例，`gyro[2] − g_imu_state.gyro_z_offset_rad_s` 得到校正后的角速度。乘上本轮 `dt_s` 后，得到本轮转过的弧度数。逐轮相加得到 `imu_snapshot.attitude_rad.z`，再乘 `180 / π` 就是 `yaw_deg`。

## 转向控制

调试时先对照三个量。实测角速度看 `imu_snapshot.angular_rate_rad_s.z`，控制器输出看 `target_w`，轮速计算实际收到的角速度看 `w`。三者单位均为 rad/s。

| 变量 | 单位 | 作用 |
| --- | --- | --- |
| `target_angle_deg` | ° | `AngleControl()` 的目标航向参数，主循环当前传入 90°。 |
| `target_rad` | rad | 目标角度换算成的弧度，90° 约等于 1.571 rad。 |
| `motion_action.kind` | 无量纲，枚举 | 指定动作类型，当前为 `MODEL_ACTION_ROTATE_TO`，即转到指定航向。 |
| `motion_action.parameters.rotate_to.target_yaw_rad` | rad | 本次请求的目标航向，目标改变时会重置控制状态。 |
| `motion_action.parameters.rotate_to.timeout_us` | μs | 本次请求允许的最长用时，当前默认值 0 表示关闭超时判断。 |
| `motion_pose.yaw_rad` | rad | 控制器使用的实测航向，取自快照的 `attitude_rad.z`。 |
| `motion_pose.angular_rad_s` | rad/s | 控制器使用的实测角速度，取自快照的 `angular_rate_rad_s.z`。 |
| `now_us` | μs | 本次控制所用快照的时间戳。 |
| `last_us` | μs | 上次控制的时间戳。与 `now_us` 相同时沿用上次输出。 |
| `dt_s`（`car_motion.c`） | s | 两次控制计算之间的时间差，供控制器更新积分。与 `imu.c` 的同名变量各自计算。 |
| `motion_state.target_yaw_rad` | rad | 控制器保存的目标航向，已折算到 `[−π, π)`。 |
| `motion_state.start_us` | μs | 该转向动作首次执行时的时间戳。 |
| `motion_state.settling_start_us` | μs | 角度和角速度同时进入允许范围的起始时刻。离开范围后清零。 |
| `motion_state.timeout_us` | μs | 动作启动时保存的超时设置，与请求中的 `timeout_us` 对应。 |
| `motion_state.flags` | 位掩码 | 第 0 位记录动作已初始化，第 1 位记录正在累计稳定时间。 |
| `motion_state.drive_flags` | 位掩码 | 第 3 位置 1 表示本次动作曾经达到目标。 |
| `motion_diag.heading_error_rad` | rad | 目标航向减当前航向后折算到 `[−π, π)` 的有符号误差。 |
| `motion_state.heading_integral_output_rad_s` | rad/s | 当前积分项对目标角速度的贡献。 |
| `motion_diag.angular_target_rad_s` | rad/s | 运动算法本轮算出的角速度指令。计算成功时写入 `target_w`。 |
| `motion_diag.elapsed_us` | μs | 从本次动作开始到现在的时长。 |
| `motion_diag.settling_us` | μs | 角度和角速度连续满足到位条件的时长。 |
| `motion_diag.outcome` | 无量纲，枚举 | 转向动作的结果。0 执行中，1 已完成，2 超时。 |
| `motion_status` | 无量纲，状态码 | 本轮控制计算的返回状态。0 表示计算成功，非零时 `target_w` 置 0。判断是否到位看 `motion_diag.outcome`。 |
| `a` | m/s | 主循环传给轮速计算的 X 方向平移速度，初值为 0。 |
| `test_w` | rad/s | 源码预设的测试角速度，初值 0.3。当前主循环使用 `w`，调试器可能找不到未使用的 `test_w`。 |

在 [car_motion.c 第 97 行](Core/Src/car_motion.c#L97) 可查看当次计算结果。当前转向分支使用 `motion_state.target_yaw_rad` 保存目标，调试时应查看该字段。`motion_diag.target_yaw_rad` 在此分支保持为 0。到位条件见 [model_motion.c](Core/Src/model_motion.c#L389)，车身速度到轮速的换算见 [speed.c](Core/Src/speed.c#L19)。

## 控制参数

以下字段位于 [car_motion.c 的只读配置](Core/Src/car_motion.c#L12)。表中的单位按[航向控制公式](Core/Src/model_motion.c#L133)推算，角度输入用 rad，角速度输出用 rad/s。

| 参数 | 当前值 | 单位 | 作用 |
| --- | ---: | --- | --- |
| `motion_config.rotate_to.state` | `MODEL_PARAMETER_ACTIVE` | 无量纲，枚举 | 标记这组转向参数已经启用。 |
| `motion_config.rotate_to.heading_kp` | 1.20 | 1/s | 比例增益，按当前角度误差产生转向指令。 |
| `motion_config.rotate_to.heading_ki` | 0.10 | 1/s² | 积分增益，按误差持续时间累加修正量。 |
| `motion_config.rotate_to.heading_kd` | 0.18 | 无量纲 | 角速度阻尼增益，按实测转速减小转向指令。 |
| `motion_config.rotate_to.heading_integral_limit_rad_s` | 0.12 | rad/s | 限制积分项的绝对值。 |
| `motion_config.rotate_to.max_abs_angular_rad_s` | 1.20 | rad/s | 限制目标角速度的绝对值，约 68.75°/s。 |
| `motion_config.rotate_to.angle_tolerance_rad` | 0.0349066 | rad | 到位允许的航向误差绝对值，约 2°。 |
| `motion_config.rotate_to.settled_angular_rate_rad_s` | 0.05 | rad/s | 到位允许的实测角速度绝对值，约 2.86°/s。 |
| `motion_config.rotate_to.settling_time_us` | 200000 | μs | 角度和角速度同时满足要求并持续 200 ms，才判定到位。 |

## 预留字段

[快照结构体](Core/Inc/bsp.h#L202)为多种传感器预留了字段。下面这些字段在当前 BMI088 采集路径中保持初始化值，调试器显示的 0 不能当作实测结果。

| 字段 | 设计单位 | 当前用途 |
| --- | --- | --- |
| `imu_snapshot.attitude_rad.x` | rad | 预留 X 轴姿态角，当前只积分 Z 轴。 |
| `imu_snapshot.attitude_rad.y` | rad | 预留 Y 轴姿态角，当前只积分 Z 轴。 |
| `imu_snapshot.acceleration_mps2` | 三轴分量为 m/s² | 预留加速度快照。当前加速度只在 `imu.c` 的局部数组 `accel` 中读取。 |
| `imu_snapshot.magnetic_raw` | 原始计数 | 预留磁场原始读数，当前采集路径没有磁场输入。 |
| `imu_snapshot.angular_rate_rad_s.auxiliary_raw` | 原始计数 | 角速度帧的扩展字段。芯片温度应查看局部变量 `temperature`。 |
| `imu_snapshot.attitude_rad.auxiliary_raw` | 原始计数 | 姿态帧的扩展字段。 |
| `imu_snapshot.observed_frame_bits` | 位掩码 | 记录接收到的帧种类。 |
| `imu_snapshot.checksum_error_count` | 次 | 记录帧校验失败次数。 |
| `imu_snapshot.unknown_frame_count` | 帧 | 记录未知类型的帧数。 |
| `imu_snapshot.discarded_byte_count` | 字节 | 记录丢弃的字节数。 |

[返回常用变量表](#常用变量表)
