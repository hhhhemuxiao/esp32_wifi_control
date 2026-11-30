# ROS 接口说明（维护文档）

> 适用工程：`esp32_wifi_control`（ESP32-S3 / ESP-IDF v6.1）
> 依据源码核对日期：2026-11-13
> 权威定义位置：`main/ros_if.h` 头部注释；解析实现：`main/ros_if.c`；上位机桥接：`ros/cmd_vel_bridge.py`
> 相关配置：`main/config.h`、`main/drive_map.h`、`main/vehicle_ctrl.h`
> 配套文档：`docs/ARCHITECTURE.md`（架构与文件作用）、`docs/PROJECT_REVIEW.md`（问题复盘与开发过程）、`docs/INTERVIEW_GUIDE.md`（面试知识点）

---

## 1. 接口一句话

ROS 侧只发 **`geometry_msgs/Twist` 的 `/cmd_vel`**（`linear.x` 线速度 m/s、`angular.z` 角速度 rad/s），
经桥接脚本转成 UDP JSON 发到 **ESP32 的 UDP :9090**；固件把 Twist 解算成左右轮 r/min，
再交给统一运动控制层。**跨网络绝不传左右轮 rpm**，轮速只出现在 MCU ↔ CAN 驱动器之间。

```
geometry_msgs/Twist (/cmd_vel)
        │  ROS1 rospy / ROS2 rclpy
        ▼
ros/cmd_vel_bridge.py   ── 20Hz 零阶保持 ──►  UDP :9090  {"linear":0.20,"angular":0.50}
        │                                          │
        │                                          ▼
        │                              main/ros_if.c  ros_udp_task → parse_twist()
        │                                          ▼
        │                              ros_if_push_twist()  限幅 → drive_map_ros_mix()
        │                                          ▼
        └── HTTP 调试旁路 /cmd_vel ─────►  vehicle_ctrl_submit(CMD_SRC_ROS, L, R)
                                                   ▼
                              3s 缓起步 / 350ms 失联急停 / 方向校准
                                                   ▼
                              motor_set_speed() → 60FFh sub03 → TWAI → ZLAC8015D
```

---

## 2. ROS 侧标准消息

| 项 | 值 |
|---|---|
| 消息类型 | `geometry_msgs/Twist` |
| 话题 | `/cmd_vel` |
| `linear.x` | 线速度，**m/s**，前进为正 |
| `angular.z` | 角速度，**rad/s**，左转为正（REP-103 右手系） |
| `linear.y/z`、`angular.x/y` | 差速底盘忽略，建议恒为 0 |
| `header` | ESP32 不使用；UDP 里可携带 `seq`/`stamp`，仅兼容、不参与过滤 |

ROS2 直接发布（20Hz）：

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}"
```

ROS1 直接发布（20Hz）：

```bash
rostopic pub -r 20 /cmd_vel geometry_msgs/Twist \
  '{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.5}}'
```

实际项目建议用 `ros/cmd_vel_bridge.py` 订阅 `/cmd_vel` 转发，不必自己写发布器。

---

## 3. 传输层（当前占位实现）

| 项 | 值 / 说明 |
|---|---|
| 协议 | UDP，IPv4，`INADDR_ANY` 绑定 |
| 端口 | `ROS_UDP_PORT` = **9090**（`main/config.h`） |
| 编码 | UTF-8，一包一条文本，缓冲区 256 字节 |
| 频率 | **10~20Hz 持续重发**，即使速度不变也要发（零阶保持） |
| 开关 | `ROS_UDP_ENABLE`（默认 1）。置 0 后 `ros_if_init()` 不建任务，只保留 `ros_if_push_twist()` 入口 |
| 鉴权 | **无**。仅在可信局域网 / 独立热点内使用 |
| 任务 | `ros_udp_task`，栈 4096 B，优先级 5，阻塞在 `recvfrom()` |

> 这套 UDP 只是**占位传输**。将来换成 micro-ROS、rosbridge 或串口时，前两节的消息语义与后面的换算逻辑都不变，只换这一层（见第 11 节）。

---

## 4. ESP32 实际接收的报文格式

固件不是完整 JSON 解析器：`json_number()` 用 `strstr` 找 `"key"` 后第一个数字（`strtof`），
`json_nested_number()` 只在对应对象的花括号范围内找 `x` / `z`，避免误取别处的同名字段。

| 形态 | 示例 | 说明 |
|---|---|---|
| a. 扁平 JSON（**推荐**，桥接脚本默认） | `{"linear":0.20,"angular":0.50}` | 最省带宽 |
| b. 标准 Twist 嵌套 JSON | `{"linear":{"x":0.20,"y":0.0,"z":0.0},"angular":{"x":0.0,"y":0.0,"z":0.50}}` | rosbridge / `ros2 topic echo` 直转形态 |
| c. 带可选元字段 | `{"seq":123,"stamp":1730000000.0,"linear":0.20,"angular":0.50}` | `seq`/`stamp`/`header` 被忽略，**不做乱序过滤** |
| d. 纯文本（仅调试） | `v 0.20 0.50` / `0.20,0.50` / `0.20 0.50` | 只给一个数时角速度按 0 |

**别名**：`linear_x` / `v` 等价 `linear`；`angular_z` / `w` 等价 `angular`。
解析优先级：扁平键 → 嵌套对象 → 纯文本兜底；只解析出线速度时角速度补 0。

Linux 下最小测试（AP 模式）：

```bash
echo -n '{"linear":0.2,"angular":0}' | nc -u -w1 192.168.4.1 9090
```

> 单发一包**会看到车动一下立刻停**，这是 350ms 失联急停的预期行为，不是故障。要连续观察请按 20Hz 循环发。

---

## 5. 等价的 HTTP 调试入口

```
GET http://<esp32-ip>/cmd_vel?linear=0.20&angular=0.50
```

由 `web_server.c` 的 `cmd_vel_get()` 构造 `ros_twist_t` 后调用 `ros_if_push_twist(&twist, "http-cmd_vel")`，
与 UDP 一包完全等价，返回 `{"ok":true,"topic":"cmd_vel","linear_mm_s":200,"angular_mrad_s":500}`。
适合没有 ROS 环境时用浏览器/curl 验证接口；同样只发一次会立刻触发急停。

**不要混用** `GET /drive?l=..&r=..`：那是网页遥控的「左右轮 rpm 直发」旁路，属于本地调试接口，
Nav2 / 仿真 / 导航栈一律走 Twist 链路。两条链路最终都汇入 `vehicle_ctrl_submit()`。

---

## 6. 换算公式与可调参数

`ros_if_push_twist()` 的四步：限幅 → `drive_map_ros_mix()` 差速解算 → 状态打印 → 提交运动层。

```
a  = angular_z * ROS_ANGULAR_SIGN                // 现场方向校准，默认 +1.0
uL = linear_x - a * wheel_base / 2              // 左轮线速度 m/s
uR = linear_x + a * wheel_base / 2              // 右轮线速度 m/s
rpm = u / (2 * pi * wheel_radius) * 60          // m/s -> r/min
(L, R) = clamp(round(uL*k), round(uR*k), +-max_rpm)
```

因此 `angular.z > 0`（左转）时右轮更快，车体逆时针转。之后还会经过
`drive_map_to_phys()` 做**物理极性校准**（默认 `MOTOR_RIGHT_INVERT=1`），再写进 `60FFh sub03`。

| 宏（`main/config.h`） | 当前值 | 含义 |
|---|---|---|
| `ROS_WHEEL_BASE_M` | `0.40f` | 左右轮距 m，按实车改 |
| `ROS_WHEEL_RADIUS_M` | `0.10f` | 轮半径 m，按实车改 |
| `ROS_MAX_LINEAR_MPS` | `0.60f` | 线速度限幅 m/s |
| `ROS_MAX_ANGULAR_RPS` | `2.00f` | 角速度限幅 rad/s |
| `ROS_MAX_RPM` | `MAX_DRIVE_RPM` = 300 | 换算后轮速上限 r/min |
| `ROS_ANGULAR_SIGN` | `+1.0f` | ROS 左右转实测相反时改成 `-1.0f` |
| `DRIVE_TURN_GAIN` | `1.0f` | **只作用于网页**，ROS 的 `angular.z` 本身是角速度，不乘它 |
| `CMD_TIMEOUT_MS` | 350 | 停发多久触发失联急停 |
| `RAMP_UP_MS` / `RAMP_STEP_MS` | 3000 / 50 | 缓起步时长 / CAN 下发节流 |

算例（`linear=0.20`、`angular=0.50`、默认几何参数）：
`uL=0.10 m/s → 约 10 rpm`，`uR=0.30 m/s → 约 29 rpm`，对应「左前弧线」。

### 方向对照表（网页与 ROS 符号相反）

| 期望动作 | 网页 `v` / `turn` | ROS `linear.x` / `angular.z` | 逻辑左右轮 |
|---|---|---|---|
| 前进 | `+1 / 0` | `+0.2 / 0` | `L=+v, R=+v` |
| 后退 | `-1 / 0` | `-0.2 / 0` | `L=-v, R=-v` |
| 原地左转 | `0 / -1` | `0 / +1.0` | `L=-v, R=+v` |
| 原地右转 | `0 / +1` | `0 / -1.0` | `L=+v, R=-v` |
| 左前弧线 | `+0.5 / -0.5` | `+0.2 / +0.5` | `L<R`（都向前） |
| 右前弧线 | `+0.5 / +0.5` | `+0.2 / -0.5` | `L>R`（都向前） |

---

## 7. 时序与失效保护

1. **零阶保持**：Twist 是速度量而非离散「前进/后退」命令。必须持续重发，`(0,0)` 表示主动停车。
2. **失联急停**：任何来源的指令都会刷新 `vehicle_ctrl` 里的 `s_cmd_us`。超过 `CMD_TIMEOUT_MS`(350ms) 无新指令，
   20ms 控制任务立即清零目标并触发 DS402 quick stop（`USE_QUICK_STOP_ON_TIMEOUT=1`）；
   最坏延迟约 `350 + 20` ms。收到下一条非零指令会先写控制字 `0x0F` 恢复使能。
3. **缓起步**：0 → 目标速度线性爬升 `RAMP_UP_MS`(3000ms)，每 `RAMP_STEP_MS`(50ms) 下发一帧 CAN；
   松键、换向、急停**绕过斜坡立即归零**。WEB / ROS / 摇杆共用同一套斜坡。
4. **驱动器心跳**：`HEARTBEAT_TIMEOUT_MS`(1500ms) 未收到 `0x700+node` 心跳会判掉线并停车；CAN 连续写失败 3 次触发 2s 周期的重新初始化。

---

## 8. 可观测性（排查与回执）

| 手段 | 内容 |
|---|---|
| 串口 `[STATE]` | 指令内容变化才打一行：`ROS_CMD | ROS cmd_vel 来源=udp linear=+200 mm/s angular=+500 mrad/s(左转正) -> L=+10 R=+29 rpm | w=-25% 半径=400 mm`（10~20Hz 重复心跳不刷屏） |
| `GET /status` | `ros_enabled`、`ros_transport`、`ros_port`、`ros_pkts`、`ros_age_ms`；另有 `cmd_src` / `cmd_l` / `cmd_r` / `cmd_age_ms`、`ramp_active/pct`、`motor_ready` 等 |
| `GET /events?since=<seq>` | 最近 16 条状态事件的增量 JSON，网页「结果返回框」每 400ms 轮询，按 WEB/ROS/JOY/STOP/CAN/RAMP 着色 |
| 网页控制台 | `http://<esp32-ip>/admin`（配网模式下 `/` 是配置页），可同时看到 ROS 与网页指令的回执 |

事件名约定见 `main/sys_state.h` 头部（含 `ROS_IF_INIT` / `ROS_IF_UP` / `ROS_CMD` / `CMD_ROS` / `RAMP_START` / `RAMP_DONE` / `SAFETY_STOP` 等）。

---

## 9. 桥接脚本 `ros/cmd_vel_bridge.py`

上位机侧脚本，自动探测 ROS2(rclpy) / ROS1(rospy) / 无 ROS 三种模式，订阅 `/cmd_vel` 并转发。
核心是**独立心跳线程**：无论 ROS 有没有新消息，都按 `--rate` 重发最后一个 twist，维持固件看门狗；
`Ctrl+C` 退出前补发 `{0,0}` 主动停车。

```bash
python cmd_vel_bridge.py --ip 192.168.4.1                    # 有 ROS 就自动订阅
python cmd_vel_bridge.py --ip 192.168.4.1 --format nested    # 模拟 rosbridge 嵌套报文
python cmd_vel_bridge.py --ip 192.168.4.1 --demo             # 无 ROS，跑 5 步方向自检
python cmd_vel_bridge.py --ip 192.168.4.1 --once 0.2 0       # 只发一条（会立刻急停）
python cmd_vel_bridge.py --ip <STA_IP> --rate 20 --verbose   # 连外部路由器时用小车 STA IP
```

| 参数 | 默认 | 说明 |
|---|---|---|
| `--ip` | `192.168.4.1` | ESP32 IP；AP 模式固定为此值，STA 模式看串口 `Got IP` |
| `--port` | `9090` | 与 `ROS_UDP_PORT` 一致 |
| `--rate` | `20` | 心跳 Hz，必须 >3Hz 才不会触发失联急停 |
| `--format` | `flat` | `flat` 扁平 JSON / `nested` 标准 Twist 嵌套 JSON |
| `--mode` | `auto` | `auto` / `ros2` / `ros1` / `none` |
| `--demo` | 关 | 依次发前进、左转、右转、右前弧线、后退各 1.5s |
| `--once V W` | — | 发一条后补停车，调试用 |
| `--verbose` | 关 | 每秒打印一次心跳 |

`--demo` 是最重要的现场自检：若出现「发前进却右转」，说明物理右轮极性反了，
在网页控制台「方向校准」打开「右轮反相」（固件默认已开 `MOTOR_RIGHT_INVERT=1`），
而不是去改 ROS 的 `angular.z` 符号。

---

## 10. 联调步骤（推荐顺序）

1. 烧录并上电，串口看到 `ROS_IF_INIT` / `ROS_IF_UP`（UDP :9090 已监听）。
2. 手机/PC 连热点 `ESP32-Config`（密码见 `main/wifi_prov.h`），或让小车连上路由器后用其 STA IP。
3. 无 ROS 先跑 `python cmd_vel_bridge.py --ip 192.168.4.1 --demo --verbose`，看串口 `ROS_CMD` 是否逐条出现。
4. 观察 `/status` 的 `ros_pkts` 是否递增、`ros_age_ms` 是否始终 < 100ms。
5. 跑通后启动 ROS，发布 `/cmd_vel` 或用桥接脚本订阅，Nav2 等导航栈无需任何改动。
6. 若 CAN 未接，`motor_ready=false`，但网络与 ROS 链路仍可完整验证（CAN 初始化在后台每 2s 重试）。

---

## 11. 未来替换传输层（维护重点）

`ros_if_push_twist(const ros_twist_t *twist, const char *origin)` 是**唯一与传输无关的核心入口**，
内部完成限幅、差速换算、状态打印、`vehicle_ctrl_submit(CMD_SRC_ROS, ...)`。

| 目标 | 改动 |
|---|---|
| micro-ROS | 在订阅回调里 `ros_if_push_twist(&twist, "micro-ros")`；把 `ROS_UDP_ENABLE` 置 0 |
| rosbridge / WebSocket | 解析 JSON 后调同一函数（嵌套 JSON 的解析逻辑已在 `json_nested_number()` 里，可复用） |
| 自定义串口 / ESP-NOW / UDP 变体 | 替换 `ros_if.c` 里的 `ros_udp_task`，收到数据后仍调 `ros_if_push_twist()` |
| 里程计 / 录包 / 回显 | `ros_if_register_sink()` 注册观察者，收到 twist 时同步拿原始数据（只保留一个，重复注册覆盖） |

以上任何一种都**不需要改** `vehicle_ctrl.c`、`drive_map.h`、CAN 层、网页层。
若将来要多来源仲裁（ROS 与摇杆同时发），只需在 `vehicle_ctrl_submit()` 一处加优先级。

---

## 12. 排错速查

| 现象 | 可能原因 / 处理 |
|---|---|
| 车动一下就停 | 只发了单包；必须 10~20Hz 持续重发，或用桥接脚本的心跳线程 |
| 完全没反应、`ros_pkts` 不涨 | IP 填错（STA 模式不是 192.168.4.1）、端口/防火墙、`ROS_UDP_ENABLE=0` |
| 串口出现「忽略无法解析的 ROS 报文」 | 报文里没有 `linear` / `linear_x` / `v` 任一键；检查是否只发了 `header` 或嵌套层级不对 |
| 发左转却右拐 | 先查物理极性 `MOTOR_RIGHT_INVERT`；确属 ROS 符号问题才改 `ROS_ANGULAR_SIGN` |
| 速度明显偏小/偏大 | `ROS_WHEEL_BASE_M` / `ROS_WHEEL_RADIUS_M` 与实车不符；换算公式见第 6 节 |
| 斜坡 3 秒才到目标 | 设计行为；调 `RAMP_UP_MS`，设 0 关闭 |
| `motor_ready=false` | CAN 物理层未通（24V、CANH/CANL、120Ω 终端、共地、500Kbps、node=1），与 ROS 链路无关 |
| 网页与 ROS 同时控制互相抢 | 目前无仲裁，最后一条指令生效；需要在 `vehicle_ctrl_submit()` 加来源优先级 |

---

## 13. 改协议时该动哪些文件

| 需求 | 修改位置 |
|---|---|
| 改端口 / 限幅 / 几何参数 / 方向符号 | `main/config.h` |
| 改差速公式、符号约定 | `main/drive_map.h`（网页与 ROS 共用，**只改一处**） |
| 新增报文字段 / 格式 | `main/ros_if.c` 的 `parse_twist()`、`json_number()` / `json_nested_number()`；同步更新 `main/ros_if.h` 头部权威注释 |
| 改上报频率 / 报文格式 | `ros/cmd_vel_bridge.py` 的 `heartbeat()` / `send_twist()` |
| 改失联阈值 / 缓起步 | `main/config.h` 的 `CMD_TIMEOUT_MS` / `RAMP_UP_MS`；实现在 `main/vehicle_ctrl.c` |
| 改 HTTP 调试入口 | `main/web_server.c` 的 `cmd_vel_get()` |
| 新增状态事件名 | `main/sys_state.h` 头部约定表 + 调用点 |

修改后请同步更新本文档，并用 `idf.py build` 确认 0 error / 0 warning；网页 JS 是 C 字符串，
ESP-IDF 编译不检查，改 `pages.h` 后需另外做一次 JS 语法校验。

---

## 14. 安全与已知限制

- UDP :9090 与 HTTP `/cmd_vel` **均无鉴权、无校验和**，任何能访问该网段的设备都能控制小车；正式环境应限制到独立热点/专用 VLAN，或加令牌与来源过滤。
- `seq`/`stamp` 目前仅兼容不参与过滤（与 `remote_if` 的摇杆 seq 过滤不同），乱序/重放保护尚未实现。
- 占位传输基于 UDP，无重传与拥塞控制；高干扰场景建议改 ESP-NOW 或串口，或换 micro-ROS 的可靠传输。
- 固件版本截至 2026-11-13 已编译通过（0 error / 0 warning），**尚未上板实测**；CAN 未接时运动链路无法验证。
- 急停最坏路径：若某次 SDO 写阻塞，350ms 阈值可能被拉长到约 570ms；需要硬实时时应把 CAN 下发拆成独立队列/任务。
