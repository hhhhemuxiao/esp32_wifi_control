# 工程架构与文件说明（维护文档）

> 适用工程：`esp32_wifi_control`（目录名）／`esp32_wifi_connect`（CMake 项目名）
> 芯片 ESP32-S3，ESP-IDF v6.1，构建系统 CMake + Ninja
> 依据源码核对日期：2026-11-13
> 配套文档：`docs/ROS_INTERFACE.md`（ROS 协议与联调）、`docs/PROJECT_REVIEW.md`（问题与知识点复盘、开发全过程）、`docs/INTERVIEW_GUIDE.md`（面试视角的知识点与项目讲法）

---

## 1. 系统一句话

一个 **AP + STA 双模 WiFi 配网底座**，加上 **CAN 总线差速小车运动控制**，对外提供
**网页键盘 / ROS Twist / 外部摇杆** 三条控制入口；三条入口汇入唯一的运动控制任务，
统一做 3 秒缓起步、350ms 失联急停、方向校准，最后通过 CANopen 下发到 ZLAC8015D 双通道驱动器。
所有状态变化统一由 `sys_state` 打串口，并可通过 `/events` 在网页回显。

```
┌──────────────── 上位机 / 外部设备 ────────────────┐
│  浏览器控制台(pages.h)   ROS1/ROS2   另一块 ESP32   │
│  /drive (L/R rpm)        /cmd_vel   摇杆 → UDP:9091│
└────────┬──────────────────┬──────────────┬────────┘
         │ HTTP :80          │ UDP :9090    │ UDP :9091
┌────────▼──────────────────▼──────────────▼────────┐
│  接口层  web_server.c  │  ros_if.c  │  remote_if.c │
│  解析/限幅/差速换算，全部调 vehicle_ctrl_submit()   │
└───────────────────────┬────────────────────────────┘
┌──────────────────────▼────────────────────────────┐
│  运动控制层 vehicle_ctrl.c（唯一写 CAN 的任务,20ms）│
│  3s 斜坡 / 350ms 失联急停 / 心跳 / drive_map_to_phys│
└───────────────────────┬────────────────────────────┘
┌──────────────────────▼────────────────────────────┐
│  驱动层 zlac8015d.c → canopen.c → twai_can.c        │
│  60FFh sub03 打包 → SDO → TWAI(GPIO4/5, 500Kbps)    │
└────────────────────────────────────────────────────┘

横向支撑：wifi_prov.c(APSTA/NVS) · dns_captive.c(UDP53) ·
          sys_state.c(状态环形缓冲) · pages.h(网页) · config.h/drive_map.h(配置与映射)
```

**分层原则**：接口层不碰 CAN，驱动层不知道指令来自网页还是 ROS，方向映射只在 `drive_map.h` 一处定义。

---

## 2. 启动链：`app_main()`（`main/main.c:56`）

ESP-IDF 没有标准 C 的 `main()`：ROM → 二级 bootloader → FreeRTOS 创建 `main` 任务 → 在任务里调 `app_main()`。
`app_main()` 返回后该任务被删除（日志 `Returned from app_main()`），系统靠它创建的常驻任务活着。

| 顺序 | 调用 | 做了什么 | 生命周期 |
|---|---|---|---|
| 1 | `esp_log_level_set("*", INFO)` | 全局日志级别 | 一次性 |
| 2 | `sys_state_init()` | 清零 16 条事件环形缓冲、序号归零 | 一次性 |
| 3 | `nvs_flash_init()` | 初始化 Flash 上的 NVS（存 WiFi 凭证），失败 abort | 一次性 |
| 4 | `vehicle_ctrl_init()` | 打 `VEHICLE_INIT` 日志 + 创建 `vehicle_ctrl` 任务（CAN 初始化在任务里 2s 重试） | 立即返回 |
| 5 | `wifi_prov_init()` | `esp_netif_init`、默认事件循环、STA/AP 两个 netif、`esp_wifi_init`、注册事件回调、APSTA 双模、`esp_wifi_start` | 立即返回，回调常驻 |
| 6 | `init_mdns()` | `mdns_init` / 主机名 `esp32` / `_http._tcp:80` | 立即返回 |
| 7 | `wifi_prov_load_creds()` → `try_connect(15000)` | NVS 有账号才执行；`xEventGroupWaitBits` **最多阻塞 15s**，是启动唯一的同步等待点 | 一次性 |
| 8 | `start_webserver()` | 配 LED GPIO2、`httpd_start()`（栈 10240）、注册 14 个 URI | 创建 HTTP 任务 |
| 9 | `dns_captive_start()` | 创建 `dns_cap` 任务，绑 UDP 53，连热点自动弹配网页 | 任务常驻 |
| 10 | `ros_if_init()` | 创建 `ros_udp` 任务，监听 UDP 9090 | 任务常驻 |
| 11 | `remote_if_init()` | 创建 `remote_udp` 任务，监听 UDP 9091 | 任务常驻 |
| 12 | `READY` + `ESP_LOGI` | 打印热点、配置页、控制台地址等 | `app_main` 返回，任务删除 |

**关键设计**：CAN 初始化放在后台任务重试，所以没接电机 / CAN bus-off 时，WiFi、网页、ROS、摇杆仍全部可用。

---

## 3. 运行时执行上下文

| 任务 / 上下文 | 优先级 | 栈 | 触发方式 | 职责 |
|---|---|---|---|---|
| `vehicle_ctrl` | 8 | 6144 B | `vTaskDelayUntil` 20ms 周期 | 唯一写 CAN 的任务：CAN 重试、3s 斜坡、350ms 失联、心跳、方向映射、速度下发 |
| `ros_udp` | 5 | 4096 B | 阻塞 `recvfrom` UDP:9090 | 收 Twist → `parse_twist()` → `ros_if_push_twist()` |
| `remote_udp` | 5 | 4096 B | 阻塞 `recvfrom` UDP:9091 | 收摇杆轴 → seq 过滤/死区 → `remote_if_push_axes()` |
| `dns_cap` | 5 | 4096 B | 阻塞 UDP:53 | 强制门户，把任意域名解析到 192.168.4.1 |
| HTTP server（IDF 内部） | — | 10240 B | 请求到达 | 执行 URI handler；`/events` 会拼约 4KB JSON，故栈特意加大 |
| WiFi/IP 事件回调 | sys_evt 任务 | — | `WIFI_EVENT` / `IP_EVENT` | `wifi_prov.c` 的 `event_handler()`，打印连上/断开/拿到 IP 等状态 |
| TWAI 收帧回调 | IDF 事件/ISR | — | 收到 CAN 帧 | 喂心跳、解析 SDO 应答 |
| IDF 系统任务 | — | — | — | IDLE / tcpip / wifi / sys_evt / esp_timer |

无事件时所有自研任务都在阻塞或延时，不占 CPU。跨任务共享数据一律 `static` 全局 + `portMUX_TYPE` 自旋锁，
**不要**把 `app_main` 的局部变量地址传给任务（返回后栈即销毁）。

---

## 4. 控制数据流（四条链路，一个出口）

| 来源 | 入口 | 报文 | 换算 | 提交 |
|---|---|---|---|---|
| 网页键盘 | `GET /drive?l=&r=&tag=&speed=`（每 100ms 心跳） | 左右轮 **rpm** | 前端 `compute()` 用与 `drive_map_mix()` 相同的公式算 L/R | `CMD_SRC_WEB` |
| ROS | `UDP :9090` 或 `GET /cmd_vel?linear=&angular=` | **Twist**(m/s, rad/s) | `drive_map_ros_mix()` → 轮 rpm | `CMD_SRC_ROS` |
| 摇杆 | `UDP :9091` | 归一化 `x/y/btn/seq` | 死区 + `drive_map_mix()` → 轮 rpm | `CMD_SRC_JOYSTICK` |
| 内部急停 | 失联 / 心跳丢失 / 网页急停按钮 | — | 直接归零 | `CMD_SRC_SAFETY` |

统一出口：`vehicle_ctrl_submit(src, l, r, tag)` → 刷新 `s_cmd_us` → 20ms 任务里
`ramp_tick()`（斜坡）→ `apply_speed()` 内 `drive_map_to_phys()`（物理极性/通道校准）→
`motor_set_speed()` → `sdo_write_u32(0x60FF, sub03, (uint32_t)(uint16_t)r << 16 | (uint16_t)l)` →
`twai_can_send(0x600 + node, ...)`。

> `60FFh sub03` 用**同一帧**打包双轮：低 16 位左轮、高 16 位右轮，保证两轮同步更新。

---

## 5. 关键机制

| 机制 | 实现位置 | 参数（`config.h`） | 说明 |
|---|---|---|---|
| 3 秒缓起步 | `vehicle_ctrl.c` 的 `ramp_tick()` | `RAMP_UP_MS=3000`、`RAMP_STEP_MS=50` | `out(t)=from+(target-from)*(t-t0)/3000`；目标变化以当前输出为新起点；每 50ms 下发一帧；松键/换向/急停立即归零；设 0 关闭 |
| 失联急停 | `vehicle_ctrl.c` 的 `do_safety_stop()` | `CMD_TIMEOUT_MS=350`、`CTRL_TASK_PERIOD_MS=20` | 超时清零 + DS402 quick stop（控制字 0x02）；下一条非零指令先写 0x0F 恢复使能；网页靠 100ms 心跳维持 |
| 驱动器心跳 | `canopen.c` 的 `hb_feed/hb_is_alive` | `ENABLE_HEARTBEAT=1`、`HEARTBEAT_INTERVAL_MS=500`、`HEARTBEAT_TIMEOUT_MS=1500` | 收 `0x700+node` 喂狗；超时判掉线并停车 |
| CAN 重试 | `vehicle_ctrl.c` 的 `try_init_can()` | `CAN_FAIL_THRESHOLD=3`、`CAN_RETRY_INTERVAL_MS=2000` | 初始化/写失败后台每 2s 重建 TWAI 节点，不阻塞网络 |
| 方向校准 | `drive_map.h` 的 `drive_map_to_phys()` | `MOTOR_LEFT_INVERT=0`、`MOTOR_RIGHT_INVERT=1`、`MOTOR_CHANNEL_SWAP=0` | 修正两轮镜像安装导致的「前进变右转」；网页 `/calib` 可在线改，免烧录 |
| 状态打印 | `sys_state.c` | `RING_SIZE=16` | 格式 `[#序号 +上电ms] EVENT | 详情`；序号临界区内分配、打印在临界区外，跨任务时串口序号可能短暂倒序，`/events` 按序号取仍正确 |
| 事件回执 | `sys_state_events_json()` / 网页 `pollEvents()` | 400ms 轮询 | 增量拉取 `since` 之后的事件，按 WEB/ROS/JOY/STOP/CAN/RAMP 着色 |

---

## 6. HTTP 接口清单（`web_server.c` 共 14 个 URI）

| 方法 | 路径 | 作用 |
|---|---|---|
| GET | `/` | 配网首页（未连外部 WiFi 时显示配网页，内附控制台直达链接） |
| GET | `/config` | 配网页内容 |
| GET | `/admin` | 小车键盘控制台（WASD / 方向键 / 空格急停 / 速度滑块 / 转向强度 / 方向校准 / 结果返回框） |
| GET | `/scan` | 扫描周围 WiFi，返回 `{"networks":[...]}` |
| POST | `/connect` | 提交 ssid/密码，写 NVS 并发起 STA 连接 |
| GET | `/status` | 全量状态 JSON（网络、电机、指令、斜坡、ROS、摇杆、校准、事件序号） |
| GET | `/events?since=<seq>` | 增量状态事件 JSON，结果返回框使用 |
| GET | `/drive?l=&r=&tag=&speed=` | 网页遥控：左右轮 rpm 直发 + 100ms 心跳 |
| GET | `/cmd_vel?linear=&angular=` | ROS 语义调试入口，与 UDP:9090 等价 |
| GET | `/calib?inv_l=&inv_r=&swap=` | 在线方向校准；不带参数则返回当前值 |
| GET | `/gpio` | 翻转板载 LED（GPIO2），Demo 用 |
| GET | `/reset` | 清除 NVS 中的 WiFi 凭证并重启（**会清掉已存账号**） |
| GET | `/generate_204`、`/hotspot-detect.html` | 强制门户探测，配合 DNS 弹窗 |

`/status` 主要字段：`sta_connected / ip / ap_ip / mode / ap_started / ap_ssid / ap_sta_count / sta_ssid`、
`motor_ready / hb_alive / estop / safety_stopped`、`cmd_src / cmd_tag / cmd_l / cmd_r / cmd_age_ms / cmd_timeout_ms / cmd_count`、
`ros_enabled / ros_transport / ros_port / ros_pkts / ros_age_ms`、`calib_inv_l / calib_inv_r / calib_swap`、
`ramp_active / ramp_pct / ramp_ms / out_l / out_r`、`joy_enabled / joy_pkts / joy_age_ms`、
`event_seq / uptime_ms / last_event`。

---

## 7. 文件清单（逐项作用）

### `main/` — 唯一参与编译的组件（`idf_component_register` 的 `SRCS` 有 11 个 `.c`）

| 文件 | 作用 |
|---|---|
| `main.c` | 固件入口 `app_main()`：上电启动顺序、mDNS、就绪信息；不含业务循环 |
| `CMakeLists.txt` | 组件注册：`SRCS` 列出 11 个 `.c`、`INCLUDE_DIRS "."`、`REQUIRES` 列出 esp_wifi/esp_netif/nvs_flash/esp_event/freertos/esp_http_server/mdns/esp_driver_gpio/driver/lwip/esp_driver_twai/esp_timer |
| `idf_component.yml` | 声明组件管理器依赖 `espressif/mdns: "*"`（IDF v6.1 起 mdns 不再内置） |
| `config.h` | **所有可调参数集中处**：CAN 引脚/波特率/node、速度上限、失联阈值、斜坡、方向校准、ROS 几何参数与限幅、摇杆端口等 |
| `drive_map.h` | **全工程唯一的方向/差速映射**（header-only，无需加 SRCS）：`drive_map_mix()` 网页、`drive_map_ros_mix()` ROS、`drive_map_to_phys()` 物理极性、`drive_map_turn_w()` 反算 |
| `vehicle_ctrl.c / .h` | 运动大脑：统一指令入口、20ms 任务、3s 斜坡、350ms 失联急停、心跳、CAN 重试、运行时校准；`.h` 定义 `cmd_source_t` 与全部状态查询 API |
| `ros_if.c / .h` | ROS 预留层：Twist 结构、UDP:9090 监听、扁平/嵌套/文本报文解析、限幅与差速换算、状态打印、`ros_if_register_sink()`；`.h` 头部是**协议权威定义** |
| `remote_if.c / .h` | 外部 ESP32 + 摇杆接收层：UDP:9091、`remote_axes_t`、seq 过滤、死区、急停按钮、观察者回调；与 ROS 层结构对称 |
| `web_server.c / .h` | `esp_http_server` 封装：14 个 URI 的 handler、参数解析与二次限幅、状态 JSON、LED、清凭证重启；HTTP 栈 10240 |
| `pages.h` | 以 C 字符串保存的 HTML/CSS/JS：配网页 + 键盘控制台 + 方向校准 + 结果返回框；**JS 不被 C 编译器检查** |
| `wifi_prov.c / .h` | APSTA 双模 WiFi、AP 参数（SSID `ESP32-Config` 等）、WiFi/IP 事件回调与状态打印、NVS 凭证读写、扫描、连接、静态 IP 兜底 |
| `dns_captive.c / .h` | UDP 53 强制门户任务，把域名解析到 192.168.4.1 |
| `sys_state.c / .h` | 统一状态打印 + 16 条环形缓冲 + `sys_state_events_json()`；`.h` 头部列出事件名约定 |
| `twai_can.c / .h` | TWAI（CAN 控制器）底层封装，基于 IDF v6 新 `esp_twai` 节点式 API；自定义帧结构、bus-off 恢复 |
| `canopen.c / .h` | 轻量 CANopen：NMT 启动、SDO 读写（u8/u16/u32）、心跳喂狗与在线判断；COB-ID `0x600/0x580/0x700 + node` |
| `zlac8015d.c / .h` | ZLAC8015D 驱动器 API：6 步初始化（NMT→速度模式 6060h=3→加减速 6083/6084→使能 0x06/0x07/0x0F）、`motor_set_speed()` 双轮打包、急停/清故障/读状态与实际速度 |

### 根目录

| 文件 / 目录 | 作用 |
|---|---|
| `CMakeLists.txt` | 顶层：`include($ENV{IDF_PATH}/tools/cmake/project.cmake)` + `project(esp32_wifi_connect)` |
| `sdkconfig.defaults` | 默认配置，当前只有 `CONFIG_ESP_MAIN_TASK_STACK_SIZE=8192` |
| `sdkconfig` / `sdkconfig.old` | 由 menuconfig / 构建生成的实际配置（target esp32s3、Flash 2MB、SINGLE_APP 等），`sdkconfig` 需纳入版本管理 |
| `dependencies.lock` | 组件管理器锁文件：mdns 1.14.1、IDF 6.1.0、target esp32s3 |
| `.clangd` | clangd 配置 |
| `idf_build.log` | 一次构建的输出日志 |
| `managed_components/` | IDF 组件管理器**自动下载**的 `espressif__mdns` 源码（类似 `node_modules`）；不要手改，建议加 `.gitignore`，但保留 `dependencies.lock` 与 `idf_component.yml` |
| `build/` | 编译产物：`esp32_wifi_connect.bin/.elf/.map`、`flasher_args.json`、`partition_table/partition-table.bin`、`compile_commands.json` 等 |
| `build_legacy_backup/` | 早期旧 `build/` 的备份（曾因缓存里残留旧路径导致 `picolibc.specs` 重复加载），可清理但不影响构建 |
| `.vscode/` | 编辑器配置；若代码跳转异常，检查 clangd 的 `--compile-commands-dir` 是否指向当前 `build/` |
| `.workbuddy/memory/` | 项目工作记录（日志与长期笔记），**不参与构建** |
| `docs/` | 四份维护文档：`ARCHITECTURE.md`（架构/文件）、`ROS_INTERFACE.md`（ROS 协议）、`PROJECT_REVIEW.md`（问题复盘/开发过程）、`INTERVIEW_GUIDE.md`（面试知识点）；均不参与编译 |

### `ros/` 与 `remote/`（**不参与本工程 IDF 编译**）

| 文件 | 作用 |
|---|---|
| `ros/cmd_vel_bridge.py` | PC/上位机侧：订阅 ROS1/ROS2 的 `/cmd_vel`，20Hz 心跳转发 UDP:9090；`--format flat\|nested`、`--demo`、`--once`、退出补 `(0,0)` |
| `remote/joystick_sender.ino` | **另一块 ESP32** 的 Arduino 工程：读 ADC 双轴摇杆 + 按键，连小车热点后 20Hz 发 UDP:9091 |
| `remote/joystick_udp_test.py` | PC 模拟摇杆发送端，用于验证 `main/remote_if.c` 接收接口 |

它们是「发送端示例」，与 `main/ros_if.c` / `main/remote_if.c`（车上的接收端）跑在不同芯片、不同构建系统里，
所以不能合并进 `main/`；两者之间只靠 UDP 报文联系。

---

## 8. 构建与 Flash 分区现状

- 组件注册：`main/CMakeLists.txt` 的 `SRCS` 目前为 11 个 `.c`。**新增 `.c` 必须加进 SRCS**，否则链接报 `undefined reference`；改 `.h` 会触发所有 include 它的 `.c` 重编。
- `INCLUDE_DIRS "."` 让 `main/` 下所有头文件互相可见；`REQUIRES` 决定跨组件的头文件路径与静态库。
- 组件管理器：`main/idf_component.yml` → `dependencies.lock` → `managed_components/espressif__mdns`（`libespressif__mdns.a` 已链接进固件）。

当前分区表（`partitions_singleapp.csv`，`CONFIG_PARTITION_TABLE_SINGLE_APP=y`）：

| 地址 | 分区 | 大小 | 内容 |
|---|---|---|---|
| `0x0` | bootloader | 预留到 0x8000（实际 21,120 B） | 二级引导 |
| `0x8000` | partition table | 文件 3,072 B，占 1 个 4KB 扇区 | 3 条 32B 记录 + MD5 |
| `0x9000` | nvs | 24 KB | WiFi 凭证（命名空间 `wifi_prov`） |
| `0xF000` | phy_init | 4 KB | 射频校准数据 |
| `0x10000` | factory | 1 MB | app 镜像（当前固件 937,264 B） |

`build/flasher_args.json` 只写 `0x0` / `0x8000` / `0x10000`，**不含 0x9000**，所以正常 `flash` 不会清 WiFi 凭证；
只有 `erase-flash`、网页 `/reset`、换分区表、整包烧录才会清掉。

**已知配置问题**：`CONFIG_ESPTOOLPY_FLASHSIZE_2MB=y`，而芯片实测 16MB，上电会打印
`Detected size(16384k) larger than the size in the binary image header(2048k)`。不影响运行，但浪费 14MB，
也是将来接 OTA 必须先改的前提。当前无 OTA 槽、无 `otadata`、`BOOTLOADER_APP_ROLLBACK_ENABLE` 未开。

---

## 9. 环境、编译与监视（本机实测结论）

这套 IDF 由 EIM 安装，工具实际在 `C:\Espressif\tools\python\v6.1\venv`，但 `idf_tools.py` 默认去
`C:\Users\WongZhi\.espressif\python_env\...` 找环境，两边路径不匹配。实测结果：

- `. 'C:\esp\v6.1\esp-idf\export.ps1'` → `Checking python dependencies ... FAILED`，`IDF_PATH` 仍为空；
- 直接 `idf.py --help` → 报找不到 `idf6.1_py3.12_env` / `espidf.constraints.v6.1.txt`，退出码 1；
- VS Code 的 ESP-IDF 扩展知道真实路径，能绕过 `idf.py` 直接调底层脚本，因此**编译/烧录/监视优先用扩展按钮**。

纯看串口可复制这条（已验证 `idf_monitor.py --help` 正常）：

```powershell
$env:IDF_PATH = 'C:\esp\v6.1\esp-idf'
& 'C:\Espressif\tools\python\v6.1\venv\Scripts\python.exe' `
  'C:\esp\v6.1\esp-idf\tools\idf_monitor.py' -p COM8 -b 115200 `
  --toolchain-prefix xtensa-esp32s3-elf- --target esp32s3 `
  'C:\Users\WongZhi\Desktop\esp32_wifi_control\build\esp32_wifi_connect.elf'
```

带 `.elf` 才能把 `0x4037b98a` 这类地址反查成源码行；退出 monitor 用 `Ctrl+]`；
monitor 占用 COM8 期间不能同时烧录。要彻底修好 `idf.py`，需 EIM 修复安装或补齐缺失的 python env。

---

## 10. 接线与 CAN 参数

| 项 | 值 | 定义位置 |
|---|---|---|
| TWAI TX | `GPIO_NUM_4` → 收发器 TXD → CANH/CANL | `config.h` |
| TWAI RX | `GPIO_NUM_5` ← 收发器 RXD | `config.h` |
| 波特率 | 500 Kbps | `CAN_BAUDRATE_KBPS` |
| 节点 ID | 1 | `MOTOR_NODE_ID` |
| SDO COB-ID | 请求 `0x600+1` / 应答 `0x580+1` / 心跳 `0x700+1` | `canopen.c` |
| 速度对象 | `60FFh sub03`（低 16 位左轮、高 16 位右轮，单位 r/min） | `zlac8015d.c` |
| 模式 / 加减速 | `6060h=3`、`6083h/6084h=100ms` | `zlac8015d.c` |
| 使能序列 | 控制字 `0x06 → 0x07 → 0x0F`；急停 `0x02`；清故障 `0x80` | `zlac8015d.c` |
| 硬件前提 | 驱动器 24V、CANH/CANL 未接反、两端 120Ω 终端、ESP32 与驱动器**共地**、收发器供电正常 | — |

上电日志若反复出现 `node is bus off` / `SDO timeout (idx=0x6060)`，是物理层没有第二个活节点回 ACK，
按上表逐项排查；网络侧功能此时完全正常。

---

## 11. 扩展指引

**新增一个模块（三步）**
1. 写 `xxx.c` / `xxx.h`；
2. 把 `xxx.c` 加进 `main/CMakeLists.txt` 的 `SRCS`；
3. 在 `app_main()` 合适位置调 `xxx_init()`。可能阻塞或失败的初始化请学 `vehicle_ctrl`，丢进后台任务重试。

**新增控制来源**：在 `vehicle_ctrl.h` 的 `cmd_source_t` 加枚举 → 传输层解析后调 `vehicle_ctrl_submit()` →
若需要多来源仲裁，只在 `vehicle_ctrl_submit()` 一处加优先级。方向换算复用 `drive_map.h`，不要另写公式。

**换传输方式**：替换 `ros_if.c` / `remote_if.c` 里的 `*_udp_task`，或把 `ROS_UDP_ENABLE` / `REMOTE_UDP_ENABLE`
置 0 关掉占位传输，保留 `ros_if_push_twist()` / `remote_if_push_axes()` 两个与传输无关的入口。
上层与 CAN 层都不用改。

**接 OTA 的顺序**：先把 Flash size 改成 16MB → 写自定义 `partitions.csv`（`nvs + otadata + phy_init + ota_0 + ota_1`）→
加固件输入通道（网页上传或 `esp_https_ota`）→ 接 `esp_ota_*` API 与启动自检确认。
换分区表第一次必须整片擦除，那一次会清掉 WiFi 凭证。

---

## 12. 已知限制与待办

| 项 | 状态 |
|---|---|
| 上板实测 | **尚未实测**；截至 2026-11-13 各版本均编译通过（0 error / 0 warning），日志显示网络侧全部正常 |
| CAN 物理层 | 曾出现 bus-off + SDO timeout，每 2s 自动重试；需按第 10 节查硬件 |
| 急停硬实时 | SDO 同步写阻塞时，350ms 阈值可能被拉长到约 570ms；需硬实时应把 CAN 下发拆成队列/独立任务 |
| Flash 容量 | 声明 2MB、物理 16MB，14MB 未使用；OTA 前必须改 |
| OTA | 未实现（单 `factory` 槽、无 `otadata`、回滚未开） |
| 安全 | UDP 9090/9091 与 HTTP `/cmd_vel`、`/drive` 均无鉴权，仅限可信局域网 |
| 多来源仲裁 | 无优先级，网页/ROS/摇杆同时发时最后一条生效 |
| 前端校验 | `pages.h` 的 JS 是 C 字符串，IDF 编译不检查；改后需单独做 JS 语法校验 |
| 事件缓冲 | 环形缓冲仅 16 条，高频事件会覆盖旧条目；`/events` 只保留最近 16 条 |
| 编辑器 | `.vscode` 的 clangd 配置曾指向旧路径，补全异常时核对 `--compile-commands-dir` |

---

## 13. 维护检查清单

- [ ] 改 `config.h` / `drive_map.h` 后，确认网页与 ROS 的方向对照表仍自洽（用 `--demo` 或 `/admin` 实测）。
- [ ] 新增 `.c` 必加 `SRCS`；新事件名同步更新 `sys_state.h` 头部约定表。
- [ ] 改协议时同步更新 `ros_if.h` 头部权威注释与 `docs/ROS_INTERFACE.md`。
- [ ] 改 `pages.h` 后单独校验 JS 语法，并确认结果返回框仍能按 `/events` 增量刷新。
- [ ] 每次构建确认 0 error / 0 warning；`fullclean` 后若报 `picolibc.specs` 重复，检查 `build/` 是否残留旧路径。
- [ ] 烧录前确认 `flasher_args.json` 未包含 `0x9000`（否则会清 WiFi 凭证）。
- [ ] 换分区表 / `erase-flash` 之后，提醒使用者需要重新配网。
- [ ] 上板验收顺序：串口日志 → `/status` → 网页键盘 → ROS/摇杆 UDP → 缓起步 → 失联急停 → CAN 实车。
