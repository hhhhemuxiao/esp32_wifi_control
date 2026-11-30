# 嵌入式开发面试指南：本项目知识点与项目讲述

> 工程：`esp32_wifi_control`（ESP32-S3 / ESP-IDF v6.1 / CAN 差速小车）
> 整理日期：2026-11-13
> 配合阅读：`ARCHITECTURE.md`（架构细节）、`ROS_INTERFACE.md`（协议细节）、`PROJECT_REVIEW.md`（问题复盘）
>
> **使用原则**：这份文档里的每个知识点都必须能落回本工程的一行代码或一条日志。面试官最反感「背概念但说不出自己项目里在哪」。
> **诚实边界**：本工程所有版本 **编译 0 error / 0 warning**、网络侧已由上板日志验证、**实车运动尚未验证**。任何涉及「跑起来效果」的说法都要带上这个限定（见第 8 节）。

---

## 1. 简历上怎么写

**项目名称**：基于 ESP32-S3 的 CAN 总线差速小车控制器（WiFi 配网 / Web / ROS / 摇杆多源控制）

**项目描述（推荐 4 条 bullet）**

- 基于 ESP-IDF v6.1 + FreeRTOS 设计分层固件：接口层（HTTP / UDP）、运动控制层、CANopen 驱动层解耦，三条控制入口汇入唯一 20ms 控制任务，避免总线竞争；
- 通过 TWAI/CANopen SDO 驱动 ZLAC8015D 双通道驱动器，用 `60FFh sub03` 单帧打包左右轮速（500Kbps，node=1），实现 DS402 使能序列与 quick stop 急停；
- 设计失效安全机制：350ms 指令失联看门狗、1500ms 驱动器心跳、CAN 故障后台 2s 重试、3 秒线性速度斜坡（50ms 节流下发），急停路径绕过斜坡立即归零；
- 对齐 ROS `geometry_msgs/Twist`（`linear.x`/`angular.z`）语义，用差速运动学在 MCU 侧解算轮速；实现 AP+STA 配网、captive DNS、mDNS、14 个 HTTP URI、16 条事件环形缓冲与网页增量回执。

**按岗位调整重心**

| 岗位 | 强调 | 弱化 |
|---|---|---|
| 嵌入式固件 | FreeRTOS 任务划分、临界区、启动链、分区表、CAN 驱动、编译链接 | ROS 生态、网页前端 |
| 机器人 / 控制 | Twist 语义、差速运动学、坐标系、零阶保持、失效安全、实时性分析 | NVS、mDNS 细节 |
| IoT / 全栈 | APSTA 配网、captive portal、HTTP/UDP、状态可观测、前后端联调 | DS402 状态机细节 |

**不要写进简历的词**：「已实现 OTA」（没有，单 factory 槽）、「实车验证通过」（没有）、「硬实时」（急停最坏约 570ms）、「高可靠通信」（UDP 无鉴权无校验和）。可以写成「预留 OTA 改造路径」「已完成编译与网络侧上板验证，待实车联调」。

---

## 2. 项目怎么讲（可直接背的口述稿）

### 2.1 30 秒电梯版

> 这是一个跑在 ESP32-S3 上的差速小车控制器。原始工程只有 WiFi 配网和网页，我把它扩展成三条控制入口：网页键盘、ROS 的 `/cmd_vel`、另一块 ESP32 的摇杆。这三条链路都不直接碰硬件，而是把「意图」提交给一个唯一的 20ms FreeRTOS 任务，由它统一做 3 秒缓起步、350ms 失联急停和方向校准，再通过 CANopen 写进双通道驱动器。最关键的两个设计决策是：**单一写者**保证安全策略只有一处，以及**跨网络只传 Twist 不传轮速**，让车体参数留在 MCU 侧。

### 2.2 2 分钟结构版（推荐）

按「原来是什么 → 要加什么 → 怎么分层 → 难点 → 怎么验证」五段讲：

1. **底座**：AP+STA 双模配网 + captive DNS + mDNS + HTTP server，WiFi 凭证存 NVS。
2. **需求**：CAN 控电机、网页键盘、ROS 预留、失联立停、所有状态变化打串口。
3. **分层**：从已有的 `esp32_motor_control` 移植 `twai_can / canopen / zlac8015d`；新增 `vehicle_ctrl`（运动大脑）、`ros_if` / `remote_if`（接口层）、`sys_state`（状态与环形缓冲）、`drive_map.h`（唯一方向映射）。
4. **难点**（挑一个讲透，见 2.4）：单向出口与失效安全；或方向错位 90° 的推导；或 3 秒斜坡与急停的冲突处理。
5. **验证**：ESP-IDF v6.1 全量/增量编译 0 error / 0 warning，固件 937 KB；没有硬件时用 Python 逐 tick 复现斜坡算法、事件环形缓冲增量拉取、6 类 Twist 报文解析；`node --check` 校验内联 JS；解析 `partition-table.bin` 二进制核对分区布局。上板日志确认网络/Web/ROS/摇杆/状态打印全部起来，CAN 因物理层未通在后台重试，实车运动待联调。

### 2.3 STAR 表

| | 内容 |
|---|---|
| **S 情境** | 已有 WiFi 配网底座，需要变成可遥控、可接 ROS 的 CAN 差速小车；上位机可能失联，电机必须安全 |
| **T 任务** | 5 项功能 + 后续 3 轮增强（方向修复 / 缓起步与回执 / 摇杆接口），且不能因为没接电机就拖垮网络功能 |
| **A 行动** | 分层解耦；单一 20ms 控制任务；软件失联看门狗 + 心跳 + quick stop；CAN 初始化放后台重试；方向逻辑集中到 `drive_map.h` 并提供在线 `/calib`；状态统一走 `sys_state_log()` 顺带做成网页回执；传输层用可替换占位实现（关掉 UDP 只留 `*_push_*()` 入口） |
| **R 结果** | 4 个版本编译 0 error / 0 warning；静态验证覆盖斜坡、环形缓冲、JSON 解析、JS 语法；上板日志确认网络侧全部就绪；明确记录未实车验证、急停最坏 ~570ms、Flash 配置偏小等遗留项 |

### 2.4 三个「讲透一个难点」的备选题

- **失联急停**（最能体现安全思维）：为什么用「持续重发 + 时间戳」而不是「发一条停一条」→ 丢包与进程崩溃都能覆盖 → 阈值怎么定（20ms 任务、350ms、上位机 100ms 心跳，留 3 倍余量）→ 急停做什么（目标清零 + DS402 quick stop `0x02`，下一条非零指令先写 `0x0F` 恢复）→ 最坏延迟与改进（SDO 同步写阻塞，拆队列/独立任务）。
- **方向错位 90°**（最能体现调试推导）：现象 → 假设物理右轮极性反相 → 代入 `v=(uL+uR)/2`、`ω=(uR−uL)/B` 推出两轴互换 → 证明上层公式没错 → 只改物理下发层，WEB/ROS 同时生效 → 补在线校准避免反复烧录。
- **缓起步与急停的冲突**（最能体现优先级判断）：斜坡是舒适性、急停是安全性，冲突时安全优先 → 松键/换向/急停绕过斜坡立即归零 → 中间帧每 50ms 一帧、不打日志，避免 SDO 风暴和刷屏。

### 2.5 面试官爱问的「为什么」（提前准备好取舍）

| 为什么… | 备选方案 | 我这么选的代价 |
|---|---|---|
| 用 UDP 不用 TCP | TCP 可靠 | 控制流是「最新值有效」，TCP 重传会带来队头阻塞与抖动；UDP 丢包由下一条补上，断链由超时急停兜底。代价：无鉴权、无校验、无乱序保护 |
| 用 SDO 不用 PDO | PDO 周期同步 | SDO 实现简单、可读可写对象字典；代价是请求-应答式，实时性差，是本项目实时性瓶颈。**量产应改 PDO** |
| 单帧打包双轮 | 两个对象分别写 | 保证两轮同一时刻更新，避免瞬时转向；代价是依赖驱动器私有 `60FFh sub03` 定义 |
| 网页传 rpm、ROS 传 Twist | 全部统一 | 网页是本地人工遥控，直发延迟最低；ROS 要给 Nav2/仿真对接。两者在 `drive_map.h` 收敛，不存在符号漂移 |
| CAN 初始化放后台 | 在 `app_main` 里同步初始化 | 没接电机时网络功能不受影响；代价是 `motor_ready` 异步变 true，上位机要读 `/status` |
| 环形缓冲 16 条 | 动态队列 / 更大缓冲 | 内存固定、无碎片、实现简单；代价是高频事件会覆盖旧条目 |
| 传输层做占位实现 | 直接上 micro-ROS | 便于在没有 ROS 环境时用 UDP/HTTP 联调；代价是现阶段不是真正的 ROS 节点 |

---

## 3. 知识点地图（按面试科目）

| 科目 | 本项目落点 | 必背概念 |
|---|---|---|
| C / 嵌入式 C | `static` 全局 + 自旋锁、位打包、`drive_map.h` header-only、环形缓冲 | 声明 vs 定义、编译/链接、宏 vs 函数、`volatile`、整数溢出、内存对齐 |
| FreeRTOS | 5 个自研任务、URI 回调、WiFi 事件回调、TWAI 收帧 | 任务/回调/ISR 上下文、优先级与抢占、栈、临界区、任务通知、周期延时 |
| 启动与存储 | ROM→bootloader→`app_main`、分区表 `0x8000`、NVS、XIP | strapping 引脚、镜像段加载、eFuse、Flash vs RAM、OTA 双槽与 otadata |
| CAN / 现场总线 | TWAI、bus-off 恢复、SDO/NMT/心跳、DS402 | 仲裁、ACK slot、TEC/REC、终端电阻、对象字典、COB-ID、状态机 |
| 网络协议 | APSTA、DHCP/DNS/mDNS、HTTP、UDP | softAP、captive portal、socket `recvfrom`、零阶保持、心跳 |
| 控制 / 机器人 | 差速解算、Twist、3s 斜坡、限幅 | REP-103、`v/ω→uL/uR`、m/s→rpm、梯形/S 曲线、开环 vs 闭环 |
| 构建与工程化 | CMake 组件、`managed_components`、`sdkconfig`、交叉编译 | `SRCS`/`REQUIRES`、静态库、组件管理器、锁文件、Kconfig |
| 调试与可靠性 | `[STATE]`、`/status`、`/events`、日志分层 | 可观测性、看门狗、fail-safe、静态验证、栈溢出排查 |

### 3.1 C 语言 / 嵌入式 C

- **声明与定义**：`wifi_prov.h` 只有原型 + `wifi_creds_t`，函数体在 `wifi_prov.c`。`#include` 是文本粘贴，编译每个 `.c` 独立成 `.o`，链接时由 `libmain.a` 解析符号。**漏把 `.c` 加进 `SRCS` → `undefined reference`**；改 `.h` → 所有 include 它的 `.c` 重编。
- **宏 vs 函数**（本项目真实问过）：`phys_left()` 用函数是为了类型检查、避免参数重复求值、可下断点，后来还被运行时校准替代；纯编译期常量开关用宏。带 `static inline` 的函数在优化后与宏一样零开销。
- **位打包**：`((uint32_t)(uint16_t)r << 16) | (uint16_t)l`。先转 `uint16_t` 再提升，避免 `int16_t` 负数符号扩展污染高 16 位 —— 这是面试常挖的细节。
- **`volatile`**：只阻止编译器优化掉读写，**不保证原子性、不保证多核内存顺序**。本项目跨任务共享用 `static` 全局 + `portMUX_TYPE` 自旋锁（`portENTER_CRITICAL`），临界区提供内存屏障；单靠 `volatile` 是错的。
- **环形缓冲**：16 条定长数组 + 头尾索引 + 序号 `seq`；`/events?since=N` 用序号做增量拉取，天然处理「客户端落后」和「条目被覆盖」。
- **浮点**：ESP32-S3 有单精度 FPU，`float` 换算可用；但 ISR 中避免浮点与耗时运算。

### 3.2 FreeRTOS / 并发

- **没有标准 `main()`**：`ROM → 二级 bootloader → cpu_start → FreeRTOS 建 main 任务 → app_main()`；`app_main()` 返回后该任务被删除，系统靠它创建的常驻任务活着。**函数返回 ≠ 效果消失**（netif 对象、socket、静态变量、回调注册都还在）。
- **拉起模块的 4 种方式**：同步直接调用（`sys_state_init`）、`xTaskCreate`（`vehicle_ctrl`/三个 UDP/DNS）、注册回调（WiFi/IP 事件、14 个 URI）、组件内部建任务（`httpd_start`）。
- **优先级与栈**（务必记牢具体数字）：`vehicle_ctrl` 优先级 8 / 栈 6144，`ros_udp`/`remote_udp`/`dns_cap` 5 / 4096，HTTP 任务栈 10240，`main` 任务栈 8192（`sdkconfig.defaults`），IDF 的 WiFi 任务优先级 23。**ESP-IDF 的 `xTaskCreate` 栈深度单位是字节**（原生 FreeRTOS 是字），这是很能体现经验的细节。数字越大优先级越高。
- **20ms 周期用 `vTaskDelayUntil`**（绝对时间），不是 `vTaskDelay`（相对延时），后者会随任务执行时间累积漂移。
- **上下文区分**：URI handler 跑在 HTTP 任务、WiFi 事件回调跑在 `sys_evt` 任务、TWAI 收帧在 IDF 事件/ISR。ISR 里不能 `ESP_LOGI`、不能 malloc、不能拿阻塞锁，只能置标志/发队列/任务通知。
- **临界区 vs 互斥量**：自旋锁临界区适合极短的共享变量读写，会禁中断并让另一核自旋；互斥量适合较长临界段但有优先级反转风险（FreeRTOS 互斥量有优先级继承）。本项目 `sys_state_log()` 只在临界区内分配序号，**打印放在临界区外** —— 这正是串口序号偶尔倒序的原因，也是一个很好的「为什么这么设计」案例。
- **无事件时不占 CPU**：所有 UDP/DNS 任务阻塞在 `recvfrom`，控制任务阻塞在 `vTaskDelayUntil`。

### 3.3 启动 / 存储 / 分区 / OTA

- **启动链**：ROM（读 Flash 头、搬 bootloader）→ 二级 bootloader（打印分区表、加载 6 个 app 段、`entry 0x403c8904`）→ `cpu_start`（console GPIO44/43、160MHz、堆、eFuse）→ `main_task: Calling app_main()`。
- **XIP**：代码从 Flash 直接执行（日志 `segment 3: vaddr=42000020 ... map` 是 MMU 映射，不复制）；所以**运行中的固件不能覆盖自己**，这是 OTA 必须双槽的根本原因。
- **分区表**：源码 `partitions_singleapp.csv` → 编译生成 `partition-table.bin`（3072 B）→ 烧在 `0x8000` → bootloader `bootloader_mmap` 读、校验 magic `0x50AA` 与 MD5 → app 侧 `esp_partition_find()` 首次调用解析进 RAM 缓存。权威副本在 Flash，RAM 只是缓存。
- **分区**：`0x0` bootloader、`0x8000` 表、`0x9000` nvs 24K、`0xF000` phy_init 4K、`0x10000` factory 1M。`flasher_args.json` 只写 `0x0/0x8000/0x10000`，所以**正常 flash 不清 WiFi 凭证**；`erase-flash`、`/reset`、换分区表、整包烧录才会清。
- **`esp_app_desc_t`**：app 镜像里 256 B 的描述结构（项目名、版本、编译时间、ELF SHA256），日志 `Application information` 就是它。
- **RST vs BOOT**：RST/EN 复位；GPIO0 是 strapping 引脚，**复位瞬间**采样决定正常启动 / 下载模式；DTR/RTS 自动下载电路（`rst:0x15 USB_UART_CHIP_RESET`）。
- **OTA**：预划双槽 + `otadata` 两份 32B 选票（`ota_seq`/`ota_state`/`crc`）→ `esp_ota_begin()` 擦「当前没在跑」的槽 → `esp_ota_write()` → `esp_ota_end()` → `esp_ota_set_boot_partition()` 改选票 → `esp_restart()` → bootloader 取序号大且 CRC 有效的一份，`boot_index = ota_seq % app_count` → 新固件自检调 `esp_ota_mark_app_valid_cancel_rollback()` 置 VALID，否则 ABORTED 回滚。状态：`NEW / PENDING_VERIFY / VALID / INVALID / ABORTED`。
- **本工程现状**：`SINGLE_APP`、无 otadata、无回滚；Flash 声明 2MB 而芯片 16MB（用 `gen_esp32part.py` 实测：`two_ota` 表在 2MB 下需 3.1MB → 生成失败，16MB 成功）。

### 3.4 CAN / CANopen / DS402

- **物理层**：差分 CANH/CANL、显性/隐性电平；**两端各 120Ω 终端电阻**防反射；非破坏性逐位仲裁（ID 越小优先级越高）；500Kbps。
- **ACK 机制与 bus-off**：发送节点在 ACK slot 发隐性，总线上任一正常节点收到正确帧就拉显性作应答。**没有第二个活节点 → ACK Error → 重传 → TEC 累加超过 255 → 控制器进入 bus-off**。本工程日志里的 `node is bus off` + `SDO timeout (0x6060)` 就是这个原因，排查顺序：24V 电源 → CANH/CANL 是否接反/虚焊 → 120Ω 终端 → 共地 → 收发器供电 → 波特率/node ID → GPIO4/5。`twai_can_recover()` 会 disable/enable 复位错误计数。
- **CANopen 基础**：对象字典（index/subindex）、NMT（`0x000` 管理所有节点）、SDO（`0x600+N` 请求 / `0x580+N` 应答，点对点、请求-应答）、PDO（过程数据、周期广播、无应答、实时性好）、Heartbeat（`0x700+N`）、COB-ID = 功能码 + Node ID。
- **DS402 状态机**：控制字 `6040h` 序列 `0x06`(shutdown) → `0x07`(switch on) → `0x0F`(enable operation)；`0x02` quick stop；`0x80` fault reset。`6060h=3` 速度模式；`60FFh sub03` 目标速度（本项目双轮打包对象）；`6083h/6084h` 加减速时间。
- **面试加分**：主动指出「SDO 是配置通道，实时速度环应该用 PDO；SDO 同步等待会阻塞 20ms 控制任务，是急停延迟的主要来源」。

### 3.5 网络与协议

- **APSTA 双模**：softAP（`ESP32-Config` / `192.168.4.1` / DHCP server）+ STA（连路由器）；NVS 存 ssid/password；事件回调 `WIFI_EVENT`/`IP_EVENT` 打状态；`esp_event_handler_instance_register` 注册的回调**由 IDF 反过来调用**。
- **captive portal**：UDP 53 把所有域名解析到 `192.168.4.1` + `/generate_204`、`/hotspot-detect.html` 探测响应；mDNS 让 `esp32.local` 可用。
- **URI handler**：`httpd_start()` 内部建任务，`httpd_register_uri_handler()` 注册 14 个；`/events` 要拼约 4KB JSON，所以栈从 8192 调到 10240 —— **栈大小与局部大缓冲**是很好的排错故事。
- **UDP 的时效模型**：20Hz 零阶保持、心跳、`seq` 过滤（摇杆侧有，ROS 侧目前仅兼容不过滤）、超时急停；退出补 `(0,0)`。
- **轻量 JSON 解析**：不是完整解析器，用 `strstr` 找键 + `strtof`，嵌套对象要限定花括号范围（`json_nested_number()`），避免误取别处的 `x`/`z`。考点：嵌入式为什么不用 cJSON（内存/栈/代码体积），以及这样做的边界（不支持转义、数组、严格校验）。

### 3.6 控制与机器人

- **差速运动学**：`uL = v − ω·B/2`、`uR = v + ω·B/2`、`rpm = u/(2πR)·60`；`B=0.40m`、`R=0.10m`，限幅 `0.60 m/s` / `2.00 rad/s` / `300 rpm`。
- **REP-103**：右手系，`linear.x` 前进为正、`angular.z` 左转为正；网页的 `turn` 是「右转为正」，两者符号相反，靠 `drive_map.h` 统一。
- **方向校准**：`MOTOR_RIGHT_INVERT` / `MOTOR_LEFT_INVERT` / `MOTOR_CHANNEL_SWAP` / `ROS_ANGULAR_SIGN` 分层处理「逻辑 → 物理」，Web `/calib` 可在线切换，不烧录。
- **斜坡**：线性斜坡 `out=from+(target−from)·p`；**jerk 不连续**（起点/终点加速度跳变），量产应改梯形或 S 曲线；急停绕过斜坡。
- **开环**：目前只有速度下发，没有编码器/里程计反馈，无法闭环、`/odom` 无法发布 —— 这是「下一步怎么改进」的标准答案。

### 3.7 构建、工程化与调试

- **CMake 组件**：`idf_component_register(SRCS ... INCLUDE_DIRS "." REQUIRES ...)`；组件目录与 `main` 平级；`REQUIRES` 决定跨组件头文件路径与静态库；`managed_components/` 由 `idf_component.yml` + `dependencies.lock` 驱动（类比 `node_modules`，给的是源码，编译成 `libespressif__mdns.a`）。
- **交叉编译**：`xtensa-esp32s3-elf-` 工具链、`sdkconfig`/Kconfig/menuconfig、`compile_commands.json`；`.elf` 用于 addr2line 反查崩溃地址（日志 `Saved PC:0x4037b98a`）。
- **日志分层**：ROM / bootloader / IDF 系统层 / WiFi 驱动 / 业务 `[STATE]`，共五层；可用 `esp_log_level_set("wifi", ESP_LOG_WARN)` 降噪。
- **没有硬件时怎么保证质量**（很加分）：Python 逐 tick 复现斜坡与环形缓冲、`py_compile`、`node --check` 校验 `pages.h` 内联 JS、按 C 解析算法复现 6 类 Twist 报文、二进制解析 `partition-table.bin`、`gen_esp32part.py` 验证分区表容量。

---

## 4. 高频追问与参考答法

> 格式：**Q：问题** → 考点 / 答法（含本项目对应）。答题模板：**先给结论 → 给本项目的具体做法/数字 → 说取舍与代价 → 说改进**。

### 通用 / 架构

**Q1 讲一下这个项目，你负责哪部分？**
考点：结构化表达。答法：30 秒版 + 主动声明「从需求到分层、驱动移植、控制策略、验证都是我做的；框架（IDF/FreeRTOS/HTTP server）是平台提供的」。

**Q2 为什么要分层？接口层不直接写 CAN 会怎样？**
多写者同时发 SDO 会争用总线、帧序错乱；急停策略要复制到 3 处，漏一处就失效。单一出口后安全策略只有一处，也方便加多来源仲裁。代价是多一次任务切换（20ms 内可忽略）。

**Q3 `app_main()` 返回后程序是不是就停了？**
停的只是 main 任务（日志 `Returned from app_main()`）。FreeRTOS 调度器与它创建的常驻任务、回调、ISR 继续跑；init 建立的 netif/socket/静态变量是持久状态。**FreeRTOS 只是调度器，不包含业务代码**。

**Q4 你怎么「拉起」一个新模块？**
写 `.c/.h` → 加进 `SRCS` → 在 `app_main` 调 `xxx_init()`；`xxx_init()` 里 `xTaskCreate` 或注册回调。可能阻塞/失败的初始化（CAN）丢进后台任务重试，别拖住网络启动。

**Q5 如果 ROS 和网页同时发指令会怎样？**
目前**无仲裁，最后一条生效**（`vehicle_ctrl_submit` 刷新同一个目标与时间戳）。改进：在唯一入口处加来源优先级（如 SAFETY > JOYSTICK > WEB > ROS）或互斥锁 + 抢占规则。

### FreeRTOS / 并发

**Q6 任务优先级怎么定的？**
控制任务 8（20ms 硬周期、唯一写 CAN），UDP/DNS 5（阻塞式、无实时要求），main 1，IDF WiFi 23（系统级）。原则：周期越短、越不能错过截止时间的优先级越高；阻塞型 I/O 任务低优先级即可。

**Q7 栈大小怎么估？为什么 HTTP 要 10240？**
`/events` 要拼约 4KB JSON，加上 `esp_http_server` 自身与 snprintf 缓冲，8192 不够，调到 10240。**注意 ESP-IDF 的 `xTaskCreate` 栈单位是字节**。上线后应该用 `uxTaskGetStackHighWaterMark()` 看高水位实测调整。

**Q8 跨任务共享数据怎么保护？`volatile` 够吗？**
不够。`volatile` 只防编译器优化，不保证原子性和多核内存顺序。本项目用 `static` 全局 + `portMUX_TYPE` 自旋锁临界区；更长的临界段用互斥量（有优先级继承），或干脆用队列/任务通知把数据传递成单写者。

**Q9 `vTaskDelay` 和 `vTaskDelayUntil` 区别？**
前者相对延时，任务体执行时间会累积成周期漂移；后者按绝对唤醒时间，20ms 周期稳定。控制环必须用后者。

**Q10 ISR 里能做什么、不能做什么？**
只能置标志、写队列/任务通知、喂硬件看门狗；不能 `ESP_LOGI`、malloc、拿阻塞锁、做浮点或长循环。本项目 TWAI 收帧只喂心跳和解析 SDO 应答，实际动作留给 20ms 任务。

**Q11 你的「看门狗」是硬件还是软件？**
**软件失联看门狗**：每次有效指令刷新 `s_cmd_us`，20ms 任务发现超过 350ms 就清零目标 + DS402 quick stop。另有 1500ms 驱动器心跳看门狗。两者都是链路/设备掉线保护，**不是**复位芯片的硬件 WDT / IDF TWDT（本工程未显式启用）。改进：启用 TWDT 监控控制任务卡死。

**Q12 350ms 是怎么定的？最坏多久能停？**
上位机 100ms 心跳 → 正常间隔 100ms，350ms 约 3 倍余量，兼顾误触发与响应速度。控制周期 20ms，理论最坏 350+20=370ms；但 SDO 同步写若阻塞，静态分析可拉长到约 570ms。改进：CAN 下发拆独立队列/任务、急停走高优先级路径或硬件使能引脚。

### C 语言 / 构建

**Q13 `#include "wifi_prov.h"` 会把 `wifi_prov.c` 引进来吗？**
不会。头文件通常只有声明，是文本级粘贴，让编译器知道参数/返回值；每个 `.c` 单独编译成 `.o`，链接器再从 `libmain.a` 解析符号。**新增 `.c` 忘记加 `SRCS` 会报 `undefined reference`**。

**Q14 你项目里 `phys_left()` 为什么用函数不用宏？**
类型检查、避免参数重复求值、可调试；后来被运行时校准替代，宏无法承载运行期状态。纯常量开关才用宏，`static inline` 函数优化后同样零开销。

**Q15 负数 `int16_t` 打包进 `uint32_t` 要注意什么？**
先转 `uint16_t` 再左移/或运算，否则负数符号扩展会污染高 16 位。本项目 `((uint32_t)(uint16_t)r << 16) | (uint16_t)l`。

**Q16 `managed_components/` 是什么？和 `main/` 里的代码有什么区别？**
组件管理器按 `idf_component.yml` 下载的第三方源码（mdns 1.14.1），锁在 `dependencies.lock`。它是**独立组件**（自己的 `CMakeLists.txt`、只暴露 `include/mdns.h`），编译成 `libespressif__mdns.a`；`main/` 的 11 个 `.c` 属于同一组件，编成 `libmain.a`。放外面是组件目录必须与 `main` 平级，不是因为不用改。

**Q17 你说过 `remote/` 不参与编译，怎么证明？**
顶层 `CMakeLists.txt` 没有 `add_subdirectory(remote)`、目录里没有 `CMakeLists.txt`；`main/CMakeLists.txt` 的 `SRCS` 只有车上的 `remote_if.c`；`build/compile_commands.json` 里搜不到 `esp32_wifi_control/remote/`；`build/esp-idf/` 没有对应 target；而且 `.ino`/`.py` 本来就不由 Xtensa C 编译器处理。它是**另一块 ESP32 的发送端示例**（一发一收、两颗芯片、两套构建系统）。

### CAN / 驱动

**Q18 为什么两个轮速要放在同一帧？**
保证两轮同一时刻更新，避免「左轮已加速、右轮还在旧值」造成瞬时非预期转向。代价是依赖驱动器私有对象 `60FFh sub03` 的打包约定。

**Q19 `node is bus off` 是什么？怎么排查？**
CAN 帧需要总线上另一节点在 ACK slot 应答；无人应答 → 重传 → TEC>255 → 控制器脱离总线。排查：24V 电源、CANH/CANL 接反/虚焊、两端 120Ω、共地、收发器供电、500Kbps、node=1、GPIO4/5。代码里 `twai_can_recover()` 会复位节点，每 2s 重试。

**Q20 SDO 和 PDO 区别？你为什么用 SDO？**
SDO 点对点、请求-应答、可读写对象字典，适合配置但慢；PDO 周期广播、无应答、实时性好，适合过程数据。本项目为快速打通用了 SDO，代价是同步等待阻塞控制任务，是实时性瓶颈；**量产应把周期速度下发改 PDO，SDO 只留初始化配置**。

**Q21 DS402 使能序列是什么？急停怎么写？**
`6040h`: `0x06 → 0x07 → 0x0F`；`6060h=3` 速度模式；`6083/6084h` 加减速；急停 `0x02` quick stop，恢复 `0x0F`，清故障 `0x80`。

**Q22 心跳的作用？**
收 `0x700+node` 判断驱动器在线，1500ms 无心跳判掉线并停车；与「上位机失联看门狗」是两条独立的失效路径。

### 网络 / 协议 / ROS

**Q23 为什么用 UDP 不用 TCP？**
速度指令是「最新值有效」，丢包可由下一条立即覆盖；TCP 重传/队头阻塞会引入延迟抖动，且断链检测慢。UDP 小包开销低、可广播。代价：无可靠性、无顺序、无鉴权 → 用 20Hz 重发 + `seq`（摇杆侧）+ 350ms 超时急停补偿。

**Q24 为什么跨网络传 Twist 不传左右轮 rpm？**
Twist 是 ROS/Nav2 标准输出；轮距、轮径、电机极性属于车体参数，应固化在 MCU。换车/换轮径时上位机零改动，仿真与实车共用同一套消息。轮速只出现在 MCU↔驱动器这一段。

**Q25 `linear.x/angular.z` 单位与方向约定？**
m/s 与 rad/s，REP-103 右手系，`angular.z>0` 左转；换算 `uL=v−ω·B/2`、`uR=v+ω·B/2`。网页的 `turn` 是右转为正，两者在 `drive_map.h` 统一。

**Q26 只发一包车为什么动一下就停？**
零阶保持 + 350ms 失联急停的预期行为。必须 10~20Hz 持续重发，`(0,0)` 才是主动停车；桥接脚本用独立心跳线程保证，退出前补 `(0,0)`。

**Q27 你的 JSON 解析器为什么不用 cJSON？**
嵌入式 RAM/栈有限，报文只有两个数值字段；用 `strstr`+`strtof` 足够且零动态内存。代价：不支持转义、数组、严格校验；嵌套对象必须限定花括号范围（本项目 `json_nested_number()`）才不会误取同名字段。

**Q28 `seq` 做了什么？ROS 侧为什么没过滤？**
摇杆侧过滤重复/小幅回退（<8 丢弃，大回退视为发送端重启接受）；ROS 侧目前只兼容解析 `seq`/`stamp`，**不参与过滤**，这是明确记录的待办（乱序/重放保护）。

### 控制 / 存储 / 排错

**Q29 3 秒斜坡怎么实现？为什么每 50ms 才下发一帧？**
20ms 任务算 `out=from+(target−from)·(t−t0)/3000`，每 50ms 写一帧（3 秒约 60 帧），避免 SDO 风暴；中间帧不打日志，只在 RAMP_START/DONE 打。松键/换向/急停立即归零。改进：线性斜坡 jerk 不连续，可换梯形/S 曲线。

**Q30 烧录会清掉 WiFi 密码吗？**
不会。凭证在 NVS `0x9000`，`flasher_args.json` 只写 `0x0/0x8000/0x10000`。只有 `erase-flash`、网页 `/reset`、换分区表、整包烧录才会清。

**Q31 分区表存在哪、谁读它？**
源码 csv → 编译成 `partition-table.bin` → 烧在 Flash `0x8000`；bootloader mmap 读并校验 `0x50AA`+MD5，app 侧 `esp_partition_find()` 首次调用解析进 RAM 缓存。权威副本在 Flash。

**Q32 OTA 为什么要两个槽？写同一个槽会怎样？**
XIP 下代码直接从 Flash 执行，覆盖运行中的槽会让下一条指令消失，立刻跑飞。双槽还能保证升级中途断电仍回到旧版本。写完不自动切换：改 `otadata` 选票 + 重启，由下次 bootloader 按 `ota_seq % app_count` 决定槽；新固件自检确认 VALID，否则回滚。

**Q33 两个槽是不是把固件重复存了两遍？**
是，每槽一份完整可独立启动的镜像（因为要能独立启动、不能跨槽借代码）。但 bootloader/表/NVS/phy/otadata 共享区只有一份；937 KB 里自己写的 `libmain.a` 仅约 23 KB，重复的主要是 IDF 框架。差分 OTA 只省网络流量，Flash 占用不减。

**Q34 上电日志为什么那么长？**
五层来源：ROM、二级 bootloader、IDF 系统层、WiFi 驱动、业务代码；框架约 85 行，我们约 25 行。带 `.elf` 的 monitor 才能把 `Saved PC` 地址反查成源码行。

**Q35 按 RST 和 BOOT 有什么区别？**
RST/EN 是复位；BOOT(GPIO0) 是 strapping 引脚，只在复位瞬间采样决定正常启动还是下载模式；单独按 BOOT 不重启。手动进下载模式：按住 BOOT → 短按 RST → 松 BOOT。

**Q36 `#0006` 打印在 `#0005` 前面是不是 bug？**
不是。`sys_state_log()` 在临界区内只分配序号并写缓冲，出临界区才打印；WiFi 事件回调任务与主任务抢串口导致输出顺序颠倒，但事件缓冲里按序号存放，`/events` 取出来是对的。这恰好证明两行来自不同任务。

**Q37 这个项目最大的不足是什么？如果重做你会改什么？**（几乎必问）
按重要性答：① 未实车验证，方向反相是按现象推断；② 急停受 SDO 同步写阻塞（~570ms），应改 PDO + 独立下发队列 + 硬件使能；③ 无来源仲裁、无鉴权、无里程计闭环；④ Flash 声明 2MB 与物理 16MB 不符，OTA 未实现；⑤ 事件环形缓冲 16 条会覆盖。**先说安全/实时性，再说功能缺失**。

---

## 5. 白板 / 手写题（本项目能出的）

| 题 | 要点 |
|---|---|
| 写 16 条环形缓冲 + `since` 增量读取 | 定长数组、`head%N`、全局序号 `seq`；`since` 小于最老序号时返回全部可用条目；注意覆盖时序号连续 |
| 写 `v/ω → (L,R) rpm` | 先限幅再换算；`uL=v−ω·B/2`、`uR=v+ω·B/2`、`rpm=u·60/(2πR)`；转 `int16` 前 clamp，避免溢出 |
| 写线性斜坡 | 记录 `t0/from/target`；目标变化以当前输出为新 from；`elapsed>=RAMP_UP_MS` 直接到目标；零目标走立即归零分支 |
| 写双轮位打包 / 解包 | `((uint32_t)(uint16_t)r<<16)|(uint16_t)l`；解包 `(int16_t)(v&0xFFFF)`、`(int16_t)(v>>16)`，强调先转无符号避免符号扩展 |
| 画启动链 / 分区布局 | ROM→bootloader→`app_main`→任务；`0x0/0x8000/0x9000/0xF000/0x10000` 各是什么、谁读写 |
| 设计失联急停 | 时间戳 + 超时阈值 + 只由单任务执行 + 恢复条件；说清阈值与心跳频率的倍数关系 |

---

## 6. 可以主动展开的加分项

1. **PDO 改造**：周期速度走 PDO、SDO 只做配置，急停延迟与总线负载都能改善；
2. **硬实时路径**：CAN 下发拆独立队列/任务，急停用 GPIO 直接拉驱动器使能，绕过软件栈；
3. **闭环**：加编码器 → 里程计 `/odom` → PID 轮速环 → 里程计与 IMU 融合，才能谈得上导航；
4. **多源仲裁与安全**：来源优先级、令牌鉴权、报文校验和、`seq` 乱序/重放保护、独立热点隔离；
5. **真正的 ROS 节点**：micro-ROS / rosbridge 替换 UDP 占位层，上层与 CAN 层零改动（因为 `ros_if_push_twist()` 与传输无关）；
6. **传输多样性**：ESP-NOW / 串口 / BLE 替换 `remote_udp_task`，`remote_if_push_axes()` 保持不变；
7. **OTA 全链路**：16MB 配置 → 自定义双槽分区表 → 网页上传或 `esp_https_ota` → 自检确认与回滚；
8. **工程化质量**：静态验证脚本纳入 CI、栈高水位监控、启用 TWDT、`/status` 做健康检查、日志分级。

---

## 7. 常见失分点

- 把「软件失联看门狗」说成硬件 WDT；把 IDF 事件回调说成「在中断里跑」；
- 说「`app_main` 结束后程序还在循环」——实际是 main 任务被删除，靠别的任务；
- 说「UDP 更可靠」——UDP 不可靠，恰恰是靠应用层超时兜底；
- 说「传输层发左右轮速度」——跨网络只发 Twist；
- 把 `managed_components` 说成预编译二进制库（它给的是源码，编译时才成 `.a`）；
- 把 `remote/` 说成固件的一部分；
- 说「OTA 升级时临时分配空间」「写完自动切换」——槽是预划的，切换要改 otadata + 重启；
- 把「编译通过」当「验证通过」，被追问现场效果时答不上来。

---

## 8. 诚实边界（怎么答才不翻车）

| 被问到 | 建议说法 |
|---|---|
| 车真的跑起来了吗？ | 「固件 4 个版本编译 0 error/0 warning，上板日志确认热点、mDNS、Web、DNS、UDP 9090/9091、状态打印全部就绪；CAN 侧当时因为物理层没接好一直 bus-off 并在后台重试，**实车运动还没联调**。方向反相是根据现象推导并用 `/calib` 留了在线切换口子，需要现场确认。」 |
| 怎么保证没硬件时的正确性？ | 列出静态验证：Python 逐 tick 复现斜坡与环形缓冲、6 类 Twist 报文解析、`py_compile`、`node --check` 校验内联 JS、二进制解析分区表、`gen_esp32part.py` 容量验证。 |
| 这些功能都是你独立设计的吗？ | 如实区分「架构决策与实现」「从已有工程移植的 CAN 驱动」「IDF/FreeRTOS 框架提供的能力」，不要把框架能力说成自己写的。 |
| 项目有什么风险？ | 主动说出：无鉴权、无仲裁、开环无反馈、急停非硬实时、OTA/Flash 配置遗留、事件缓冲会覆盖。能主动讲缺陷比被问出来加分。 |

> 一句话原则：**把「我做了什么、用什么验证过、还有哪一步没验证」三件事分清楚**，比把项目说成「全部完成」更可信。

---

## 9. 面试前 10 分钟速记卡

```
芯片/框架   ESP32-S3 · ESP-IDF v6.1 · FreeRTOS · CMake+Ninja
总线        TWAI/CAN 500Kbps · GPIO4=TX GPIO5=RX · node=1
            SDO 0x600/0x580 · 心跳 0x700 · 速度 60FFh sub03（低16左/高16右）
            DS402: 6060h=3 · 控制字 06→07→0F · quick stop 02
控制        20ms 任务（prio 8 / 栈 6144）· 斜坡 3000ms / 下发 50ms
            失联 350ms · 心跳 1500ms · CAN 重试 2000ms · 3 次失败阈值
方向        drive_map.h 唯一映射 · MOTOR_RIGHT_INVERT=1 · /calib 在线校准
ROS         geometry_msgs/Twist · linear.x(m/s) / angular.z(rad/s, 左转正)
            UDP:9090 · 20Hz 零阶保持 · B=0.40m R=0.10m · 限幅 0.6/2.0/300rpm
            网页 /drive=rpm 直发；/cmd_vel=Twist 旁路
摇杆        UDP:9091 · x/y/btn/seq · 死区 + seq 过滤
网络        AP ESP32-Config/192.168.4.1 + STA · DNS:53 · mDNS esp32.local · HTTP:80(14 URI)
任务        ros_udp/remote_udp/dns_cap = prio5/栈4096 · HTTP 栈 10240 · main 栈 8192
状态        sys_state 16 条环形缓冲 · /events?since= · 网页 400ms 轮询
存储        0x0 bootloader · 0x8000 分区表(3072B) · 0x9000 nvs 24K
            0xF000 phy 4K · 0x10000 factory 1M · 固件 937,264 B
            Flash 声明 2MB / 物理 16MB · SINGLE_APP 无 OTA
主线        三条入口 → vehicle_ctrl_submit() → 唯一 20ms 任务 → CANopen → 双轮
```

**最后记一句**：这个项目的价值不在功能多，而在**「单一写者 + 失效安全 + 可替换传输层 + 可观测性」这四个架构决策**，以及你能说清每个决策的代价。
