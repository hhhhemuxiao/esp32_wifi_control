# 学习复盘：问题清单、知识点与工程全过程

> 工程：`esp32_wifi_control`（CMake 项目名 `esp32_wifi_connect`）｜ ESP32-S3 / ESP-IDF v6.1
> 整理日期：2026-11-13
> 定位：**以「我提过的问题」为线索的复盘笔记**，不是架构手册。
>
> 文档体系（四份互不重复，按需查阅）：
> | 文档 | 回答什么 |
> |---|---|
> | `docs/ARCHITECTURE.md` | 分层、启动链、任务表、URI、全部文件作用、构建与分区配置 |
> | `docs/ROS_INTERFACE.md` | ROS 侧协议、Twist 报文、换算公式、桥接脚本、联调排错 |
> | **`docs/PROJECT_REVIEW.md`（本文）** | 我遇到过哪些问题、当时不理解的概念、整个开发过程、易混淆之处 |
> | `docs/INTERVIEW_GUIDE.md` | 面试视角的知识点地图、项目讲法、高频追问 |

---

## 第一部分 · 我问过的问题，以及现在应该记住的结论

### 1.1 问题索引（按提问顺序）

| # | 当时的问题（概括） | 一句话结论 | 主题 |
|---|---|---|---|
| 1 | 五大需求怎么落地（CAN／网页键盘／ROS 预留／失联停／状态打印） | 移植 4 个 CAN 文件 + 新增分层「接口层 → 唯一运动层 → 驱动层」 | 总览 |
| 2 | 怎么接线？代码里在哪定义？ | `config.h` 里 `GPIO4=TX / GPIO5=RX / 500Kbps / node=1`，经 CAN 收发器接 CANH/CANL | A |
| 3 | 两个电机怎么控制？代码在哪？ | `60FFh sub03` **一帧打包双轮**：低 16 位左轮、高 16 位右轮 | A |
| 4 | `phys_left()` 为什么不直接写成宏？ | 函数能做类型检查、可调试、可被运行时校准替代；纯极性判断才适合宏 | A |
| 5 | 按「右」前进、按「前进」右转，怎么判断？ | 逻辑 `(L,R)` → 物理 `(L,−R)`，前进轴与转向轴互换 90°；改 `MOTOR_RIGHT_INVERT=1` | A/B |
| 6 | ROS 仿真/导航该发左右轮速，还是发速度+运动信号？ | 发 **`geometry_msgs/Twist`**（`linear.x` m/s、`angular.z` rad/s），轮速只在 MCU↔驱动器层出现 | B |
| 7 | 从实时控制、抗干扰角度怎么选？ | ROS 高频小包持续重发 + 零阶保持 + 超时急停；比离散方向命令更抗丢包、更易做失效安全 | B |
| 8 | 改成 Twist、写格式注释、网页端要不要跟着改？ | 原本已是 Twist，补齐标准嵌套 JSON 与权威注释；**网页保持 L/R rpm 直发**，因为它是本地人工遥控，不进导航栈 | B |
| 9 | 3 秒缓起步怎么做？ | `out(t)=from+(target−from)·(t−t0)/3000`，20ms 任务里计算、每 50ms 下发一帧；急停绕过斜坡 | B |
| 10 | 结果返回框怎么同时覆盖 ROS 和网页？ | 所有来源都打 `sys_state_log()` → 16 条环形缓冲 → `/events?since=` → 网页 400ms 增量轮询 | C |
| 11 | 另一块 ESP32 + 摇杆能留接口吗？ | `main/remote_if.c` 的 `remote_if_push_axes()` 是与传输无关的入口；UDP:9091 只是占位传输 | C |
| 12 | 看门狗是什么？本项目的看门狗做什么？ | 这里是**软件失联看门狗**（指令时间戳超时），不是复位芯片的硬件 WDT | B |
| 13 | `remote_if` 里的 `if` 是什么？ | `interface`（接口层），不是 `if` 语句 | C |
| 14 | 截图里那些文件都是干什么的？ | 见本文第三部分与 `ARCHITECTURE.md` 第 7 节 | D |
| 15 | `managed_components/` 是什么？`remote/` 为什么不能和 `main/remote_if.c` 合并？ | 前者是组件管理器下载的第三方源码；后者是**另一块芯片**的发送端，一发一收、两套构建系统 | D |
| 16 | `managed_components/` 谁生成的？`remote/` 参与编译了吗？ | 编译时由 IDF Component Manager 自动下载（时间戳早于本项目改造）；`remote/` 完全不参与编译，`compile_commands.json` 里查不到 | D |
| 17 | 它像 `main/` 里打包好的函数吗？因为不用改才放外面？ | 都是 `.c` 源码、都靠 `.h` 暴露；本质区别是**独立组件 + 公开 API 边界**；放外面是组件目录必须与 `main` 平级，不是因为不用改 | D |
| 18 | `main` 怎么调用 `wifi_prov.c` 里的函数？ | 头文件声明 → 各自编译成 `.o` → 归档 `libmain.a` → 链接器解析符号；`#include` 只是文本粘贴，不引入 `.c` | C |
| 19 | `app_main()` 怎么运行？逐个调了什么？怎么「拉起」`remote_if`？ | 没有标准 `main()`；`app_main()` 只跑一遍，靠 **init 函数创建 FreeRTOS 任务 / 注册回调**把运行状态留下来 | C |
| 20 | 上板日志每一行对应什么？为什么那么长？ | 五层日志源：ROM / bootloader / IDF 系统层 / WiFi 驱动 / 我们的代码；我们只占约五分之一 | E |
| 21 | 为什么 `idf.py -p COM8 monitor` 不行？ | 这台机器 EIM 安装导致 `IDF_PATH` 为空、`idf.py` 不在 PATH，且 venv 路径与 `idf_tools.py` 默认路径不匹配 | E |
| 22 | `app_main` 跑一遍就结束、之后全由 FreeRTOS 控制？ | 大方向对，但停的只是 **main 这一个任务**；FreeRTOS 只是调度器，业务在任务/回调/ISR 里；init 建立的**状态**是持久的 | C |
| 23 | 初始化环境类似 Linux 的 `cd` 吗？ | 不，类似 `source export.sh`（PowerShell 里 `. export.ps1`，dot-source），注入环境变量 + 改 PATH | E |
| 24 | 每次烧录会清空保存的 WiFi 吗？ | 不会。`flasher_args.json` 只写 `0x0 / 0x8000 / 0x10000`，不动 `0x9000` 的 NVS | F |
| 25 | 按 RST 和 BOOT 有什么区别？ | RST/EN 是复位；BOOT(GPIO0) 是 strapping 引脚，只在**复位瞬间**被采样决定进不进下载模式 | F |
| 26 | OTA 的原理？ | 双 app 槽 + `otadata` 选票：写另一个槽 → 改选票 → 重启 → bootloader 按选票加载 | F |
| 27 | 存储/Flash 怎么分区？分区表存在哪？ | 分区只作用于片外 SPI Flash；表本身烧在 `0x8000`，上电由 bootloader 读，RAM 里只是缓存 | F |
| 28 | OTA 是不是升级时临时「切」一块区域？ | 不是。两个槽在**编译/烧录时**由分区表划死；写的是「当前没在跑」的那个槽，写完还要改选票 + 重启 | F |
| 29 | 两个槽放什么？不是把固件重复存两遍吗？ | 是，每槽一份完整可独立启动的固件；但共享区只有一份，且 937 KB 里约 23 KB 才是自己写的代码 | F |
| 30 | ROS 接口到底长什么样？写维护文档 | `docs/ROS_INTERFACE.md` + `docs/ARCHITECTURE.md` | G |

### 1.2 按主题把知识点补完整

#### A. 硬件与驱动层

**接线链路**：`ESP32 GPIO4(TX)/GPIO5(RX)` → CAN 收发器（TJA1050 / SN65HVD230）TXD/RXD → `CANH/CANL` → ZLAC8015D。定义全在 `main/config.h`。硬件前提：驱动器 24V、总线两端 120Ω 终端、**ESP32 与驱动器共地**、波特率 500Kbps、node ID=1。

**双电机为什么用一帧**：`zlac8015d.c` 的 `motor_set_speed(l, r)` 把两个 `int16` 打包进一个 `uint32`：

```c
uint32_t sync = ((uint32_t)(uint16_t)r << 16) | (uint16_t)l;  /* 低16左轮，高16右轮 */
sdo_write_u32(0x60FF, 0x03, sync);
```

一帧同时更新两轮，避免「左轮已经加速、右轮还在旧值」造成瞬时转向。COB-ID 约定：SDO 请求 `0x600+1`、应答 `0x580+1`、心跳 `0x700+1`、NMT `0x000`。

**`phys_left()` 为什么用函数不用宏**（当时的疑惑）：
- 宏是文本替换，没有类型检查，参数有副作用时（如 `phys_left(x++)`）会重复求值；
- 函数可下断点、可单步、能被编译器做常量折叠（带 `static inline` 时零开销）；
- 更重要：后来它要被**运行时校准**（`/calib` 在线改 `inv_l/inv_r/swap`）替代，宏无法承载运行期状态；
- 结论：纯编译期常量开关适合宏，涉及运行期状态/类型/调试的逻辑用函数。最终它被 `drive_map_to_phys()` 取代，方向逻辑统一收进 `drive_map.h`。

**方向错位 90° 的推导**（本项目最值得记住的一次排错）：
两轮镜像安装 → 右轮「正电压正转」在车体上其实是后退 → 实际下发 `(L, −R)`。代入差速运动学
`v=(uL+uR)/2`、`ω=(uR−uL)/B`，得到 `v ∝ turn`、`ω ∝ −lin` —— 正好把「前进」和「转向」两根轴互换，于是「按右→前进、按前进→右转」。所以**网页方向表和 ROS 差速公式都是对的，错在物理下发层**。修复只需下发前把右轮取反，WEB/ROS 两条链路自动同时生效；并把所有方向逻辑集中到 `drive_map.h`，另提供 `/calib` 在线切换，免烧录验证。

#### B. 控制与算法

**为什么跨网络传 Twist 而不传左右轮 rpm**：`Twist` 是 ROS 生态标准（`geometry_msgs/Twist`，REP-103 右手系，`angular.z>0` 为左转），Nav2 / 仿真 / 导航栈直接产出；轮距、轮径、电机极性属于**车体参数**，应该固化在 MCU 侧。这样换车、换轮径、换驱动器时上位机一行不用改。换算在 `drive_map_ros_mix()`：
`uL = v − ω·B/2`，`uR = v + ω·B/2`，`rpm = u/(2πR)·60`。

**实时性与抗干扰的结论**：速度是连续量，用「10~20Hz 持续重发的零阶保持」而不是「按一次发一条离散命令」。好处：① 丢一两包不会失控（下一条马上补上）；② 断链必然在 350ms 内被检测到并急停；③ 不需要可靠传输的重传与拥塞控制，UDP 小包延迟抖动最小；④ 上位机退出补 `(0,0)` 主动停车。代价是无鉴权、无校验和、无乱序保护，只能在可信局域网用。

**3 秒缓起步**（`vehicle_ctrl.c` 的 `ramp_tick()`）：
- `p=(now−t0)/RAMP_UP_MS`，`out = from + (target−from)·p`；目标变化时以**当前输出**作为新 `from` 重新规划，所以中途换向/加速平滑；
- 20ms 任务算、每 `RAMP_STEP_MS=50ms` 才下发一帧 CAN（3 秒约 60 帧），避免 SDO 风暴；
- 中间帧不打日志，只在 `RAMP_START` / `RAMP_DONE` 打，防止刷屏；
- **松键、换向、急停绕过斜坡立即归零**（安全优先于舒适）；`RAMP_UP_MS=0` 可关闭；
- WEB / ROS / 摇杆共用同一套，因为三条链路都汇入 `vehicle_ctrl_submit()`。

**看门狗的三层**（容易混淆）：
| 层 | 本工程 | 作用 |
|---|---|---|
| 软件失联看门狗 | ✅ `s_cmd_us` 时间戳 + 350ms 超时 | 上位机不发指令就停车 |
| 驱动器心跳 | ✅ `0x700+node`，1500ms 超时 | 驱动器掉线就停车 |
| 硬件 WDT / IDF TWDT | ❌ 未显式启用 | 任务卡死时复位芯片 |
> 所以面试官问「看门狗」时，要说清是**通信链路的失联保护**，不是复位芯片的硬件看门狗。

#### C. 软件架构与运行机制

**跨文件调用的三步**：`.h` 里只有**声明**（原型 + 类型，没有函数体）→ 每个 `.c` 单独编译成 `.o`，调用处暂时是「未解析符号」→ 链接时归档成 `libmain.a`（跨组件则来自 `libespressif__mdns.a` 等），链接器解析。`#include "wifi_prov.h"` 是**文本级粘贴**，不把 `.c` 引进来。`REQUIRES` 负责把其它组件的头文件路径 + 静态库带进来。

**`app_main()` 的运行模型**（问得最多的一个点）：
- ESP-IDF 没有标准 C `main()`：`ROM → 二级 bootloader → cpu_start → FreeRTOS 建 main 任务 → 调 app_main()`；
- `app_main()` **只执行一次**，日志 `main_task: Returned from app_main()` 后这个任务被删除；
- 但它建立的**状态是持久的**：WiFi 寄存器/netif 对象、socket、`static` 全局变量、注册好的回调都还在；消失的只有它自己的局部栈变量；
- 之后靠四类上下文活着：常驻任务（`vehicle_ctrl`/`ros_udp`/`remote_udp`/`dns_cap`/HTTP）、回调（WiFi/IP 事件、URI handler）、ISR（TWAI 收帧）、IDF 系统任务；
- **FreeRTOS 只是调度器（排班表），不包含业务代码**。业务在一个个任务函数里；
- 因此「拉起 `remote_if`」不是加载文件，而是 `remote_if_init()` 里 `xTaskCreate(remote_udp_task, "remote_udp", 4096, NULL, 5, NULL)`；因为新任务优先级 5 > main 的 1，代码特意**先打日志再建任务**保证串口顺序；
- 禁止把 `app_main` 的局部变量地址传给任务（返回后栈销毁），本项目跨任务数据一律 `static` 全局 + `portMUX_TYPE` 自旋锁。

> 完整的任务优先级 / 栈大小表见 `ARCHITECTURE.md` 第 3 节；这些数字在面试里怎么被追问，见 `INTERVIEW_GUIDE.md` 第 3.2、4 节。

**唯一出口原则**：网页 / ROS / 摇杆谁都不直接碰 CAN，只调 `vehicle_ctrl_submit(src,l,r,tag)` 写共享静态变量，由**唯一**的 20ms `vehicle_ctrl_task` 统一做斜坡、失联急停、方向校准再下发。这是整个工程最重要的架构决策：单一写者避免总线竞争，也让安全策略只有一处。

**结果返回框为什么能自动覆盖所有来源**：所有模块状态变化都调 `sys_state_log()` → 16 条环形缓冲 → `sys_state_events_json(since,...)` → `/events?since=` → 网页 400ms 增量轮询。不需要每个接口单独记账。附带一个有趣现象：串口上偶尔出现 `#0006` 打印在 `#0005` 前面，因为**序号在临界区内分配、日志在临界区外打印**，两个任务抢串口导致短暂倒序；`/events` 按序号取，顺序仍正确。

#### D. 工程结构与构建

**`managed_components/` 的真相**：`main/idf_component.yml` 声明 `espressif/mdns: "*"`（IDF v6.1 起 mdns 不再内置）→ Component Manager 拉取到 `managed_components/espressif__mdns/` → 生成 `dependencies.lock`（1.14.1）。它的创建时间早于本项目改造，是**原工程带来的缓存**，不是谁手写的，也不是这次编译新建的；但这次编译确实用了它（`project_description.json` 指向该目录，产物 `libespressif__mdns.a` 已链接）。类比 `node_modules`：给的是源码，编译时才变 `.a`。不要手改，建议 `.gitignore`，但保留 `idf_component.yml` 与 `dependencies.lock`。

**它和 `main/` 的区别**（关键纠正）：都是 `.c` 源码、都靠 `.h` 暴露、都不是预编译二进制；区别在于
1. 组织单位：`main/` 的 11 个 `.c` 是**同一个组件**，`managed_components/` 是**另一个独立组件**（有自己的 `CMakeLists.txt`）；
2. 产物：`libmain.a` vs `libespressif__mdns.a`；
3. 接口边界：`INCLUDE_DIRS "."` 整个目录对外可见 vs `INCLUDE_DIRS "include"` 只暴露 `mdns.h`。
「放在 main 外面」是因为 IDF 规定组件目录必须与 `main` 平级（构建扫描根目录、`components/`、`managed_components/`），**不是因为不需要改**；「不要改」只是维护策略（升级会被覆盖）。

**`remote/` 与 `main/remote_if.c` 的边界**（问了三轮的那个点）：
| | `main/remote_if.c` | 根目录 `remote/` |
|---|---|---|
| 跑在哪 | 小车这块 ESP32-S3 | 另一块 ESP32（`.ino`）/ PC（`.py`） |
| 角色 | **接收端**接口 | **发送端**示例 |
| 构建 | 在 `SRCS` 里，参与 IDF 编译 | 无 `CMakeLists.txt`，`compile_commands.json` 查不到，完全不参与 |
| 内容 | UDP:9091 收包、seq 过滤、死区、提交运动层 | `joystick_sender.ino`（Arduino）、`joystick_udp_test.py` |
一发一收、两颗芯片、两套构建系统，硬合并只会让 IDF 编译失败；两者唯一的联系是 UDP 报文。`ros/` 同理。

**`remote_if` 的 `if`** = **interface**（接口层），与 `ros_if`、`wifi_prov`、`sys_state` 的命名一致，不是条件语句。

#### E. 工具链与环境

- **长命令**：VS Code 的 ESP-IDF 扩展不依赖终端环境，把 `idf.py monitor` 隐式推断的东西全显式写出来：`-p COM8`、`-b 115200`、`--toolchain-prefix xtensa-esp32s3-elf-`、`--make ...`、`--target esp32s3`、最后是 `build/esp32_wifi_connect.elf`（符号表，用来把 `0x4037b98a` 反查成源码行，对应日志里的 `Saved PC`）。不是多余，是「把封装拆开了」。
- **日志为什么长**：ROM、二级 bootloader、IDF 系统层、WiFi 驱动、我们的代码五层都在打；框架约 85 行，我们约 25 行（`[STATE]` 20 行 + `main:` 5 行）。想安静可对 `wifi`/`esp_netif_lwip` 设 `ESP_LOG_WARN`；bootloader 段只能改 menuconfig 默认日志级别。
- **初始化环境 ≈ Linux `source`，不是 `cd`**：`cd` 只改当前目录；`. 'C:\esp\v6.1\esp-idf\export.ps1'`（`.` = dot-source，等价于 `source`）向**当前 shell** 注入 `IDF_PATH`、专用 Python venv、Xtensa 工具链/cmake/ninja 的 PATH。用 `&` 直接执行会在子作用域跑，变量带不回来。
- **本机实测坑**：这套 IDF 由 EIM 安装，工具在 `C:\Espressif\tools\python\v6.1\venv`，但 `idf_tools.py` 默认去 `C:\Users\WongZhi\.espressif\python_env\...` 找。`export.ps1` 报 `Checking python dependencies ... FAILED`，直接调 `idf.py` 报找不到 venv/constraints。**结论：编译/烧录/监视优先点扩展按钮**；纯看串口可用绝对路径调 `idf_monitor.py`（命令见 `ARCHITECTURE.md` 第 9 节）。这是安装环境问题，不是工程代码问题。
- **构建缓存坑**：早期 `build/` 残留旧目录名 `esp32_wifi_connect`，`cflags/cxxflags/asmflags` 有两条 `-specs=.../picolibc.specs`，GCC 报 `attempt to rename spec 'link'...`。逐文件修补不可靠（bootloader 子构建也有旧路径），最终把旧 `build/` 改名 `build_legacy_backup/`，全新配置编译成功。

#### F. 存储、启动与 OTA

**存储层次**：分区只作用于**片外 SPI Flash**。芯片内部 ROM（出厂不可改）、SRAM/DRAM（掉电丢失）、eFuse（芯片版本/配置）都不归分区表管。Flash 不能像 RAM 直接读写：代码走 XIP（MMU 把 `0x42000020` 映射到 Flash），数据走 `spi_flash` / NVS API。

**当前分区表**（`partitions_singleapp.csv`，从 `partition-table.bin` 逐字节解出）：

| 地址 | 分区 | 大小 | 作用 |
|---|---|---|---|
| `0x0` | bootloader | 预留到 0x8000（实际 ~21KB） | 二级引导 |
| `0x8000` | partition table | 3072 B | 3 条 32B 记录 + MD5，是「地址簿」不是文件系统 |
| `0x9000` | nvs | 24 KB | WiFi 账号密码（命名空间 `wifi_prov`），掉电保留 |
| `0xF000` | phy_init | 4 KB | 射频校准数据 |
| `0x10000` | factory | 1 MB | app 镜像（当前 937,264 B） |

**分区表存在哪 / 谁读**：三种形态 —— ① 源码 `partitions_singleapp.csv`；② 编译产物 `build/partition_table/partition-table.bin`；③ 烧在 Flash `0x8000`。上电 bootloader 用 `bootloader_mmap(0x8000, 0xC00)` 读、校验 magic `0x50AA` 与 MD5；app 侧 `esp_partition_find()` 首次调用时解析进 RAM 的 `s_partition_list` 缓存。**权威副本一直在 Flash，RAM 里只是缓存**。

**烧录不清 WiFi**：`flasher_args.json` 只写 `0x0 / 0x8000 / 0x10000`，不含 `0x9000`。真正会清的只有：`erase-flash`、网页 `GET /reset`、换分区表、整包烧录别的框架、NVS 损坏时代码主动擦。日志里「未找到已存 WiFi 凭证」表示 NVS 里确实没有，不是烧录清的。

**RST vs BOOT**：RST/EN 是复位引脚；BOOT 在 ESP32-S3 上是 GPIO0，**strapping 引脚**，只在复位瞬间被采样：高/悬空 → 正常 SPI Flash 启动（日志 `boot:0x2b`），低 → UART/USB 下载模式（`waiting for download`）。单独按 BOOT 不会重启。手动进下载模式 = 按住 BOOT → 短按 RST → 松 BOOT。平时烧录不用按，是板载 DTR/RTS 自动下载电路做的（`rst:0x15 USB_UART_CHIP_RESET`）。

**OTA 完整模型**（前后问了四轮才补齐）：
- 槽是**编译/烧录时**由分区表划死的固定区域，不是升级时临时「切」出来的；
- ESP32 是 XIP，运行中的固件不能覆盖自己，所以必须写**当前没在跑**的那个槽（`esp_ota_get_next_update_partition()` 保证不等于运行分区）；`esp_ota_begin()` 第一步就是擦这个已存在的分区；
- 写完**不会自动切换**，旧固件照常跑；`esp_ota_end()` 校验后 `esp_ota_set_boot_partition()` 只改 `otadata` 里的 32B 选票，再 `esp_restart()`；
- 下次上电 bootloader 读两张选票 → 取序号大且 CRC 有效的一份 → `boot_index = ota_seq % app_count` → 从对应槽加载；
- 新固件首次启动是 `PENDING_VERIFY`，必须自检通过调 `esp_ota_mark_app_valid_cancel_rollback()` 置 `VALID`，否则回滚；
- 两个槽 A/B 乒乓轮换，没有固定的「新固件区」；`factory` 只作出厂兜底；
- 每个槽都是**完整可独立启动的固件**，确实重复存了两遍，但共享区（bootloader/表/NVS/phy/otadata）只有一份；937 KB 里自己写的 `libmain.a` 仅约 23 KB，重复的主要是 WiFi/lwIP/FreeRTOS 框架；差分 OTA 省的是**网络流量**，Flash 占用一点不减；
- 本工程**当前不支持 OTA**：`CONFIG_PARTITION_TABLE_SINGLE_APP=y`，无 `otadata`、无第二槽、回滚未开；且 Flash 声明 2MB（实测 16MB），用官方 `two_ota` 表实测在 2MB 下生成失败（需 3.1MB），16MB 下成功。改造顺序：Flash size 改 16MB → 自定义 `partitions.csv`（可用 `two_ota_large` 去掉 factory）→ 固件输入通道 → `esp_ota_*` API + 自检。**换表第一次必须整片擦除，那一次会清掉 WiFi 凭证**。

#### G. 交付文档

第 30 个问题产出了 `docs/ROS_INTERFACE.md`（224 行）与 `docs/ARCHITECTURE.md`（238 行）；本次收尾产出本文与 `docs/INTERVIEW_GUIDE.md`。四份文档都按源码逐项核对过，均未改动固件代码。

---

## 第二部分 · 工程全过程（时间线）

### 2.1 阶段划分

| 阶段 | 日期 | 需求 / 触发 | 主要改动 | 验证 |
|---|---|---|---|---|
| **0 底座** | 改造前 | 已有工程 | AP+STA 配网、captive DNS、mDNS、HTTP server、NVS 存凭证；`CMakeLists` 项目名仍是 `esp32_wifi_connect` | 原工程可编译 |
| **1 五大需求** | 11-04 | CAN 控电机／网页键盘／ROS 预留／失联停／状态打印 | 从 `esp32_motor_control/main` 移植 `config.h`/`twai_can`/`canopen`/`zlac8015d`；新增 `sys_state.c`、`vehicle_ctrl.c`、`ros_if.c`；`pages.h` 加 WASD 控制台；`web_server.c` 加 `/drive`、`/cmd_vel`、`/status` | 全量+增量编译 0 error / 0 warning，固件 923,680 B |
| **2 方向错位修复** | 11-05 | 实测「按右前进、按前进右转」 | `MOTOR_RIGHT_INVERT=1`；新增 `drive_map.h` 统一映射；`vehicle_ctrl` 改 `drive_map_to_phys()`、加运行时校准；新增 `/calib`；网页加转向强度与校准卡片；`ros_if` 改调 `drive_map_ros_mix()`；新增 `ros/cmd_vel_bridge.py` | 编译 0/0，927,712 B；`py_compile` 通过；**未上板实测** |
| **3 Twist 规范化** | 11-05 | 要求写清 ROS 发送格式注释 | `ros_if.h` 加权威格式注释；`ros_if.c` 加 `json_nested_number()` 支持标准嵌套 Twist；`cmd_vel_bridge.py` 加 `--format flat\|nested`；明确网页维持 L/R rpm 直发 | 编译 0/0，928,320 B；6 类报文解析用例全 PASS；**未上板实测** |
| **4 缓起步 / 回执 / 摇杆** | 11-05 | 3 秒渐增、结果返回框、第二块 ESP32 摇杆接口 | `vehicle_ctrl.c` 加 `ramp_tick()`；`sys_state.c` 改 16 条环形缓冲 + `events_json()`；新增 `/events`（HTTP 栈 8192→10240）、网页结果框 400ms 轮询；新增 `main/remote_if.c/h` + `remote/` 两个发送端示例 | 编译 0/0，937,264 B；Python 逐 tick 复现斜坡（0.5s≈16、1.5s=50、3s=100 rpm，松键 20ms 归零）、事件增量拉取、`py_compile`、`node --check` 校验内联 JS 全通过 |
| **5 上板日志诊断** | 11-11 | 贴出 monitor 全量启动日志 | 逐条对照代码；定位 `node is bus off` 为 **CAN 物理层无应答**（查 24V / CANH-CANL / 120Ω / 共地 / 500Kbps / node=1），网络侧全部正常；发现 Flash 2MB vs 16MB 警告、`#0006/#0005` 序号倒序 | 日志实证网络/Web/ROS/摇杆/状态打印全部就绪；电机未动 |
| **6 概念答疑** | 11-11~13 | 连续追问 app_main、组件、分区、OTA | 只读源码与二进制解析、用 `gen_esp32part.py` 实测 2MB/16MB 分区表生成；**未改任何代码** | 结论写入对话与后续文档 |
| **7 交付文档** | 11-13 | 要求维护文档 | `docs/ROS_INTERFACE.md`、`docs/ARCHITECTURE.md`、本文、`docs/INTERVIEW_GUIDE.md` | 落盘校验、编码与引用路径检查 |

### 2.2 三条贯穿始终的设计主线

1. **分层解耦**：接口层（web/ros/remote）不碰 CAN，驱动层不知道指令来源，方向映射只在 `drive_map.h` 一处。换传输只改 `*_udp_task`，换车只改 `config.h`。
2. **单一出口 + 失效安全**：所有指令汇入 `vehicle_ctrl_submit()`，唯一 20ms 任务负责斜坡、350ms 失联急停、心跳、CAN 重试；CAN 初始化放后台重试，所以没接电机也不影响网络功能。
3. **可观测性**：统一 `sys_state_log()` 打串口 + 环形缓冲 + `/events` 网页回执，一条链路同时满足调试与人机反馈。

### 2.3 固件体积演进（app 分区 1MB）

| 阶段 | 大小 | 增量来源 |
|---|---|---|
| 1 | 923,680 B | CAN 驱动 + 运动层 + ROS |
| 2 | 927,712 B | 校准、方向映射、桥接脚本（脚本不进固件） |
| 3 | 928,320 B | 嵌套 JSON 解析 |
| 4 | 937,264 B | 斜坡 + 环形缓冲 + `remote_if.c` |

> 所有版本均 ESP-IDF v6.1 编译 **0 error / 0 warning**；但**均未上板完成实车运动验证**（网络侧已由上板日志确认）。

---

## 第三部分 · 文件作用速查（最简版）

> 完整逐项说明见 `ARCHITECTURE.md` 第 7 节；这里只给「一眼看懂」的分组。

**参与 IDF 编译的只有 `main/` 这个组件**（`SRCS` 列 11 个 `.c`）：

| 层 | 文件 | 一句话 |
|---|---|---|
| 入口 | `main.c` | `app_main()`：12 步初始化，然后返回 |
| 配置 | `config.h` | 所有可调参数（引脚/波特率/阈值/斜坡/ROS 几何/端口） |
| 配置 | `drive_map.h` | 全工程唯一的方向与差速公式（header-only） |
| 横向 | `sys_state.c/.h` | 统一 `[STATE]` 打印 + 16 条环形缓冲 + 事件 JSON |
| 网络 | `wifi_prov.c/.h` | APSTA 双模、事件回调、NVS 凭证、扫描/连接 |
| 网络 | `dns_captive.c/.h` | UDP 53 强制门户 |
| 网络 | `web_server.c/.h` | 14 个 URI、状态 JSON、清凭证重启 |
| 网络 | `pages.h` | C 字符串形式的 HTML/CSS/JS（配网页 + 控制台 + 结果框） |
| 接口 | `ros_if.c/.h` | Twist 解析、UDP:9090、`ros_if_push_twist()` |
| 接口 | `remote_if.c/.h` | 摇杆轴、UDP:9091、`remote_if_push_axes()` |
| 运动 | `vehicle_ctrl.c/.h` | 唯一写 CAN 的任务：斜坡/急停/心跳/校准 |
| 驱动 | `zlac8015d.c/.h` | 驱动器 6 步初始化、双轮打包、急停 |
| 驱动 | `canopen.c/.h` | NMT、SDO 读写、心跳 |
| 驱动 | `twai_can.c/.h` | IDF v6 节点式 TWAI 封装、bus-off 恢复 |
| 构建 | `main/CMakeLists.txt`、`idf_component.yml` | `SRCS`/`INCLUDE_DIRS`/`REQUIRES`、声明 mdns 依赖 |

**根目录**：`CMakeLists.txt`（顶层 project）、`sdkconfig.defaults`（main 任务栈 8192）、`sdkconfig`/`.old`、`dependencies.lock`（mdns 1.14.1）、`.clangd`、`idf_build.log`。

**不参与本工程编译**：
- `managed_components/` — 组件管理器下载的第三方源码，**但会编译成 `.a` 链接进固件**；
- `ros/` — PC 侧 ROS↔UDP 桥接脚本；
- `remote/` — **另一块 ESP32** 的 Arduino 发送端 + PC 测试脚本；
- `docs/` — 四份维护文档；
- `build/` — 编译产物；`build_legacy_backup/` — 旧缓存备份；
- `.vscode/`、`.workbuddy/memory/` — 编辑器配置与项目工作记录。

### 最容易混淆的六组

| 容易当成一回事 | 实际区别 |
|---|---|
| `managed_components/` ↔ `main/` 里的 `.c` | 独立第三方组件 ↔ 自己写的同一组件；前者有独立 `CMakeLists.txt` 与公开 `include/` 边界 |
| 根目录 `remote/` ↔ `main/remote_if.c` | 另一块芯片的**发送端示例** ↔ 小车上的**接收端接口**；前者不编译 |
| `ros/` ↔ `main/ros_if.c` | PC 桥接脚本 ↔ 固件里的接收层；靠 UDP:9090 联系 |
| `sys_state_log()` ↔ `ESP_LOGI()` | 前者是带序号、进环形缓冲、能推给网页的业务状态；后者是 IDF 普通日志 |
| `sys_state.c` 的环形缓冲 ↔ IDF 日志缓冲 | 前者 16 条业务事件，供 `/events` 增量拉取；后者只是串口输出 |
| `build/esp32_wifi_connect.bin` ↔ `partition-table.bin` | 应用镜像（写 `0x10000`）↔ Flash 地址簿（写 `0x8000`） |

---

## 第四部分 · 踩过的坑（值得留在备忘录里）

| 坑 | 现象 | 处理 / 结论 |
|---|---|---|
| 旧 build 缓存 | `picolibc.specs` 重复加载，GCC 报 `attempt to rename spec 'link'` | 整个 `build/` 改名备份，全新配置编译；逐文件修补无效 |
| 未用 TAG 警告 | `wifi_prov.c`/`web_server.c` 编译警告 | 删掉多余的 `ESP_LOGI`，恢复 0 warning |
| 配网页挡住控制台 | 未连外部 WiFi 时 `/` 只显示配网页 | 配网页加「进入小车键盘控制台」直达 `/admin` |
| 内联 JS 不被检查 | `pages.h` 的 JS 是 C 字符串，IDF 编译不报错但浏览器会挂 | 用 Python 还原 HTML/JS 后单独 `node --check`；JS 里**只能用块注释**（相邻字符串拼接后无换行，行注释会吞掉脚本） |
| 日志缓冲溢出 | 中文按 3 字节算，`detail[192]` 易超 | 压缩文案；`/status` 缓冲 1024→1280，`/events` 控制在 4KB 内 |
| 串口序号倒序 | `#0006` 出现在 `#0005` 前 | 序号临界区内分配、打印在临界区外，多任务竞争；不是 bug，`/events` 按序号取仍正确 |
| CAN bus-off | `node is bus off` + `SDO timeout (0x6060)` 每 2s 重试 | CAN 无第二个活节点回 ACK → TEC 超 255；查电源/接线/终端电阻/共地/波特率/node ID |
| Flash 容量警告 | `Detected size(16384k) larger than ... (2048k)` | `CONFIG_ESPTOOLPY_FLASHSIZE_2MB=y` 与物理 16MB 不符；不影响运行，是接 OTA 的前提 |
| 本机 `idf.py` 不可用 | `export.ps1` 依赖检查失败、`idf.py` 不在 PATH | EIM 安装路径与 `idf_tools.py` 默认路径不匹配；用扩展按钮或绝对路径调 `idf_monitor.py` |
| clangd 旧路径 | 代码跳转/补全异常 | `.vscode/settings.json` 的 `--compile-commands-dir` 曾指向旧 `build` 路径（尚未修改，需要时再改） |

---

## 第五部分 · 还没弄清楚 / 下一步建议

**诚实边界**：截至 2026-11-13，固件**全部版本仅编译通过，未上板完成实车运动验证**；网络侧（热点、mDNS、Web、DNS、UDP 9090/9091、状态打印、READY）已由 11-11 上板日志确认正常；CAN 曾 bus-off，电机未转。对外描述时务必区分「编译通过」「网络侧实测」「实车验证」三种证据强度。

**待办按优先级**：
1. 接好 CAN 物理层，让 `motor_ready=true`，用 `/admin` 的方向校准卡片现场确认 `MOTOR_RIGHT_INVERT=1` 是否真的适用（目前是按现象推断）；
2. 实车验证 3 秒斜坡、松键急停、350ms 失联急停、ROS/摇杆链路；
3. 若要硬实时：把 CAN 下发拆成独立队列/任务，避免 SDO 同步写把急停从 350ms 拉长到约 570ms；
4. 多来源仲裁（网页/ROS/摇杆同时发时目前「最后一条生效」）；
5. UDP/HTTP 加鉴权或限制到独立热点；
6. Flash size 改 16MB → 自定义分区表 → OTA；
7. 加里程计反馈做闭环（目前是纯开环速度控制，没有编码器回读）；
8. 补单元测试 / HIL：环形缓冲、报文解析、斜坡算法可脱离硬件做自动化回归。

**建议的学习路径**（按这次提问暴露的薄弱点排序）：
`C 的声明/定义/链接与静态库` → `FreeRTOS 任务、优先级、临界区与栈` → `MCU 启动链与 Flash 分区` →
`CAN/CANopen/DS402` → `差速运动学与 ROS Twist` → `CMake/组件系统` → `实时性与失效安全设计` → `OTA 与可靠性`。

面试向的知识点梳理、项目讲法与高频追问，见 `docs/INTERVIEW_GUIDE.md`。
