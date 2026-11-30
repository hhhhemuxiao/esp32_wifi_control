#include "zlac8015d.h"
#include "canopen.h"    /* 依赖：sdo_write_xxx / sdo_read_xxx、canopen_nmt_start、hb_xxx */
#include "config.h"     /* 依赖：MOTOR_NODE_ID、ACCEL/DECEL_TIME_MS、ENABLE_HEARTBEAT 等 */
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "zlac";

/* ---- CANopen 对象字典索引（DS402 标准 + ZLAC8015D 约定）---- */
#define OBJ_MODE        0x6060   /* 运行模式：1=位置 3=速度 4=转矩（写） */
#define OBJ_MODE_DISP   0x6061   /* 模式显示（读，确认已切换到目标模式） */
#define OBJ_CTRL        0x6040   /* 控制字（写，用于状态机切换/使能/清故障） */
#define OBJ_STATUS      0x6041   /* 状态字（读） */
#define OBJ_TGT_SPEED   0x60FF   /* 目标速度（sub03=同步对象，低16=左 高16=右） */
#define OBJ_ACC         0x6083   /* 加速时间（sub01=左 sub02=右） */
#define OBJ_DEC         0x6084   /* 减速时间（sub01=左 sub02=右） */
#define OBJ_ACT_SPEED   0x606C   /* 实际速度（sub03 同步对象，低16=左 高16=右） */
#define OBJ_FAULT       0x603F   /* 故障码（0x0000 表示无故障） */
#define OBJ_HB          0x1017   /* 心跳生产间隔（单位 0.5ms） */

#define SPEED_LIMIT     1000     /* 目标速度上下限 r/min（与驱动器规格一致） */

/* 简单的毫秒延时封装（FreeRTOS 任务延时）。 */
static void delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* 内部封装：写控制字 6040h sub0（16 位）。状态机切换/使能/停/清故障都走它。 */
static bool ctrl_write(uint8_t node, uint16_t value)
{
    return sdo_write_u16(node, OBJ_CTRL, 0, value);
}

/* ============ motor_init：驱动器上电/复位后的一次性初始化 ============
   顺序严格遵循 DS402 状态机：
     NMT 启动 → 设速度模式 → 设加/减速时间 → 使能序列(06→07→0F) → (心跳) → 确认模式
   任一步失败立即返回 false，由 main 的retry循环处理。 */
bool motor_init(uint8_t node)
{
    ESP_LOGI(TAG, "init node=%d ...", node);

    /* 1) NMT 启动：广播让节点进入“操作状态”，激活 PDO。 */
    if (!canopen_nmt_start(node)) {
        ESP_LOGE(TAG, "NMT start failed");
        return false;
    }
    ESP_LOGI(TAG, "[step 1/6] NMT started");
    delay_ms(50);   /* 给驱动器一点时间进入操作状态 */

    /* 2) 设速度模式：写 6060h=3（1=位置 3=速度 4=转矩）。 */
    if (!sdo_write_u8(node, OBJ_MODE, 0, 3)) {
        ESP_LOGE(TAG, "set speed mode failed");
        return false;
    }
    ESP_LOGI(TAG, "[step 2/6] speed mode (3) set");

    /* 3) 设加/减速时间：6083h/6084h，sub01=左轮 sub02=右轮（单位 ms）。 */
    if (!sdo_write_u32(node, OBJ_ACC, 1, ACCEL_TIME_MS) ||
        !sdo_write_u32(node, OBJ_ACC, 2, ACCEL_TIME_MS) ||
        !sdo_write_u32(node, OBJ_DEC, 1, DECEL_TIME_MS) ||
        !sdo_write_u32(node, OBJ_DEC, 2, DECEL_TIME_MS)) {
        ESP_LOGE(TAG, "set accel/decel failed");
        return false;
    }
    ESP_LOGI(TAG, "[step 3/6] accel/decel set");

    /* 4) 使能序列：控制字 06→07→0F，对应状态机 shutdown→switch on→enable。
          每步之间加 20ms 等待，确保驱动器完成状态切换。 */
    if (!ctrl_write(node, 0x0006)) { ESP_LOGE(TAG, "enable step1 failed"); return false; }
    delay_ms(20);
    if (!ctrl_write(node, 0x0007)) { ESP_LOGE(TAG, "enable step2 failed"); return false; }
    delay_ms(20);
    if (!ctrl_write(node, 0x000F)) { ESP_LOGE(TAG, "enable step3 failed"); return false; }
    delay_ms(20);
    ESP_LOGI(TAG, "[step 4/6] driver enabled (06->07->0F)");

    /* 5) 开启心跳监控（可选，由 config.h 的 ENABLE_HEARTBEAT 控制）。
          写 1017h = 间隔(0.5ms单位)，例如 500ms → 1000。 */
#if ENABLE_HEARTBEAT
    if (!sdo_write_u16(node, OBJ_HB, 0,
                       (uint16_t)(HEARTBEAT_INTERVAL_MS * 2))) {   /* 0.5ms 单位 */
        ESP_LOGW(TAG, "set heartbeat failed (non-fatal)");
    } else {
        ESP_LOGI(TAG, "[step 5/6] heartbeat configured");
    }
#endif

    /* 6) 确认模式：读 6061h 模式显示，应为 3（速度模式）。仅是验证，不致命。 */
    uint16_t mode_disp = 0;
    if (sdo_read_u16(node, OBJ_MODE_DISP, 0, &mode_disp)) {
        ESP_LOGI(TAG, "[step 6/6] mode display = %d (expect 3)", mode_disp & 0xFF);
    }

    ESP_LOGI(TAG, "motor enabled");
    return true;
}

/* ============ motor_set_speed：设置左右轮目标速度（r/min） ============ */
bool motor_set_speed(int16_t left_rpm, int16_t right_rpm)
{
    uint8_t node = MOTOR_NODE_ID;

    /* 钳位到 ±1000 r/min，防止越界写坏驱动器。 */
    if (left_rpm  >  SPEED_LIMIT) left_rpm  =  SPEED_LIMIT;
    if (left_rpm  < -SPEED_LIMIT) left_rpm  = -SPEED_LIMIT;
    if (right_rpm >  SPEED_LIMIT) right_rpm =  SPEED_LIMIT;
    if (right_rpm < -SPEED_LIMIT) right_rpm = -SPEED_LIMIT;

    /* 60FFh sub03 是“同步目标速度”对象：把一个 I32 一次写给左右两轮，
       低 16 位 = 左轮，高 16 位 = 右轮。单位 r/min。 */
    int32_t sync = ((int32_t)right_rpm << 16) | ((uint16_t)left_rpm);
    return sdo_write_u32(node, OBJ_TGT_SPEED, 3, (uint32_t)sync);
}

/* 停机：控制字 0x06（shutdown）。注意这会退出“操作使能”，
   之后想再转需重跑 06→07→0F，故 demo 里不用它，只用 set_speed(0,0)。 */
bool motor_stop(uint8_t node)
{
    return ctrl_write(node, 0x0006);
}

/* 急停：控制字 0x02（quick stop），停止但保持使能；用 motor_release_estop 解除。 */
bool motor_estop(uint8_t node)
{
    return ctrl_write(node, 0x0002);
}

/* 解除急停：控制字 0x0F（重新 enable）。 */
bool motor_release_estop(uint8_t node)
{
    return ctrl_write(node, 0x000F);
}

/* 清除故障：控制字 0x80。驱动器报警/故障后需要先清故障再使能。 */
bool motor_clear_fault(uint8_t node)
{
    return ctrl_write(node, 0x0080);
}

/* 读状态字 6041h（可用于判断“操作使能/报警/故障”等位）。 */
bool motor_read_status(uint8_t node, uint16_t *status_word)
{
    return sdo_read_u16(node, OBJ_STATUS, 0, status_word);
}

/* 读故障码 603Fh（0x0000 表示无故障）。 */
bool motor_read_fault(uint8_t node, uint16_t *fault)
{
    return sdo_read_u16(node, OBJ_FAULT, 0, fault);
}

/* 读实际速度 606Ch sub03（同步对象，低16=左 高16=右）。
   按手册单位 0.1 r/min，这里返回原始 int16，换算交给调用方。 */
bool motor_read_speed(uint8_t node, int16_t *left_rpm_raw, int16_t *right_rpm_raw)
{
    uint32_t v = 0;
    if (!sdo_read_u32(node, OBJ_ACT_SPEED, 3, &v)) {
        return false;
    }
    *left_rpm_raw  = (int16_t)(v & 0xFFFF);          /* 低 16 位 → 左轮 */
    *right_rpm_raw = (int16_t)((v >> 16) & 0xFFFF);  /* 高 16 位 → 右轮 */
    return true;
}
