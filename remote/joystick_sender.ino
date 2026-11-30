/*
 * joystick_sender.ino — 另一台 ESP32 + 双轴摇杆，作为小车遥控信号发送端
 * =====================================================================
 * 本文件是 **Arduino-ESP32 工程**，不参与本项目 ESP-IDF 编译。
 * 接收端代码见 main/remote_if.c/h，协议见 remote_if.h 头部。
 *
 * 【接线（按实际板子改 GPIO）】
 *   摇杆 VRx -> GPIO34 (ADC)      摇杆 VRy -> GPIO35 (ADC)
 *   摇杆 SW  -> GPIO32 (内部上拉，按下为低)
 *   摇杆 VCC -> 3.3V             摇杆 GND -> GND
 *
 * 【网络】发送端以 STA 身份连上小车自身的热点（默认 ESP32-Config/12345678），
 *   小车 AP 的 IP 固定为 192.168.4.1，UDP 端口 9091。
 *   若小车已连外部路由器，把 TARGET_IP 改成小车的 STA IP。
 *
 * 【报文】UDP 一包一条 JSON，20Hz 持续发：
 *   {"x":0.350,"y":0.800,"btn":0,"seq":123}
 *     x : 横轴，右为正 -1..1
 *     y : 纵轴，前为正 -1..1
 *     btn : bit0=1 表示按下急停按钮
 *     seq : 每包自增，固件用它丢弃重复/乱序包（可省略）
 *
 * 【非常重要】固件有 350ms 失联急停，所以即使摇杆不动也必须按 20Hz 重发。
 *   本 loop() 无条件每 50ms 发一包，退出/断电后小车会自动停下。
 *   只发一包（例如 --once 调试）会看到车动一下立刻停，这是预期行为。
 *
 * 【方向不对怎么办】
 *   - 前后反了 / 左右反了：改 norm() 里的取反符号，或交换 PIN_VRX/PIN_VRY。
 *   - 转向不对：改 config.h 的 MOTOR_*_INVERT / MOTOR_CHANNEL_SWAP，
 *     或在网页控制台「方向校准」里在线切换，不要改这里的协议。
 *
 * 【换成 ESP-NOW（不连 WiFi，更低延迟）】
 *   把 udp 发送部分换成 esp_now_send()，接收端把 main/remote_if.c 的
 *   remote_udp_task 换成 esp_now_register_recv_cb() 回调，回调里解析出
 *   remote_axes_t 后仍调 remote_if_push_axes(&axes, "esp-now") 即可。
 *   运动控制层、CAN 层、网页与 ROS 全都不用改。
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include <string.h>

#define AP_SSID       "ESP32-Config"
#define AP_PASS       "12345678"
#define TARGET_IP     "192.168.4.1"
#define TARGET_PORT   9091

#define PIN_VRX       34
#define PIN_VRY       35
#define PIN_BTN       32

#define SEND_HZ       20
#define DEADZONE      0.08f
#define ADC_MID_DEFAULT 2048

static int      midX = ADC_MID_DEFAULT;
static int      midY = ADC_MID_DEFAULT;
static uint32_t seq  = 0;
static WiFiUDP  udp;

/* ADC 原始值 -> 归一化 -1..+1。
 * 常见摇杆「上推 / 右推」时 ADC 变小，所以这里对读数取反。
 * 若你的模块方向相反，把 return -v 改成 return v。 */
static float norm(int raw, int mid)
{
    float v = (float)(raw - mid) / 2048.0f;
    if (v >  1.0f) v =  1.0f;
    if (v < -1.0f) v = -1.0f;
    return -v;
}

void setup()
{
    Serial.begin(115200);
    pinMode(PIN_BTN, INPUT_PULLUP);
    analogReadResolution(12);

    /* 中位校准：上电时请保持摇杆在中立位置 */
    long sx = 0, sy = 0;
    for (int i = 0; i < 64; i++) {
        sx += analogRead(PIN_VRX);
        sy += analogRead(PIN_VRY);
        delay(5);
    }
    midX = (int)(sx / 64);
    midY = (int)(sy / 64);
    Serial.printf("摇杆中位: X=%d Y=%d\n", midX, midY);

    WiFi.mode(WIFI_STA);
    WiFi.begin(AP_SSID, AP_PASS);
    while (WiFi.status() != WL_CONNECTED) {
        delay(200);
        Serial.print(".");
    }
    Serial.printf("\n已连上小车热点，本地 IP=%s\n", WiFi.localIP().toString().c_str());
    udp.begin(0);
}

void loop()
{
    float x = norm(analogRead(PIN_VRX), midX);
    float y = norm(analogRead(PIN_VRY), midY);
    if (fabsf(x) < DEADZONE) x = 0.0f;
    if (fabsf(y) < DEADZONE) y = 0.0f;

    uint8_t btn = (digitalRead(PIN_BTN) == LOW) ? 1 : 0;

    char buf[128];
    snprintf(buf, sizeof(buf),
             "{\"x\":%.3f,\"y\":%.3f,\"btn\":%u,\"seq\":%u}",
             x, y, (unsigned)btn, (unsigned)seq++);

    udp.beginPacket(TARGET_IP, TARGET_PORT);
    udp.write((const uint8_t *)buf, strlen(buf));
    udp.endPacket();

    delay(1000 / SEND_HZ);   /* 必须持续发，停发 350ms 小车即急停 */
}
