# BR 上下位机 USART2 协议 v1

接收方为 BR STM32 固件组。上位机实现见 [uart.py](../src/br_bringup/br_bringup/uart.py)、[速度编码](../src/br_bringup/br_bringup/wire.py)、[状态解码](../src/br_bringup/br_bringup/drive_link.py)。[操作手册](../order.md) 附录 A.2 给出启动顺序。

**联调状态**　[BR 1ffffd3](https://github.com/wang1024914/BR/tree/1ffffd3b934eff068c3e6378975c2a622f61349f) 已初始化 USART2，未实现本协议。下文为待双方验收的接口。上位机用 PTY 和本地旧版 Test/Mecanum C 模拟器验证了 21/22，机构扩展仅用模拟报文验证。未烧录、未接电机，禁止将模拟 PASS 视为实车许可。

## 1　物理层和方向

- [usart.c](https://github.com/wang1024914/BR/blob/1ffffd3b/Core/Src/usart.c#L124) 中 huart2 异步 115200 bit/s、8 数据位、无校验、1 停止位、无流控。PA2 TX → 适配器 RX，PA3 RX ← 适配器 TX。先查原理图和板端引出，确认是兼容的逻辑电平及共地方式。不要接 RS-232 电平或用适配器给控制板反向供电。USART1 保留调试，USART2 禁止混入 printf。
- STM32 建议 DMA 环形接收 + IDLE/半满/满事件，需自行配置 DMA、IRQ 和 H7 缓存一致性。中断只推进写指针，任务消费字节流。处理环回、溢出和 UART 错误。IDLE 不能当帧尾。TX 用独立缓冲，DMA 完成前不重用。
- 上位机目标周期 20 ms，每次只允许一个未完成请求。每条 0x21 都需回同序号 0x22，含失能和故障。可先发一条同序号 0x23。17+33 字节占线约 4.34 ms，加 12 字节约 5.38 ms。建议整轮小于 20 ms，主机从发送开始最多等 40 ms，超时退出。故障或慢响应会降低实际频率，不排队补发。

## 2　公共封包

所有偏移从 0 开始，十六进制表示类型和字节。整数小端，i16 为二补码。按字段读写，避免直接映射有对齐填充的结构体。

|偏移|内容|
|---|---|
|0、1|固定 A5 5A|
|2|u8 载荷长度 N，仅计数据区|
|3|u8 类型|
|4 至 3+N|载荷|
|4+N、5+N|CRC 低、高字节，总长 N+6|

CRC-16/CCITT-FALSE，初值 FFFF，多项式 1021，不反射，末异或 0000。覆盖 LEN、TYPE 和载荷，不含帧头及 CRC。ASCII 123456789 应得 29B1。参考实现如下。

```c
#include <stdint.h>
static uint16_t br_crc(const uint8_t *p, unsigned n) {
    uint16_t c = 0xffff;
    while (n--) {
        c ^= (uint16_t)*p++ << 8;
        for (unsigned k = 0; k < 8; ++k)
            c = (uint16_t)((c << 1) ^ ((c & 0x8000) ? 0x1021 : 0));
    }
    return c;
}
// br_crc(packet + 2, packet[2] + 2) 仅在长度合法且收齐后调用
```

接收时扫描帧头，检查类型和长度配对，半包保留，粘包循环处理。错头、错长度、坏 CRC 时移一字节重新同步，保留末尾单个 A5。无效命令不能更新控制量或续期。RX 溢出或 UART 硬件错误立刻撤销自主授权并清空残帧。

## 3　上位机 → BR，0x21，N=11，总长 17

|偏移|类型|意义|
|---|---|---|
|4|u16|seq，进程首次为 1，每帧递增，65535 后为 0|
|6|i16|vx，mm/s，车头前正|
|8|i16|vy，mm/s，向左正|
|10|i16|wz，mrad/s，俯视逆时针正|
|12|u8|0 失能，1 请求自主行走，其他值非法|
|13|u16|TTL 毫秒，本版固定 150|
|15|u16|CRC|

ROS 输入为车身 base_link 的 Twist，m/s 和 rad/s。按 BR board_config.h 当前三轴上限 1.2、1.2、2.0 取共同缩放系数保持比例，再乘 1000 四舍到最近整数。下位机独立拒绝越界、非法使能、错误 TTL 或失能带非零速度。零速度主机统一发失能。轮速饱和、电流和加速度限制仍由固件负责。

**接入位置**　[Chassis_Control_Update](https://github.com/wang1024914/BR/blob/1ffffd3b/User/Control/Chassis/chassis_control.c) 在 Mecanum_Solve 前仲裁。传入 vx、vy 原整数 mm/s，wz 除以 1000 转 rad/s。现有 Chassis_AutoDrive 只供爬楼纵向控制，不能拿它接三轴。轮序 LF/RF/LB/RB，轮向、O 型安装符号、轮距、减速比和 PID 在下位机处理一次。保留 CAN2 ID 4～7 及现有七电机集中发送，串口任务不得直接另发 CAN 电流。

## 4　BR → 上位机，0x22，N=27，总长 33

|偏移|类型|意义|
|---|---|---|
|4|u16|对应命令 seq，不能用独立计数器|
|6|u8|state，见下表|
|7|u8|flags，bit0 轮速限幅、bit1 加速度限幅、bit2 电流限幅，其余 0|
|8|u8|bad_wheels，bit0～3 依次左前、右前、左后、右后，其余 0|
|9、11、13、15|4 × i16|同轮序目标电机转子 rpm，带方向|
|17、19、21、23|4 × i16|实测转子 rpm，停车允许滞后|
|25、27、29|3 × i16|反馈轮速解算的 vx、vy、wz，单位及方向同命令|
|31|u16|CRC|

|值（十进制）|状态及处理|
|---|---|
|0 OFF|人工模式、接管、爬楼占用或未授权，自主禁止|
|1 READY|失能零帧已处理，可接受下一帧，目标转速为零，不代表物理停稳|
|2 RUNNING|本次自主请求已进入控制周期|
|3 NO_LINK、4 EXPIRED、5 INVALID_FRAME|链路故障、过期、非法命令|
|6 FEEDBACK、7 OVERHEAT、8 CAN_ERROR|轮反馈、过温、总线故障|
|9 BAD_CONFIG、10 NEED_ZERO、11 TIMING、12 GYRO|配置、待零帧、调度、陀螺仪故障|

完成控制仲裁后原子快照再回传，禁止先无条件回 RUNNING。主机仅接受当前 seq，零帧期望 READY、非零期望 RUNNING，异常轮或不符时发失能并结束。CRC 错和旧 ACK 丢弃，窗口内没有有效 ACK 则超时。状态发布到 /br/serial/status，std_msgs/String JSON，twist 换回 SI，轮速不作为 SLAM 真值。

## 5　可选机构状态 0x23，N=6，总长 12

同一请求下必须在 0x22 之前发送。偏移 4 为 u16 seq，6/7/8/9 为 u8 lift、claw、climb、faults，10 为 CRC。lift 和 claw 指天空升降、天空夹爪，取值 0 未知、1 空闲、2 动作中、3 到位。climb 为 0 未知、1 未接管、2 接管。faults 位 0～3 表示天空升降、天空夹爪、爬楼、底盘升降故障，其余留零。任一故障或爬楼接管触发主机退出。缺帧时 mechanism 为 null，不能据此推断到位。无论是否发送扩展，接管或不允许自主时必须在本机切断自主并用 0x22 报告。v1 不下发机构动作。

## 6　状态机与时序

1. 上电默认禁止自主。急停、遥控掉线、车轮反馈异常及硬件限位优先。保留已有遥控 100 ms、单轮反馈 10 ms 保护。遥控手有权立即撤销自主。爬楼与自主互斥，切换清空旧命令。失能帧仅撤销串口驱动，不能覆盖人工接管或替代急停。
2. 物理开关允许、遥控在线、全部联锁正常后，接受合法失能零帧建立会话，返回 READY。首次非零帧拒绝并报 NEED_ZERO。只在自主模式启用串口输入。命令和接收时间一起交给控制任务，禁止三轴跨帧混用。
3. 同会话 d=(uint16_t)(seq-last)，仅 1～32767 是新帧。重复、倒序不续期。合法失能始终允许停车。看门狗用本地单调毫秒计数无符号相减，距最后有效新帧达到 150 ms 立即停驱，清目标、电流及 PID，撤销会话。断链重启需人工重新授权并以零帧重新建立序号基准。禁用旧缓存重放。
4. 主机以 DDS 源时间检查速度年龄，使用本机时钟，非零指令超过 100 ms 未更新即锁停退出。正常零指令可持续等待。异常退出尽力发失能，拔线、断电或进程被杀只能依赖下位机。150 ms 从最后有效串口接收算，不等于上游故障到机械停稳时间。CRC 不提供身份认证，隔离 ROS 域和调试发布者。

## 7　对拍和验收

```text
失能 seq=1
A5 5A 0B 21 01 00 00 00 00 00 00 00 00 96 00 22 EB
READY seq=1，无限幅，全零
A5 5A 1B 22 01 00 01 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 CB 29
运动 seq=2，+250、-100、+200
A5 5A 0B 21 02 00 FA 00 9C FF C8 00 01 96 00 DA F4
```

```bash
cd ~/up_ws
source env.sh
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=191
./run.sh link
python3 -m pytest -q tests/test_uart.py
python3 tests/uart_ros.py
# 仅本机装有旧版 BR-main/Test/Mecanum 时可选
python3 tests/uart_ros.py --c
```

固件组先禁用动力，用逻辑分析仪验证样例和 50 Hz 时序。分字节、连发、破坏 CRC、跨 65535、旧帧重放、串口重启均须测试。再架空逐轴检查方向和四轮反馈，分别模拟单轮掉线、拔串口、停止 ROS、爬楼抢占、遥控接管及急停。记录最后合法帧、撤销自主、电流清零、车轮停稳四个时刻。恢复时不得自动续跑。双方确认后才能低速落地。

### 最新 BR 麦轮解算复核

本机执行 `python3 tests/uart_mecanum.py ~/br_ws/BR-1ffffd3`，其他同学将最后的目录换成 BR 检出路径。该程序以 Python 参考接收器解包，直接编译 BR 的 mecanum.c。按 1ffffd3 的 board_config.c 测试轴距 340、轮距 408 mm，非实测。样例 seq=2 应得到四轮线速度 275.2、224.8、75.2、424.8 mm/s。仅验单位、轴和顺序，未运行 STM32 的中断、PID 或 CAN。若后续修改底盘运动学，双方同步复核此用例。
