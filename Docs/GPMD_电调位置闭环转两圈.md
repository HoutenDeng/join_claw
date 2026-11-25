# GPMD 电调：位置闭环转固定两圈

> 依据源码：`GPMD_Code/APP/APP/position_control.{hpp,cpp}`、`uart_com.cpp`、`fdcan_com.cpp`、`encoder.cpp`、`motor.cpp`、`motor.hpp`
> 配套驱动：`UserCode/gpmd/gpmd_esc.hpp` + `UserCode/gpmd/gpmd_esc.cpp`（命名空间 `gpmd`，根 `CMakeLists.txt` 的 `GLOB_RECURSE "UserCode/*.*"` 会自动收集，不需要改构建文件）

## 0. 先说结论

- 位置闭环**已经在电调固件里**（位置环 → 速度环 → dq 电流环，20 kHz，`system_sample_time = 50 µs`），你不用自己写 FOC，只要给目标。
- 位置量的单位是**累计机械角度，单位 度（deg）**，参考系是电调初始化时刻的编码器位置（`mechanical_total_angle` 上电清零后一直累加，不折返）。
- 所以"固定转两圈" = **目标 = 当前累计角度 + 720.0**（反向就 −720.0）。它不是"相对多少度"的增量指令，直接发 `720` 只在当前正好是 0° 时才等于两圈。
- 两条控制通道都支持位置模式：**UART4 文本协议（460800 8N1 CRLF）** 和 **FDCAN（CAN FD，仲裁 1 Mbps / 数据 2 Mbps）**。

## 1. 接线与上电

| 项目 | 要求 |
| --- | --- |
| 电源 | 按电调与电机额定母线电压供电，先限流；母线采样参与电压限幅 |
| 编码器 | AS5600 / MT6701(IIC/SPI) / AS5047P，型号必须与设备内 `encoder config` 一致，否则上电即无反馈 |
| 串口 | UART4（电调侧 **PC10 = TX / PC11 = RX**），**460800**、8N1、无流控、命令以 `\r\n` 结尾 |
| CAN | FDCAN1（电调侧 **PA11 = RX / PA12 = TX**），标准 11 位 ID = 电机 ID（`config_id`，范围 0~2047，**出厂默认 0**），**CAN FD + BRS**，请求固定 8 字节，响应固定 16 字节 |

上电后 `init()` 里先 `HAL_Delay(1000)`，随后进入 `Ready`；`state` 变化会主动通过串口上报一行 `state Ready\r\n`。

## 2. 最快验证路径（先用上位机，别急着写代码）

1. 装 `GPMD_Assistant/artifacts/windows-x64/GPMD-Assistant-Setup-win-x64.exe`（或解压 zip 直接跑 `GPMD.Assistant.Desktop.exe`）。
2. 串口 460800 连接，`get_config` 读一遍配置，确认：
   - `encoder pole_pairs=… direction=… offset=… type=…` 与实机一致；
   - `current_pi`、`speed_pi` 不是 0（**没做过完整校准就是 0，位置环会直接进不去**）。
3. 没校准过就先点"校准"（会把 `rs/ld/lq`、`current_pi`、`speed_pi` 写进 Flash，全程电机会正反转，务必架空）。
4. 切到 `position` 波形，先用小角度（例如 `30`）确认方向与跟随正常。
5. 再发"当前角度 + 720"的目标，看 `position:<ref>,<fdb>` 两条曲线收敛。

## 3. 写代码：两种通道

### 3.1 UART4 文本协议（推荐先用它调通）

命令（大小写敏感，参数多余会返回 `error parameter`）：

| 发送 | 含义 | 正常返回 |
| --- | --- | --- |
| `get_config\r\n` | 读全部配置 | 多行配置 + `ok\r\n` |
| `set_position 720.000\r\n` | 绝对位置目标（deg），顺带进入位置模式 | `ok\r\n` |
| `get_position\r\n` | 打开 1 kHz 回传 | 持续 `position:<ref>,<fdb>\r\n` |
| `get_none\r\n` | 关回传 | 无 |
| `stop\r\n` | 退出当前控制、关输出 | `ok\r\n` |
| `clear_fault\r\n` | 仅 Fault 状态可用 | `ok\r\n` |
| `config_position_pid kp ki kd outmax\r\n` | 位置环参数，**写 Flash**，仅 Ready 可发 | `ok\r\n` |

`set_position` 的返回含义：
- `ok` → 已进入/保持在 `PositionControl`；
- `error state` → 当前不是 Ready/电流/速度/位置状态（比如正在校准或 Fault）；
- `error internal` → 进不去位置环：没有编码器、母线电压无效，或 `position_pid`/`speed_pi`/`current_pi` 里有非正数（最常见就是**没校准**）；
- `error parameter` → 数值非法。

### 3.2 FDCAN（机器人主控直连时用）

请求 8 字节，`ID = 电机 ID`：

```
byte0      : 2   （2 = Position；1 = Stop；3 = Speed；4 = Current）
byte1..4   : 目标角度，大端 float32，单位 deg
byte5..7   : 0
```

响应 16 字节（同一个 ID）：

```
byte0      : 当前模式（5 = Fault）
byte1..4   : 机械速度 rpm      （大端 float32）
byte5..8   : 累计位置 deg      （大端 float32）
byte9..12  : q 轴电流 A        （大端 float32）
byte13..15 : 保留
```

对应你现在的 `join_claw` 工程（`Core/Src/fdcan.c`）：FDCAN1/2/3 都是 `FDCAN_FRAME_FD_BRS`，`NominalPrescaler=2, Seg1=41, Seg2=13` → **仲裁段 1 Mbps**（与电调一致）；但 `DataPrescaler=2, Seg1=7, Seg2=3` → 数据段 **5 Mbps**，**和电调要求的 2 Mbps 不匹配，会通信失败**。按 PLL1Q = 550/5 = 110 MHz 算，改成 2 Mbps（两种等效写法，推荐第一种，`DataPrescaler = 1` 时驱动里 TDC 发送延迟补偿才允许打开）：

```c
/* 方案 A（推荐）：与仲裁段共用 55 tq，DataPrescaler = 1，TDC 可用 */
hfdcan1.Init.DataPrescaler      = 1;    /* 110 MHz / (1 × 55 tq) = 2 Mbps */
hfdcan1.Init.DataTimeSeg1       = 41;
hfdcan1.Init.DataTimeSeg2       = 13;
hfdcan1.Init.DataSyncJumpWidth  = 13;

/* 方案 B：11 tq × 5 分频，同样是 2 Mbps，但此时 TDC 必须保持关闭 */
// hfdcan1.Init.DataPrescaler = 5; DataTimeSeg1 = 7; DataTimeSeg2 = 3; DataSyncJumpWidth = 3;
```

（若你实际 HSE/时钟不同，按 `f_fdcan / (DataPrescaler × (1+Seg1+Seg2)) = 2 MHz` 反算。`Modules/BasicComponents/bsp/can_driver2` 的 `configure_tx_delay_compensation()` 也明确只在 `DataPrescaler` 为 1/2 时允许启用，所以方案 A 更省事。）

发送直接走现有的 `bsp::can::Can` 即可，不用碰 HAL：

```cpp
bsp::can::FrameView frame{};
frame.header.id              = ESC_ID;
frame.header.id_type         = bsp::can::IdType::Standard;
frame.header.format          = bsp::can::FrameFormat::Fd;
frame.header.type            = bsp::can::FrameType::Data;
frame.header.bit_rate_switch = true;
frame.data                    = std::span<const std::uint8_t>(payload, 8);
can_bus.send(frame);   // 返回 Submitted/Queued 表示已受理
```

发送时注意四个细节：
1. `FDFormat = FDCAN_FD_CAN`、`BitRateSwitch = FDCAN_BRS_ON`、`DataLength = FDCAN_DLC_BYTES_8`——电调只接受 **恰好 8 字节**的请求帧；
2. ID 必须等于电机的 `config_id`（默认 **0**，建议先 `config_id 1` 之类改成非 0，避免和总线上其他设备撞）；
3. 电调的请求只有一个**单槽缓存**，主循环没处理完之前新到的帧会被直接丢弃——所以不要靠"发得密"来保证生效，按 1~5 ms 周期重发同一个目标，或在目标变化时发一次并检查响应模式即可；
4. **必须及时把响应读走**。电调的 CAN 发送 FIFO/Queue 只有 **3 个元素**（`SRAMCAN_TFQ_NBR = 3`，编译期固定），塞满后 `response_pending` 会一直卡住主循环里的请求处理，表现就是"发目标没反应"。主循环里持续 `HAL_FDCAN_GetRxMessage(..., FDCAN_RX_FIFO0, ...)` 收走响应即可。

## 4. "正好转两圈"的正确写法

驱动在 `UserCode/gpmd/`（`gpmd_esc.hpp` + `gpmd_esc.cpp`，命名空间 `gpmd`）：`gpmd::Move` 负责锁存目标、按周期重发、判定到位/超时/故障；`gpmd::build_position_request` 负责组 8 字节帧。根 `CMakeLists.txt` 里 `GLOB_RECURSE "UserCode/*.*"` 已经会把它收进编译，不用改构建文件；但该 GLOB 没有 `CONFIGURE_DEPENDS`，**新加文件后要重新跑一次 CMake configure**（IDE 里 reload 一下 CMake 工程）才会真正参与编译。

```cpp
#include "gpmd/gpmd_esc.hpp"

gpmd::Move     two_turns;   // 动作状态机
gpmd::Feedback latest{};    // 最近一帧反馈

/* A. 收帧（CAN 接收处理里；length 必须是 HAL_FDCAN_DLC2Bytes 换算出的字节数） */
void on_esc_frame(const std::uint8_t* data, std::size_t length)
{
    (void)gpmd::parse_feedback({data, length}, latest);
}

/* B. 动作开始：只在这里锁存一次目标 */
two_turns.start(latest.position_deg, +2.0f, HAL_GetTick());   // 反向就 -2.0f

/* C. 周期推进（例如 1 ms 任务） */
if (two_turns.poll(latest, HAL_GetTick()) == gpmd::Action::SendTarget) {
    std::uint8_t payload[gpmd::kRequestBytes];
    gpmd::build_position_request(payload, two_turns.target_deg());

    bsp::can::FrameView frame{};
    frame.header.id              = ESC_ID;                       // = 电调 config_id
    frame.header.id_type         = bsp::can::IdType::Standard;
    frame.header.format          = bsp::can::FrameFormat::Fd;
    frame.header.type            = bsp::can::FrameType::Data;
    frame.header.bit_rate_switch = true;
    frame.data                   = std::span<const std::uint8_t>(payload, gpmd::kRequestBytes);
    can_bus.send(frame);
}

/* D. 结果 */
switch (two_turns.status()) {
    case gpmd::MoveStatus::Arrived: /* 到位；要松力矩就在这里发送 stop 帧 */ break;
    case gpmd::MoveStatus::Timeout: /* 机械卡死 / outmax 太小 / 负载超能力 */  break;
    case gpmd::MoveStatus::Fault:   /* 过流或编码器故障 */                    break;
    default: break;
}
```

`gpmd::Move::config()` 可改 `resend_period_ms`（默认 2 ms）、`timeout_ms`（默认 3000 ms）、`tolerance_deg`（默认 1°）。

UART 版（`format_set_position()` 负责拼 `set_position <deg>\r\n`，同样先取当前反馈）：

```cpp
char buf[48];
const std::size_t n = gpmd::format_set_position(
        buf, sizeof buf, gpmd::target_turns(latest.position_deg, +2.0f));
HAL_UART_Transmit(&huart4, reinterpret_cast<std::uint8_t*>(buf),
                  static_cast<std::uint16_t>(n), 20);
```

到位后如果机构不自锁、不需要持续出力，发 `stop`（CAN：`gpmd::build_stop_request()`；UART：`gpmd::format_stop()`）再松力矩，避免长时间堵转发热。

> ⚠️ **目标要锁存**：`two_turns.start()` 只在动作开始调用一次。如果每毫秒都用最新反馈重算 `当前 + 720` 再发出去，目标会随反馈一起往前跑，电机就变成匀速正转（而且永远到不了"到位"），这是做增量式两圈动作最常见的写法错误。

## 5. 参数与整定（这一步决定会不会撞）

默认值（`motor.hpp`）：`position_kp=3.0, ki=3.0, kd=0.0, outputmax=2000 rpm`，速度环输出上限（即 q 轴电流上限）默认 **2.0 A**，单相过流保护 **20 A**。

注意这个 PID 是**增量式**（`focmath.cpp`：`Δout = kp·Δe + kd·Δ²e + ki·Ts·e`，20 kHz 下 `Ts=50 µs`）：

- 720° 阶跃时 `kp·Δe = 3 × 720 = 2160 rpm`，直接撞到 `outputmax` 上限——默认 2000 rpm 对两圈位移非常猛（约 60 ms 转完），机械和电流冲击都大；
- 真机第一次一定先把 `outmax` 压小：`config_position_pid 3 3 0 150`（150 rpm，两圈约 0.8 s），确认方向、限位、负载都正常后再往上加；
- 想更"硬"（抗负载扰动、静态误差小）就加 `kp`；有超调/振荡再加 `kd`（`kd` 放大会放大编码器噪声，AS5600 12 位量化只有 0.088°/LSB，`kd` 慎用）；
- `ki` 在增量式结构里就是稳态误差消除项，受 `outmax` 条件积分约束；官方示例给的是 `3 15 0 2000`，先用默认 3 看响应，欠阻尼再往 15 方向加；
- 承载能力瓶颈通常在速度环 `config_speed_pi kp ki outmax`（`outmax` 单位是 **A**），默认 2 A 对带减速器的大负载可能不够，会表现为"到了但顶不住、被负载推走"。

## 6. 必坑清单

1. **没校准 → 位置环进不去**。`position_control_t::enter()` 要求 `position_pid`、`speed_pi`、`current_pi` 全部为正，而 `current_pi` 是校准算出来的；表现为 `set_position` 回 `error internal`。
2. **`set_position` 是绝对量**。同一目标连发两次，第二次不动（已经在目标上）；连续两圈要用"当前 + 720"累加，`set_position 720` 只在零点时等于两圈。
3. **断电位置记忆丢失**。`mechanical_total_angle` 上电由编码器单圈绝对角重新起算为 0，所以"两圈"永远是相对本次上电的零点；要绝对机构零位得靠外部寻零开关。
4. **单位**。位置/角度是 deg；速度是 rpm；速度环 `outmax` 是 A；电压限幅是 `母线/√3`。别把 rad 和 deg 混了（源码里 `total_angle` 是 rad，协议层已经乘了 57.2958）。
5. **位置环会自己退出**。`update()` 里一旦 `i_valid` 或 `encoder_valid` 为假就 `exit()` 回 Ready 并撤电压——编码器 I2C 偶发错误、母线掉电都会掉力矩，务必在 `state` 行/响应里监视。
6. **Fault 只能显式清除**：`clear_fault`，且在 Fault 下其他命令一律 `error state`。
7. **CAN 数据段必须是 2 Mbps**，请求必须恰好 8 字节，且主机要持续收响应（见 3.2）。
8. **`config_*` 类命令会写 Flash**，且多数只在 Ready 可发；别在主循环里高频发。
9. 减速器场景：这里 720° 是**电机轴（编码器）**机械角，输出轴角度要除以减速比。
10. 精度上限由编码器决定：AS5600 12 位 ≈ 0.09°，AS5047P 14 位 ≈ 0.02°；再叠加齿隙和连杆柔性，"两圈"实际重复精度按机构另算。
11. **1 kHz 回传很占带宽**。`position:` 一帧约 30 字节，460800 下每秒只能发约 46 KB，回传已接近跑满；这时再频繁发命令容易撞上 128 字节的接收环形缓冲溢出（溢出后整段丢弃）。做法：调参时先 `get_none`，再发命令，最后重新 `get_position`；或者干脆走 CAN 拿反馈。

## 7. 验证确实转了两圈

- 串口：`get_position` 看 `position:<ref>,<fdb>`，`fdb - 起始fdb ≈ 720.000`；
- CAN：响应 `byte5..8` 的 float 差值 ≈ 720.000；
- 机械：在联轴器/输出轴贴标记，或加一个零位开关做外部复核（推荐，能发现编码器方向 `direction` 配反、`pole_pairs` 错这类问题）。

## 8. 最小上电时序（照抄）

```
上电 → 等 1 s → 收 "state Ready"
     → "get_config"          检查 encoder / current_pi / speed_pi
     → "config_position_pid 3 3 0 150"    （首次保守限速）
     → "get_position"        取当前反馈作为零点参考
     → "set_position <cur+720.000>"
     → 观察 position 曲线收敛到目标 ±1°
     → "stop"                 （需要保持力矩就别发）
```

任何一步出现 `error state`，先查 `state` 行当前处于什么状态；出现 `error internal`，先回第 6 节第 1 条。

## 9. 参考与自查

电调仓库内的原始文档（比本文更全，冲突时以它们和源码为准）：

- `GPMD_Code/APP/Doc/UART指令文档.md`：全部串口命令、应答码、连续数据帧格式
- `GPMD_Code/APP/Doc/软件说明文档.md`：引脚、20 kHz 控制时序、三环结构、FDCAN 帧格式、默认参数
- `GPMD_Code/APP/APP/position_control.cpp`：位置环实现（本文所有结论的出处）
- `GPMD_Code/APP/APP/fdcan_com.hpp`：CAN 请求/响应字节布局
- `UserCode/gpmd/gpmd_esc.hpp`：本项目里的驱动接口（`gpmd::Move` 状态机、组帧、文本命令），实现见 `gpmd_esc.cpp`

不用串口也能粗看状态：`LED_G` 常亮 = Ready 或三种控制模式（校准中不亮）；`LED_H` 亮 = 校准中；`LED_R` 亮 = Fault；`LED_P` 每组快闪次数表示当前模式，1/2/3 次分别是电流/速度/位置控制。`set_position` 成功后 `LED_P` 应该变成每组 3 次快闪，`LED_G` 保持常亮——这是不接串口也能判断"确实进了位置模式"的办法。

