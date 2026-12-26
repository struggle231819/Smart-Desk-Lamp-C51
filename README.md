# Smart Desk Lamp Controller (STC89C52RC / Keil C51)

基于 **STC89C52RC（11.0592MHz · 12T 模式）** 与 **100×100mm 双层 PCB 底板（AI 辅助布板 · 打样装配验证）** 设计的非阻塞智能台灯控制系统，支持离线语音控制、暗光有人自动照明、防近视超声波声光报警及传感器故障降级。

![Smart Desk Lamp Hardware Setup](docs/hardware_setup.jpg)

---

## 核心工程亮点

- **10ms / 200ms 前后台周期调度**：主循环无任何阻塞延时，按键扫描、自动开灯、光照采样、超声测距与语音队列解耦推进。
- **Timer0 硬件自动重装 417Hz 软件 PWM**：模式 2（`TH0=TL0=0x48`，184 机器周期 ≈ 199.65µs），12 时隙周期约 2.4ms（≈417Hz），按人眼对数感知分配 `0 / 1 / 4 / 12` 占空比实现四档调光；每 5 次中断独立产生 1ms 系统节拍（误差 `-0.17%`），更改 PWM 时隙数不影响毫秒计时。
- **INT0 + Timer1 零误差软件串口 + 8B 环形缓冲区**：`11.0592MHz / 12T` 下 9600bps 每位恰好 `96` 机器周期（`TH1=0xA0`，`104.17µs`），首段 `TL1=0xF3` 补偿中断延迟将首采样点压回起始位中点，入口锁存 `rx_level`；**完全保留 P3.0/P3.1 硬件 UART0 给 CH340E/STC-ISP 下载，烧录无需拔线**。
- **软件 I2C 总线容错与失效降级**：启动及故障重试前执行 9-SCL 时钟总线恢复 + STOP；4 点滑动平均滤波（`lux = raw * 5 / 6`），连续失败 10 次（约 2s）触发重初始化并自动降级为“检测到人即开灯”，恢复后自动清空旧队列并恢复光照判据。
- **HC-SR04 非阻塞状态机与回差防抖**：Timer2 仅量测 Echo 高电平，主循环 `Ultrasonic_Poll()` 分步推进并设 `3ms / 25ms` 超时；`<30cm` 连续 3 次触发 `2Hz` 闪烁+蜂鸣器报警，`>33cm` 连续 3 次解除，连续 5 次无效测距自动解除防卡死。
- **寄存器组隔离 & `idata` 内存优化**：Timer0/INT0/Timer1 分别独占 `using 1/2/3`，滤波数组与语音环形缓冲放入 `idata` 节省紧张的 `DATA` 区；所有 16 位时间差判断使用 `(unsigned int)(now - start) >= interval` 安全处理 `sys_ms` 回绕。

---

## 系统架构

```mermaid
flowchart LR
    V["HLK-V20 离线语音<br/>(9600bps UART)"] -->|"P3.2 / INT0 + Timer1"| RB["8B 环形缓冲区<br/>(idata)"]
    L["GY-302 BH1750<br/>光照传感器"] <-->|"P1.0/P1.1 软 I2C<br/>(9-SCL 恢复)"| M["STC89C52RC<br/>10ms/200ms 前后台调度"]
    P["D203S / EG4002<br/>热释电红外"] -->|"P1.4"| M
    U["HC-SR04 宽压版<br/>超声波测距"] <-->|"P1.2 Trig / P1.3 Echo<br/>Timer2 非阻塞状态机"| M
    K["按键 K1<br/>短按切档 / 长按切模式"] -->|"P2.0 (自动采样空闲电平)"| M
    RB --> M
    M -->|"Timer0 模式2 417Hz PWM"| LED["台灯负载 LED D1<br/>(P3.5)"]
    M -->|"Timer0 节拍输出"| BZ["MH-FMD 有源蜂鸣器<br/>(P2.5)"]
```

---

## 硬件接线与 BOM

| 模块 | 引脚 / 连接 | 说明 |
| :--- | :--- | :--- |
| **主控板** | STC89C52RC（11.0592MHz · 12T） | STC12/STC89 系统板 V1.0，Type-C + CH340E |
| **底板（REV2）** | 100×100mm 双层 PCB | AI 辅助设计并打样装配，集成传感与声光外设接口 |
| **LED D1（调光负载）** | `P3.5`（默认低电平点亮） | 可改 `LED_ON_LEVEL` / `LED_OFF_LEVEL` 适配极性 |
| **GY-302 BH1750** | `SCL=P1.0`, `SDA=P1.1`, `ADDR=GND` | I2C 7 位地址 `0x23`（写 `0x46` / 读 `0x47`） |
| **HC-SR04（宽压版）** | `Trig=P1.2`, `Echo=P1.3` | 5V 供电直连；20µs 触发 + Timer2 脉宽测量 |
| **D203S / EG4002 PIR** | `OUT=P1.4` | 默认低有效（可改 `PIR_ACTIVE_LEVEL`）；预热 5s 且回归空闲后启用 |
| **MH-FMD 有源蜂鸣器** | `IO=P2.5`（低电平触发） | `100ms` 响 / `150ms` 停节奏输出 |
| **HLK-V20 离线语音** | `TX -> P3.2 (INT0)`, `RX` 悬空 | 9600-8N1 单字节指令，不占下载口 `P3.0/P3.1` |
| **按键 K1** | `P2.0` | 上电自动采样松开电平，短按 4 档循环 / 长按 ≥800ms 切模式 |

---

## HLK-V20 语音指令协议（单字节）

| 指令字节 | 功能 | 指令字节 | 功能 |
| :---: | :--- | :---: | :--- |
| `0xA1` | 开灯（切手动并恢复上次亮度） | `0xA7` | 切换自动模式（清旧光照滤波） |
| `0xA2` | 关灯（记住当前亮度） | `0xA8` | 切换手动模式（保持当前亮度） |
| `0xA3` | 调亮一点（低→中→高） | `0xA9` | 阅读模式（高档 12/12） |
| `0xA4` | 调暗一点（高→中→低→关） | `0xAA` | 写作模式（中档 4/12） |
| `0xA5` | 最大亮度（高档） | `0xAB` | 休息模式（低档 1/12） |
| `0xA6` | 最小亮度（低档） | — | — |

---

## 目录说明与编译步骤

```text
Smart-Desk-Lamp-C51/
├── src/taideng_main.c          # UTF-8 编码源码（便于 GitHub 在线阅读与审阅）
├── keil_gb18030/taideng_main.c # GB18030 编码源码（Keil C51 直接编译中文注释无乱码）
├── docs/hardware_setup.jpg     # 实物装机照片（100×100mm 双层 PCB 底板）
├── .gitignore
├── LICENSE                     # MIT
└── README.md
```

**Keil C51 + STC-ISP 编译烧录：**
1. 新建 Keil C51 工程，芯片选 `STC89C52RC`（或 `AT89C52`），加入 `keil_gb18030/taideng_main.c` 并勾选生成 `.hex`。
2. 晶振频率设为 `11.0592MHz`。
3. STC-ISP 下载时**取消勾选“使能 6T(双倍速)模式”**（保持 12T），否则所有定时器及 9600bps 软串口速率将翻倍。

---

## 代码审阅与优化记录

- `VOICE_BUF_MASK` 取代硬编码 `& 0x07`，修改 `VOICE_BUF_SIZE`（2 的幂）时队列回绕自动保持一致。
- `GetTime()` 改为保存并恢复 `ET0` 状态（`bit et0_bak = ET0;`），避免后续在关中断上下文复用时误开中断。
- 提供 `src/`（UTF-8）与 `keil_gb18030/`（GB18030）双编码副本，兼顾在线代码审阅与 Keil C51 原生编译。

---

## 关联项目

- 维护者：[`struggle231819`](https://github.com/struggle231819)
- 关联开源仓库：[Corridor-Light-Controller](https://github.com/struggle231819/Corridor-Light-Controller) ｜ [FPGA-Multi-Timbre-Piano](https://github.com/struggle231819/FPGA-Multi-Timbre-Piano)
