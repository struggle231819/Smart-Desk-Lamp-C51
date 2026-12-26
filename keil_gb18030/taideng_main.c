/* ============================================================
 * 智能台灯（51 单片机课程设计 · 项目 1）
 * 主控：STC89C52RC（STC12/STC89 系统板 V1.0，11.0592MHz 晶振，CH340E + Type-C），Keil C51 工程编译
 * 时钟：必须在 STC-ISP 硬件选项里保持 12T（12 时钟/机器周期）；
 *       STC89C52RC 的“使能6T(双倍速)模式”必须不勾选，否则所有定时器都会快一倍。
 *
 * 引脚接线（模块型号按实物配置）：
 *   LED D1        P3.5        系统板唯一可由单片机普通 IO 控制的板载 LED（经 PCB 走线核对），低电平点亮（台灯演示负载）
 *   LED D2 / D3   CH340E 串口    板载 TX/RX 收发指示灯，接 CH340E，不由单片机 GPIO 控制，本方案不驱动
 *   LED POWR      电源指示       板载电源指示灯，本方案不驱动，不作为台灯灯珠
 *   P3.4 / P3.6   排针预留       空闲，不接台灯负载，不声明、不驱动
 *   GY-302 BH1750 光照模块（板载 662K 3.3V 稳压）：
 *                 VCC=5V（推荐；3.3V 也能工作但压差余量小） GND=GND SCL=P1.0 SDA=P1.1 ADD/ADDR=GND，I2C 地址 0x23
 *   热释电模块    VCC=5V GND=GND OUT=P1.4   优信电子 D203S/EG4002 三针热释电模块
 *   HC-SR04 超声  VCC=5V GND=GND Trig=P1.2 Echo=P1.3
 *                 宽电压版（3.3V/5V，4 针：VCC/Trig/Echo/GND）；VCC 接 5V 时 Echo 为 5V TTL，
 *                 与 5V 供电的 STC89C52RC 直连即可
 *   蜂鸣器模块    VCC=5V GND=GND IO=P2.5   优信电子 MH-FMD 5V 有源蜂鸣器（低电平触发）
 *   HLK-V20 语音  VCC=5V GND=GND TX=P3.2 RX悬空，9600 bit/s，8 位数据，1 停止位，无校验（软件串口）
 *   按键 K1       P2.0        系统板板载，松开电平上电自动采样，高/低有效均可识别
 *   下载口        P3.0 / P3.1  只接系统板 CH340，不接其它模块
 *
 * 说明：语音接收走 P3.2/INT0 外部中断 + Timer1 软件串口，
 *       P3.0、P3.1 完整留给 STC-ISP 下载，烧录 51 时不用拔语音线。
 *
 * 语音指令（HLK-V20 定制固件，串口单字节）：
 *   0xA1 开灯   0xA2 关灯   0xA3 调亮一点  0xA4 调暗一点
 *   0xA5 最大   0xA6 最小   0xA7 自动模式  0xA8 手动模式
 *   0xA9 阅读(高档)  0xAA 写作(中档)  0xAB 休息(低档)
 *
 * 工作逻辑：
 *   自动模式：软件预热 5s（且热释电回到空闲状态）后，光照 < 50lx 且热释电检测到有人
 *             -> 10ms 内响应，以中档亮度开灯；
 *             热释电模块（优信电子 D203S/EG4002 三针模块）上电后模块自带 LED 会先亮一段时间预热，
 *             模块 LED 熄灭后才进入正常检测；检测到人体活动时模块 LED 亮、
 *             OUT 输出触发电平（默认按低电平有效，保持约 5s；不同批次保持时间由外围 RC 决定）。
 *             若实测你的板子触发时 OUT 为高电平，只把下面 PIR_ACTIVE_LEVEL 改为 1 即可
 *             （关灯延时按 OUT 回到空闲电平后开始计时）。
 *             灯亮后只要热释电检测到有人活动就保持；OUT 回到空闲电平后再等 3.0s 关灯，
 *             即默认模块保持约 5s + 软件 3.0s ≈ 约 8.0s 后灭灯；
 *             开灯后不再用光照判断，避免自光振荡。
 *             若 BH1750 连续 2s 读不到（未接或故障），自动模式退化为
 *             “检测到人就开灯”，避免整项自动功能失效；传感器恢复后自动恢复光照判断。
 *   手动模式：K1 短按 4 档循环（关/低档/中档/高档），长按(>=800ms)
 *             切换自动/手动；语音可开/关灯、调亮/调暗、切模式和场景。
 *   防近视  ：HC-SR04 宽电压版连续 3 次有效测距 < 30cm -> 板载 LED D1 以 2Hz 闪烁
 *             + MH-FMD 有源蜂鸣器断续响；
 *             连续 3 次 > 33cm 解除（33cm 为回差），偶发一次无效测距不打断计数；
 *             报警闪烁最低按中档亮度，即使手动关灯或低档也能看清。
 *
 * 实物极性说明：若测试发现 D1 为高电平点亮，
 *              只需修改下面 LED_ON_LEVEL / LED_OFF_LEVEL 两个宏；
 *              K1 的松开电平在 Init_All() 中自动采样。
 * 语音模块 RX 悬空不接；语音 TX 接 P3.2，P3.0/P3.1 只留给下载。
 * ============================================================ */

#include <reg52.h>
#include <intrins.h>

/* ---------- 可调参数 ---------- */
#define MODE_AUTO            0
#define MODE_MANUAL          1

/* 四档亮度：关 / 低档 / 中档 / 高档（逻辑档位 0/1/2/3）。
   人眼对 LED 亮度感知偏对数，PWM 不做线性 33%/67%，而按观感分配占空比：
   低档 1/12≈8%、中档 4/12≈33%、高档 12/12=100%，三档肉眼拉开明显差距。
   若以后想微调明暗手感，只改下面 DUTY_LOW / DUTY_MID / DUTY_HIGH 三个宏即可 */
#define BRIGHT_OFF           0
#define BRIGHT_LOW           1
#define BRIGHT_MID           2
#define BRIGHT_HIGH          3
#define PWM_SLOTS            12
#define DUTY_LOW             1
#define DUTY_MID             4
#define DUTY_HIGH            PWM_SLOTS

#define AUTO_BRIGHT          BRIGHT_MID   /* 自动模式开灯亮度：中档 */
#define ALARM_BRIGHT         BRIGHT_MID   /* 报警闪烁的最低亮度：中档 */
#define LUX_THRESHOLD        50      /* 低光阈值，单位 lx */
#define LUX_FAIL_AS_DARK     1       /* 1=BH1750 连续读不到时按低光降级处理；0=读不到时禁止自动开灯 */
#define LUX_FAIL_SAMPLES     10      /* 连续失败 10 次（200ms×10=2s）视为传感器失效 */
#define PIR_ACTIVE_LEVEL     0       /* 优信电子 D203S/EG4002 热释电模块：默认触发时 OUT 输出低电平、空闲高电平（1=高有效，0=低有效） */
#define PIR_WARMUP_MS        5000U   /* 软件屏蔽预热 5s；满 5s 且热释电回到空闲状态（Pir_Detected()==0）才开始自动检测 */
#define NO_PERSON_MS         3000U   /* OUT 回到空闲电平后再等 3.0s 关灯（默认模块保持触发电平约 5s，合计约 8.0s）；留 0.5s 余量越过模块约 2~2.5s 硬件封锁期；若持续挥手仍闪灭，可继续改 3500U~5000U */
#define LONG_PRESS_MS        800U    /* 长按判定 800ms */

#define ALARM_NEAR_CM        30      /* 小于 30cm 触发报警 */
#define ALARM_FAR_CM         33      /* 大于 33cm 解除报警（回差） */
#define ALARM_COUNT          3       /* 连续 3 次满足才动作 */

#define BLINK_HALF_MS        250U    /* 每 250ms 翻转一次，2Hz 闪烁 */
#define BEEP_ON_MS           100U    /* 蜂鸣器响 100ms */
#define BEEP_OFF_MS          150U    /* 蜂鸣器停 150ms */

/* 实物极性：默认 D1 低电平点亮；K1 松开电平上电自动采样 */
#define LED_ON_LEVEL         0
#define LED_OFF_LEVEL        1

/* 蜂鸣器：优信电子 MH-FMD 5V 有源蜂鸣器模块（电磁式，低电平触发）。
   P2.5 输出低电平持续响，输出高电平停止；实际电平由 Timer0_ISR 统一输出 */
#define BUZZER_ON_LEVEL      0
#define BUZZER_OFF_LEVEL     1

/* ---------- 引脚定义 ---------- */
sbit LED = P3^5;        /* 板载 D1：系统板上唯一可由普通 IO 控制的 LED，低电平点亮 */
/* 经系统板 PCB 走线核对：D1 接 P3.5，P3.4 空闲未接板载 LED；
   D2、D3 是 CH340E 的 TX/RX 指示灯，不由单片机 GPIO 控制；P3.6 不接台灯负载，不声明、不驱动 */

sbit I2C_SCL = P1^0;
sbit I2C_SDA = P1^1;

sbit TRIG = P1^2;
sbit ECHO = P1^3;
sbit PIR  = P1^4;

sbit VOICE_RX = P3^2;   /* HLK-V20 TX -> P3.2/INT0，软件串口接收 */

sbit BUZZER = P2^5;
sbit KEY    = P2^0;

/* ---------- 全局变量 ---------- */
volatile unsigned char out_duty = 0;   /* PWM 占空比 0~12（0/1/4/12 对应四档亮度），主循环写、中断读 */
volatile unsigned int  sys_ms   = 0;   /* 系统毫秒计数，Timer0 中断更新 */

unsigned char g_mode;                  /* 当前模式：MODE_AUTO / MODE_MANUAL */
unsigned char g_auto_on;               /* 自动模式下灯是否点亮 */
unsigned char g_brightness;            /* 手动模式当前亮度档位：0关/1低/2中/3高 */
unsigned char g_saved_bright;          /* 上次有效亮度档位，开灯时恢复 */

unsigned char g_lux_valid;             /* 光照读数是否有效 */
unsigned char g_lux_fail_cnt;          /* BH1750 连续失败次数（封顶 255），用于降级判断 */
unsigned char g_lux_retry_cnt;         /* 独立的 10 次失败计数，保证连续失败时每 2s 仍重试 */
unsigned int  g_lux_avg;               /* 4 次平均光照值，单位 lx */
/* 两个数组放到 idata（高 128B 内部 RAM）：数组本来就用 @R0/@R1 间接寻址，
   放 idata 几乎不增加耗时，却能腾出 16B 紧张的 DATA 区 */
unsigned int idata lux_buf[4];
unsigned char lux_pos;
unsigned char lux_count;

unsigned int  g_dist_cm;               /* 最近一次超声距离，0xFFFF 表示无效 */
unsigned char g_dist_valid;
unsigned char near_cnt;
unsigned char far_cnt;
unsigned char invalid_cnt;             /* 超声连续无效计数，防止报警卡死 */
unsigned char g_ultra_state;           /* 超声非阻塞状态机：0空闲 1等Echo高 2等Echo低 */
unsigned int  g_ultra_start_ms;        /* 超声状态机超时计时起点 */

unsigned char g_alarm_on;              /* 超声报警标志 */
unsigned char g_blink_on;              /* 闪烁的亮半周期标志 */
volatile unsigned char g_beep_on;      /* 蜂鸣器节奏使能（Timer0 ISR 读，主循环写） */
unsigned char g_output_base;           /* 上次 Update_Output 的亮度档位(0~3)，避免每 10ms 重复算占空比 */

unsigned char g_warmup_done;           /* 热释电预热是否结束 */
unsigned char g_warmup_time_ok;        /* 预热 5s 已满的锁存标志，避免 16 位回绕后重算 */
unsigned int  g_last_person_ms;        /* 最近一次检测到人的时刻 */
unsigned char g_pir_seen;              /* 10ms 任务锁存到的人体触发，防止漏掉短脉冲 */
unsigned int  g_blink_ms;              /* 闪烁翻转计时起点 */
unsigned int  g_beep_ms;               /* 蜂鸣器节奏计时起点 */

/* 按键松开电平：上电采样，兼容低有效（板载常见）和高有效电路 */
unsigned char g_key_idle;

/* 软件串口（P3.2/INT0 + Timer1，9600 bit/s）接收状态
   接收中断写 8 字节环形队列，主循环按顺序取指令；队列满时丢弃并计数溢出，
   连续到来的语音指令不会互相覆盖 */
#define VOICE_BUF_SIZE       8
#define VOICE_BUF_MASK       (VOICE_BUF_SIZE - 1)
/* 放 idata 节省 DATA；Timer1 中断用寄存器组 3、主循环用组 0，互不干扰，中断安全 */
volatile unsigned char idata g_voice_buf[VOICE_BUF_SIZE];
volatile unsigned char g_voice_head = 0;
volatile unsigned char g_voice_tail = 0;
volatile unsigned char g_voice_overflow = 0;
volatile unsigned char g_uart_state = 0;
volatile unsigned char g_uart_bit = 0;
volatile unsigned char g_uart_shift = 0;

/* Timer0 中断用：PWM 时隙计数（0~11）和 1ms 节拍分频（每 5 次中断 = 约 1ms） */
unsigned char pwm_cnt = 0;
unsigned char pwm_ms_cnt = 0;

/* ---------- 函数声明 ---------- */
void DelayMs(unsigned int ms);
void Delay20us(void);
void I2C_Delay(void);
void I2C_Bus_Recover(void);
void I2C_Start(void);
void I2C_Stop(void);
unsigned char I2C_WriteByte(unsigned char dat);
unsigned char I2C_ReadByte(unsigned char send_ack);
unsigned char BH1750_WriteCmd(unsigned char cmd);
unsigned char BH1750_ReadRaw(unsigned int *raw);
void BH1750_Init(void);
void Light_Update(void);
void Light_Clear_Filter(void);
unsigned char Pir_Detected(void);
unsigned char Auto_Dark_Ok(void);
void Auto_Try_TurnOn(unsigned int now);
void Ultrasonic_Start(void);
void Ultrasonic_Poll(void);
unsigned int GetTime(void);
void Update_Output(void);
void Enter_Manual_Keep(void);
void Manual_SetBright(unsigned char b);
unsigned char Bright_Next(unsigned char b);
unsigned char Bright_Up(unsigned char b);
unsigned char Bright_Down(unsigned char b);
void Key_Short_Action(void);
void Key_Long_Action(void);
void Enter_Auto(void);
void Voice_Handle(unsigned char cmd);
void Key_Process(unsigned int now);
void Alarm_Process(unsigned int now);
void Alarm_Update(unsigned int now);
void Task_10ms(unsigned int now);
void Task_200ms(void);
void Init_All(void);

/* ============================================================
 * 基础延时（11.0592MHz 下约 1ms，偏长不偏短，保证器件时序）
 * ============================================================ */
void DelayMs(unsigned int ms)
{
    unsigned int i;
    unsigned char j;
    for (i = 0; i < ms; i++) {
        for (j = 0; j < 100; j++) {
            _nop_(); _nop_(); _nop_(); _nop_();
            _nop_(); _nop_(); _nop_(); _nop_();
        }
    }
}

/* 约 20us 高电平（含函数调用开销），用于 HC-SR04 宽电压版（3.3V/5V）的 Trig 触发脉冲
   HC-SR04 要求 Trig 高电平至少 10us，这里留约一倍余量 */
void Delay20us(void)
{
    _nop_(); _nop_(); _nop_(); _nop_();
    _nop_(); _nop_(); _nop_(); _nop_();
    _nop_(); _nop_(); _nop_(); _nop_();
}

/* ============================================================
 * 软件 I2C（P1.0 = SCL，P1.1 = SDA）
 * ============================================================ */
void I2C_Delay(void)
{
    _nop_(); _nop_(); _nop_();
}

/* 上电/复位时若 BH1750 正卡在发数据阶段，可能一直拉低 SDA；
   先释放 SDA、发 9 个 SCL 时钟让它走完当前字节并释放总线，再补一个 STOP */
void I2C_Bus_Recover(void)
{
    unsigned char i;

    I2C_SDA = 1;
    I2C_SCL = 0;
    I2C_Delay();
    for (i = 0; i < 9; i++) {
        I2C_SCL = 1;
        I2C_Delay();
        I2C_SCL = 0;
        I2C_Delay();
    }
    I2C_Stop();
}

void I2C_Start(void)
{
    I2C_SDA = 1;
    I2C_SCL = 1;
    I2C_Delay();
    I2C_SDA = 0;
    I2C_Delay();
    I2C_SCL = 0;
    I2C_Delay();
}

void I2C_Stop(void)
{
    I2C_SDA = 0;
    I2C_Delay();
    I2C_SCL = 1;
    I2C_Delay();
    I2C_SDA = 1;
    I2C_Delay();
}

/* 返回 0：收到从机应答 ACK；返回 1：无应答 NACK */
unsigned char I2C_WriteByte(unsigned char dat)
{
    unsigned char i;
    unsigned char ack;

    for (i = 0; i < 8; i++) {
        if (dat & 0x80) I2C_SDA = 1;
        else            I2C_SDA = 0;
        dat <<= 1;
        I2C_Delay();
        I2C_SCL = 1;
        I2C_Delay();
        I2C_SCL = 0;
    }

    I2C_SDA = 1;          /* 释放 SDA，等待从机拉低应答 */
    I2C_Delay();
    I2C_SCL = 1;
    I2C_Delay();
    ack = I2C_SDA;        /* 0 = ACK */
    I2C_SCL = 0;
    I2C_Delay();
    return ack;
}

/* send_ack = 1：读完发 ACK；send_ack = 0：读完发 NACK（最后一个字节用） */
unsigned char I2C_ReadByte(unsigned char send_ack)
{
    unsigned char i;
    unsigned char dat;

    dat = 0;
    I2C_SDA = 1;          /* 释放 SDA，由从机输出数据 */
    for (i = 0; i < 8; i++) {
        I2C_SCL = 1;
        I2C_Delay();
        dat <<= 1;
        if (I2C_SDA) dat |= 0x01;
        I2C_SCL = 0;
        I2C_Delay();
    }

    if (send_ack) I2C_SDA = 0;   /* ACK：拉低 */
    else          I2C_SDA = 1;   /* NACK：释放 */
    I2C_Delay();
    I2C_SCL = 1;
    I2C_Delay();
    I2C_SCL = 0;
    I2C_Delay();
    I2C_SDA = 1;
    return dat;
}

/* ============================================================
 * GY-302 BH1750 光照模块（板载 662K 3.3V 稳压芯片）
 * 供电：VCC 接 5V 最稳（板载稳压降到 3.3V 给 BH1750）；接 3.3V 时经过稳压压差余量小
 * 引脚：VCC / GND / SCL(P1.0) / SDA(P1.1) / ADD(接 GND)
 * ADD/ADDR 接 GND 时 7 位 I2C 地址为 0x23：写地址 0x46，读地址 0x47
 * ============================================================ */
unsigned char BH1750_WriteCmd(unsigned char cmd)
{
    I2C_Start();
    if (I2C_WriteByte(0x46) != 0) {
        I2C_Stop();
        return 1;
    }
    if (I2C_WriteByte(cmd) != 0) {
        I2C_Stop();
        return 1;
    }
    I2C_Stop();
    return 0;
}

/* 返回 0：成功，*raw 为 16 位原始值；返回 1：I2C 无应答 */
unsigned char BH1750_ReadRaw(unsigned int *raw)
{
    unsigned char hi;
    unsigned char lo;

    I2C_Start();
    if (I2C_WriteByte(0x47) != 0) {
        I2C_Stop();
        return 1;
    }
    hi = I2C_ReadByte(1);   /* 高字节，发 ACK */
    lo = I2C_ReadByte(0);   /* 低字节，发 NACK */
    I2C_Stop();
    *raw = ((unsigned int)hi << 8) | (unsigned int)lo;
    return 0;
}

void BH1750_Init(void)
{
    I2C_Bus_Recover();       /* 先解锁可能卡住的 I2C 总线，再发初始化命令 */
    BH1750_WriteCmd(0x01);   /* 上电 */
    DelayMs(10);
    BH1750_WriteCmd(0x10);   /* 连续高分辨率模式 */
    DelayMs(210);            /* 首次测量至少等 180ms，留足余量 */
}

/* 读一次并做 4 点滑动平均：光照度(lx) = raw * 5 / 6 ≈ raw / 1.2 */
void Light_Update(void)
{
    unsigned int raw;
    unsigned int lux;
    unsigned long sum;
    unsigned char i;

    if (BH1750_ReadRaw(&raw) == 0) {
        /* 故障恢复后丢掉旧滤波值，避免故障前的亮/暗采样混进新平均值 */
        if (g_lux_fail_cnt > 0) {
            lux_pos = 0;
            lux_count = 0;
        }
        lux = (unsigned int)(((unsigned long)raw * 5UL) / 6UL);
        lux_buf[lux_pos] = lux;
        lux_pos++;
        if (lux_pos >= 4) lux_pos = 0;
        if (lux_count < 4) lux_count++;

        sum = 0;
        for (i = 0; i < lux_count; i++) {
            sum += (unsigned long)lux_buf[i];
        }
        g_lux_avg = (unsigned int)(sum / lux_count);
        g_lux_valid = 1;
        g_lux_fail_cnt = 0;
        g_lux_retry_cnt = 0;
    } else {
        g_lux_valid = 0;
        if (g_lux_fail_cnt < 255) g_lux_fail_cnt++;
        /* 重试计数与封顶的失败次数分开：g_lux_fail_cnt 到 255 后不再增加，
           但 g_lux_retry_cnt 仍每累计 10 次失败（约 2s）归零并重新初始化 BH1750 */
        g_lux_retry_cnt++;
        if (g_lux_retry_cnt >= 10) {
            g_lux_retry_cnt = 0;
            /* 连续失败至少 5 次才尝试重新初始化，避免偶发干扰时反复复位传感器 */
            if (g_lux_fail_cnt >= 5) {
                /* 0x01 上电命令无应答时立即返回，不白等 10ms；
                   先发 9 个时钟做总线恢复，收到 ACK 后才等 10ms 让测量启动，再发 0x10 连续高分辨率模式 */
                I2C_Bus_Recover();
                if (BH1750_WriteCmd(0x01) == 0) {
                    DelayMs(10);
                    BH1750_WriteCmd(0x10);
                }
            }
        }
    }
}

/* 清空光照滑动平均：切回自动模式或自动关灯时调用。
   旧队列里存的是之前（可能被台灯自己照亮）的高亮度采样，不清掉会误判成“天亮”，
   延迟自动开灯；清空后下一次 200ms 采样即按当前真实光照判断 */
void Light_Clear_Filter(void)
{
    lux_pos = 0;
    lux_count = 0;
    g_lux_valid = 0;
}

/* 热释电统一极性判断：改 PIR_ACTIVE_LEVEL 即可兼容高/低有效模块 */
unsigned char Pir_Detected(void)
{
    return (PIR == PIR_ACTIVE_LEVEL) ? 1 : 0;
}

/* 自动模式光照条件：光照有效时判 <50lx；BH1750 连续 2s 读不到时
   按低光处理（可通过 LUX_FAIL_AS_DARK 关闭），避免传感器故障导致自动功能完全失效 */
unsigned char Auto_Dark_Ok(void)
{
    if (g_lux_valid) {
        return (g_lux_avg < LUX_THRESHOLD) ? 1 : 0;
    }
#if LUX_FAIL_AS_DARK
    if (g_lux_fail_cnt >= LUX_FAIL_SAMPLES) return 1;
#endif
    return 0;
}

/* 自动模式开灯判断（单独成函数，便于测试） */
void Auto_Try_TurnOn(unsigned int now)
{
    if (g_mode != MODE_AUTO || !g_warmup_done || g_auto_on) return;

    if (Auto_Dark_Ok() && (Pir_Detected() || g_pir_seen)) {
        g_auto_on = 1;
        g_last_person_ms = now;
    }
    g_pir_seen = 0;
}

/* ============================================================
 * HC-SR04 宽电压版（3.3V/5V，4 针：VCC/Trig/Echo/GND）超声波测距
 * 非阻塞状态机：每次 200ms 任务只发一次 Trig 并登记状态，主循环每圈调用
 * Ultrasonic_Poll() 分步推进，不忙等 Echo，10ms 按键扫描和自动开灯判断不受影响。
 * 时序：Trig 给约 20us 高电平 -> 模块发 8 个 40kHz 脉冲 -> Echo 拉高，
 *       高电平持续时间就是声波往返时间；距离(cm) = 高电平时间(us) / 58
 *       ≈ Timer2 计数值 t * 2 / 107（12T、11.0592MHz，1 计数≈1.085us）
 * ============================================================ */
/* 发一次约 20us Trig 脉冲，清 Timer2 并进入“等 Echo 变高”状态 */
void Ultrasonic_Start(void)
{
    TRIG = 0;
    _nop_(); _nop_();
    TRIG = 1;
    Delay20us();
    TRIG = 0;

    T2CON = 0x00;                       /* 确保定时器 2 停止 */
    TH2 = 0;
    TL2 = 0;
    g_ultra_start_ms = GetTime();
    g_ultra_state = 1;                  /* 等 Echo 变高 */
}

/* 主循环反复调用推进测距：
   state=1 等 Echo 变高并启动 Timer2 计时（超过 3ms 判无效，留 1ms 余量兼容宽电压版启动稍慢）；
   state=2 等 Echo 变低后读取 Timer2 计数值换算距离（超过 25ms 判无效） */
void Ultrasonic_Poll(void)
{
    unsigned int now;
    unsigned int t;

    if (g_ultra_state == 0) return;
    now = GetTime();

    if (g_ultra_state == 1) {
        if (ECHO == 1) {
            TH2 = 0;
            TL2 = 0;
            RCAP2H = 0;
            RCAP2L = 0;
            T2CON = 0x04;               /* TR2=1，16 位定时，开始量高电平 */
            g_ultra_start_ms = now;
            g_ultra_state = 2;          /* 等 Echo 变低 */
        } else if ((unsigned int)(now - g_ultra_start_ms) >= 3U) {
            g_dist_cm = 0xFFFF;
            g_dist_valid = 0;
            g_ultra_state = 0;
            Alarm_Update(now);
        }
        return;
    }

    if (ECHO == 0) {
        T2CON = 0x00;
        t = ((unsigned int)TH2 << 8) | (unsigned int)TL2;
        if (t == 0) {
            g_dist_cm = 0xFFFF;
            g_dist_valid = 0;
        } else {
            g_dist_cm = (unsigned int)(((unsigned long)t * 2UL) / 107UL);
            g_dist_valid = 1;
        }
        g_ultra_state = 0;
        Alarm_Update(now);
    } else if ((unsigned int)(now - g_ultra_start_ms) >= 25U) {
        T2CON = 0x00;
        g_dist_cm = 0xFFFF;
        g_dist_valid = 0;
        g_ultra_state = 0;
        Alarm_Update(now);
    }
}

/* ============================================================
 * 时间与输出
 * ============================================================ */
unsigned int GetTime(void)
{
    unsigned int t;
    bit et0_bak;
    et0_bak = ET0;
    ET0 = 0;
    t = sys_ms;
    ET0 = et0_bak;
    return t;
}

/* 根据当前模式/报警/闪烁状态计算 PWM 占空比（0~12 个时隙）
   四档逻辑亮度按人眼观感非线性映射：关=0、低档=1/12、中档=4/12、高档=12/12。
   只有 base 变化时才重新计算，其他 10ms 调用只比较一个字节，
   缩短主循环占用时间，减少超声轮询边沿抖动 */
void Update_Output(void)
{
    unsigned char base;

    if (g_mode == MODE_AUTO) {
        base = g_auto_on ? AUTO_BRIGHT : 0;
    } else {
        base = g_brightness;
    }

    if (g_alarm_on) {
        /* 报警时即使手动调到低档或关灯，也至少按中档闪烁，保证看得见 */
        if (base < ALARM_BRIGHT) base = ALARM_BRIGHT;
        if (!g_blink_on) base = 0;
    }

    if (base != g_output_base) {
        g_output_base = base;
        /* PWM 一个周期 12 个时隙（12×199.7us≈2.4ms，约417Hz），按观感取 0/1/4/12 个时隙 */
        if (base >= BRIGHT_HIGH)      out_duty = DUTY_HIGH;
        else if (base >= BRIGHT_MID)  out_duty = DUTY_MID;
        else if (base >= BRIGHT_LOW)  out_duty = DUTY_LOW;
        else                          out_duty = 0;
    }
}

/* ============================================================
 * 手动模式与按键动作
 * ============================================================ */
/* 从自动模式切到手动模式，保留当前看到的亮度 */
void Enter_Manual_Keep(void)
{
    if (g_mode == MODE_AUTO) {
        g_brightness = g_auto_on ? AUTO_BRIGHT : 0;
        g_mode = MODE_MANUAL;
        if (g_brightness > 0) g_saved_bright = g_brightness;
    }
    g_auto_on = 0;       /* 手动模式下保持状态变量一致，避免残留自动开灯标志 */
}

void Manual_SetBright(unsigned char b)
{
    g_mode = MODE_MANUAL;
    g_auto_on = 0;
    if (b > BRIGHT_HIGH) b = BRIGHT_HIGH;
    g_brightness = b;
    if (b > BRIGHT_OFF) g_saved_bright = b;
}

void Enter_Auto(void)
{
    g_mode = MODE_AUTO;
    g_auto_on = 0;
    g_last_person_ms = GetTime();
    g_pir_seen = 0;
    Light_Clear_Filter();
}

/* 四档亮度上下切换：0(关) / 1(低档) / 2(中档) / 3(高档) */
unsigned char Bright_Next(unsigned char b)
{
    if (b < BRIGHT_LOW)  return BRIGHT_LOW;
    if (b < BRIGHT_MID)  return BRIGHT_MID;
    if (b < BRIGHT_HIGH) return BRIGHT_HIGH;
    return BRIGHT_OFF;
}

unsigned char Bright_Up(unsigned char b)
{
    if (b < BRIGHT_LOW)  return BRIGHT_LOW;
    if (b < BRIGHT_MID)  return BRIGHT_MID;
    if (b < BRIGHT_HIGH) return BRIGHT_HIGH;
    return BRIGHT_HIGH;
}

unsigned char Bright_Down(unsigned char b)
{
    if (b > BRIGHT_MID) return BRIGHT_MID;
    if (b > BRIGHT_LOW) return BRIGHT_LOW;
    return BRIGHT_OFF;
}

void Key_Short_Action(void)
{
    Enter_Manual_Keep();
    g_brightness = Bright_Next(g_brightness);
    if (g_brightness > 0) {
        g_saved_bright = g_brightness;
    }
    Update_Output();
}

void Key_Long_Action(void)
{
    if (g_mode == MODE_AUTO) {
        Enter_Manual_Keep();
        if (g_brightness > 0) g_saved_bright = g_brightness;
    } else {
        Enter_Auto();
    }
    Update_Output();
}

/* ============================================================
 * 语音指令（软件串口收到单字节后调用）
 * ============================================================ */
void Voice_Handle(unsigned char cmd)
{
    switch (cmd) {
        case 0xA1:            /* 开灯：切手动，恢复上次亮度档位 */
            g_mode = MODE_MANUAL;
            g_auto_on = 0;
            g_brightness = (g_saved_bright == 0) ? AUTO_BRIGHT : g_saved_bright;
            if (g_brightness > BRIGHT_HIGH) g_brightness = BRIGHT_HIGH;
            break;

        case 0xA2:            /* 关灯：记住当前亮度，切手动并熄灭 */
            if (g_mode == MODE_AUTO) {
                if (g_auto_on) g_saved_bright = AUTO_BRIGHT;
            } else {
                if (g_brightness > 0) g_saved_bright = g_brightness;
            }
            g_mode = MODE_MANUAL;
            g_auto_on = 0;
            g_brightness = 0;
            break;

        case 0xA3:            /* 调亮一点：低档->中档->高档 */
            Enter_Manual_Keep();
            g_brightness = Bright_Up(g_brightness);
            if (g_brightness > 0) g_saved_bright = g_brightness;
            break;

        case 0xA4:            /* 调暗一点：高档->中档->低档->关 */
            Enter_Manual_Keep();
            g_brightness = Bright_Down(g_brightness);
            if (g_brightness > 0) g_saved_bright = g_brightness;
            break;

        case 0xA5:            /* 最大亮度：高档 */
            Manual_SetBright(BRIGHT_HIGH);
            break;

        case 0xA6:            /* 最小亮度：低档 */
            Manual_SetBright(BRIGHT_LOW);
            break;

        case 0xA7:            /* 自动模式 */
            Enter_Auto();
            break;

        case 0xA8:            /* 手动模式：保持当前亮度 */
            Enter_Manual_Keep();
            if (g_brightness > 0) g_saved_bright = g_brightness;
            break;

        case 0xA9:            /* 阅读模式：高档 */
            Manual_SetBright(BRIGHT_HIGH);
            break;

        case 0xAA:            /* 写作模式：中档 */
            Manual_SetBright(BRIGHT_MID);
            break;

        case 0xAB:            /* 休息模式：低档 */
            Manual_SetBright(BRIGHT_LOW);
            break;

        default:
            break;
    }
    Update_Output();
}

/* ============================================================
 * 按键扫描：10ms 采样一次，连续 3 次一致（约 20ms 稳定）确认按下/松开
 * 短按<800ms，长按>=800ms 立即执行一次
 * ============================================================ */
void Key_Process(unsigned int now)
{
    static unsigned char key_hist = 0xFF;
    static unsigned char key_down = 0;
    static unsigned char key_long_sent = 0;
    static unsigned int  key_down_ms = 0;
    unsigned char raw;
    unsigned int duration;

    /* 上电已采样松开电平：与松开电平不同即为按下，兼容低/高有效电路 */
    raw = (KEY == g_key_idle) ? 1 : 0;       /* 0 表示按下 */
    key_hist = (unsigned char)((key_hist << 1) | raw);

    if (!key_down) {
        if ((key_hist & VOICE_BUF_MASK) == 0x00) {     /* 连续 3 次（间隔 10ms，稳定 20ms）为按下 */
            key_down = 1;
            key_long_sent = 0;
            key_down_ms = now;
        }
        return;
    }

    if ((key_hist & VOICE_BUF_MASK) == 0x07) {         /* 连续 3 次为放开 */
        key_down = 0;
        if (!key_long_sent) {
            key_long_sent = 1;
            duration = (unsigned int)(now - key_down_ms);
            if (duration >= LONG_PRESS_MS) Key_Long_Action();
            else                           Key_Short_Action();
        }
        return;
    }

    if (!key_long_sent) {
        duration = (unsigned int)(now - key_down_ms);
        if (duration >= LONG_PRESS_MS) {
            key_long_sent = 1;
            Key_Long_Action();
        }
    }
}

/* ============================================================
 * 报警输出：闪烁与蜂鸣器节奏
 * ============================================================ */
void Alarm_Process(unsigned int now)
{
    if (g_alarm_on) {
        if ((unsigned int)(now - g_blink_ms) >= BLINK_HALF_MS) {
            g_blink_ms = now;
            g_blink_on = !g_blink_on;
        }

        if (g_beep_on) {
            if ((unsigned int)(now - g_beep_ms) >= BEEP_ON_MS) {
                g_beep_on = 0;
                g_beep_ms = now;
            }
        } else {
            if ((unsigned int)(now - g_beep_ms) >= BEEP_OFF_MS) {
                g_beep_on = 1;
                g_beep_ms = now;
            }
        }
        /* 实际引脚电平由 Timer0_ISR 统一输出（有源蜂鸣器低电平响） */
    } else {
        g_beep_on = 0;
    }
}

/* 根据本次距离更新报警状态：<30cm 连续 3 次进入，>33cm 连续 3 次解除 */
void Alarm_Update(unsigned int now)
{
    if (!g_dist_valid) {
        /* 单次测距无效（偶发干扰）不打断连续计数；只有连续 5 次
           都无效才认为传感器异常，并解除报警，避免拆线后一直响 */
        if (invalid_cnt < 10) invalid_cnt++;
        if (g_alarm_on && invalid_cnt >= 5) {
            g_alarm_on = 0;
            g_blink_on = 1;
            g_beep_on = 0;
            near_cnt = 0;
            far_cnt = 0;
        }
        return;
    }
    invalid_cnt = 0;

    if (g_dist_cm < ALARM_NEAR_CM) {
        far_cnt = 0;
        if (near_cnt < 10) near_cnt++;
        if (!g_alarm_on && near_cnt >= ALARM_COUNT) {
            g_alarm_on = 1;
            g_blink_on = 1;
            g_blink_ms = now;
            g_beep_on = 1;
            g_beep_ms = now;
            far_cnt = 0;
        }
    } else if (g_dist_cm > ALARM_FAR_CM) {
        near_cnt = 0;
        if (far_cnt < 10) far_cnt++;
        if (g_alarm_on && far_cnt >= ALARM_COUNT) {
            g_alarm_on = 0;
            g_blink_on = 1;
            g_beep_on = 0;
            near_cnt = 0;
            far_cnt = 0;
        }
    } else {
        near_cnt = 0;
        far_cnt = 0;
    }
}

/* ============================================================
 * 周期任务
 * ============================================================ */
void Task_10ms(unsigned int now)
{
    /* 预热计时：满 5s 只是最低等待；还必须看到热释电回到空闲状态（Pir_Detected()==0），
       避免模块自身预热还没结束时 OUT 仍处于触发电平，被误判成“有人”而误开灯。
       g_warmup_time_ok 锁存“已满 5s”，防止 sys_ms 每 65.5s 回绕后重新变假 */
    if (!g_warmup_time_ok && now >= PIR_WARMUP_MS) {
        g_warmup_time_ok = 1;
    }
    if (!g_warmup_done) {
        if (g_warmup_time_ok && !Pir_Detected()) {
            g_warmup_done = 1;
        }
    }

    /* 按键扫描 */
    Key_Process(now);

    /* 自动模式：热释电检测到有人活动就刷新计时；10ms 任务同时锁存 PIR，
       防止 200ms 任务采样时刚好漏掉较短的有效触发脉冲（有效电平由 PIR_ACTIVE_LEVEL 决定）。
       不使用超声测距结果判断“有人”，否则探头对着墙或椅背时
       空座位也会落在 20~100cm 内，导致无人永远不关灯。 */
    if (g_mode == MODE_AUTO && g_warmup_done) {
        if (g_auto_on) {
            g_pir_seen = 0;
            if (Pir_Detected()) {
                g_last_person_ms = now;
            }
            if ((unsigned int)(now - g_last_person_ms) >= NO_PERSON_MS) {
                g_auto_on = 0;
                g_pir_seen = 0;
                Light_Clear_Filter();       /* 灯灭后旧光照值作废，下次要重新采暗光 */
            }
        } else {
            if (Pir_Detected()) g_pir_seen = 1;
            /* 在 10ms 任务里直接调用开灯判断，响应约 10ms */
            if (g_pir_seen) Auto_Try_TurnOn(now);
        }
    }

    Alarm_Process(now);
    Update_Output();
}

void Task_200ms(void)
{
    /* 1. 光照采样（4 点平均） */
    Light_Update();

    /* 2. 启动一次 HC-SR04 宽电压版超声测距；等待 Echo 由主循环 Ultrasonic_Poll() 分步完成，
          不阻塞按键扫描和自动开灯判断 */
    Ultrasonic_Start();

    /* 3. 更新输出占空比 */
    Update_Output();
}

/* ============================================================
 * 初始化与主函数
 * ============================================================ */
void Init_All(void)
{
    EA = 0;

    /* 上电安全状态：灯灭（只控制 D1）、蜂鸣器不响、Trig 低 */
    LED = LED_OFF_LEVEL;
    BUZZER = BUZZER_OFF_LEVEL;
    TRIG = 0;
    I2C_SCL = 1;
    I2C_SDA = 1;

    /* 准双向口作输入时先写 1 */
    PIR = 1;
    ECHO = 1;
    KEY = 1;
    VOICE_RX = 1;

    /* 硬件 UART0 关闭，P3.0/P3.1 完整留给 CH340 下载 */
    SCON = 0x00;
    ES = 0;
    TI = 0;
    RI = 0;

    /* T0 模式 2：8 位自动重装，184 机器周期（约 199.7us）一次，PWM + 1ms 节拍
       T1 模式 2：软件串口位定时，9600 bit/s 下 96 机器周期/位 */
    TMOD = 0x22;
    TH0 = 0x48;              /* 256 - 184 = 72 = 0x48，硬件自动重装无中断延迟误差 */
    TL0 = 0x48;
    TH1 = 0xA0;              /* 模式 2 重装值：后续每位 96 机器周期（1 位） */
    TL1 = 0xA0;
    TR1 = 0;

    /* Timer2：16 位定时，RCAP2=0，测距时临时启动 */
    T2CON = 0x00;
    RCAP2H = 0x00;
    RCAP2L = 0x00;
    TH2 = 0;
    TL2 = 0;

    /* 上电采样 K1 松开电平（此时不要按着 K1），兼容低有效/高有效电路 */
    DelayMs(50);
    g_key_idle = KEY;

    BH1750_Init();

    g_mode = MODE_AUTO;
    g_auto_on = 0;
    g_brightness = AUTO_BRIGHT;
    g_saved_bright = AUTO_BRIGHT;

    g_lux_valid = 0;
    g_lux_fail_cnt = 0;
    g_lux_retry_cnt = 0;
    g_lux_avg = 0;
    lux_pos = 0;
    lux_count = 0;

    g_dist_cm = 0xFFFF;
    g_dist_valid = 0;
    near_cnt = 0;
    far_cnt = 0;
    invalid_cnt = 0;
    g_ultra_state = 0;
    g_ultra_start_ms = 0;

    g_alarm_on = 0;
    g_blink_on = 1;
    g_beep_on = 0;
    g_output_base = 0xFF;
    g_warmup_done = 0;
    g_warmup_time_ok = 0;
    g_last_person_ms = 0;
    g_pir_seen = 0;
    g_blink_ms = 0;
    g_beep_ms = 0;

    g_voice_head = 0;
    g_voice_tail = 0;
    g_voice_overflow = 0;
    g_uart_state = 0;
    g_uart_bit = 0;
    g_uart_shift = 0;

    out_duty = 0;
    sys_ms = 0;
    pwm_cnt = 0;
    pwm_ms_cnt = 0;

    /* 语音软件串口：P3.2/INT0 下降沿触发；高优先级保证采样时刻 */
    IT0 = 1;
    IE0 = 0;
    PX0 = 1;
    ET1 = 0;
    PT1 = 1;
    EX0 = 1;

    ET0 = 1;
    TR0 = 1;
    EA = 1;
}

/* Timer0 中断：199.7us 一次（模式 2 硬件自动重装）
   12 个时隙组成约 2.4ms（约417Hz）的软件 PWM；1ms 节拍单独用 pwm_ms_cnt 每 5 次中断累加，
   这样改 PWM 时隙数不会影响 sys_ms 毫秒计时；200us 时基把中断 CPU 占用从约 48% 降到约 24% */
void Timer0_ISR(void) interrupt 1 using 1
{
    unsigned char d;

    /* 模式 2 由硬件在溢出时自动把 TH0 重装到 TL0，无需软件写初值 */
    pwm_cnt++;
    if (pwm_cnt >= PWM_SLOTS) {
        pwm_cnt = 0;
    }
    pwm_ms_cnt++;
    if (pwm_ms_cnt >= 5) {
        pwm_ms_cnt = 0;
        sys_ms++;
    }

    d = out_duty;
    if (pwm_cnt < d) {
        LED = LED_ON_LEVEL;
    } else {
        LED = LED_OFF_LEVEL;
    }

    /* 蜂鸣器统一在 200us 中断里输出引脚电平，Alarm_Process 只负责 g_beep_on 节奏：
   优信 MH-FMD 有源版低电平触发，g_beep_on=1 时持续输出低电平，否则输出高电平 */
    if (g_beep_on) BUZZER = BUZZER_ON_LEVEL;
    else           BUZZER = BUZZER_OFF_LEVEL;
}

/* ============================================================
 * 语音软件串口接收：P3.2/INT0 下降沿 + Timer1 位采样
 * 9600 bit/s、8 位数据、1 停止位、无校验，LSB 先发
 * 11.0592MHz 下 1 位 = 96 个机器周期 = 104.17us（零误差）
 * ============================================================ */
void Int0_ISR(void) interrupt 0 using 2
{
    EX0 = 0;                 /* 接收期间关闭起始沿中断 */
    IE0 = 0;                 /* 清除可能锁存的下降沿标志 */
    TR1 = 0;
    TF1 = 0;
    g_uart_state = 0;
    g_uart_bit = 0;
    g_uart_shift = 0;
    TH1 = 0xA0;              /* 溢出后自动重装 0xA0：之后每位 96 机器周期 */
    /* 首段只数 13 周期（0xF3），把首采样点压回起始位中间：
       下降沿->INT0向量 3~8 周期 + 向量 LJMP 2 + ISR 16（到 SETB TR1）
       = 21~26 周期；+ 首段 13 + Timer1 响应/LJMP 3~8 + 现场保护/入口锁存 7
       （PUSH ACC/PSW 4 + MOV PSW,#18H 2 + 入口第一行锁存 VOICE_RX 1）
       = 46~56 周期 ≈ 50~61us；起始位中点 48 周期≈52.1us，
       首采样落在起始位 48%~58% 处。
       Timer1_ISR 一进来先锁存 rx_level，所有状态（起始/数据/停止）都读
       同一个时刻的电平，不再受分支指令多少影响；后续每位 96 周期（104.17us）零误差 */
    TL1 = 0xF3;
    ET1 = 1;                 /* 先开中断再启动定时器 */
    TR1 = 1;
}

void Timer1_ISR(void) interrupt 3 using 3
{
    bit rx_level;

    /* 关键：一进中断先锁存 RX，后面的所有分支都读 rx_level。
       这样起始位、8 个数据位、停止位的采样时刻完全一致，
       不会因为 if/else 分支或移位操作把数据位往后推 7~10us */
    rx_level = VOICE_RX;
    TF1 = 0;

    if (g_uart_state == 0) {
        /* 起始位中点：应为低电平，否则是干扰 */
        if (rx_level == 0) {
            /* 硬件在本次溢出时已自动把 TH1(0xA0) 装入 TL1，无需软件重装 */
            g_uart_state = 1;
            g_uart_bit = 0;
            g_uart_shift = 0;
        } else {
            TR1 = 0;
            ET1 = 0;
            IE0 = 0;
            EX0 = 1;
        }
    } else if (g_uart_state == 1) {
        /* 8 个数据位，LSB 先到 */
        g_uart_shift >>= 1;
        if (rx_level) g_uart_shift |= 0x80;
        g_uart_bit++;
        if (g_uart_bit >= 8) g_uart_state = 2;
    } else {
        /* 停止位中点：高电平表示帧有效，写入环形缓冲区；队列满则丢弃并计数 */
        if (rx_level) {
            if (((unsigned char)(g_voice_tail + 1) & VOICE_BUF_MASK) != g_voice_head) {
                g_voice_buf[g_voice_tail] = g_uart_shift;
                g_voice_tail = (unsigned char)((g_voice_tail + 1) & VOICE_BUF_MASK);
            } else {
                if (g_voice_overflow < 255) g_voice_overflow++;
            }
        }
        g_uart_state = 0;
        TR1 = 0;
        ET1 = 0;
        IE0 = 0;
        EX0 = 1;
    }
}

void main(void)
{
    unsigned int now;
    unsigned int last_10ms;
    unsigned int last_200ms;
    unsigned char cmd;

    Init_All();

    last_10ms = 0;
    last_200ms = 0;

    while (1) {
        /* 语音软件串口：按顺序处理环形队列里的全部字节 */
        while (g_voice_head != g_voice_tail) {
            cmd = g_voice_buf[g_voice_head];
            g_voice_head = (unsigned char)((g_voice_head + 1) & VOICE_BUF_MASK);
            Voice_Handle(cmd);
        }

        now = GetTime();

        if ((unsigned int)(now - last_10ms) >= 10U) {
            last_10ms = now;
            Task_10ms(now);
        }

        if ((unsigned int)(now - last_200ms) >= 200U) {
            last_200ms = now;
            Task_200ms();
        }

        /* 超声非阻塞状态机：主循环每圈推进，Echo 计时和超时都不阻塞按键扫描 */
        Ultrasonic_Poll();
    }
}
