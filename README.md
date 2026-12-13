# BMI088 姿态解算库 + VOFA 测试程序

面向智能车比赛的 BMI088 六轴 IMU 库：**SPI 驱动 + 四元数中值积分 + 6 状态卡尔曼滤波（ESKF）+ 欧拉角/四元数输出 + VOFA 上位机测试**。

主函数里只需要 2 行调用；驱动与姿态解算不依赖 HAL，换 MCU 只改一个移植层文件。

---

## 1. 特性

| 功能 | 说明 |
|------|------|
| BMI088 驱动 | 加速度计 + 陀螺仪独立片选，软复位、量程/带宽/ODR 配置、温度读取，自动处理加速度计 SPI 的 dummy 字节 |
| 姿态传播 | 四元数**中值积分**（用相邻两拍角速度的平均值积分，误差 O(dt³)） |
| 数据融合 | **6 状态误差状态卡尔曼滤波**：姿态误差 δθ(3) + 陀螺零偏 δb(3)，用加速度计做观测量 |
| 输出 | 四元数 `[w,x,y,z]`、欧拉角（ZYX，单位度/弧度） |
| 上电标定 | 静止自动估计陀螺零偏，并用加速度计做初始水平对准 |
| 抗动态加速度 | 加速度模长门限 + 零偏学习门控，避免刹车/转弯把姿态和零偏带偏 |
| 采样 | TIM4 500 Hz 中断采样，实测 dt（中断被推迟也不会丢时间） |
| 上位机 | VOFA+ JustFloat，15 通道，460800 波特率 |
| 可移植 | `bmi088.c` / `bmi088_ahrs.c` 纯 C，不含任何 MCU 头文件；移植只实现 5 个回调 |
| 可验证 | `Tests/` 下有 PC 端单元测试（模拟 SPI 的 BMI088 + 姿态数值仿真） |

---

## 2. 目录结构

```
Core/Inc/
  bmi088.h             BMI088 寄存器/配置/数据结构/API
  bmi088_port.h        移植层接口（5 个回调）
  bmi088_ahrs.h        四元数 + ESKF 姿态解算 API
  bmi088_app.h         应用层：初始化 / 定时任务 / VOFA 通道定义
  vofa.h               VOFA+ JustFloat 发送（移植自 NJOSENS_MORTOR_C8T6）
  tim.h                TIM4（500 Hz 采样时基）
Core/Src/
  bmi088.c             驱动实现（含时序、换算、安装方向重映射）
  bmi088_port_stm32.c  STM32 HAL 移植层（SPI1 + PA4/PB0 片选）★移植只改这里
  bmi088_ahrs.c        中值积分 + 卡尔曼滤波 + 四元数/欧拉角
  bmi088_app.c         应用层：标定状态机、采样中断、VOFA 组帧
  vofa.c
  tim.c
  main.c               只保留 BMI088_App_Init() / BMI088_App_Loop()
Tests/                 PC 端单元测试（不参与固件编译）
```

数据流：

```
TIM4 更新中断 (500 Hz)
   └─ BMI088_App_TIM_ISR()
        ├─ BMI088_Read()      读一帧加速度/角速度（SPI，约 20 µs）
        └─ AHRS_Update()      中值积分 + 卡尔曼融合
main 主循环
   └─ BMI088_App_Loop()      50 Hz 通过 VOFA 上传姿态、原始数据、状态
```

---

## 3. 快速开始

### 3.1 编译

工程是 STM32CubeMX 生成的 CMake 工程（VS Code + CMake Tools / Ninja）。

```bash
cmake --preset Release
cmake --build build/Release
```

`build/Release/bmi088_test.elf` 即可烧录。

> **建议用 Release 构建**。Debug（-O0）下软浮点滤波明显更慢；如果需要单步调试，
> 可以把 `AHRS_Update()` 从定时器中断挪到主循环（见第 6 节），或在 `CMakeLists.txt`
> 里给库文件单独加 `-O2`。

### 3.2 上电流程

1. 上电后 **保持车身静止约 1 秒**（500 个静止样本的零偏标定）；
2. 标定完成后自动进入运行状态，开始输出姿态；
3. 如果传感器没接好，程序不会死机：每 500 ms 重试一次，接好后自动恢复。

### 3.3 VOFA+ 设置

1. 数据格式选 **JustFloat**；
2. 串口波特率 **460800**；
3. 通道数 **15**（JustFloat 会自动识别，按下面顺序显示）。

| 通道 | 含义 | 单位 | 通道 | 含义 | 单位 |
|----:|------|------|---:|------|------|
| 0 | roll 横滚 | ° | 8 | acc_y | m/s² |
| 1 | pitch 俯仰 | ° | 9 | acc_z | m/s² |
| 2 | yaw 偏航 | ° | 10 | gyro_x | °/s |
| 3 | qw | - | 11 | gyro_y | °/s |
| 4 | qx | - | 12 | gyro_z | °/s |
| 5 | qy | - | 13 | 温度 | °C |
| 6 | qz | - | 14 | 状态：0=INIT 1=CALIB 2=RUN 3=ERROR | - |
| 7 | acc_x | m/s² | | | |

> 状态通道一直是 3，说明传感器初始化失败：用调试器看 `g_bmi088_app.init_status`
> （-2 = 加速度计 ID 错，-3 = 陀螺仪 ID 错）。

### 3.4 典型波形

- 静止时 roll/pitch 应在 0° 附近，抖动 < 0.5°；
- 绕 Z 轴转动，yaw 跟着变化，roll/pitch 基本不动；
- 把板子倾斜 90°，roll 或 pitch 应稳定在 ±90°（不要出现缓慢漂移）；
- 温度通道应接近室温。

---

## 4. main.c 里只有这些

```c
#include "bmi088_app.h"

int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_TIM4_Init();

  BMI088_App_Init();

  while (1)
  {
    BMI088_App_Loop();
  }
}
```

---

## 5. 移植到自己的工程

### 5.1 分层

```
应用层  bmi088_app.c      ← STM32 相关（定时器、VOFA），可按需替换
解算层  bmi088_ahrs.c     ← 纯 C，与硬件无关
驱动层  bmi088.c          ← 纯 C，只调用 bmi088_port_t
移植层  bmi088_port_stm32.c ← 唯一需要按平台改写的文件
```

### 5.2 移植层接口（`bmi088_port.h`）

```c
typedef struct bmi088_port
{
    void    (*cs_acc)(uint8_t level);      /* 1=释放, 0=选中 */
    void    (*cs_gyro)(uint8_t level);
    int32_t (*spi_transfer)(uint8_t *tx, uint8_t *rx, uint16_t len); /* 0=成功 */
    void    (*delay_ms)(uint32_t ms);
    void    (*init)(void);                 /* 可选，CS 引脚初始化；可为 NULL */
} bmi088_port_t;
```

**换成别的 MCU / 别的 SPI**：复制 `bmi088_port_stm32.c`，把 4 个 HAL 调用换成你的
平台函数，然后：

```c
bmi088_config_t cfg = BMI088_CONFIG_DEFAULT;
bmi088_t imu;
BMI088_Init(&imu, &你的_port, &cfg);
bmi088_data_t data;
BMI088_Read(&imu, &data);                  /* data.gyro: rad/s, data.acc: m/s² */
```

如果只是换 SPI 外设/引脚，改 `bmi088_port_stm32.c` 里的 `hspi1`、
`bmi088_port_init()` 和 `main.h` 中的 `ACC_CS_*` / `GYRO_CS_*` 宏即可。

### 5.3 时间基准

`AHRS_Update()` 需要传入本次采样的 `dt`（秒）。推荐做法：

- 用一个 1 MHz 计数的定时器产生采样中断，在中断里读 `CNT` 求差得到 dt
  （本工程 `app_measure_dt()` 就是这么做的）；
- 没有条件时也可以直接传固定值 `1.0f / 采样率`，只要中断周期稳定。

### 5.4 只想要库，不要 app 层？

完全没问题。删掉 `bmi088_app.c/h`、`vofa.c/h`，在自己的定时器里：

```c
static ahrs_t ahrs;
static bmi088_t imu;

void IMU_Init(void)
{
    bmi088_config_t cfg = BMI088_CONFIG_DEFAULT;
    BMI088_Init(&imu, &bmi088_port_stm32, &cfg);
    AHRS_Init(&ahrs, NULL, NULL, NULL);   /* 也可以传入标定好的零偏 */
}

void IMU_Task_1kHz(void)                  /* 定时器中断里调用 */
{
    bmi088_data_t d;
    BMI088_Read(&imu, &d);
    AHRS_Update(&ahrs, d.gyro, d.acc, 0.001f);

    ahrs_euler_t e;
    AHRS_GetEuler(&ahrs, &e);             /* e.roll / e.pitch / e.yaw，单位度 */
}
```

---

## 6. 姿态解算算法

### 6.1 坐标系约定

- `q = [qw, qx, qy, qz]` 表示 **机体系 → 世界系** 的旋转（右手系）；
- 世界系 Z 轴竖直向上，重力加速度为 `[0, 0, +g]`；
- 静止水平放置时 BMI088 加速度计输出约 `[0, 0, +9.80665]`，与约定一致；
- 欧拉角采用航空顺序 ZYX（yaw → pitch → roll），`roll/pitch ∈ [-180°,180°]/[-90°,90°]`。

### 6.2 中值积分（姿态传播）

陀螺仪输出的是角速度，一个周期内用**前后两拍的平均值**作为等效角速度：

```
ω_mid = ( ω(k-1) + ω(k) ) / 2 - bias
Δq    = [ cos(|ω_mid|dt/2),  sin(|ω_mid|dt/2) · ω_mid/|ω_mid| ]
q(k)  = normalize( q(k-1) ⊗ Δq )
```

相比“直接用当前角速度积分”的欧拉法，中值积分把截断误差从 O(dt²) 降到 O(dt³)；
`sin/cos` 在小角度时用泰勒展开（`sin(x)/x ≈ 1/2 - x²/48`），中断里没有三角函数。

### 6.3 卡尔曼滤波（ESKF）

状态取误差量 `x = [δθ(3), δb(3)]`：δθ 为姿态误差旋转矢量（机体系），δb 为陀螺零偏误差。

**预测**

```
δθ' = -[ω×]·δθ - δb + n_θ
δb' = n_b

 F  = [ I-[ω×]dt   -I·dt ]      Q = diag(q_angle, q_angle, q_angle,
        [    0         I   ]              q_bias,  q_bias,  q_bias)·dt
 P' = F·P·Fᵀ + Q
```

**量测**（加速度计）

```
h(q) = R(q)ᵀ·[0,0,1]          预测的重力方向（机体系）
ν    = a/|a| - h              新息
H    = [h×]                   3×3 观测矩阵
S    = H·Pθθ·Hᵀ + R
K    = P·Hᵀ·S⁻¹
δθ̂   = K1·ν ,  δb̂ = K2·ν
q    ← q ⊗ Δq(δθ̂) ,  bias ← bias + δb̂
P    ← (I - K·H)·P
```

对 3 维姿态误差做滤波（而不是 4 维四元数）避免了四元数范数方向的不可观状态，
矩阵只有 3×3，`AHRS_Update()` 的栈占用 648 字节。

### 6.4 两个工程上的处理（重要）

1. **绕重力轴的旋转不可观**：加速度计感知不到偏航。代码把 `δθ̂`、`δb̂` 在重力方向
   上的分量投影掉，否则噪声会在偏航角和偏航零偏上慢慢积分，出现每分钟几度的漂移。
2. **零偏学习门控**：只有“加速度模长非常接近 1g 且新息很小”的样本才更新零偏。
   否则刹车/转弯的动加速度会被误学成陀螺零偏，而零偏一旦学错会长时间污染姿态。

### 6.5 默认参数

`AHRS_CONFIG_DEFAULT` = `{ q_angle, q_bias, r_accel, acc_gate, bias_max }`

| 参数 | 默认值 | 作用 | 调大 | 调小 |
|------|--------|------|------|------|
| `q_angle` | 1e-6 | 姿态过程噪声 (rad²/s) | 更信任加速度计、倾斜收敛快、振动下更抖 | 更信任陀螺、更平滑 |
| `q_bias` | 1e-7 | 零偏随机游走 ((rad/s)²/s) | 零偏跟踪快，但更易被运动加速度带偏 | 零偏更稳定 |
| `r_accel` | 0.01 | 归一化加速度量测噪声 | 更信任陀螺、抗振动/加减速 | 更信任加速度计 |
| `acc_gate` | 0.03 | 加速度模长门限（`abs(|a|/g - 1)`） | 允许更大动态加速度参与修正 | 更严格，动态加速度直接跳过 |
| `bias_max` | 0.2 rad/s | 零偏限幅 | - | - |

**整定建议（智能车）**

- 赛道平整、主要用 yaw 控制：保持默认即可；yaw 由陀螺积分，加速度计只纠正 roll/pitch。
- 车振动大、roll/pitch 抖：把 `r_accel` 加到 `0.05~0.1`，或把 `q_angle` 减到 `1e-7`。
- 长直道 yaw 慢慢跑偏：先确认上电标定时车是静止的；仍偏大说明零偏随温度漂移，
  可把 `q_bias` 适当加大（如 `1e-6`）或缩短两次标定的间隔。
- 急刹车时 pitch 被拉偏：把 `acc_gate` 减到 `0.02`；代价是颠簸时更容易跳过修正。
- 需要更快跟随真实倾斜（例如坡道）：把 `q_angle` 加到 `1e-5`。

也可以在 PC 上先用 `Tests/test_ahrs 1e-5 1e-7 0.02` 这种形式对比指标，再烧到板子上。

---

## 7. 外设配置（`.ioc` 已改好）

| 外设 | 配置 | 用途 |
|------|------|------|
| SPI1 | Master，Mode 3（CPOL=High/CPHA=2Edge），9 MHz，软件 NSS | BMI088 |
| PA4 | GPIO 输出，默认高，标签 `ACC_CS` | 加速度计片选 |
| PB0 | GPIO 输出，默认高，标签 `GYRO_CS` | 陀螺仪片选 |
| USART1 | 460800 8N1，TX=PA9 | VOFA+ |
| TIM4 | 72 MHz / 72 = 1 MHz 计数，ARR=1999 → **500 Hz** 更新中断，优先级 1 | 采样时基 |

本工程相对原始工程还改了：

- `stm32f1xx_hal_conf.h`：打开 `HAL_TIM_MODULE_ENABLED`；
- `STM32F103xx_FLASH.ld` 与 `.ioc`：栈从 0x400 增加到 **0x800**（滤波矩阵需要约 700 字节栈）；
- `cmake/stm32cubemx/CMakeLists.txt`：加入 `tim.c`；
- 顶层 `CMakeLists.txt`：加入 `bmi088*.c` / `vofa.c`。

> 改了采样率？只改 TIM4 的 `Period`（和 `Prescaler`）即可：`dt` 由计数器实测，
> 代码会自动适应；加速度计/陀螺仪的 ODR 在 `BMI088_CONFIG_DEFAULT` 里改。

---

## 8. 常见问题

**Q1：状态通道一直是 3（ERROR），读不到 ID**

- 检查 3.3 V 供电、GND 共地；
- 检查 SPI1 的 SCK/MISO/MOSI（PA5/PA6/PA7）和两个片选（PA4/PB0）；
- 用调试器看 `g_bmi088_app.init_status`：`-2` = 加速度计 ID 不是 0x1E，`-3` = 陀螺仪不是 0x0F；
- BMI088 对 SPI 模式有要求：必须是 Mode 3（或 Mode 0），本工程已配置为 Mode 3。

**Q2：VOFA 没有波形**

- 数据格式是否选了 **JustFloat**、波特率 **460800**、通道数 **15**；
- 串口 TX 是否接对（PA9 → USB 转串口 RX）；
- 上电后先看状态通道：0/1 表示还在初始化/标定，3 表示初始化失败。

**Q3：yaw 会慢慢漂移**

6 轴 IMU 没有磁力计，yaw 只能靠陀螺积分，零偏误差会直接积分成角度漂移，这是原理决定的。
本库通过“上电静止标定 + 卡尔曼零偏估计”把漂移压到很小（仿真中 60 s < 0.3°），
但温度变化、剧烈振动仍会带来残余漂移。智能车通常每次发车前重新上电标定即可。

**Q4：急加速/急刹车时 pitch 或 roll 跳变**

加速度计测量的是“比力”，刹车时水平方向也有加速度，会被误认为重力方向。
本库用 `acc_gate` 把模长明显偏离 1g 的样本跳过（默认 3%），因此 0.3g 以上的持续
加减速不会影响姿态；更小的加速度仍会带来少量倾斜误差，这是 6 轴 IMU 的固有限制。
有轮速/编码器时可以用向心加速度做补偿，再进一步收紧门限。

**Q5：Debug 构建下姿态更新很慢/中断占用高**

Debug 是 `-O0`，软浮点运算没有优化。比赛请用 Release；或把 `AHRS_Update()` 从
定时器中断移到主循环（采样仍在中断里，主循环检测到新样本再解算）。

**Q6：板子旋转安装怎么办？**

不用在应用层转换，直接改配置里的安装方向即可：

```c
bmi088_config_t cfg = BMI088_CONFIG_DEFAULT;
/* 例：IMU 绕 Z 转了 90°：传感器 Y 轴 -> 机体 X 轴，传感器 X 轴 -> 机体 -Y 轴 */
cfg.mount_axis[0] = 1; cfg.mount_sign[0] =  1;
cfg.mount_axis[1] = 0; cfg.mount_sign[1] = -1;
cfg.mount_axis[2] = 2; cfg.mount_sign[2] =  1;
```

注意 `mount_axis` 必须是右手系的合法置换，否则姿态会镜像。

---

## 9. 性能

- Release（-Os，软浮点）下 `AHRS_Update()` 约 1 万条指令量级，估算 **0.15~0.25 ms/次**；
  500 Hz 采样时约占 8~12% CPU，1 kHz 时约 15~25%。
- `BMI088_Read()` 每次 3 段 SPI 共 18 字节，9 MHz 下约 20 µs。
- 栈：`AHRS_Update()` 648 B + 调用链，2 KB 栈足够。
- 内存：全局对象约 1 KB（滤波器协方差 3×3×3 + 应用状态），无动态分配。

---

## 10. 验证

`Tests/` 下有两个不依赖硬件的测试：

```powershell
.\Tests\run_host_tests.ps1
```

- `test_bmi088`：用软件模拟的 BMI088 检查 SPI 时序、dummy 字节、软复位、量程换算、
  安装方向重映射、错误码；
- `test_ahrs`：四元数/欧拉角往返、积分精度、静止漂移、收敛速度、动态跟踪、门限。

当前默认参数下的结果：

```
[euler]   err < 0.0001 deg
[integ]   max attitude error 0.097 deg (10 s, |ω|=1.15 rad/s)
[static]  roll+pitch max 0.15 deg, yaw max 0.25 deg (60 s)
[converge] 20 deg -> <1 deg : 0.058 s
[dynamic] roll+pitch mean 0.26 deg, max 1.06 deg
PASS
```
