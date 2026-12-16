# BMI088 姿态解算库 · 使用说明

面向智能车比赛的 BMI088 六轴 IMU 库：**SPI 驱动 + 四元数中值积分 + 6 状态卡尔曼滤波（ESKF）+ 欧拉角/四元数输出 + VOFA+ 上位机测试**。

- `main()` 里只留 3 行调用；
- 驱动、姿态解算都是纯 C，不含 HAL，换 MCU 只改一个移植层文件；
- 附带 PC 端单元测试，不需要硬件就能验证算法。
- 运行中可以调用 `BMI088_App_Recalibrate()`（按键/串口命令触发）重新标定零偏并把航向归零。

> 本文档按「先跑起来 → 再看懂 → 最后移植/调参」的顺序组织。
> 只想知道怎么用，看第 1、2 章；遇到问题看第 5 章；想了解原理看第 7 章。

---

## 目录

1. [快速上手（5 分钟）](#1-快速上手5-分钟)
2. [在代码里使用](#2-在代码里使用)
3. [常用修改一览](#3-常用修改一览)
4. [参数整定](#4-参数整定)
5. [结果判读与调试](#5-结果判读与调试)
6. [文件结构与数据流](#6-文件结构与数据流)
7. [算法说明](#7-算法说明)
8. [移植到其它工程](#8-移植到其它工程)
9. [测试与验证](#9-测试与验证)
10. [资源占用](#10-资源占用)
11. [常见问题 FAQ](#11-常见问题-faq)

---

## 1. 快速上手（5 分钟）

### 1.1 硬件接线

| BMI088 模块 | STM32F103C8T6 | 说明 |
|---|---|---|
| VCC | 3.3V | **不要接 5V** |
| GND | GND | 必须共地 |
| SCL / SCK | PA5 | SPI1_SCK |
| SDA / SDI / MOSI | PA7 | SPI1_MOSI |
| SDO / MISO | PA6 | SPI1_MISO |
| CSB1（加速度计片选） | PA4 | 低电平选中 |
| CSB2（陀螺仪片选） | PB0 | 低电平选中 |
| INT1 / INT3 | 不接 | 本工程用定时器轮询，不用中断引脚 |
| USB 转串口 RX | PA9（USART1_TX） | VOFA+ 数据 |
| USB 转串口 GND | GND | 与板子共地 |

> 有些模块把两颗芯片的片选引成 CS1/CS2，有些丝印是 `ACC_CS` / `GYRO_CS`，对应关系以模块原理图为准；
> 如果接反了，初始化会返回“ID 不正确”（见 5.2）。

### 1.2 编译下载

工程是 STM32CubeMX 生成的 CMake 工程（VS Code + CMake Tools + Ninja）。

```bash
cmake --preset Release
cmake --build build/Release
```

烧录 `build/Release/bmi088_test.elf`。

> **比赛/日常使用请用 Release**。Debug 是 `-O0`，软浮点滤波会慢 2~3 倍；
> 需要单步调试滤波过程时，可以把 `AHRS_Update()` 挪到主循环（见 8.3）。

### 1.3 上电

1. 上电后 **保持板子完全静止约 1 秒**（500 个静止样本的陀螺零偏标定）；
2. 标定完成后自动进入运行状态，VOFA 通道 14 从 `1` 变成 `2`；
3. 传感器没接好也不会死机：程序每 500 ms 重试一次，接好后自动恢复。
4. 运行中想重新标定：调用一次 `BMI088_App_Recalibrate()`（按键用法见 2.4）。

### 1.4 VOFA+ 设置

1. 数据格式选 **JustFloat**；
2. 串口波特率 **460800**，8N1；
3. 通道数 **15**（JustFloat 会自动识别帧长，不用手动填）。

| 通道 | 含义 | 单位 | 通道 | 含义 | 单位 |
|----:|------|------|---:|------|------|
| 0 | roll 横滚 | ° | 8 | acc_y | m/s² |
| 1 | pitch 俯仰 | ° | 9 | acc_z | m/s² |
| 2 | yaw 偏航 | ° | 10 | gyro_x | °/s |
| 3 | qw | – | 11 | gyro_y | °/s |
| 4 | qx | – | 12 | gyro_z | °/s |
| 5 | qy | – | 13 | 温度 | °C |
| 6 | qz | – | 14 | 状态：0=INIT 1=CALIB 2=RUN 3=ERROR | – |
| 7 | acc_x | m/s² | | | |

### 1.5 第一次使用检查清单

- [ ] 通道 14 = **2**（不是 1/3）；
- [ ] 板子水平静止：roll/pitch ≈ 0°，acc ≈ `[0, 0, 9.8]`；
- [ ] 板子倾斜 90°：roll（或 pitch）稳定在 ±90°，不是缓慢爬升；
- [ ] 绕 Z 轴慢慢转一圈：yaw 跟着变，roll/pitch 基本不动；
- [ ] 温度通道接近室温（十几到二十几度）；
- [ ] 静止时 gyro 三轴都在 ±1 °/s 以内（越小说明零偏标定越好）。

---

## 2. 在代码里使用

### 2.1 main.c 只需要这些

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

  BMI088_App_Init();          /* ≈160 ms，失败不阻塞，会自动重试 */

  while (1)
  {
    BMI088_App_Loop();        /* 非阻塞：VOFA 上传 + 失败重试 */
  }
}
```

`BMI088_App_Init()` 返回 `BMI088_OK`（0）或错误码；不检查也能正常工作（内部进入 ERROR 状态并重试）。

### 2.2 读取姿态

应用层已经把最新姿态放在全局对象 `g_bmi088_app` 里：

```c
#include "bmi088_app.h"

ahrs_quat_t  q;
ahrs_euler_t e;
float        bias[3];

/* ⚠ 姿态是在 TIM4 中断里更新的，主循环读取时要和中断互斥，避免读到一半 */
uint32_t primask = __get_PRIMASK();
__disable_irq();
AHRS_GetQuaternion(&g_bmi088_app.ahrs, &q);
AHRS_GetBias(&g_bmi088_app.ahrs, bias);  /* 零偏估计，rad/s */
__set_PRIMASK(primask);

AHRS_QuatToEuler(&q, &e);                /* e.roll / e.pitch / e.yaw，单位度 */

if (g_bmi088_app.state == BMI088_APP_STATE_RUN) { /* 标定完成，数据可用 */ }
```

常用接口：

| 函数 | 说明 |
|---|---|
| `AHRS_GetQuaternion(&ahrs, &q)` | 取四元数 `[w,x,y,z]`（机体系→世界系） |
| `AHRS_GetEuler(&ahrs, &e)` | 取欧拉角，单位 **度**，ZYX 顺序 |
| `AHRS_GetEulerRad(&ahrs, &r, &p, &y)` | 取欧拉角，单位 **弧度** |
| `AHRS_GetBias(&ahrs, bias)` | 取三轴陀螺零偏，rad/s |
| `AHRS_Reset(&ahrs, acc, bias)` | 用当前加速度重新做水平对准（yaw 归 0） |
| `AHRS_QuatToEuler / AHRS_QuatFromEuler` | 四元数 ↔ 欧拉角换算工具 |
| `BMI088_App_Recalibrate()` | 请求重新标定零偏并重新水平对准（非阻塞，见 2.4） |

### 2.3 只想要驱动，或只想要算法

三层可以单独拆开用，头文件互不依赖 HAL。

**只用 BMI088 驱动**（自己写滤波/控制）：

```c
#include "bmi088.h"
#include "bmi088_port.h"     /* 本工程已提供 bmi088_port_stm32 */

static bmi088_t imu;

void IMU_Init(void)
{
    bmi088_config_t cfg = BMI088_CONFIG_DEFAULT;
    BMI088_Init(&imu, &bmi088_port_stm32, &cfg);
}

void IMU_Read(bmi088_data_t *d)
{
    BMI088_Read(&imu, d);    /* d->acc: m/s², d->gyro: rad/s, d->temp: °C */
}
```

**只用姿态解算**（例如把 MPU6050 的数据喂进来）：

```c
#include "bmi088_ahrs.h"

static ahrs_t ahrs;

void AHRS_Start(void)
{
    AHRS_Init(&ahrs, NULL, NULL, NULL);      /* 参数默认，单位四元数起步 */
}

void AHRS_Step(const float gyro_rad_s[3], const float acc_m_s2[3], float dt)
{
    AHRS_Update(&ahrs, gyro_rad_s, acc_m_s2, dt);

    ahrs_euler_t e;
    AHRS_GetEuler(&ahrs, &e);
}
```

> 输入要求：`gyro` 单位 rad/s、`acc` 单位 m/s²，都是**机体系**；
> 加速度静止时模长要接近 9.80665，否则会被模长门限跳过（见 4、5.3）。

### 2.4 运行中重新标定（按键触发）

运行一段时间后温度变了、或者想重新找一次水平，可以调用：

```c
int32_t BMI088_App_Recalibrate(void);   /* 非阻塞，可在主循环或按键中断里调用 */
```

它做的是“重新标定陀螺零偏 + 重新水平对准”：

- 调用后只置一个请求标志，真正的动作在**下一个 TIM4 采样中断**里开始；
- 状态机进入 `CALIB`（VOFA 通道 14 变成 `1`），重新收集 `BMI088_APP_CALIB_SAMPLES` 个
  静止样本（默认 500 个，500 Hz 下约 1 秒）；
- 收满后：用这些样本重新计算陀螺零偏，用加速度均值重新做水平对准
  （roll/pitch 归位、**yaw 清零**），然后自动回到 `RUN`（通道 14 = `2`）；
- 返回值：`BMI088_OK` = 请求已受理；`BMI088_ERR_PARAM` = 传感器还在 INIT/ERROR，未就绪；
- 若超过 `BMI088_APP_CALIB_TIMEOUT_MS`（默认 5000 ms）还没收满静止样本，则自动放弃本次标定，
  保持原来的零偏和姿态继续运行；把该宏设为 0 表示一直等待。上电首次标定不设超时。

**按键接法**：把按键配成一个 GPIO 输入（上拉或下拉按你的电路），下面两种写法任选其一。

方式一：主循环轮询（最简单，推荐）：

```c
#define KEY_PRESSED()  (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET) /* 低电平有效 */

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

        if (KEY_PRESSED())
        {
            HAL_Delay(20);                      /* 简单消抖 */
            if (KEY_PRESSED())
            {
                (void)BMI088_App_Recalibrate(); /* 发起重新标定 */
                while (KEY_PRESSED()) { }       /* 等松手，避免重复触发 */
            }
        }
    }
}
```

方式二：EXTI 外部中断（CubeMX 里把按键引脚配成 GPIO_EXTI，并打开对应 NVIC）：

```c
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == KEY_Pin)              /* KEY_Pin 换成你的按键宏 */
    {
        (void)BMI088_App_Recalibrate();   /* 只置标志，立即返回，适合放在中断里 */
    }
}
```

**使用时注意：**

- 调用后要**保持车静止约 1 秒**，建议在发车前停稳后再按；
- 标定期间姿态通道（roll/pitch/yaw/四元数）**暂停更新**，等通道 14 回到 `2` 再使用；
  加速度/陀螺/温度通道仍实时更新，可在 VOFA 里确认板子是否真的静止；
- 标定完成会把 **yaw 清零**，相当于同时做了一次“航向归零”；
- 如果失败（静不下来）会超时回到 RUN，原来的零偏和姿态保留；
- 调试器里看 `calib_done_count`（成功次数）和 `calib_abort_count`（超时放弃次数），
  可确认按键请求是否真正生效；
- 如果车正在用姿态做控制，建议只在停车时触发，或在调用前自己加一个“车速为 0”的判断。

---

## 3. 常用修改一览

| 想改什么 | 改哪里 | 怎么改 |
|---|---|---|
| 采样/融合频率（默认 500 Hz） | `Core/Src/tim.c` | `htim4.Init.Prescaler` / `htim4.Init.Period`；`dt` 由计数器实测，代码自动适应 |
| 加速度计量程（默认 ±6g） | `BMI088_CONFIG_DEFAULT` | `acc_range` 取 `BMI088_ACC_RANGE_3G/6G/12G/24G` |
| 加速度计 ODR（默认 800 Hz） | 同上 | `acc_odr` 取 `BMI088_ACC_ODR_xxx`，建议不低于采样率 |
| 陀螺量程（默认 ±1000 dps） | 同上 | `gyro_range`，猛打方向/碰撞多可换 ±2000 |
| 陀螺带宽（默认 116 Hz@1000 Hz） | 同上 | `gyro_bw`，车振动大可用 `BMI088_GYRO_BW_47_400`（需相应降采样率） |
| IMU 旋转安装 | `bmi088_config_t.mount_axis / mount_sign` | 见 5.4 |
| VOFA 上传频率（默认 50 Hz） | `Core/Inc/bmi088_app.h` | `BMI088_APP_VOFA_HZ` |
| VOFA 通道数 | `Core/Inc/vofa.h` + `bmi088_app.c` | `DATA_NUM` 与 `app_vofa_send()` 里的 `Vofa_Data_Write` 对应修改 |
| 标定采样数（默认 500 个） | `Core/Inc/bmi088_app.h` | `BMI088_APP_CALIB_SAMPLES` |
| 运行中重新标定超时（默认 5000 ms） | `Core/Inc/bmi088_app.h` | `BMI088_APP_CALIB_TIMEOUT_MS`，0 = 一直等待 |
| 滤波参数 | `Core/Inc/bmi088_ahrs.h`（或 `bmi088_app.h` 的 `BMI088_APP_AHRS_CFG`） | 改 `AHRS_CONFIG_DEFAULT`，整定方法见第 4 章 |

---

## 4. 参数整定

默认参数在 [bmi088_ahrs.h](Core/Inc/bmi088_ahrs.h)：

```c
#define AHRS_CONFIG_DEFAULT { 1.0e-6f, 1.0e-7f, 1.0e-2f, 0.03f, 0.2f }
/*                     q_angle  q_bias  r_accel acc_gate bias_max */
```

| 参数 | 默认值 | 作用 | 调大 | 调小 |
|------|--------|------|------|------|
| `q_angle` | 1e-6 | 姿态过程噪声 (rad²/s) | 更信任加速度计、倾斜跟随快、振动下更抖 | 更信任陀螺、更平滑 |
| `q_bias` | 1e-7 | 零偏随机游走 ((rad/s)²/s) | 零偏跟踪快，但更容易被运动加速度带偏 | 零偏更稳定 |
| `r_accel` | 0.01 | 归一化加速度量测噪声 | 更信任陀螺、抗振动/加减速 | 更信任加速度计 |
| `acc_gate` | 0.03 | 加速度模长门限 `abs(\|a\|/g − 1)` | 允许更大的动态加速度参与修正 | 更严格，动态加速度直接跳过 |
| `bias_max` | 0.2 | 零偏估计限幅 (rad/s) | – | – |

**按场景调整：**

| 现象 | 建议 |
|---|---|
| 车振动大、roll/pitch 抖 | `r_accel` → 0.05~0.1，或 `q_angle` → 1e-7 |
| 需要更快跟随真实倾斜（坡道） | `q_angle` → 1e-5 |
| 急刹车/急加速时 pitch 被拉偏 | `acc_gate` → 0.02 |
| 静止时姿态仍有缓慢漂移 | 先查标定（5.2），再考虑 `q_bias` → 1e-6 |
| 小车主要用 yaw，roll/pitch 只是参考 | 保持默认即可，yaw 不受加速度计影响 |

调参前建议先在 PC 上跑仿真对比：

```bash
# 参数顺序：q_angle q_bias r_accel
./Tests/bin/test_ahrs.exe 1e-5 1e-7 0.02
```

输出里的 `[static]`（静止漂移）、`[converge]`（收敛速度）、`[dynamic]`（动态误差）可以直接横向比较。

---

## 5. 结果判读与调试

### 5.1 正常表现

| 场景 | 期望 |
|---|---|
| 水平静止 | roll/pitch ≈ 0°（±0.5°），acc ≈ `[0, 0, 9.8]`，gyro 三轴 ≤ ±1 °/s |
| 倾斜 90° | roll 或 pitch 到 ±90°，**稳定不爬升** |
| 绕 Z 轴旋转 | yaw 跟随，roll/pitch 基本不变 |
| 绕 X/Y 轴旋转 | roll/pitch 跟随；yaw 会因为欧拉角分解而跟着变化（正常现象） |
| 用力晃动后放下 | 0.5~1 s 内 roll/pitch 自动回正；yaw 的变化会保留（无绝对航向参考） |

### 5.2 调试器里值得看的变量（`g_bmi088_app`）

| 变量 | 含义 | 正常值 |
|---|---|---|
| `state` | 0=INIT 1=CALIB 2=RUN 3=ERROR | 上电 1 s 后为 2 |
| `init_status` | 初始化返回码 | 0；`-2` 加速度计 ID 错，`-3` 陀螺仪 ID 错，`-4` SPI 失败 |
| `ahrs.bias[3]` | 陀螺零偏估计 (rad/s) | 标定后 < 0.01（≈0.6 °/s） |
| `sample_count` | 运行后累计样本 | 每 2 ms +1 |
| `acc_used_count` | 其中用到加速度计的次数 | 静止时应 ≈ `sample_count` |
| `read_error` | SPI 读失败次数 | 0 |
| `dt` | 最近一次采样周期 | ≈ 0.002 s |
| `calib_done_count` | 成功完成的标定次数（上电 + 按键） | 上电后 ≥1，每按一次 +1 |
| `calib_abort_count` | 运行中重新标定超时放弃的次数 | 0 |
| `calib_ticks` | 本次标定已经过的采样数（CALIB 时递增） | 完成后归零 |

如果 `acc_used_count / sample_count` 明显小于 1，说明加速度计修正被门限大量跳过
（振动或持续加减速），此时 roll/pitch 只靠陀螺积分，会慢慢漂——可以把 `acc_gate` 放宽。

### 5.3 为什么 yaw 会“自己旋转”（重点）

这是 6 轴 IMU 的**原理性现象**，不是滤波器坏了：

```
yaw = ∫ (gyro_z − 零偏) dt
```

加速度计只能感知重力方向，约束 roll/pitch，对绕重力轴的旋转（yaw）没有任何信息。
代码里也刻意做了处理：把加速度修正量投影到重力垂直面（[bmi088_ahrs.c](Core/Src/bmi088_ahrs.c)
中“绕重力轴的旋转不可观”一段），不让它污染 yaw。所以 yaw 只能靠陀螺积分，
**残余零偏会 1:1 积分成角度漂移**：剩 0.5 °/s 就是 30°/min。

残余零偏主要来自：

1. **温漂**（最符合“运行一段时间后才开始转”）：芯片跑几分钟后温度上升，零偏跟着变；
2. **上电标定不干净**：标定那 1 秒里板子动过；
3. **振动/安装应力**：电机一转，MEMS 零偏会随振动偏移。

**三步定位：**

1. 断电重上电，手离开板子，等通道 14 = 2；用调试器看 `g_bmi088_app.ahrs.bias[3]`，
   正常应 < 0.01 rad/s。如果接近 ±0.2（限幅值），说明标定被破坏或零偏估计跑飞了。
2. 板子放桌上 60 s，记录 yaw 变化速率，和通道 12（gyro_z）比较：
   - 两者一致 → 纯零偏，属于正常物理现象；
   - yaw 在转但 gyro_z ≈ 0 → 看下一步。
3. 对比 `acc_used_count` 和 `sample_count`：如果加速度计修正大部分被跳过，
   roll/pitch 也会漂。另外确认烧录的固件、VOFA 通道顺序没有被改动过。

**实用对策：**

- 智能车只需**相对航向**：每次发车前把当前朝向置 0，用相对 yaw 控制。
  现在可以直接调用 `BMI088_App_Recalibrate()`（见 2.4，按键触发）：它重新做一次静止零偏标定 +
  水平对准，并把 **yaw 清零**，相当于同时完成了“重新标定零偏”和“航向归零”。
  如果只想把 yaw 清零、不想重新标定零偏，也可以自己加一个只旋转四元数的函数：

  ```c
  /* 只把当前朝向置为 0°，保留 roll/pitch，不重新标定零偏。 */
  void AHRS_ResetYaw(ahrs_t *a)
  {
      ahrs_euler_t e;
      AHRS_QuatToEuler(&a->q, &e);
      e.yaw = 0.0f;
      AHRS_QuatFromEuler(&a->q, &e);
  }
  ```

- 需要**绝对航向**（不随上电方向变化）：必须加磁力计（如 AK09918），或融合轮速/舵机角，
  这是 6 轴 IMU 做不到的。
- 长时间比赛/温度变化明显：车停稳后用按键触发 `BMI088_App_Recalibrate()` 重新标定一次，
  可以消掉大部分温漂。

### 5.4 安装方向不对（IMU 在车上转了角度）

不用在应用层再转一次，直接改配置的安装方向：

```c
bmi088_config_t cfg = BMI088_CONFIG_DEFAULT;
/* 例：IMU 相对车体绕 Z 轴转了 90°：
 * 传感器 Y 轴 -> 车体 X 轴，传感器 X 轴 -> 车体 -Y 轴 */
cfg.mount_axis[0] = 1;  cfg.mount_sign[0] =  1;
cfg.mount_axis[1] = 0;  cfg.mount_sign[1] = -1;
cfg.mount_axis[2] = 2;  cfg.mount_sign[2] =  1;

BMI088_Init(&imu_dev, &bmi088_port_stm32, &cfg);
```

`mount_axis[i]` 表示“车体 i 轴取传感器的哪一轴”，`mount_sign` 是符号。
必须是右手系合法置换（行列式 +1），否则姿态会镜像。默认 `{0,1,2}` / `{1,1,1}`。

---

## 6. 文件结构与数据流

```
Core/Inc/
  bmi088.h             驱动：寄存器、配置、数据结构、API
  bmi088_port.h        移植层接口（5 个回调）
  bmi088_ahrs.h        姿态解算：四元数 + ESKF API 与参数
  bmi088_app.h         应用层：初始化 / 定时任务 / 配置宏
  vofa.h               VOFA+ JustFloat 发送
  tim.h                TIM4（500 Hz 采样时基）
Core/Src/
  bmi088.c             驱动实现（SPI 时序、换算、安装方向重映射）
  bmi088_port_stm32.c  STM32 HAL 移植层（SPI1 + PA4/PB0 片选）★移植只改这里
  bmi088_ahrs.c        中值积分 + 卡尔曼滤波 + 四元数/欧拉角
  bmi088_app.c         应用层：标定状态机、采样中断、VOFA 组帧
  vofa.c
  tim.c
  main.c               只有 App_Init / App_Loop
Tests/                 PC 端单元测试（不参与固件编译）
```

数据流：

```
TIM4 更新中断（500 Hz，优先级 1）
  └─ BMI088_App_TIM_ISR()
       ├─ BMI088_Read()      SPI 读一帧（约 20 µs）
       └─ AHRS_Update()      中值积分 + 卡尔曼融合
主循环
  └─ BMI088_App_Loop()      50 Hz 组帧 → USART1 中断发送
```

状态机：

```
上电 → INIT ──初始化成功──→ CALIB ──收满 500 个静止样本──→ RUN
         └────初始化失败────→ ERROR ──每 500 ms 重试──┘

RUN ──调用 BMI088_App_Recalibrate()（按键）──→ CALIB
CALIB ──收满样本──→ RUN（更新零偏、重新水平对准、yaw 清零）
CALIB ──超时（约 5 s，仅运行中触发）──→ RUN（保留原零偏与姿态）
```

---

## 7. 算法说明

### 7.1 坐标系约定

- `q = [qw, qx, qy, qz]`：**机体系 → 世界系** 的旋转（右手系）；
- 世界系 Z 轴竖直向上，重力加速度 `[0, 0, +g]`；
- 静止水平放置时 BMI088 加速度计输出约 `[0, 0, +9.80665]`，与约定一致；
- 欧拉角 ZYX 顺序：yaw（绕 Z）→ pitch（绕 Y）→ roll（绕 X）。

### 7.2 中值积分

一个周期内用前后两拍角速度的平均值作为等效角速度：

```
ω_mid = (ω(k-1) + ω(k)) / 2 − bias
Δq    = [ cos(|ω_mid|dt/2), sin(|ω_mid|dt/2)·ω_mid/|ω_mid| ]
q(k)  = normalize( q(k-1) ⊗ Δq )
```

相比直接用当前角速度积分（欧拉法），截断误差从 O(dt²) 降到 O(dt³)。
小角度时 `sin/cos` 用泰勒展开，中断里没有三角函数。

### 7.3 卡尔曼滤波（6 状态 ESKF）

状态 `x = [δθ(3), δb(3)]`：姿态误差旋转矢量 + 陀螺零偏误差。

```
预测： δθ' = −[ω×]δθ − δb + n_θ ,  δb' = n_b
       F = [ I−[ω×]dt   −I·dt ;  0   I ]
       P' = F·P·Fᵀ + Q

量测： h  = R(q)ᵀ·[0,0,1]            预测重力方向（机体系）
       ν  = a/|a| − h                新息
       H  = [h×]
       S  = H·Pθθ·Hᵀ + R
       K  = P·Hᵀ·S⁻¹
       δθ̂ = K1·ν ,  δb̂ = K2·ν
       q ← q ⊗ Δq(δθ̂) ,  bias ← bias + δb̂ ,  P ← (I−K·H)·P
```

对 3 维姿态误差做滤波（不是 4 维四元数协方差），避免了四元数范数方向的不可观状态，
矩阵只有 3×3。`AHRS_Update()` 栈占用 648 字节。

两个关键工程处理：

1. **绕重力轴的修正被投影掉**：加速度计感知不到偏航，如果不投影，噪声会在 yaw 上慢慢积分；
2. **零偏学习门控**：只有“模长非常接近 1g 且新息很小”的样本才更新零偏，
   避免把刹车/转弯的动加速度误学成零偏（零偏学错会长时间污染姿态）。

---

## 8. 移植到其它工程

### 8.1 分层

```
应用层  bmi088_app.c        ← STM32 相关（定时器、VOFA），可替换
解算层  bmi088_ahrs.c       ← 纯 C，与硬件无关
驱动层  bmi088.c            ← 纯 C，只调用 bmi088_port_t
移植层  bmi088_port_stm32.c ← 唯一需要按平台改写的文件
```

### 8.2 移植层接口

```c
typedef struct bmi088_port
{
    void    (*cs_acc)(uint8_t level);       /* 1=释放(高), 0=选中(低) */
    void    (*cs_gyro)(uint8_t level);
    int32_t (*spi_transfer)(uint8_t *tx, uint8_t *rx, uint16_t len); /* 0=成功 */
    void    (*delay_ms)(uint32_t ms);
    void    (*init)(void);                  /* 可选：CS 引脚初始化，可为 NULL */
} bmi088_port_t;
```

换 MCU / 换 SPI：复制 `bmi088_port_stm32.c`，把 HAL 调用替换成你的平台函数即可。
如果只是换 SPI 外设或引脚，改 `hspi1`、`bmi088_port_init()` 和 `main.h` 里的
`ACC_CS_*` / `GYRO_CS_*` 宏。

### 8.3 时间基准

`AHRS_Update()` 需要传入本次采样周期 `dt`（秒）。推荐：

- 用 1 MHz 计数的定时器产生采样中断，中断里读 `CNT` 求差（本工程 `app_measure_dt()`）；
- 中断周期足够稳定时，也可以直接传固定值 `1.0f / 采样率`。

如果想把滤波从中断挪到主循环（Debug 或主循环很闲时）：

```c
static bmi088_t      imu;
static bmi088_data_t imu_data;
static ahrs_t        ahrs;

volatile uint8_t imu_ready;
volatile float   imu_dt;

void TIM_ISR(void)                    /* 500 Hz */
{
    BMI088_Read(&imu, &imu_data);     /* 中断里只采样 */
    imu_dt = 0.002f;
    imu_ready = 1;
}

void main_loop(void)
{
    if (imu_ready) {
        imu_ready = 0;
        AHRS_Update(&ahrs, imu_data.gyro, imu_data.acc, imu_dt);
    }
}
```

### 8.4 本工程对 CubeMX 工程的改动

| 文件 | 改动 |
|---|---|
| `bmi088_test.ioc` | 新增 TIM4（1 MHz 计数、ARR=1999 → 500 Hz 中断、优先级 1）；栈 0x400 → 0x800 |
| `Core/Src/tim.c` `Core/Inc/tim.h` | CubeMX 生成 |
| `Core/Src/stm32f1xx_it.c` | 增加 `TIM4_IRQHandler`，USER CODE 里调用 `BMI088_App_TIM_ISR()` |
| `Core/Inc/stm32f1xx_hal_conf.h` | 打开 `HAL_TIM_MODULE_ENABLED` |
| `STM32F103xx_FLASH.ld` | `_Min_Stack_Size = 0x800` |
| `CMakeLists.txt` / `cmake/stm32cubemx/CMakeLists.txt` | 加入新源文件 |

用 CubeMX 重新生成代码时，以上改动会保留：中断调用和 `BMI088_App_Init/Loop`
都在 `USER CODE` 区内。

---

## 9. 测试与验证

`Tests/` 下有两个不依赖硬件的测试：

```powershell
.\Tests\run_host_tests.ps1
```

| 测试 | 内容 |
|---|---|
| `test_bmi088` | 用软件模拟的 BMI088 检查 SPI 时序（加速度计 dummy 字节、软复位、SPI 模式切换）、量程换算、安装方向重映射、错误码 |
| `test_ahrs` | 四元数/欧拉角往返、常角速度积分精度、静止漂移、大初始误差收敛、动态跟踪、2g 门限 |

当前默认参数下的结果：

```
[euler]    err < 0.0001 deg
[integ]    max attitude error 0.097 deg   (10 s, |ω| = 1.15 rad/s)
[static]   roll+pitch max 0.15 deg, yaw max 0.25 deg  (60 s)
[converge] 20 deg → <1 deg : 0.058 s
[dynamic]  roll+pitch mean 0.26 deg, max 1.06 deg
PASS
```

也可以传参数扫参：

```bash
./Tests/bin/test_ahrs.exe <q_angle> <q_bias> <r_accel>
```

---

## 10. 资源占用

| 项目 | 数值（Release，-Os） |
|---|---|
| 整机 Flash | 23.0 KB / 64 KB（含 HAL） |
| 整机 RAM | 3.70 KB / 20 KB（含 2 KB 栈、512 B 堆） |
| 库代码 | `bmi088.c` 1.5 KB、`bmi088_ahrs.c` 4.6 KB、`bmi088_app.c` 1.3 KB、`vofa.c` 0.2 KB |
| `AHRS_Update()` | 约 0.15~0.25 ms/次（72 MHz、软浮点），500 Hz 约占 8~12% CPU |
| `BMI088_Read()` | 约 20 µs/次（9 MHz SPI，18 字节） |
| `AHRS_Update()` 栈 | 648 B（调用链约 800 B） |
| 动态内存 | 无（全部静态分配） |

> 上面是估算值，实际可在调试器里用 DWT 周期计数器测量。

---

## 11. 常见问题 FAQ

**Q1：通道 14 一直是 3（ERROR），读不到 ID**

- 查 3.3 V 供电、共地；
- 查 SPI1：PA5/PA6/PA7、CS PA4/PB0 有没有接对、有没有接反；
- 调试器看 `g_bmi088_app.init_status`：`-2` 加速度计 ID 不是 0x1E，`-3` 陀螺仪不是 0x0F，`-4` SPI 传输失败；
- SPI 必须是 **Mode 3**（本工程已配置），9 MHz 以内。

**Q2：VOFA 没有波形**

- 数据格式是不是 **JustFloat**，波特率 **460800**；
- PA9（TX）是否接到 USB 转串口的 RX；
- 上电后先看状态通道：0/1 表示还在初始化/标定，3 表示初始化失败。

**Q3：yaw 会自己旋转 / 慢慢漂**

见 [5.3](#53-为什么-yaw-会自己旋转重点)。这是 6 轴 IMU 的固有限制，
靠“上电静止标定 + 零偏估计”只能减小、不能消除。比赛用相对航向（发车前 yaw 置 0）；
上电标定之后温度变了，可按键调用 `BMI088_App_Recalibrate()` 重新标定（见 2.4）。

**Q4：急加速/急刹车时 pitch 或 roll 跳变**

加速度计测的是“比力”，刹车时水平方向也有加速度，会被误认为重力方向。
本库用 `acc_gate`（默认 3%）把模长明显偏离 1g 的样本跳过，0.3g 以上的持续加减速不会影响姿态；
更小的加速度仍有少量倾斜误差，这是 6 轴 IMU 的固有限制。有轮速时可做向心加速度补偿。

**Q5：放回桌面后姿态自己“转”一下才稳定**

晃动过程中加速度模长不接近 1g，修正被门限跳过，姿态只靠陀螺积分；放下后门限恢复，
滤波器用 0.5~1 s 把 roll/pitch 拉回重力方向。这期间欧拉角（尤其 yaw）会有一次明显变化，属正常现象。

**Q6：Debug 构建下很慢 / 中断占用高**

Debug 是 `-O0`，软浮点没优化。比赛用 Release；或把 `AHRS_Update()` 移到主循环（8.3）。

**Q7：板子旋转安装怎么办？**

改 `mount_axis` / `mount_sign`，见 5.4。

**Q8：想 1 kHz 采样可以吗？**

可以。把 TIM4 的 `Period` 改成 **999**（1 MHz / 1000 = 1 kHz，`dt` 自动适应），同时把陀螺 ODR
提到 2000 Hz（`BMI088_GYRO_BW_532_2000` 或 `BMI088_GYRO_BW_230_2000`）、加速度计 ODR 至少
1600 Hz（`BMI088_ACC_ODR_1600HZ`）。注意 CPU 占用会翻倍（约 15~25%）。

**Q9：能用在别的芯片上吗？**

能。`bmi088.c`、`bmi088_ahrs.c` 只依赖 `<stdint.h>` / `<math.h>`，移植层按 8.2 重写即可。
姿态解算不依赖 float FPU，M0/M3/M4 都能跑（M4 有 FPU 会快很多）。

**Q10：怎么用按键重新标定？**

调用 `BMI088_App_Recalibrate()` 即可，主循环轮询按键或 EXTI 回调里调用都行，
完整示例、状态变化和超时行为见 [2.4](#24-运行中重新标定按键触发)。

---

## 附：版本与许可

- 本工程代码可自由用于学习与比赛；
- BMI088 寄存器定义参考 Bosch BMI08x SensorAPI 与数据手册；
- VOFA+ 协议：JustFloat，帧尾 `0x00 0x00 0x80 0x7F`。
