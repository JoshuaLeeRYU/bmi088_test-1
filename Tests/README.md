# 主机端单元测试

这两个测试不需要任何硬件，用来验证 `bmi088.c` 与 `bmi088_ahrs.c` 的逻辑：

| 文件 | 验证内容 |
|------|----------|
| `test_bmi088.c` | 用软件模拟的 BMI088 检查 SPI 时序（加速度计 dummy 字节、软复位、SPI 模式切换）、量程换算、安装方向重映射、错误码 |
| `test_ahrs.c`   | 四元数/欧拉角往返、常角速度积分精度、静止噪声下的漂移、20° 初始误差收敛、动态跟踪、2g 加速度门限 |

两者都只依赖 `math.h`，x86 / ARM / Linux / Windows 都可以编译。

## Windows（PowerShell + MinGW gcc）

```powershell
cd <工程根目录>
.\Tests\run_host_tests.ps1
```

## 手动编译

```bash
# 陀螺/加速度计
gcc -std=c11 -O2 -Wall -Wextra -I Core/Inc \
    Tests/test_bmi088.c Core/Src/bmi088.c -lm -o test_bmi088
./test_bmi088

# 姿态解算
gcc -std=c11 -O2 -Wall -Wextra -I Core/Inc \
    Tests/test_ahrs.c Core/Src/bmi088_ahrs.c -lm -o test_ahrs
./test_ahrs
```

也可以给 `test_ahrs` 传三个参数覆盖滤波参数，观察不同整定下的指标：

```bash
./test_ahrs 1e-6 1e-7 0.01     # q_angle, q_bias, r_accel
```

输出中的参考指标（本工程默认参数）：

```
[euler]   err < 0.0001 deg
[integ]   max attitude error ~ 0.1 deg (10 s, 660 dps)
[static]  roll+pitch max ~ 0.15 deg, yaw max ~ 0.25 deg (60 s)
[converge] 20 deg -> <1 deg < 0.1 s
[dynamic] roll+pitch mean ~ 0.2 deg, max ~ 1 deg
PASS
```
