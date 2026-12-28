# STM32F407 单轮转速控制

打开 `Motor_Wheel_Speed_Closed_Loop.uvprojx`，在 Keil 中选择 WheelSpeed_F407，使用 Rebuild 重新生成固件。目标为 STM32F407VET6，内部时钟 16 MHz，F4 标准外设库。当前版本为手册设计与桌面仿真，尚待目标板验证。

## 从编码器到占空比

1. `transfer16` 独立控制每个 16 位帧的片选，等待 TXE、RXNE 和 BSY，超时返回失败。
2. `encoder_read` 发送带偶校验的读命令，再发送空操作取回上一帧的回复，并检查校验位与错误位。`sample` 检查 DIAAGC 的磁场及就绪标志，再读取 ANGLECOM 的 14 位角度。
3. 每约 10 ms 采样一次。用实际间隔和有符号计数差计算转速，假定编码器在轮轴上、两次有效采样间转动不足半圈。若改装在电机轴，要重新设计采样周期并换算减速比。
4. PI 控制使用滤波轮速，输出限制在 0–1000 千分比。开环模式则直接使用指定占空比。默认停止。异常采样会将 PWM 清零，恢复采样后须再次下达运行指令。

## 引脚和命令

| 功能 | 引脚及假设 |
|---|---|
| AS5047P | PA4 片选，PA5 SCK，PA6 MISO，PA7 MOSI。SPI1 模式 1，16 位，1 MHz |
| 电机驱动器控制输入 | PB6，TIM4_CH1，20 kHz，高电平有效。设计为固定正转的 PWM 输入，驱动板的方向、使能及电气条件须按实际型号确认 |
| 串口 | PA2 TX，PA3 RX，USART2，115200、8N1 |

命令以换行结束。`pwm 300` 表示开环 30%，`rpm 90` 表示闭环 90 rpm，`stop` 停止。启动需要两次有效采样。串口每 100 ms 输出一行，`rpm_x10` 为有符号转速的十倍，`duty_permille` 为占空比千分数。转向与定义相反时检查安装方向和 ENCODER_DIRECTION。PI 参数、方向监测和堵转判定阈值都是未在真实电机调校的初值。

## 桌面实验

`Sim/wheel_sim.c` 使用与固件相同的角度差分、测速和 PI 函数，另用一阶模型模拟电机。用支持 C11 的桌面编译器同时编译此文件与 User/wheel_control.c 即可运行，标准输出为 CSV。例如在 Visual Studio 开发者命令提示符进入 Sim 目录，执行：

```bat
cl /nologo /utf-8 /std:c11 wheel_sim.c ..\User\wheel_control.c /Fe:wheel_sim.exe
wheel_sim.exe > simulated.csv
```

模型假设满占空比稳态速度为 300 rpm，时间常数为 0.20 s，6 s 时施加相当于 20 rpm 稳态降速的负载阶跃。开环占空比固定 30%，闭环目标为 90 rpm。simulated.csv 和 simulated-response.png 是模拟结果。SPI 电平时序、电机实际响应和实机恢复时间需上板测量。
