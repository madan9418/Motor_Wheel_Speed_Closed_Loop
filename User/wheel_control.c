#include "wheel_control.h"

//当前数值-之前的 差  看看是正转还是反转 一圈是16384 半圈是8192 手册定的
//**只有一次采样内转动不足半圈，方向才是唯一确定的。**
int wheel_delta(uint16_t current, uint16_t previous)
{
    int delta = (int)current - (int)previous;
    if (delta > 8191) delta -= 16384;
    if (delta < -8192) delta += 16384;
    return delta;
}

//偶校验  判断1的个数是否奇数
int even_parity(uint16_t value)
{
    value ^= value >> 8;
    value ^= value >> 4;
    value ^= value >> 2;
    value ^= value >> 1;
    return (value & 1u) == 0;
}
//rpm 转每分
//根据芯片手册转一圈格数 ，除一圈格数换算成分钟 ，选每分钟当单位（时间毫秒要除/60000）

float wheel_rpm(int delta, unsigned elapsed_ms)
{
    return (float)delta * 60000.0f / (16384.0f * elapsed_ms);
}

/* Output is in permille. Initial gains are bench starting values. */
unsigned wheel_pi(float error, unsigned elapsed_ms, float *integral)
{
    const float proportional = 3.0f * error;
    float next = *integral + 5.0f * error * elapsed_ms / 1000.0f;
    if (next < 0.0f) next = 0.0f;
    if (next > 1000.0f) next = 1000.0f;
    if (!((proportional + next > 1000.0f && error > 0.0f) ||
          (proportional + next < 0.0f && error < 0.0f))) *integral = next;
    float output = proportional + *integral;
    if (output <= 0.0f) return 0;
    if (output >= 1000.0f) return 1000;
    return (unsigned)(output + 0.5f);
}
