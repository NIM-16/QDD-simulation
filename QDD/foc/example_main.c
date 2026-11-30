/**
 * FOC 调用示例（桌面仿真 / 嵌入式伪代码）
 *
 * 嵌入式中通常放在：
 *   - ADC 电流采样中断末尾，或
 *   - PWM 周期中断（如 10~20 kHz）
 */
#include "foc.h"
#include <stdio.h>
#include <math.h>

int main(void)
{
    foc_t foc;
    const float dt    = 1.0f / 10000.0f; /* 10 kHz 电流环 */
    const float v_bus = 24.0f;           /* 母线 24 V */
    float theta = 0.0f;
    float omega_e = 2.0f * FOC_PI * 50.0f; /* 电气 50 Hz，仅演示 */

    /* Id/Iq PI 增益需按电机 Rs、Ls、采样率整定 */
    foc_init(&foc, 0.5f, 200.0f, 0.5f, 200.0f, v_bus);
    foc_set_current_ref(&foc, 0.0f, 2.0f); /* Id*=0, Iq*=2A（转矩） */

    for (int n = 0; n < 5; ++n) {
        /* --- 实际系统：从 ADC / 编码器读取 --- */
        float ia = 2.0f * sinf(theta);
        float ib = 2.0f * sinf(theta - 2.0f * FOC_PI / 3.0f);
        float ic = -(ia + ib);

        foc_set_theta(&foc, theta);
        foc_step(&foc, ia, ib, ic, dt);

        printf("n=%d  Id=%.3f Iq=%.3f  duty=[%.3f %.3f %.3f]\n",
               n, foc.i_d, foc.i_q, foc.duty_a, foc.duty_b, foc.duty_c);

        /* --- 实际系统：写入 PWM 比较寄存器 --- */
        /* TIM1->CCR1 = foc.duty_a * PWM_PERIOD; ... */

        theta += omega_e * dt;
    }

    return 0;
}
