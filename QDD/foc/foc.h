/**
 * FOC (Field-Oriented Control) — PMSM 磁场定向控制
 *
 * 流程: Ia,Ib,Ic + θe
 *   → Clarke → Park → Id/Iq PI → InvPark → SVPWM → 三相占空比
 */
#ifndef FOC_H
#define FOC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- 配置 ---------------- */
#ifndef FOC_PI
#define FOC_PI 3.14159265358979323846f
#endif

#ifndef FOC_SQRT3
#define FOC_SQRT3 1.7320508075688772f
#endif

#ifndef FOC_SQRT3_INV
#define FOC_SQRT3_INV 0.5773502691896257f /* 1/√3 */
#endif

#ifndef FOC_2_SQRT3
#define FOC_2_SQRT3 1.1547005383792517f /* 2/√3 */
#endif

/* ---------------- PI 控制器 ---------------- */
typedef struct {
    float kp;
    float ki;
    float integral;
    float out_min;
    float out_max;
    float integral_min;
    float integral_max;
} foc_pi_t;

/* ---------------- FOC 主状态 ---------------- */
typedef struct {
    /* 电流环 PI */
    foc_pi_t pi_id;
    foc_pi_t pi_iq;

    /* 电气角度 (rad)，通常由编码器/观测器提供 */
    float theta_e;
    float sin_theta;
    float cos_theta;

    /* Clarke / Park 中间量 */
    float i_alpha;
    float i_beta;
    float i_d;
    float i_q;

    /* 电压指令 (归一化或 V，与 v_bus 一致即可) */
    float v_d;
    float v_q;
    float v_alpha;
    float v_beta;

    /* SVPWM 输出：三相占空比 [0, 1] */
    float duty_a;
    float duty_b;
    float duty_c;

    /* 母线电压，用于限幅/标幺（可选） */
    float v_bus;

    /* 电流给定 */
    float id_ref;
    float iq_ref;
} foc_t;

/* ---------------- API ---------------- */

/** 初始化 FOC，设置电流环 PI 与默认限幅 */
void foc_init(foc_t *foc,
              float kp_d, float ki_d,
              float kp_q, float ki_q,
              float v_bus);

/** 重置积分与中间状态 */
void foc_reset(foc_t *foc);

/** 设置 Id / Iq 参考（A 或标幺，与采样一致） */
void foc_set_current_ref(foc_t *foc, float id_ref, float iq_ref);

/** 设置电气角 (rad) */
void foc_set_theta(foc_t *foc, float theta_e);

/**
 * 单周期 FOC 步进
 * @param ia, ib, ic  三相电流（若仅两相采样，可传 ic = -(ia+ib)）
 * @param dt          控制周期 (s)，用于 PI 积分
 */
void foc_step(foc_t *foc, float ia, float ib, float ic, float dt);

/* ---- 可单独调用的变换 / 调制 ---- */

void foc_clarke(float ia, float ib, float ic, float *i_alpha, float *i_beta);
void foc_park(float i_alpha, float i_beta, float sin_th, float cos_th,
              float *i_d, float *i_q);
void foc_inv_park(float v_d, float v_q, float sin_th, float cos_th,
                  float *v_alpha, float *v_beta);

/**
 * 空间矢量 PWM
 * v_alpha / v_beta 与母线电压同量纲时，内部按 v_bus 归一化到占空比 [0,1]
 */
void foc_svpwm(float v_alpha, float v_beta, float v_bus,
               float *da, float *db, float *dc);

/** PI 单步；err = ref - feedback */
float foc_pi_update(foc_pi_t *pi, float err, float dt);

#ifdef __cplusplus
}
#endif

#endif /* FOC_H */
