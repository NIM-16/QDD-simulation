#include "foc.h"
#include <math.h>

/* ---------------- 内部工具 ---------------- */

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static void wrap_theta(float *theta)
{
    const float two_pi = 2.0f * FOC_PI;
    while (*theta >= two_pi) *theta -= two_pi;
    while (*theta < 0.0f)    *theta += two_pi;
}

/* ---------------- PI ---------------- */

float foc_pi_update(foc_pi_t *pi, float err, float dt)
{
    float p = pi->kp * err;
    pi->integral += pi->ki * err * dt;
    pi->integral = clampf(pi->integral, pi->integral_min, pi->integral_max);
    return clampf(p + pi->integral, pi->out_min, pi->out_max);
}

/* ---------------- 坐标变换 ---------------- */

/* 等幅 Clarke: iα = ia, iβ = (ia + 2*ib)/√3  （三相平衡时）
 * 更常用: iα = ia, iβ = (ia + 2*ib) * (1/√3)
 */
void foc_clarke(float ia, float ib, float ic, float *i_alpha, float *i_beta)
{
    (void)ic; /* 两相采样时 ic 未用；三相可改为 (2*ia - ib - ic)/3 等幅形式 */
    *i_alpha = ia;
    *i_beta  = (ia + 2.0f * ib) * FOC_SQRT3_INV;
}

void foc_park(float i_alpha, float i_beta, float sin_th, float cos_th,
              float *i_d, float *i_q)
{
    *i_d =  i_alpha * cos_th + i_beta * sin_th;
    *i_q = -i_alpha * sin_th + i_beta * cos_th;
}

void foc_inv_park(float v_d, float v_q, float sin_th, float cos_th,
                  float *v_alpha, float *v_beta)
{
    *v_alpha = v_d * cos_th - v_q * sin_th;
    *v_beta  = v_d * sin_th + v_q * cos_th;
}

/* ---------------- SVPWM（七段对称） ---------------- */

void foc_svpwm(float v_alpha, float v_beta, float v_bus,
               float *da, float *db, float *dc)
{
    float va, vb, vc;
    float vmax, vmin, vcom;
    float inv_vbus;

    if (v_bus < 1e-6f) {
        *da = *db = *dc = 0.5f;
        return;
    }

    inv_vbus = 1.0f / v_bus;

    /* αβ → 三相，再零序注入，等效七段 SVPWM */
    va = v_alpha;
    vb = -0.5f * v_alpha + 0.5f * FOC_SQRT3 * v_beta;
    vc = -0.5f * v_alpha - 0.5f * FOC_SQRT3 * v_beta;

    vmax = va;
    if (vb > vmax) vmax = vb;
    if (vc > vmax) vmax = vc;
    vmin = va;
    if (vb < vmin) vmin = vb;
    if (vc < vmin) vmin = vc;

    vcom = 0.5f * (vmax + vmin);
    *da = clampf(0.5f + (va - vcom) * inv_vbus, 0.0f, 1.0f);
    *db = clampf(0.5f + (vb - vcom) * inv_vbus, 0.0f, 1.0f);
    *dc = clampf(0.5f + (vc - vcom) * inv_vbus, 0.0f, 1.0f);
}

/* ---------------- FOC 主体 ---------------- */

void foc_init(foc_t *foc,
              float kp_d, float ki_d,
              float kp_q, float ki_q,
              float v_bus)
{
    float vmax;

    foc->v_bus  = v_bus;
    foc->id_ref = 0.0f;
    foc->iq_ref = 0.0f;
    foc->theta_e = 0.0f;
    foc->sin_theta = 0.0f;
    foc->cos_theta = 1.0f;

    foc->i_alpha = foc->i_beta = 0.0f;
    foc->i_d = foc->i_q = 0.0f;
    foc->v_d = foc->v_q = 0.0f;
    foc->v_alpha = foc->v_beta = 0.0f;
    foc->duty_a = foc->duty_b = foc->duty_c = 0.5f;

    /* 电压限幅：留一点裕量，约 0.95 * Vbus/√3（线电压约束近似） */
    vmax = 0.95f * v_bus * FOC_SQRT3_INV;

    foc->pi_id.kp = kp_d;
    foc->pi_id.ki = ki_d;
    foc->pi_id.integral = 0.0f;
    foc->pi_id.out_min = -vmax;
    foc->pi_id.out_max =  vmax;
    foc->pi_id.integral_min = -vmax;
    foc->pi_id.integral_max =  vmax;

    foc->pi_iq.kp = kp_q;
    foc->pi_iq.ki = ki_q;
    foc->pi_iq.integral = 0.0f;
    foc->pi_iq.out_min = -vmax;
    foc->pi_iq.out_max =  vmax;
    foc->pi_iq.integral_min = -vmax;
    foc->pi_iq.integral_max =  vmax;
}

void foc_reset(foc_t *foc)
{
    foc->pi_id.integral = 0.0f;
    foc->pi_iq.integral = 0.0f;
    foc->i_alpha = foc->i_beta = 0.0f;
    foc->i_d = foc->i_q = 0.0f;
    foc->v_d = foc->v_q = 0.0f;
    foc->v_alpha = foc->v_beta = 0.0f;
    foc->duty_a = foc->duty_b = foc->duty_c = 0.5f;
}

void foc_set_current_ref(foc_t *foc, float id_ref, float iq_ref)
{
    foc->id_ref = id_ref;
    foc->iq_ref = iq_ref;
}

void foc_set_theta(foc_t *foc, float theta_e)
{
    foc->theta_e = theta_e;
    wrap_theta(&foc->theta_e);
    foc->sin_theta = sinf(foc->theta_e);
    foc->cos_theta = cosf(foc->theta_e);
}

void foc_step(foc_t *foc, float ia, float ib, float ic, float dt)
{
    float id_err, iq_err;
    float vd, vq, vmag, vmax, scale;

    /* 1. Clarke */
    foc_clarke(ia, ib, ic, &foc->i_alpha, &foc->i_beta);

    /* 2. Park */
    foc_park(foc->i_alpha, foc->i_beta, foc->sin_theta, foc->cos_theta,
             &foc->i_d, &foc->i_q);

    /* 3. 电流环 PI → vd, vq */
    id_err = foc->id_ref - foc->i_d;
    iq_err = foc->iq_ref - foc->i_q;
    vd = foc_pi_update(&foc->pi_id, id_err, dt);
    vq = foc_pi_update(&foc->pi_iq, iq_err, dt);

    /* 电压圆限幅，防止过调制 */
    vmax = 0.95f * foc->v_bus * FOC_SQRT3_INV;
    vmag = sqrtf(vd * vd + vq * vq);
    if (vmag > vmax && vmag > 1e-9f) {
        scale = vmax / vmag;
        vd *= scale;
        vq *= scale;
    }
    foc->v_d = vd;
    foc->v_q = vq;

    /* 4. 逆 Park */
    foc_inv_park(foc->v_d, foc->v_q, foc->sin_theta, foc->cos_theta,
                 &foc->v_alpha, &foc->v_beta);

    /* 5. SVPWM → 占空比 */
    foc_svpwm(foc->v_alpha, foc->v_beta, foc->v_bus,
              &foc->duty_a, &foc->duty_b, &foc->duty_c);
}
