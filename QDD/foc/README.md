# FOC 磁场定向控制（PMSM）

纯 C 实现，覆盖电流环 FOC 核心链路：

`三相电流 → Clarke → Park → Id/Iq PI → 逆 Park → SVPWM → 三相占空比`

## 文件

| 文件 | 说明 |
|------|------|
| `foc.h` / `foc.c` | FOC 算法库 |
| `example_main.c` | 调用示例 |
| `sim/index.html` | 可视化闭环仿真（浏览器打开即可） |

## 可视化仿真

用浏览器直接打开：

```
foc/sim/index.html
```

或在本目录执行：

```bash
start sim/index.html
```

可调 Id/Iq 给定、电气转速、母线电压与 PI；实时显示 dq 电流、三相电流、占空比、Vd/Vq 与 αβ 矢量。算法与 `foc.c` 一致，电机为简化 dq 电气模型。

## 编译示例

```bash
gcc -O2 -Wall foc.c example_main.c -lm -o foc_demo
./foc_demo
```

Windows (MinGW):

```bash
gcc -O2 -Wall foc.c example_main.c -lm -o foc_demo.exe
foc_demo.exe
```

## 嵌入式接入要点

1. **电流采样**：PWM 谷点/中点触发 ADC，得到 `ia, ib`（可 `ic = -ia-ib`）。
2. **角度**：编码器 / 霍尔 / 观测器给出电气角 `θe`（rad），调用 `foc_set_theta`。
3. **周期中断**：调用 `foc_step`，把 `duty_a/b/c` 写入三相 PWM。
4. **给定**：`foc_set_current_ref(id_ref, iq_ref)`；表贴式 PMSM 常 `id_ref = 0`，`iq_ref` 由外环（速度/转矩）给出。

## API 速查

```c
foc_init(&foc, kp_d, ki_d, kp_q, ki_q, v_bus);
foc_set_current_ref(&foc, 0.0f, iq_ref);
foc_set_theta(&foc, theta_e);
foc_step(&foc, ia, ib, ic, dt);
/* 使用 foc.duty_a / duty_b / duty_c ∈ [0,1] */
```

## 注意

- PI 增益、电压限幅需按实机参数整定。
- 本模块未含速度环、弱磁、观测器、死区补偿；可在此基础上扩展。
- SVPWM 采用零序注入形式，与七段 SVPWM 占空比等效，便于 MCU 实现。
