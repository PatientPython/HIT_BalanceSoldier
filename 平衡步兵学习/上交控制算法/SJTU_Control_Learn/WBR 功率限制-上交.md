# WBR 功率限制

## 1. 电机功率估计

$$
P = K_r I^2 + K_{ew} I \omega + K_{|w|} |\omega| \quad (1)
$$

> **公式 (1) 物理含义**：
> 直流无刷电机总功率消耗模型。
>
> * $K_r I^2$：**热损耗（铜损）**，电流流过线圈产生的焦耳热，与电流平方成正比。
> * $K_{ew} I \omega$：**机械功率**，电机对外做功部分。$I$ 表征力矩，$\omega$ 表征转速。
> * $K_{|w|} |\omega|$：**摩擦损耗**，轴承摩擦与风阻，与转速绝对值成正比。

## 2. 功率约束方程

电机电流-力矩映射关系：
$$
I = m_T T \quad (2)
$$

> **公式 (2) & (3) 推导说明**：
>
> * 公式 (2) 描述了电流与力矩的线性关系 ($I = m_T T$)。
> * 公式 (3) 将电流替换为力矩，并对左右轮求和，得到底盘总功率表达式。这是后续基于力矩控制进行功率估算的基础。

考虑左右轮电机，将式 (2) 代入式 (1)，得到底盘功率方程：
$$
\begin{aligned}
P &= \sum_{i=L,R} (K_r m_T^2 T_i^2 + K_{ew} m_T \omega_i T_i + K_{|w|} |\omega_i|) \\
&= K_r m_T^2 (T_{lw,L}^2 + T_{lw,R}^2) + K_{ew} m_T (\dot{\theta}_{w,L} T_{lw,L} + \dot{\theta}_{w,R} T_{lw,R}) + K_{|w|} (|\dot{\theta}_{w,L}| + |\dot{\theta}_{w,R}|) \quad (3)
\end{aligned}
$$

**控制律**：
$$
u = K(x_d - x) \quad (4)
$$

> **公式 (4) LQR 控制律**：
> 机器人的力矩输出 $u$ 由状态误差 $(x_d - x)$ 决定。
>
> * $x$：当前状态（位移、速度、倾角等）。
> * $x_d$：目标状态。
> * $K$：LQR 增益矩阵。

其中：
$$
x = [s \ \dot{s} \ \phi \ \dot{\phi} \ \theta_{l,L} \ \dot{\theta}_{l,L} \ \theta_{l,R} \ \dot{\theta}_{l,R} \ \theta_b \ \dot{\theta}_b]^T
$$
$$
u = [T_{lw,L} \ T_{lw,R} \ T_{bl,L} \ T_{bl,R}]^T
$$
$$
x_d = [s_d \ \dot{s}_d \ \phi_d \ \dot{\phi}_d \ 0 \ 0 \ 0 \ 0 \ 0 \ 0]^T
$$

### K 矩阵结构与物理影响映射表

下表展示了 $4 \times 10$ 的 LQR 增益矩阵 $K$ 如何将状态误差映射到控制力矩。

| 控制量 $u$ \ 状态量 $x$ | $s$ (位移) | $\dot{s}$ (速度) | $\phi$ (航向) | $\dot{\phi}$ (航向率) | $\theta_{l,L}$ (左腿角) | $\dot{\theta}_{l,L}$ (左腿速) | $\theta_{l,R}$ (右腿角) | $\dot{\theta}_{l,R}$ (右腿速) | $\theta_b$ (机体角) | $\dot{\theta}_b$ (机体速) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **$T_{lw,L}$ (左轮)** | $K_{1,1}$ <font color="blue">共模(平移)</font> | $K_{1,2}$ <font color="blue">共模(平移)</font> | $K_{1,3}$ <font color="red">差模(转向)</font> ($\approx -K_{2,3}$) | $K_{1,4}$ <font color="red">差模(转向)</font> ($\approx -K_{2,4}$) | $K_{1,5}$ <font color="blue">共模(平移)</font> | $K_{1,6}$ <font color="blue">共模(平移)</font> | $K_{1,7}$ <font color="blue">共模(平移)</font> | $K_{1,8}$ <font color="blue">共模(平移)</font> | $K_{1,9}$ <font color="gray">影响较小</font> | $K_{1,10}$ <font color="gray">影响较小</font> |
| **$T_{lw,R}$ (右轮)** | $K_{2,1}$ <font color="blue">共模(平移)</font> | $K_{2,2}$ <font color="blue">共模(平移)</font> | $K_{2,3}$ <font color="red">差模(转向)</font> ($\approx -K_{1,3}$) | $K_{2,4}$ <font color="red">差模(转向)</font> ($\approx -K_{1,4}$) | $K_{2,5}$ <font color="blue">共模(平移)</font> | $K_{2,6}$ <font color="blue">共模(平移)</font> | $K_{2,7}$ <font color="blue">共模(平移)</font> | $K_{2,8}$ <font color="blue">共模(平移)</font> | $K_{2,9}$ <font color="gray">影响较小</font> | $K_{2,10}$ <font color="gray">影响较小</font> |
| **$T_{bl,L}$ (左髋)** | $K_{3,1}$ | $K_{3,2}$ | $K_{3,3} \approx 0$ <font color="green">解耦</font> | $K_{3,4} \approx 0$ <font color="green">解耦</font> | $K_{3,5}$ | $K_{3,6}$ | $K_{3,7}$ | $K_{3,8}$ | $K_{3,9}$ | $K_{3,10}$ |
| **$T_{bl,R}$ (右髋)** | $K_{4,1}$ | $K_{4,2}$ | $K_{4,3} \approx 0$ <font color="green">解耦</font> | $K_{4,4} \approx 0$ <font color="green">解耦</font> | $K_{4,5}$ | $K_{4,6}$ | $K_{4,7}$ | $K_{4,8}$ | $K_{4,9}$ | $K_{4,10}$ |

> **表注说明**：
>
> * <font color="blue">**共模（平移/平衡）**</font>：主要影响机器人的前后运动和平衡。左右轮参数符号通常相同（$K_{1,x} \approx K_{2,x}$）。在近似计算中，常将左右腿对应的项合并（如 $K_{i,5}+K_{i,7}$）。
> * <font color="red">**差模（转向/旋转）**</font>：主要影响机器人的航向。左右轮参数符号通常相反（$K_{1,x} \approx -K_{2,x}$），产生差速力矩。
> * <font color="green">**解耦**</font>：转向状态（$\phi, \dot{\phi}$）对髋关节力矩几乎无影响，体现了转向与平衡的解耦特性。

## 3. 观察矩阵 K，结合实际控制中表现，有以下特点

(1) 纯旋转中状态量 $x_3, x_4$ 外分量产生的控制输出分量基本为 0，旋转+移动复合运动中旋转对轮电机控制量的影响依然可近似认为与移动产生的影响解耦。即：
$K$矩阵是4✕10的矩阵，第三列和第四列分别对应角度变量和角速度变量。
所以$K_{i,3}(\phi_d - \phi)$
$$
T_{lw, i, rot} = K_{i,3}(\phi_d - \phi) + K_{i,4}(\dot{\phi}_d - \dot{\phi}) \quad (5)
$$
($K_{1,3} \approx -K_{2,3}, K_{1,4} \approx -K_{2,4}$)

> **公式 (5) 物理含义详解**：
>
> * **$T_{lw, i, rot}$**：指轮电机输出力矩中，专门用于**转向（旋转）**的分量。
> * **$K_{i,3}(\phi_d - \phi)$**：**回正力矩**。当航向角 $\phi$ 存在误差时，产生力矩将车头“拉”回目标方向。
> * **$K_{i,4}(\dot{\phi}_d - \dot{\phi})$**：**转向阻尼**。防止转向过快或超调，相当于转向动作的“刹车”。
> * **$K_{1,3} \approx -K_{2,3}$**：体现了**差速转向**原理。要产生旋转力矩，左右轮必须施加方向相反（或大小不同）的力。
> * **全状态反馈与解耦**：虽然 LQR 数学上是全状态反馈（每个状态影响每个电机），但物理优化结果显示，转向状态 ($\phi, \dot{\phi}$) 主要影响轮子差速，对髋关节影响极小；而平衡状态主要影响轮子共模力矩。因此可以将转向力矩 $T_{lw, i, rot}$ 视为独立叠加的分量。

(2) 移动 & 平衡控制中，注意到 $K_{i,1}, K_{i,2}, K_{i,11}, K_{i,12}$ 均小于 0。结合 PID 控制倒立摆的思路，可以发现 $s_d - s$, $\dot{s}_d - \dot{s}$ 产生的影响为使轮反向运动。瞬态平衡点含义等价于 速度误差 $\Rightarrow$ 腿倾角，再通过对腿倾角的控制分量 ($K_{i,5 \sim 8}$) 使轮电机向前运动。

(3) 机体倾角产生的控制分量远小于腿倾角产生的控制分量，忽略该部分分量在功率计算的误差允许范围内。

(4) 对于平衡控制，功率峰值对应以下 3 种情况：

* (a) 加速过程，腿部大倾角产生较大的控制电流；
* (b) 高速状态，电机高转速状态的功率，与 $\dot{\theta}_w$ 高度关联；
* (c) 减速过程，高转速状态轮电机继续向前加速。

> **物理机理深度解析**：
>
> * **解耦特性**：LQR 矩阵中控制转向的列参数（$\phi, \dot{\phi}$）对左右轮通常呈现对称反向特性（如 $K_{L} \approx -K_{R}$），因此转向动作产生的力矩与直线运动产生的力矩在物理上可视为独立叠加。
> * **倒立摆加速逻辑**：LQR 控制器实现加速的物理过程为“反向造势”。当 $\dot{s}_d > \dot{s}$（需要加速）时，控制器首先输出负向力矩使轮子后转，导致机体（腿部）前倾，利用重力分量产生加速度。因此，**“期望的加速度”在数学上等价于“期望的腿部倾角”**，这为后文将 $\theta_l$ 替换为 $(\dot{s}_d - \dot{s})$ 提供了物理依据。
> * **核心代换关系**：为了将复杂的矩阵运算转化为可计算的功率公式，引入以下两个关键代换：
>   1. **力矩/电流 $\approx$ 速度误差**：$I \propto T \propto (\dot{s}_d - \dot{s})$。原理：LQR 控制器通过增大电流来消除速度误差。误差越大，电流越大。
>   2. **转速 $\approx$ 当前速度**：$\omega \approx \dot{s} / R_{wheel}$。原理：车辆行驶速度与轮子转速成正比。

## 5. 对力矩进行一定放缩和简化

$$
\begin{aligned}
T_{lw, i, \theta_l} &= -K_{i,5}\theta_{l,L} - K_{i,6}\dot{\theta}_{l,L} - K_{i,7}\theta_{l,R} - K_{i,8}\dot{\theta}_{l,R} \\
&\approx -(K_{i,5} + K_{i,7})\theta_l - (K_{i,6} + K_{i,8})\dot{\theta}_l \quad (6)
\end{aligned}
$$
($K_{1,5} + K_{1,7} \approx K_{2,5} + K_{2,7}$, $K_{i,6} + K_{i,8} \approx \dots$)

> **工程近似原理：模态解耦与线性叠加**
>
> 本文档中的力矩估算基于**线性系统叠加原理**，将复杂的整车运动解耦为**平移（共模）**和**旋转（差模）**两个独立模态分别处理，最终叠加得到总力矩。
>
> 1. **平移模态（共模近似）**：
>     * **物理场景**：直线行驶、前后平衡。
>     * **运动特征**：左右腿/轮运动状态一致（$\theta_{l,L} \approx \theta_{l,R}$, $\dot{s}_L \approx \dot{s}_R$）。
>     * **近似方法**：忽略左右腿微小差异，将左右对应的反馈增益**相加**（如 $K_{i,5} + K_{i,7}$），视为“腿部整体倾角”对轮子的总作用。
>
> 2. **旋转模态（差模近似）**：
>     * **物理场景**：原地转向、行进间调整航向。
>     * **运动特征**：左右轮运动状态相反（$\Delta \phi$ 导致 $T_L \approx -T_R$）。
>     * **近似方法**：利用 LQR 参数的反对称性（$K_{L} \approx -K_{R}$），提取专门用于转向的力矩分量 $T_{rot}$。
>
> 3. **叠加原理**：
>     由于 LQR 是线性控制器 ($u = Kx$)，总输出力矩等于各模态分量之和：
>     $$ T_{total} \approx T_{平移(共模)} + T_{旋转(差模)} $$
>     这种处理方式在保证工程精度的前提下，极大地简化了功率估算模型的复杂度。

$$
T_{lw, L} \sim -K_\phi (\phi_d - \phi) + K_{\theta_l} \theta_l \quad (7)
$$
$$
T_{lw, R} \sim K_\phi (\phi_d - \phi) + K_{\theta_l} \theta_l \quad (8)
$$
其中 $K_\phi \approx 0.75(K_{2,3} - K_{1,3})$, $K_{\theta_l} \approx -0.6(K_{1,5} + K_{1,7} + K_{2,5} + K_{2,7})$

又 $K_{\theta_l} \theta_l \sim K_{\dot{s}} (\dot{s}_d - \dot{s})$ ($K_{\dot{s}} \approx -0.5(K_{1,2} + K_{2,2})$)

$$
T_{lw, L} \sim \pm K_{\dot{s}} (\dot{s}_d - \dot{s}) - K_\phi \Delta \phi \quad (9)
$$
$$
T_{lw, R} \sim \pm K_{\dot{s}} (\dot{s}_d - \dot{s}) + K_\phi \Delta \phi \quad (10)
$$
(减速状态功率峰值近似视为 $-K_{\dot{s}}(\dot{s}_d - \dot{s})$，故该项取正)

将峰值力矩估计 (式 9, 10) 代入式 (3)：
$$
\begin{aligned}
P(\dot{s}_d, \Delta \phi) &\approx 2 K_r m_T^2 (K_{\dot{s}}^2 (\dot{s}_d - \dot{s})^2 + K_\phi^2 \Delta \phi^2) \\
&+ K_{ew} m_T (K_{\dot{s}} (|\dot{\theta}_{w,L} + \dot{\theta}_{w,R}|) (\dot{s}_d - \dot{s}) + K_\phi (-\dot{\theta}_{w,L} + \dot{\theta}_{w,R}) \Delta \phi) \\
&+ K_{|w|} (|\dot{\theta}_{w,L}| + |\dot{\theta}_{w,R}|) \quad (11)
\end{aligned}
$$

可以发现，式 (11) 中关于 $\dot{s}$ 的项对应了实际中 3 种功率峰值情况：

* (a) $2 K_r m_T^2 K_{\dot{s}}^2 (\dot{s}_d - \dot{s})^2$：受阻 & 上坡
* (b) $\frac{K_{\dot{s}}}{2 R_w} \dot{s} (\dot{s}_d - \dot{s})$：加速中段
* (c) $\frac{K_{\dot{s}}}{2 R_w} \dot{s} (\dot{s} - \dot{s}_d)$：急减速中轮向前加速瞬间

> **公式 (11) 的物理含义与量纲说明**：
> 该公式本质上是将电机功率公式 $P = I^2 R + T \omega$ 经由控制律映射后的表达：
>
> 1. **热损耗项** (对应 a)：$P_{heat} \propto (\dot{s}_d - \dot{s})^2$。由于 $I \propto T \propto (\dot{s}_d - \dot{s})$，故功率与速度误差的平方成正比。物理意义为堵转或大扭矩维持平衡时的焦耳热损耗，与当前车速无关。
> 2. **机械功率项** (对应 b, c)：$P_{mech} \propto \dot{s} (\dot{s}_d - \dot{s})$。由于 $T \propto (\dot{s}_d - \dot{s})$ 且 $\omega \propto \dot{s}$，故功率与“速度误差 $\times$ 当前速度”成正比。物理意义为电机对外做功的有效功率。
> *注：公式中的系数包含了电机内阻 $R$、力矩常数 $K_T$ 等物理参数，保证了最终计算结果单位为瓦特 (W)。*

## 6. 功率限制思路

(1) 对于功率峰值状态 (b)(c)，显然可通过调整最大目标速度进行控制，合理的目标速度的平方与功率成正比。

(2) 对于受阻挡、上坡的情况，根据缓冲能量、电容电量进行闭环控制。

## 7. 功率控制器

$$
\dot{S}_{d, max} = K_p \sqrt{P_{ref}}
$$
$$
P_{ref} = P_{limit} + f_1(V_{cap}) + f_2(E_{buffer})
$$

**控制策略核心逻辑**：
基于上述模型，功率限制转化为对**目标加速度**的限制：

1. **算“家底” ($P_{ref}$)**：根据电池能力、电容电压（$V_{cap}$）和缓冲能量池（$E_{buffer}$）计算当前允许的最大功率。
2. **定“预算” ($\dot{S}_{d, max}$)**：由于功率 $P$ 与速度误差（即加速度需求）的平方近似成正比，因此允许的最大加速度 $\dot{S}_{d, max}$ 应与 $\sqrt{P_{ref}}$ 成正比。
3. **执行限制**：在生成目标速度曲线时，强制限制其斜率不超过 $\dot{S}_{d, max}$，从而从源头上将电机功率控制在安全范围内。

### 功率控制逻辑流程图

```mermaid
graph TD
    Start[开始] --> Input{输入状态};
    Input --> |V_cap, E_buffer| CalcPref[计算参考功率 P_ref];
    CalcPref --> |P_limit, f1, f2| Formula1["P_ref = P_limit + f1(V_cap) + f2(E_buffer)"];
    Formula1 --> CalcSd[计算最大目标速度变化率];
    CalcSd --> Formula2["S_d_max = Kp * sqrt(P_ref)"];
    Formula2 --> Limit[限制目标速度];
    Limit --> Output[输出控制指令];
    
    subgraph 功率峰值处理
    Case1[加速/高速/减速] -.-> |调整| Limit
    Case2[受阻/上坡] -.-> |闭环控制| Formula1
    end
```
