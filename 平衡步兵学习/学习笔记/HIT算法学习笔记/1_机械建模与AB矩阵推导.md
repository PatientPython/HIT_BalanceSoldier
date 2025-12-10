# 1. LQR 机械建模与 AB 矩阵推导

## 一、控制架构：从五连杆到虚拟摆杆

本控制系统的核心思想在于**模型降阶**：通过运动学解算，将复杂的五连杆机构抽象为简单的**虚拟摆杆（Virtual Rod）**模型。整个控制回路围绕这个虚拟模型展开。

### 1. 核心转化逻辑

系统的数据流向可以概括为“从真实到虚拟，再回归真实”的过程：

1. **正向映射（真实 $\rightarrow$ 虚拟）**：
    * **输入**：五连杆电机的编码器角度 $(\phi_1, \phi_4)$。
    * **处理**：**正运动学解算**。
    * **输出**：虚拟摆杆的几何状态——杆长 $L$ 和 摆角 $\theta$。
    * **作用**：为 LQR 控制器提供状态反馈（State Feedback）。

2. **核心控制（虚拟域）**：
    * **模型**：基于**虚拟摆杆**建立倒立摆动力学模型。
    * **算法**：LQR（线性二次型调节器）。
    * **输入**：虚拟摆杆的状态 $(L, \dot{L}, \theta, \dot{\theta})$ 及轮子状态。
    * **输出**：施加在虚拟摆杆上的广义力——沿杆推力 $F$ 和 髋关节扭矩 $T_p$。

3. **逆向映射（虚拟 $\rightarrow$ 真实）**：
    * **输入**：控制器计算出的虚拟力 $F$ 和力矩 $T_p$。
    * **处理**：**VMC（虚拟模型控制）** / 力矩映射。
    * **输出**：真实电机的输出力矩 $(T_1, T_4)$。
    * **作用**：驱动物理电机执行控制指令。

---

## 二、五连杆运动学：连接真实与虚拟的桥梁

运动学解算是实现上述“模型抽象”的数学基础。

### 1. 机构定义

五连杆机构由基座、主动臂、从动臂组成闭链结构。我们的目标是建立**关节空间**（电机角度）与**工作空间**（摆杆末端位置）之间的映射。

### 2. 正运动学 (Forward Kinematics)

* **任务**：已知电机角度 $\rightarrow$ 计算虚拟摆杆状态（长度 $L_0$、角度 $\phi_0$）。
* **应用**：用于实时更新系统状态向量 $X$，供 LQR 计算。

### 3. 逆运动学 (Inverse Kinematics)

* **任务**：已知期望的摆杆状态 $\rightarrow$ 计算电机角度。
* **应用**：主要用于系统初始化、位置闭环控制或调试。

> **📚 详细算法说明**
>
> 关于五连杆闭链约束的详细几何推导、万能代换法求解步骤以及代码实现细节，请直接查阅：
> **[附录 A：五连杆闭链约束求解器](附录A_五连杆闭链约束求解器.md)**
>
> 该附录详细解释了如何通过解算几何约束方程 $A\cos\theta + B\sin\theta = C$ 来完成正逆运动学的求解。

---

## 三、LQR 动力学建模与 AB 矩阵推导

*本部分基于 MATLAB 符号计算工具箱，对应 `BalanceSoldier_LQR_ABMatrix.m` 脚本。*

**核心观点澄清**：

* 此处的 $A, B$ 矩阵用于描述**系统动力学演化**（即下一时刻状态如何变化）。
* 它们通常在 PC 端**离线计算**，通过对动力学方程进行**显式求导**（符号微分）得到。
* 下位机不进行求导运算，而是直接使用离线拟合好的函数或查表。

### 1. 变量与参数定义

#### 1.1 状态变量 (State Variables)

状态向量 $X$ (10 维) 选取如下：
$$ X = \begin{bmatrix} s & \dot{s} & \phi & \dot{\phi} & \theta_{ll} & \dot{\theta}_{ll} & \theta_{lr} & \dot{\theta}_{lr} & \theta_{b} & \dot{\theta}_{b} \end{bmatrix}^T $$

* $s, \dot{s}$: 机体水平位移与速度
* $\phi, \dot{\phi}$: 偏航角 (Yaw) 与角速度
* $\theta_{l}, \dot{\theta}_{l}$: **虚拟摆杆**的摆角与角速度（左右腿）
* $\theta_{b}, \dot{\theta}_{b}$: 机体 Pitch 角与角速度

#### 1.2 输入变量 (Input Variables)

输入向量 $u$ (4 维)：
$$ u = \begin{bmatrix} T_{wl} & T_{wr} & T_{bl} & T_{br} \end{bmatrix}^T $$

* $T_{w}$: 轮毂电机扭矩
* $T_{b}$: **虚拟髋关节**扭矩（即 VMC 中的 $T_p$）

### 2. 动力学建模 (Newton-Euler)

采用隔离体法，对简化后的刚体系统建立动力学方程：

1. **驱动轮**：受地面摩擦力、轮腿相互作用力。
2. **虚拟摆杆**：视为连接轮轴与机身的刚体，长度 $L$ 为参数。受轮子反作用力、机身反作用力。
3. **机体**：受左右摆杆的作用力。

### 3. 线性化与 AB 矩阵

系统的非线性方程 $\dot{X} = f(X, u)$ 极其复杂。为了使用 LQR 控制，我们需要在**直立静止平衡点** ($X=0, u=0$) 处进行线性化。

利用 MATLAB 的 `jacobian` 函数求解：
$$ A = \frac{\partial f}{\partial X}\bigg|_{0}, \quad B = \frac{\partial f}{\partial u}\bigg|_{0} $$

最终得到线性状态空间方程 $\dot{X} = A X + B u$。

#### 3.1 A 矩阵结构与物理含义

$$
A=\begin{bmatrix}
0&1&0&0&0&0&0&0&0&0 \\
0&0&0&0&a_{2,5}&0&a_{2,7}&0&a_{2,9}&0 \\
0&0&0&1&0&0&0&0&0&0 \\
0&0&0&0&a_{4,5}&0&a_{4,7}&0&a_{4,9}&0 \\
0&0&0&0&0&1&0&0&0&0 \\
0&0&0&0&a_{6,5}&0&a_{6,7}&0&a_{6,9}&0 \\
0&0&0&0&0&0&0&1&0&0 \\
0&0&0&0&a_{8,5}&0&a_{8,7}&0&a_{8,9}&0 \\
0&0&0&0&0&0&0&0&0&1 \\
0&0&0&0&a_{10,5}&0&a_{10,7}&0&a_{10,9}&0 \\
\end{bmatrix}
$$

* **第 1 行** ($\dot{s}$ 的导数)：$[0, 1, 0, \dots]$。表示 $\frac{d}{dt}(s) = \dot{s}$，这是运动学定义，恒成立。
* **第 2 行** ($\ddot{s}$ 的方程)：
  * $a_{2,1}=0$：加速度与位移 $s$ 无关（物理定律的空间平移不变性）。
  * $a_{2,2}=0$：忽略了空气阻力，认为加速度与速度 $\dot{s}$ 无关。
  * $a_{2,5}, a_{2,7}, a_{2,9} \neq 0$：**耦合项**。腿部摆角 ($\theta_l$) 和机体倾角 ($\theta_b$) 会改变系统重心位置，通过重力分量产生水平加速度。这体现了倒立摆系统的本质——**欠驱动与耦合**。

#### 3.2 B 矩阵结构

$$
B=\begin{bmatrix}
0&0&0&0 \\
b_{2,1}&b_{2,2}&b_{2,3}&b_{2,4} \\
0&0&0&0 \\
b_{4,1}&b_{4,2}&b_{4,3}&b_{4,4} \\
0&0&0&0 \\
b_{6,1}&b_{6,2}&b_{6,3}&b_{6,4} \\
0&0&0&0 \\
b_{8,1}&b_{8,2}&b_{8,3}&b_{8,4} \\
0&0&0&0 \\
b_{10,1}&b_{10,2}&b_{10,3}&b_{10,4} \\
\end{bmatrix}
$$

#### 3.3 矩阵元素计算公式

矩阵中的元素 $a_{i,j}$ 和 $b_{i,j}$ 是通过对角加速度求偏导得到的：

$$
a_{i,j}=\left\{\begin{array}{l}\frac{R_w}{2}\left(\frac{\partial\ddot\theta_{w,l}}{\partial{x}_j}+\frac{\partial\ddot\theta_{w,r}}{\partial{x}_j}\right) & (i=2) \\
\frac{R_w}{2R_l}\left(-\frac{\partial\ddot\theta_{w,l}}{\partial{x}_j}+\frac{\partial\ddot\theta_{w,r}}{\partial{x}_j}\right)-\frac{l_l}{2R_l}\frac{\partial\ddot\theta_{l,l}}{\partial{x}_j}+\frac{l_r}{2R_l}\frac{\partial\ddot\theta_{l,r}}{\partial{x}_j} & (i=4) \\
\frac{\partial\dot{x}_i}{\partial{x}_j} & (i=6,8,10)\end{array}\right.
$$

$$
b_{i,j}=\left\{\begin{array}{l}\frac{R_w}{2}\left(\frac{\partial\ddot\theta_{w,l}}{\partial{u}_j}+\frac{\partial\ddot\theta_{w,r}}{\partial{u}_j}\right) & (i=2) \\
\frac{R_w}{2R_l}\left(-\frac{\partial\ddot\theta_{w,l}}{\partial{u}_j}+\frac{\partial\ddot\theta_{w,r}}{\partial{u}_j}\right)-\frac{l_l}{2R_l}\frac{\partial\ddot\theta_{l,l}}{\partial{u}_j}+\frac{l_r}{2R_l}\frac{\partial\ddot\theta_{l,r}}{\partial{u}_j} & (i=4) \\
\frac{\partial\dot{x}_i}{\partial{u}_j} & (i=6,8,10)\end{array}\right.
$$

> **注意**：由于虚拟腿长 $L$ 是变化的，因此 $A, B$ 矩阵也是变化的。在工程实现中，我们将矩阵元素拟合为关于腿长的线性函数：
> $$ A(l_l,l_r)=K_{A,1}l_l+K_{A,2}l_r+K_{A,3} $$
> $$ B(l_l,l_r)=K_{B,1}l_l+K_{B,2}l_r+K_{B,3} $$

#### 3.4 从公式结构看参数影响大小：定量解析与调参指导

上述偏导数公式虽然精确，但其物理含义和工程应用往往不够直观。本小节通过**具体分析关键矩阵元素**，说明为什么某些元素数值大（强耦合），某些数值小（弱耦合），以及如何直接指导 $Q$ 矩阵的调参。

##### 3.4.1 A 矩阵结构与元素分析

下表展示了 $10 \times 10$ 的 A 矩阵如何将各状态变量耦合在一起，关键元素的数值范围和物理含义：

| 加速度 \ 状态 | $s$ | $\dot{s}$ | $\phi$ | $\dot{\phi}$ | $\theta_{l,L}$ | $\dot{\theta}_{l,L}$ | $\theta_{l,R}$ | $\dot{\theta}_{l,R}$ | $\theta_b$ | $\dot{\theta}_b$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| $\ddot{s}$ | <span style="color:gray">$0$</span> | <span style="color:gray">$0$</span> | <span style="color:gray">$0$</span> | <span style="color:gray">$0$</span> | <span style="color:blue">$a_{2,5}\approx -15$</span> | <span style="color:blue">$a_{2,6}$</span> | <span style="color:blue">$a_{2,7}\approx -15$</span> | <span style="color:blue">$a_{2,8}$</span> | <span style="color:red">$a_{2,9}\approx -40$</span> | <span style="color:red">$a_{2,10}$</span> |
| $\ddot{\phi}$ | <span style="color:gray">$0$</span> | <span style="color:gray">$0$</span> | <span style="color:gray">$0$</span> | <span style="color:gray">$0$</span> | <span style="color:blue">$a_{4,5}$</span> | <span style="color:blue">$a_{4,6}$</span> | <span style="color:blue">$a_{4,7}$</span> | <span style="color:blue">$a_{4,8}$</span> | <span style="color:green">$a_{4,9}\approx 0$</span> | <span style="color:green">$a_{4,10}\approx 0$</span> |
| 其他 | … | … | … | … | … | … | … | … | … | … |

> 表注：
>
> * <span style="color:red">$\theta_b \rightarrow \ddot{s}$（强耦合）</span>：机体倾角对水平加速度有强烈影响，$a_{2,9} \approx -\frac{g}{l_0} \approx -40 \, \mathrm{s^{-2}}$。必须在 $Q$ 矩阵中给予极高权重（$q_{\theta_b} \geq 1000$）。
> * <span style="color:blue">$\theta_l \rightarrow \ddot{s}$（弱耦合）</span>：腿部摆角影响较小，$a_{2,5} \approx 0.4 \times a_{2,9} \approx -15 \, \mathrm{s^{-2}}$。可设置 $q_{\theta_l} = 10 \sim 100$（较小权重）。
> * <span style="color:green">$\phi$ 与 $\ddot{\phi}$（解耦）</span>：转向状态 $(\phi, \dot{\phi})$ 对水平加速度无耦合，$a_{4,9} \approx 0$。支持分离式控制。
> * <span style="color:gray">$a_{2,1} \approx 0$（平移不变性）</span>：加速度与绝对位移无关，用于建模验证。

##### 3.4.2 关键耦合项的定量分析

**强耦合：机体倾角 $\theta_b \rightarrow$ 水平加速度 $\ddot{s}$**

在动力学方程中：
$$
m \ddot{s} \approx -mg\sin\theta_b + \text{（其他项）}
$$

线性化得：
$$
a_{2,9} = \frac{\partial \ddot{s}}{\partial \theta_b}\bigg|_0 = -\frac{g}{l_0} \approx -40 \, \mathrm{s^{-2}}
$$
（典型参数：$g = 9.8$，$l_0 = 0.25 \, \mathrm{m}$）

这个大系数表明机体倾角失控会立即导致系统发散。

**弱耦合：腿部摆角 $\theta_l \rightarrow$ 水平加速度 $\ddot{s}$**

腿部通过改变重心位置对加速度产生较弱影响：
$$
a_{2,5} \approx 0.4 \times a_{2,9} \approx -15 \, \mathrm{s^{-2}}
$$

约为 $a_{2,9}$ 的 $\frac{1}{2.7}$，说明腿部影响相对温和。

**解耦：转向 $\phi$ 与平衡 $\ddot{s}, \ddot{\phi}$**

对称机构保证 $a_{4,9} \approx a_{4,1} \approx 0$，使得转向与平衡动力学近似正交，支持分离式控制：
* **平衡控制器**：处理 $\{s, \dot{s}, \theta_b, \dot{\theta}_b, \theta_l, \dot{\theta}_l\}$（6 维）
* **转向控制器**：处理 $\{\phi, \dot{\phi}\}$（2 维，通常用 PD）
* **输出叠加**：$u_{total} = u_{balance} + u_{turn}$

##### 3.4.3 调参指导

基于矩阵元素的大小，初始化 $Q$ 矩阵的启发式规则：

$$
q_i = \alpha \times \left( \sum_j |a_{*,i}| \right)^{\beta} + q_{base}
$$

其中 $\alpha \approx 100 \sim 1000$，$\beta \approx 1 \sim 2$，$q_{base} \approx 1 \sim 10$。

**权重比例指导**：
* $q_{\theta_b} : q_s \approx 100:1$ 或更高（机体倾角优先）
* $q_{\theta_l} : q_{\theta_b} \approx 1:10 \sim 1:100$（腿部次要）
* $q_{\phi} \sim 1 \sim 10$（可用 PD 替代）

然后通过仿真验证和微调响应性能。

> **工程提示：中间变量 vs 最终执行者**
>
> 虽然理论上 $A, B$ 矩阵是随腿长变化的，但在最终的嵌入式控制代码（如 STM32）中，我们通常**不需要**实时计算 $A, B$ 矩阵。
>
> * **中间变量**：$A, B$ 矩阵主要用于在 PC 端离线求解 Riccati 方程。
> * **最终执行者**：我们直接将计算出的最优增益矩阵 $K$ 拟合为关于腿长的函数 $K(l_l, l_r)$。
> * **下位机逻辑**：单片机直接代入腿长计算 $K$，跳过 $A, B$ 的计算环节，以节省算力。
>
> 详见 **4. LQR 离散化与工程实现**。

### 4. 矩阵分析的工程价值：调参指导与解耦

上交文档中对 $A, B$ 矩阵稀疏结构的分析，其核心价值在于**指导控制器的参数整定**和**系统解耦**。通过观察矩阵元素，我们可以清晰地看到哪些状态变量是相互耦合的，哪些是相对独立的。

#### 4.1 关键耦合项与 Q 矩阵调参策略

在 $A$ 矩阵中，某些非零项揭示了系统的“敏感神经”。

* **强耦合项分析**：
  * $a_{2,9}$ (对应 $\theta_b \rightarrow \ddot{s}$)：表示**机体倾角**对**水平加速度**的影响。此项通常数值较大，意味着机体微小的倾斜都会导致剧烈的水平加速趋势。
  * **调参指导**：这表明 $\theta_b$ 是维持平衡的关键状态。在设计 $Q$ 矩阵时，必须显著提高 $q_{\theta_b}$ (机体角度权重) 和 $q_{\dot{\theta}_b}$ (机体角速度权重) 的值。
  * **物理意义**：赋予 $\theta_b$ 高权重，相当于告诉控制器：“宁可牺牲一点位置精度 ($s$)，也要优先把机体扶正 ($\theta_b$)”。

* **弱耦合项分析**：
  * $a_{2,5}$ (对应 $\theta_l \rightarrow \ddot{s}$)：表示**腿部摆角**对**水平加速度**的影响。相比于机体倾角，腿部摆动引起的重心变化较小，因此该项数值通常较小。
  * **调参指导**：$q_{\theta_l}$ (腿部角度权重) 可以设置得相对较小，允许腿部在运动过程中有一定的自由度，不必像机体那样死死锁住。

#### 4.2 转向与平衡的解耦 (Decoupling)

这是矩阵分析带来的最大工程红利。观察 $A$ 矩阵的第 3 行（偏航角 $\phi$ 的动力学方程）：

$$ \ddot{\phi} = a_{3,1}s + \dots + a_{3,3}\phi + \dots $$

我们会发现，偏航角 $\phi$ 与倒立摆的核心状态（$s, \theta_b$）之间的耦合系数非常小，甚至接近于零。

* **理论结论**：机器人的**转向运动 (Yaw)** 与**平衡运动 (Pitch/Linear)** 在动力学上几乎是正交的（互不干扰）。
* **工程应用**：这意味着我们可以将复杂的 MIMO (多输入多输出) 系统拆解为两个简单的 SISO (单输入单输出) 系统：
    1. **平衡控制器**：专注于调节 $s, \dot{s}, \theta_b, \dot{\theta}_b, \theta_l, \dot{\theta}_l$。忽略 $\phi$ 的影响。
    2. **转向控制器**：专注于调节 $\phi, \dot{\phi}$。通常使用简单的 PD 控制即可。
* **叠加控制**：最终的电机输出是两者的线性叠加：
    $$ u_{total} = u_{balance} + u_{turn} $$
    这种解耦策略极大地降低了参数调试的维度和难度。

#### 4.3 模型验证 (Sanity Check)

虽然不是重点，但矩阵结构也能用于快速排查建模错误：

* $a_{2,1} \equiv 0$：验证了系统具有**平移不变性**（加速度与绝对位置无关）。若算出非零值，必是建模推导有误。
* 对称性检查：左腿参数 ($a_{i,5}$) 与右腿参数 ($a_{i,7}$) 应当数值相近、符号符合物理逻辑。

### 5. 控制器设计

#### 4.1 LQR 控制器

LQR 控制器通过求解 Riccati 方程得到最优增益矩阵 $K$：
$$ K = \text{lqr}(A, B, Q, R) $$

权重矩阵设计如下：
$$
Q=diag\left(\begin{bmatrix}q_s & q_{\dot{s}} & q_\phi & q_{\dot\phi} & q_{\theta_l} & q_{\dot\theta_l} & q_{\theta_l} & q_{\dot\theta_l} & q_{\theta_b} & q_{\dot\theta_b}\end{bmatrix}\right)
$$

$$
R=diag\left(\begin{bmatrix}r_{T_{lw}} & r_{T_{lw}} & r_{T_{bl}} & r_{T_{bl}}\end{bmatrix}\right)
$$

同样地，增益矩阵 $K$ 也被拟合为关于腿长的函数：
$$ K(l_l,l_r)=K_{K,1}l_l+K_{K,2}l_r+K_{K,3} $$

#### 4.2 PID 控制器 (辅助)

除了 LQR 主控制器外，还可以引入 PID 控制器用于辅助调节：
$$
u_{pid}=\begin{bmatrix}0 & 0 & T_{bl,l} & T_{bl,r}\end{bmatrix}^T
$$

$$
T_{bl,l}=k_{p,l}(\theta_{l,l,ref}-\theta_{l,l})+k_{d,l}(\dot\theta_{l,l,ref}-\dot\theta_{l,l})
$$

$$
T_{bl,r}=k_{p,r}(\theta_{l,r,ref}-\theta_{l,r})+k_{d,r}(\dot\theta_{l,r,ref}-\dot\theta_{l,r})
$$

#### 4.3 最终输出

$$
u=u_{lqr}+u_{pid}
$$

---

## 四、虚拟模型控制 (VMC)：力的映射

在 LQR 控制器计算出作用在**虚拟摆杆**上的期望力之后，我们需要将其转化为真实的电机力矩。这一步的核心是**雅可比矩阵 (Jacobian Matrix)**。

### 1. 雅可比矩阵的工程求解：隐式微分法

在车身下位机中，我们需要实时计算雅可比矩阵。虽然理论上可以对正运动学公式求偏导，但由于涉及反三角函数，计算量巨大且不稳定。因此，工程上采用**速度约束法（隐式微分）**。

**步骤 1：建立闭链几何约束方程**

五连杆机构是一个闭链结构。对于左右两条腿链，其末端点 C 的坐标必须相等。
代码中的约束方程 `equ1_1`：
$$
\begin{cases}
x_B + l_2 \cos(\phi_2) = x_D + l_3 \cos(\phi_3) \\
y_B + l_2 \sin(\phi_2) = y_D + l_3 \sin(\phi_3)
\end{cases}
$$

**步骤 2：对时间求导 (隐式微分)**

直接对上述方程两边对时间 $t$ 求导。这一步只涉及基本的三角函数，完全没有反三角函数。
$$
\begin{cases}
\dot{x}_B - l_2 \sin(\phi_2)\dot{\phi}_2 = \dot{x}_D - l_3 \sin(\phi_3)\dot{\phi}_3 \\
\dot{y}_B + l_2 \cos(\phi_2)\dot{\phi}_2 = \dot{y}_D + l_3 \cos(\phi_3)\dot{\phi}_3
\end{cases}
$$

**步骤 3：求解与代入**

解出中间变量 $\dot{\phi}_2, \dot{\phi}_3$，代入末端速度公式 $\dot{x}_C, \dot{y}_C$，最终整理得到雅可比矩阵 $\boldsymbol{J}$：

$$
\begin{bmatrix} \dot{x}_C \\ \dot{y}_C \end{bmatrix} = \underbrace{\begin{bmatrix} J_{11} & J_{12} \\ J_{21} & J_{22} \end{bmatrix}}_{\boldsymbol{J}} \cdot \begin{bmatrix} \dot{\phi}_1 \\ \dot{\phi}_4 \end{bmatrix}
$$

**雅可比矩阵元素详解**

以 X 方向速度 $\dot{x}_C$ 为例，其推导过程如下：
$$ \dot{x}_C = \dot{x}_B - l_2 \sin(\phi_2)\dot{\phi}_2 $$
将 $\dot{x}_B = -l_1 \sin(\phi_1)\dot{\phi}_1$ 和 $\dot{\phi}_2 = k_{21}\dot{\phi}_1 + k_{24}\dot{\phi}_4$ 代入：
$$
\begin{aligned}
\dot{x}_C &= \underbrace{(-l_1 \sin\phi_1)\dot{\phi}_1}_{\dot{x}_B} - l_2 \sin\phi_2 \underbrace{(k_{21}\dot{\phi}_1 + k_{24}\dot{\phi}_4)}_{\dot{\phi}_2} \\
&= (-l_1 \sin\phi_1 - l_2 \sin\phi_2 \cdot k_{21}) \cdot \dot{\phi}_1 + (-l_2 \sin\phi_2 \cdot k_{24}) \cdot \dot{\phi}_4
\end{aligned}
$$
由此可得第一行元素：

* $J_{11} = -l_1 \sin\phi_1 - l_2 k_{21} \sin\phi_2$
* $J_{12} = -l_2 k_{24} \sin\phi_2$

同理，对于 Y 方向速度 $\dot{y}_C$，代入 $\dot{y}_B$ 和 $\dot{\phi}_2$ 可得第二行元素：
$$
\begin{aligned}
\dot{y}_C &= \underbrace{(l_1 \cos\phi_1)\dot{\phi}_1}_{\dot{y}_B} + l_2 \cos\phi_2 \underbrace{(k_{21}\dot{\phi}_1 + k_{24}\dot{\phi}_4)}_{\dot{\phi}_2} \\
&= (l_1 \cos\phi_1 + l_2 \cos\phi_2 \cdot k_{21}) \cdot \dot{\phi}_1 + (l_2 \cos\phi_2 \cdot k_{24}) \cdot \dot{\phi}_4
\end{aligned}
$$

* $J_{21} = l_1 \cos\phi_1 + l_2 k_{21} \cos\phi_2$
* $J_{22} = l_2 k_{24} \cos\phi_2$

### 2. 虚功原理与力矩映射

我们求出了速度关系的 $\boldsymbol{J}$，但我们需要的是力矩关系。根据**虚功原理 (Principle of Virtual Work)**：
$$ \text{输入功率} = \text{输出功率} \implies \boldsymbol{\tau}^T \cdot \dot{\boldsymbol{q}} = \boldsymbol{F}^T \cdot \boldsymbol{v} $$
代入 $\boldsymbol{v} = \boldsymbol{J}\dot{\boldsymbol{q}}$，可得：
$$ \boldsymbol{\tau}^T \cdot \dot{\boldsymbol{q}} = \boldsymbol{F}^T \cdot (\boldsymbol{J} \cdot \dot{\boldsymbol{q}}) $$
$$ \boldsymbol{\tau}^T = \boldsymbol{F}^T \cdot \boldsymbol{J} $$
两边转置：
$$ \boldsymbol{\tau} = \boldsymbol{J}^T \cdot \boldsymbol{F} $$

这就是为什么公式中会出现 $\boldsymbol{J}^T$（转置）。

### 3. 坐标与量纲变换

LQR 输出的控制量是极坐标系下的推力 $F$ 和扭矩 $T_p$，而雅可比矩阵对应的是笛卡尔坐标系。因此需要进行变换：

1. **量纲变换**：将扭矩 $T_p$ 转化为切向力 $F_{\tau} = T_p / L$。
2. **旋转变换**：将径向力 $F$ 和切向力 $F_{\tau}$ 投影到全局直角坐标系 $(F_x, F_y)$。

最终的力矩映射公式为：
$$
\begin{bmatrix} T_1 \\ T_2 \end{bmatrix} = \boldsymbol{J}^T(\boldsymbol{q}) \cdot \boldsymbol{R}(\theta) \cdot \begin{bmatrix} T_p/L \\ F \end{bmatrix}
$$

> 详细的 VMC 实现代码见 `BalanceSoldier_VMC.m`。
