# Hybrid $A^*$ 与 Path planner

## 介绍

论文开头指出当时路径规划算法存在几个核心难点，第一个在于连续的控制与轨迹空间带来了复杂的连续变量优化问题，一些简单的路径规划算法，都倾向于产生那种非光滑的，不满足非完整约束的路径。Hybrid A*很好的解决了这个问题，主要算法包括两个阶段：第一步在连续坐标系内使用启发式搜索来计算运动学可行的轨迹，第二步再用共轭梯度法对第一步得到的轨迹进行优化。
第二个则是如何设计代价函数，以使轨迹产生期望的驾驶行为。它的难点在于，如何保证轨迹足够平滑与障碍物保持舒适距离的同时，使路径在长度上接近最优。惩罚靠近障碍物的常见方法是使用势场，但是当通道十分狭窄时，可能会使通道变得无法通行。为此引入了Voronoi场。

## Hybrid-State $A^*$ 搜索

这一节介绍的是前文提到的第一阶段，它采用经典 $A^*$ 算法的一种变体，将其应用于车辆的三维运动学状态空间，但修改了状态更新规则，使 $A^*$ 的离散搜索节点能够捕获连续状态数据。
与经典的$A^*$一样，搜索空间 $(x, y, \theta)$ 被离散化；但不同的是，Hybrid-State $A^{*}$ 对每一个栅格单元关联一个连续的三维状态。

### 启发式函数

本算法由两个启发式函数引导，
第一个启发式函数称为“无障碍物非完整”启发式，它忽略障碍物，但考虑车辆的非完整特性。计算时，假设目标状态为 $(x_g, y_g, \theta_g) = (0, 0, 0)$，并在完全无障碍物的假设下，计算目标点某个离散邻域内每一点 $(x, y, \theta)$ 到目标点的最短路径。随后我们取“无障碍物非完整代价”与二维欧氏距离的最大值作为启发式值。该启发式函数的作用是剪除那些以错误航向角接近目标点的搜索分支。这里说取最大值看起来有点奇怪，主要原因可能是出于预计算邻域范围有限或者查表时的离散量化误差的考虑。

第二个则是忽略车辆的非完整特性，但利用障碍物地图在二维空间执行动态规划，计算到目标点的最短距离。

在实际应用中，通常取这二者的最大值。

### 解析扩展

上述的搜索过程使用离散化的控制动作空间，永远无法准确的到达最终目标，为了解决这一问题，引入了基于Reeds-Shepp模型来增强搜索。
在普通搜索时，树节点的扩展方式是在一小段时间内使用特定控制动作仿真车辆运动学模型，同时，对于部分节点，我们会计算它与终点的Reeds-Shepp路径来生成一个额外的子结点，随后进行碰撞检测，仅当无碰撞时才将该子节点加入搜索树。

## 基于 Voronoi 势场的路径代价函数

论文采用Voronoi势场来定义路径长度与障碍物的接近程度。Voronoi 势场定义为：

$$\rho_{\mathcal{V}}(x, y) = \underbrace{\left( \frac{\alpha}{\alpha + d_{\mathcal{O}}(x, y)} \right)}_{\text{项 1：基础障碍物斥力}} \cdot \underbrace{\left( \frac{d_{\mathcal{V}}(x, y)}{d_{\mathcal{O}}(x, y) + d_{\mathcal{V}}(x, y)} \right)}_{\text{项 2：局部净空归一化}} \cdot \underbrace{\frac{(d_{\mathcal{O}}(x, y) - d_{\mathcal{O}}^{\max})^2}{(d_{\mathcal{O}}^{\max})^2}}_{\text{项 3：有限截断与光滑过渡} \tag{1}}$$

其中，$d_{\mathcal{O}}$ 和 $d_{\mathcal{V}}$ 分别表示到最近障碍物以及到广义 Voronoi 图（Generalized Voronoi Diagram, GVD）边的距离；$\alpha > 0$ 和 $d_{\mathcal{O}}^{\max} > 0$为控制势场衰减速率和最大有效作用范围的常数。式 (1) 适用于 $d_{\mathcal{O}} \le d_{\mathcal{O}}^{\max}$ 的情况；否则，$\rho_{V}(x,y) = 0$ 。

这里的第一项就是传统的反比例势场项。障碍物越近（$d_{\mathcal{O}} \to 0$），该项越趋近于 $1$；离障碍物越远，衰减越快，速率由 $\alpha$ 控制。
第二项从几何上看，$d_{\mathcal{O}} + d_{\mathcal{V}}$ 近似表征了当前通道的局部可用半宽，这项把势场按当前通道宽度做了等比例缩放：只要点落在通道中轴线（GVD 边）上，就有 $d_{\mathcal{V}} = 0$，无论通道有多窄，整项直接归零，从而保证了窄缝里永远存在一条 $\rho_{\mathcal{V}} = 0$ 的连续可通行走廊；只要点贴上障碍物表面（$d_{\mathcal{O}} = 0$），无论通道多宽，该项都等于 $1$。第三项则是保证函数值与导数在截断边界处平滑归零。

## 局部优化与平滑

这一部分介绍算法的第二阶段，算法通过两阶段优化流程对Hybrid $A^*$ 的解进行后处理。第一阶段在路径顶点坐标上构建非线性优化问题，以改善解的长度和平滑度。第二阶段在更高分辨率的路径离散化上再执行一轮共轭梯度迭代，进行非参数化插值。

给定顶点序列 $\mathbf{x}_i = (x_i, y_i),\ i \in [1, N]$，定义$o_i$ 为距离顶点最近的障碍物位置；$\Delta \mathbf{x}_i = \mathbf{x}_i - \mathbf{x}_{i-1}$ 为顶点处的位移向量；$\Delta \phi_i = \left\vert{}\tan^{-1}\frac{\Delta y_{i+1}}{\Delta x_{i+1}} - \tan^{-1}\frac{\Delta y_i}{\Delta x_i}\right\vert{}$ 为顶点处切线角的变化量。目标函数为：

$$w_{\rho}\sum_{i=1}^{N}\rho_{V}(x_{i},y_{i}) + w_{o}\sum_{i=1}^{N}\sigma_{o}\left(\vert{}\mathbf{x}_{i}-o_{i}\vert{}-d_{\max}\right) + w_{\kappa}\sum_{i=1}^{N-1}\sigma_{\kappa}\left(\frac{\Delta\phi_{i}}{\vert{}\Delta \mathbf{x}_{i}\vert{}}-\kappa_{\max}\right) + w_{s}\sum_{i=1}^{N-1}(\Delta \mathbf{x}_{i+1}-\Delta \mathbf{x}_{i})^{2}$$

其中，$\rho_V$ 为 Voronoi 势场；$\kappa_{\max}$ 为路径允许的最大曲率（由车辆转弯半径决定）；$\sigma_o$ 和 $\sigma_\kappa$ 为惩罚函数（经验上我们发现简单的二次惩罚函数效果良好）；$w_\rho, w_o, w_\kappa, w_s$ 为权重系数。

上述$\rho_V$的梯度可以直接算出解析形式，只需要简单的链式法则，就是麻烦些：

$$\frac{\partial\rho_{V}}{\partial \mathbf{x}_{i}} = \frac{\partial\rho_{V}}{\partial d_{\mathcal{O}}}\frac{\partial d_{\mathcal{O}}}{\partial \mathbf{x}_{i}} + \frac{\partial\rho_{V}}{\partial d_{\mathcal{V}}}\frac{\partial d_{\mathcal{V}}}{\partial \mathbf{x}_{i}}$$
$$\frac{\partial d_{\mathcal{O}}}{\partial \mathbf{x}_{i}} = \frac{\mathbf{x}_{i}-o_{i}}{\vert{}\mathbf{x}_{i}-o_{i}\vert{}}, \qquad \frac{\partial d_{\mathcal{V}}}{\partial \mathbf{x}_{i}} = \frac{\mathbf{x}_{i}-v_{i}}{\vert{}\mathbf{x}_{i}-v_{i}\vert{}}$$
$$\frac{\partial\rho_{V}}{\partial d_{\mathcal{V}}} = \frac{\alpha}{\alpha+d_{\mathcal{O}}}\frac{(d_{\mathcal{O}}-d_{\mathcal{O}}^{\max})^{2}}{(d_{\mathcal{O}}^{\max})^{2}}\frac{d_{\mathcal{O}}}{(d_{\mathcal{O}}+d_{\mathcal{V}})^{2}}$$
$$\frac{\partial\rho_{V}}{\partial d_{\mathcal{O}}} = \frac{\alpha}{\alpha+d_{\mathcal{O}}}\frac{d_{\mathcal{V}}}{d_{\mathcal{O}}+d_{\mathcal{V}}}\frac{(d_{\mathcal{O}}-d_{\mathcal{O}}^{\max})}{(d_{\mathcal{O}}^{\max})^{2}}\left[\frac{-(d_{\mathcal{O}}-d_{\mathcal{O}}^{\max})}{\alpha+d_{\mathcal{O}}} - \frac{d_{\mathcal{O}}-d_{\mathcal{O}}^{\max}}{d_{\mathcal{O}}+d_{\mathcal{V}}} + 2\right]$$

其中，$v_i$ 是广义 Voronoi 图（GVD）边上距离顶点 $i$ 最近的点的二维坐标向量。我们通过维护所有障碍物点和 GVD 边点的 kd 树，并在共轭梯度的每次迭代中更新各顶点的最近邻来计算最近障碍物 $o_i$ 和最近 GVD 边点 $v_i$。

这里面出现的$\frac{x_i - o_i}{\Vert{}x_i - o_i\Vert{}}$ 和 $\frac{x_i - v_i}{\Vert{}x_i - v_i\Vert{}}$，本质上都是欧氏距离对坐标向量求梯度得到的结果。设 $x = (x_1, x_2)^T$ 为待优化的路径点坐标，$o = (o_1, o_2)^T$ 为当前迭代中查到的最近障碍物坐标，两者之间的欧氏距离为：
$$d(x) = \Vert{}x - o\Vert{} = \sqrt{(x_1 - o_1)^2 + (x_2 - o_2)^2}$$
分别对分量 $x_1, x_2$ 求偏导：
$$\frac{\partial d}{\partial x_1} = \frac{1}{2\sqrt{(x_1 - o_1)^2 + (x_2 - o_2)^2}} \cdot 2(x_1 - o_1) = \frac{x_1 - o_1}{\Vert{}x - o\Vert{}}$$
$$\frac{\partial d}{\partial x_2} = \frac{x_2 - o_2}{\Vert{}x - o\Vert{}}$$
这样便得到了对应的结果。


然后是障碍物防撞项 $\sigma_o$的导数，可以直接用上面的结论：
$$\frac{\partial \sigma_o}{\partial x_i} = \frac{\partial \sigma_o}{\partial d_i} \cdot \frac{\partial d_i}{\partial x_i} = 2\left(\Vert{}x_i - o_i\Vert{} - d_{\max}\right)\frac{x_i - o_i}{\Vert{}x_i - o_i\Vert{}}$$

接下来是曲率项 $\kappa_i$ 与正交补 $p_1, p_2$ 的推导，我们记两个相邻位移向量为
$$u \triangleq \Delta x_i = x_i - x_{i-1}, \qquad v \triangleq \Delta x_{i+1} = x_{i+1} - x_i$$

切线转角余弦、转角与曲率分别为
$$c \triangleq \cos(\Delta\phi_i) = \frac{u^T v}{\Vert{}u\Vert{}\Vert{}v\Vert{}}, \qquad \Delta\phi_i = \arccos(c), \qquad \kappa_i = \frac{\Delta\phi_i}{\Vert{}u\Vert{}}$$

先对夹角余弦 $c(u, v) = \frac{u^T v}{\Vert{}u\Vert{}\Vert{}v\Vert{}}$ 关于向量 $u$ 求导，注意到$\frac{\partial (u^T v)}{\partial u} = v$，$\frac{\partial (\Vert{}u\Vert{}\Vert{}v\Vert{})}{\partial u} = \Vert{}v\Vert{} \frac{u}{\Vert{}u\Vert{}}$，有：

$$\frac{\partial c}{\partial u} = \frac{(\Vert{}u\Vert{}\Vert{}v\Vert{}) \cdot v - (u^T v) \cdot \left(\Vert{}v\Vert{} \frac{u}{\Vert{}u\Vert{}}\right)}{\Vert{}u\Vert{}^2 \Vert{}v\Vert{}^2}$$

整理有：
$$\frac{\partial c}{\partial u} = \frac{v - \dfrac{v^T u}{\Vert{}u\Vert{}^2} u}{\Vert{}u\Vert{}\Vert{}v\Vert{}}$$

可以看到分子是向量 $v$ 在向量 $u$ 方向上的正交投影，论文引入了正交补记号：
$$a \perp b \triangleq a - \frac{a^T b}{\Vert{}b\Vert{}^2} b$$
所以我们可以把导数写成
$$\frac{\partial c}{\partial u} = \frac{v \perp u}{\Vert{}u\Vert{}\Vert{}v\Vert{}}, \qquad \frac{\partial c}{\partial v} = \frac{u \perp v}{\Vert{}u\Vert{}\Vert{}v\Vert{}}$$
之后再由链式法则得
$$\frac{\partial c}{\partial x_{i+1}} = \frac{\partial c}{\partial v} \cdot (+1) = \frac{u \perp v}{\Vert{}u\Vert{}\Vert{}v\Vert{}}$$
$$\frac{\partial c}{\partial x_{i-1}} = \frac{\partial c}{\partial u} \cdot (-1) = -\frac{v \perp u}{\Vert{}u\Vert{}\Vert{}v\Vert{}}$$
$$\frac{\partial c}{\partial x_i} = \frac{\partial c}{\partial u}(+1) + \frac{\partial c}{\partial v}(-1) = \frac{v \perp u}{\Vert{}u\Vert{}\Vert{}v\Vert{}} - \frac{u \perp v}{\Vert{}u\Vert{}\Vert{}v\Vert{}}$$

之后记
$$p_1 = \frac{u \perp v}{\Vert{}u\Vert{}\Vert{}v\Vert{}}, \quad p_2  = -\frac{v \perp u}{\Vert{}u\Vert{}\Vert{}v\Vert{}}$$

上述三个式子化简为
$$\frac{\partial c}{\partial x_{i+1}} = p_1, \qquad \frac{\partial c}{\partial x_{i-1}} = p_2, \qquad \frac{\partial c}{\partial x_i} = -p_1 - p_2$$

再考虑外层的$\arccos$与分母$\Vert{}\Delta x_i\Vert{}$，可得到
$$\frac{\partial \kappa_i}{\partial x_{i+1}} = \frac{1}{\Vert{}\Delta x_i\Vert{}}\frac{\partial \Delta\phi_i}{\partial c}\,p_1$$
$$\frac{\partial \kappa_i}{\partial x_i} = \frac{1}{\Vert{}\Delta x_i\Vert{}}\frac{\partial \Delta\phi_i}{\partial c}(-p_1 - p_2) - \frac{\Delta\phi_i}{\Vert{}\Delta x_i\Vert{}^2}\frac{\Delta x_i}{\Vert{}\Delta x_i\Vert{}}$$
$$\frac{\partial \kappa_i}{\partial x_{i-1}} = \frac{1}{\Vert{}\Delta x_i\Vert{}}\frac{\partial \Delta\phi_i}{\partial c}\,p_2 + \frac{\Delta\phi_i}{\Vert{}\Delta x_i\Vert{}^2}\frac{\Delta x_i}{\Vert{}\Delta x_i\Vert{}}$$

最后再套上外层的二次惩罚即可。


对于平滑项
$$S = \sum_{k=1}^{N-1} \Vert{}\Delta x_{k+1} - \Delta x_k\Vert{}^2$$

先把括号里的相邻位移差全部展开成顶点坐标：
$$e_k \triangleq \Delta x_{k+1} - \Delta x_k = x_{k+1} - 2x_k + x_{k-1}$$

于是平滑项其实就是对所有连续三元组求二阶差分的平方和：$S = \sum_{k=1}^{N-1} \Vert{}e_k\Vert{}^2$。
现在任选一个内部顶点 $x_i$, 只有紧挨着的三项，即$k = i-1,\ i,\ i+1$包含 $x_i$。
对这三项求导再合并同类项有
$$\frac{\partial S}{\partial x_i} = 2\left(x_{i-2} - 4x_{i-1} + 6x_i - 4x_{i+1} + x_{i+2}\right)$$

## Path Planner代码阅读

该代码是对Hybrid $A^*$的C++/ROS 1实现，保留了三维连续状态前端混合 $A^*$ 搜索 + 后端梯度下降局部平滑的双阶段框架，但是在细节上做了一些修改，比如将曲线换成了 Dubins，后端优化器也换成了普通的梯度下降等等。


具体的代码解释可以见（正在施工）
    [text](https://github.com/RippyKuang/path_planner)