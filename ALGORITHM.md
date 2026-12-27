# FAST-LIVO2 算法逻辑详解

FAST-LIVO2 要回答两个问题：传感器现在在哪里？这次看到的表面应放在地图的什么位置？在三传感器模式下，**IMU 预测运动，激光用局部表面修正位姿，相机再用图像亮度修正同一个状态**。激光还给视觉提供三维点和表面法向，视觉不必先从两张图像中恢复深度。

本文以本仓库的 C++ 实现和 [Avia 配置](FAST-LIVO2-main/config/avia.yaml) 为例。先跟踪一张图像进入系统后发生的事，再展开各阶段的公式。文中的“帧末”指本次估计的目标时刻，在融合模式下不一定是激光扫描结束时刻。

## 目录

- [1. 跟踪一次融合周期](#1-跟踪一次融合周期)
  - [1.1 一张图像为什么要分两次处理](#11-一张图像为什么要分两次处理)
  - [1.2 运行模式和当前阶段是两件事](#12-运行模式和当前阶段是两件事)
  - [1.3 时间戳从哪里来](#13-时间戳从哪里来)
- [2. 坐标系与共享状态](#2-坐标系与共享状态)
  - [2.1 先确定变换方向](#21-先确定变换方向)
  - [2.2 为什么是 19 维](#22-为什么是-19-维)
- [3. IMU 预测与逐点去畸变](#3-imu-预测与逐点去畸变)
  - [3.1 初始化](#31-初始化)
  - [3.2 从 IMU 样本推到目标时刻](#32-从-imu-样本推到目标时刻)
  - [3.3 为什么传播之后还要反向遍历点云](#33-为什么传播之后还要反向遍历点云)
- [4. 激光更新：用局部平面约束运动](#4-激光更新用局部平面约束运动)
  - [4.1 首帧如何得到可供匹配的地图](#41-首帧如何得到可供匹配的地图)
  - [4.2 平面残差方差的由来](#42-平面残差方差的由来)
  - [4.3 从一束激光得到一个有效残差](#43-从一束激光得到一个有效残差)
  - [4.4 从点面残差更新 19 维状态](#44-从点面残差更新-19-维状态)
  - [4.5 写回地图与交给视觉的数据](#45-写回地图与交给视觉的数据)
- [5. 视觉更新：让已有三维点的图像块对齐](#5-视觉更新让已有三维点的图像块对齐)
  - [5.1 三种容易混淆的数据](#51-三种容易混淆的数据)
  - [5.2 检索、遮挡检查与参考块变换](#52-检索遮挡检查与参考块变换)
  - [5.3 光度残差如何改变位姿](#53-光度残差如何改变位姿)
  - [5.4 为什么先跟踪旧点，再生成新点](#54-为什么先跟踪旧点再生成新点)
- [6. 对照示例配置与输出](#6-对照示例配置与输出)
  - [6.1 哪些参数影响哪一步](#61-哪些参数影响哪一步)
  - [6.2 输出对应哪个状态](#62-输出对应哪个状态)

## 1. 跟踪一次融合周期

[main.cpp](FAST-LIVO2-main/src/main.cpp) 创建 `LIVMapper`，注册 ROS 回调后进入 [LIVMapper::run](FAST-LIVO2-main/src/LIVMapper.cpp)。回调只负责接收、预处理和缓存数据。主循环每次 `spinOnce()` 后尝试 `sync_packages()`；成功时依次调用 `handleFirstFrame()`、`processImu()` 和 `stateEstimationAndMapping()`。其中 `handleFirstFrame()` 只在第一次记录时间基准，不负责建图。

### 1.1 一张图像为什么要分两次处理

假设系统已初始化，上次更新时间是 **10.000 s**，一包激光覆盖 **10.000～10.100 s**，校正后的图像时刻是 **10.065 s**。此时相机看到的是扫描进行到一半的场景。若把整包点都当成 10.065 s 采集，运动中的传感器会把同一面墙投到不同位置。

1. **等数据。** 若最新 IMU 只到 10.060 s，就保留图像并等待。只有最新激光点和最新 IMU 都覆盖 10.065 s，才能开始本次切分。
2. **第一次同步，返回 `LIO`。** 取时间在 `(10.000, 10.065]` 的 IMU。激光点按严格小于目标时间切分：10.040 s 的点进入 `pcl_proc_cur`，偏移为 40 ms；恰好在切分边界的点和 10.080 s 的点进入 `pcl_proc_next`，相对新起点的偏移分别为 0 和 15 ms。图像仍在队首。
3. **预测并执行激光更新。** IMU 将状态推进到 10.065 s，并把本段激光点补偿到该时刻。`handleLIO()` 匹配地图平面，得到激光后验，更新几何地图，留下世界系点云和带不确定性的点列表。
4. **第二次同步，返回 `VIO`。** 下次满足同步入口的队列非空条件时，取出同一张图像。此包不再取一段新 IMU。主循环仍调用 `processImu()`，但不会重复积分这 65 ms；此时 `state_propagat` 保存的是刚得到的激光后验。
5. **执行视觉更新。** `handleVIO()` 用激光后验投影已有视觉点，让参考图像块与当前图像对齐，然后维护视觉地图。修正后的 `_state` 是下一周期的起点。

若下一张图像在 10.125 s，系统先接上上一包留下的后段，再从下一包取 10.125 s 之前的点。于是一次激光更新既可能只用半包点，也可能跨越多包。激光切分与 IMU 取样的边界不同：边界上的激光点留给后段，边界上的 IMU 样本可用于结束当前段。

### 1.2 运行模式和当前阶段是两件事

`initializeComponents()` 选择运行模式 `slam_mode_`；`sync_packages()` 设置本轮要执行的 `lio_vio_flg`。两组枚举和测量包见 [common_lib.h](FAST-LIVO2-main/include/common_lib.h)。

- **`LIVO`**：`img_en && lidar_en` 优先命中此分支。正常使用还需要 IMU，因为同步逻辑会读取 IMU 队列。阶段从 `WAIT` 或上次 `VIO` 进入 `LIO`，再从 `LIO` 进入 `VIO`。这里的 `VIO` 是融合周期内的视觉校正，并非独立的纯视觉惯性运行模式。
- **`ONLY_LIO`**：通常关闭图像、保留激光和 IMU。以整包激光的末点时间为目标，等待 IMU 覆盖后处理整包，不执行图像更新。
- **`ONLY_LO`**：通常同时关闭图像和 IMU。`Forward_without_imu()` 按点时间排序，用恒速度和恒角速度模型预测；此时 `bias_g` 槽位用作角速度。除 `L515` 外还做运动补偿。`LO` 和 `LIO` 最终都进入 `handleLIO()`。

### 1.3 时间戳从哪里来

[preprocess.cpp](FAST-LIVO2-main/src/preprocess.cpp) 将不同雷达的数据转成统一点类型。以 `avia_handler()` 的非特征提取路径为例，它按线号、回波标记、`point_filter_num` 和盲区筛点，并处理异常时间跳变。字段 `curvature` 在这里存的是**点相对包头的时间偏移，单位毫秒**，不是曲率。Livox 的 `offset_time` 从纳秒除以 $10^6$ 得到毫秒，之后再除以 1000 与秒制时间戳相加。

在 [LIVMapper.cpp](FAST-LIVO2-main/src/LIVMapper.cpp) 中，各回调对时间的处理并不对称：

- `standard_pcl_cbk()` 对包头加 `lidar_time_offset`；`livox_pcl_cbk()` 直接使用消息时间。最新点时间按最后一包包头加末点偏移估算。
- `imu_cbk()` 减去 `imu_time_offset`。启用 `ros_driver_bug_fix` 时还按与激光时间的差做整秒校正。
- `img_cbk()` 加 `img_time_offset`；`sync_packages()` 再加 `exposure_time_init` 得到切分时刻。若该时刻小于 `last_lio_update_time + 0.00001` 秒，则丢弃这张过早的图像，而不是倒退状态。

`exposure_time_init` 改变的是**同步时刻**。下文的 `inv_expo_time` 改变的是**灰度残差**。后者不能弥补前者设置错误造成的几何错位。

## 2. 坐标系与共享状态

### 2.1 先确定变换方向

用 $W,I,L,C$ 分别表示世界、IMU、激光雷达和相机坐标系。记 $T_{AB}$ 为把 **B 系坐标变为 A 系坐标** 的刚体变换，即 $p_A=R_{AB}p_B+t_{AB}$。状态中的 $R=R_{WI}$、$p=t_{WI}$ 描述 IMU 在世界中的位姿。

激光点从雷达系到世界系的路径是：

$$
q_I=R_{IL}q_L+t_{IL},\qquad q_W=R q_I+p.
$$

这里 $R_{IL},t_{IL}$ 对应 `extrinsic_R`、`extrinsic_T`，即代码中的 `extR`、`extT`。相机外参 `Rcl`、`Pcl` 则表示 $T_{CL}$。在 [vio.cpp](FAST-LIVO2-main/src/vio.cpp) 中，`setImuToLidarExtrinsic()` 先将传入的 $T_{IL}$ 求逆，`initializeVIO()` 再组合出 $T_{CI}=T_{CL}T_{IL}^{-1}$。所以世界点投影到图像的公式为：

$$
q_C=R_{CI}R^\top(q_W-p)+t_{CI},\qquad u=\pi(q_C).
$$

$\pi$ 是相机模型的投影函数。`updateFrameState()` 保存的是世界到相机的 `T_f_w_`，不是相机在世界中的位姿。一个方向检查方法是：对同一时刻的激光点，先变到世界再投到相机，结果应等于直接计算 $T_{CL}q_L$ 后投影。

### 2.2 为什么是 19 维

[StatesGroup](FAST-LIVO2-main/include/common_lib.h) 用旋转矩阵存姿态，但只用三维向量表示小角度修正。误差状态按源码中的零基索引排列：

$$
\delta x=(\delta\theta,\ \delta p,\ \delta\tau,\ \delta v,\ \delta b_g,\ \delta b_a,\ \delta g).
$$

- `0–2`：`rot_end` 的局部旋转扰动；`3–5`：`pos_end` 的世界系位置扰动。
- `6`：`inv_expo_time`，记作 $\tau$，初值 1，是相对曝光的逆尺度。
- `7–9`：`vel_end`，世界系速度；`10–12`、`13–15`：`bias_g` 和 `bias_a`，陀螺仪与加速度计零偏。
- `16–18`：`gravity`，世界系重力加速度。`cov` 是上述误差的 $19\times19$ 协方差 $P$。

`operator+=` 以 $R\leftarrow R\operatorname{Exp}(\delta\theta)$ **右乘**更新旋转，其他量直接相加。`operator-` 用 $\operatorname{Log}(R_b^\top R_a)$ 表示两个姿态的差。下文用 $\boxplus$、$\boxminus$ 表示这两种运算。外参和地图点不在这 19 维内。

`_state` 是主状态。`processImu()` 每轮把它复制到 `state_propagat` 作为本轮固定先验，并同步到 `voxelmap_manager->state_`。激光模块在副本上迭代后写回 `_state`；视觉模块通过指针直接修改 `_state`。因此两个模块共享估计结果，却各有自己的迭代起点。

## 3. IMU 预测与逐点去畸变

入口是 [ImuProcess::Process2](FAST-LIVO2-main/src/IMU_Processing.cpp)。有 IMU 时，输入是上次后验、目标时间与本段 IMU 样本；正常的 `LIO` 阶段输出预测状态、预测协方差和 `feats_undistort`。

### 3.1 初始化

`IMU_init()` 累积加速度和角速度均值。若启动时近似静止，加速度计测得的比力主要与重力反向，因此设置

$$
g=-g_0\frac{\bar a_0}{\|\bar a_0\|},\qquad g_0=9.81\ \mathrm{m/s^2}.
$$

初始旋转设为单位阵。尽管计算了 `mean_gyr`，当前赋给 `bias_g` 的是零向量。`imu_int_frame` 传给 `MAX_INI_COUNT`，计数器在遍历 **IMU 样本**时递增，不是每张图像加一。超过阈值的这次调用仍从初始化分支返回，后续才进入正常传播。没有去畸变点时，`handleLIO()` 提前返回，不会用空云初始化地图。

若开启 `gravity_align_en`，`gravityAlignment()` 在初始化完成后一次性旋转位置、姿态、速度和重力，使重力指向世界系负 Z 轴。这只确定竖直方向，不提供绝对航向。

### 3.2 从 IMU 样本推到目标时刻

`UndistortPcl()` 把上一段末样本 `last_imu` 接到队首，使用相邻样本的均值，并根据上一传播终点和本次目标时刻调整首尾积分步长。令 $\omega_m,a_m$ 为该对样本的平均读数，$\bar a_0$ 为初始化均值，则

$$
\omega=\omega_m-b_g,\qquad f=a_m\frac{g_0}{\|\bar a_0\|}-b_a.
$$

对一个时间步 $\Delta t$，代码先更新旋转，再把比力转到世界系并加重力：

$$
\begin{aligned}
R_{k+1}&=R_k\operatorname{Exp}(\omega\Delta t),\\
a_W&=R_{k+1}f+g,\\
p_{k+1}&=p_k+v_k\Delta t+\tfrac12 a_W\Delta t^2,\\
v_{k+1}&=v_k+a_W\Delta t.
\end{aligned}
$$

同时传播 $P_{k+1}=F_kP_kF_k^\top+Q_k$。源码的 `F_x` 包含位置对速度的依赖 $F_{pv}=I\Delta t$、速度对姿态的依赖 $F_{v\theta}=-R_k[f]_\times\Delta t$ 等；$[f]_\times y=f\times y$。零偏和重力相关的部分耦合项受估计开关控制。`cov_w` 注入角速度、加速度、零偏以及可选的逆曝光过程噪声，各项在这里按 $\Delta t^2$ 缩放。

这一步建立了状态分量之间的相关性。例如，原本的速度误差会演变成位置误差；激光随后即使只直接测到位姿，也能通过交叉协方差修正速度。

### 3.3 为什么传播之后还要反向遍历点云

正向积分得到的是一段轨迹 `IMUpose`。每个激光点却是在这段轨迹的不同位置采集的。代码从末点和末段 IMU 位姿开始向前遍历，用所在区间起点的旋转、角速度、位置、速度和加速度，插算出采点时刻 $t_i$ 的 $R_i,p_i$。记本段末时刻为 $t_e$，则补偿后的点是

$$
q_{L_e}=R_{IL}^\top\left[
R_e^\top\left(R_i(R_{IL}q_{L_i}+t_{IL})+p_i-p_e\right)-t_{IL}
\right].
$$

即先把点放到它被测量时对应的世界位置，再从末时刻的雷达看同一个静态点。若这段时间完全静止，公式退化为原点坐标不变。它补偿的是传感器自身运动，不能消除行人等独立运动物体的位移。输出仍在**末时刻雷达系**，之后才用估计位姿变到世界系做匹配。

## 4. 激光更新：用局部平面约束运动

[LIVMapper::handleLIO](FAST-LIVO2-main/src/LIVMapper.cpp) 对去畸变点云做体素降采样，得到 `feats_down_body`，再用预测位姿变换到世界系。接下来的配准、平面建模和地图管理位于 [voxel_map.cpp](FAST-LIVO2-main/src/voxel_map.cpp)，数据结构见 [voxel_map.h](FAST-LIVO2-main/include/voxel_map.h)。

### 4.1 首帧如何得到可供匹配的地图

第一次获得非空点云时没有历史地图，`BuildVoxelMap()` 先用本帧降采样点创建初始地图。它按世界坐标和 `voxel_size` 算出三维整数键，用哈希表查找根体素。每个根体素内部是一棵八叉树。`init_octo_tree()` 在点数**超过**当前层 `layer_init_num` 后调用 `init_plane()`。

对节点内 $N$ 个世界点 $q_j$，计算中心 $c$ 和点集的空间散布矩阵 $S$：

$$
c=\frac{1}{N}\sum_j q_j,\qquad
S=\frac{1}{N}\sum_j q_j q_j^\top-cc^\top.
$$

将 $S$ 的特征值从小到大记为 $\lambda_1,\lambda_2,\lambda_3$。沿最小特征值对应的方向，点集最薄。若 $\lambda_1$ 小于 `min_eigen_value`，代码就把对应单位特征向量作为法向 $n$，令 $d=-n^\top c$，以 $\sqrt{\lambda_3}$ 作为 `radius_`。若不满足平面条件且未到 `max_layer`，则按空间位置分到八个子区域，在更小尺度上尝试拟合。

这解释了为什么墙面和墙角会得到不同大小的节点：一片墙通常可以由一个大平面近似，而跨越两面墙的点集可能需要继续拆分。达到深度上限仍不成面的节点不能直接作为平面约束。

这里有两个不同的协方差：

- `covariance_` 是上面的 $3\times3$ 矩阵 $S$，描述点在空间里铺开的形状，用于判定平面。
- `plane_var_` 是法向和中心拼成的六维量 $(n,c)$ 的不确定性。`init_plane()` 对每个点计算它对法向、中心的影响 $J_j$，累加 $\Sigma_{\mathrm{plane}}=\sum_j J_j\Sigma_jJ_j^\top$。它决定这个平面在后续匹配中有多可信。第 4.2 节给出从点协方差到 $\sigma_{\mathrm{plane}}^2$ 的完整推导。

首帧建图后不会立即返回，仍会执行 `StateEstimation()` 和 `UpdateVoxelMap()`。所以第一帧的匹配来自刚建立的地图，不能把它理解成与独立历史观测的配准。

### 4.2 平面残差方差的由来

匹配门限和滤波权重都要用到平面自身的残差方差。源码在 `StateEstimation()`、`build_single_residual()` 和视觉侧的 `updateReferencePatch()` 中，都先计算同一投影。以 `build_single_residual()` 为例：

```cpp
J_nq.block<1, 3>(0, 0) = p_w - plane.center_;
J_nq.block<1, 3>(0, 3) = -plane.normal_;
double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();
```

这里的 `sigma_l` 就是下文的 $\sigma_{\mathrm{plane}}^2$。它回答的问题是：即使查询点 $q_W$ 本身没有误差，仅因为拟合出的法向 $n$ 和中心 $c$ 带有不确定性，点面残差还会抖动多少。

#### 残差对平面参数的一阶变化

点面残差写成

$$
r=n^\top(q_W-c)=n^\top q_W+d,\qquad d=-n^\top c.
$$

把平面参数收成六维向量 $\pi=(n,c)$。查询点先固定，只让平面参数发生小扰动 $\delta n,\delta c$：

$$
\begin{aligned}
\delta r
&=(q_W-c)^\top\delta n-n^\top\delta c\\
&=J_{nc}\,\delta\pi,\\
J_{nc}
&=\begin{bmatrix}(q_W-c)^\top & -n^\top\end{bmatrix}.
\end{aligned}
$$

这正是 `J_nq` 的两段。前三段是杠杆臂：法向稍微倾斜时，离中心越远，残差变化越大。后三段带负号：中心沿法向移动时，点到平面的有符号距离反向变化。

若 $\pi$ 的协方差是 $\Sigma_{\mathrm{plane}}=\operatorname{Cov}(\pi)$，一阶误差传播给出

$$
\sigma_{\mathrm{plane}}^2
=\operatorname{Var}(J_{nc}\,\delta\pi)
=J_{nc}\Sigma_{\mathrm{plane}}J_{nc}^\top.
$$

因此，要得到 $\sigma_{\mathrm{plane}}^2$，先要知道 $\Sigma_{\mathrm{plane}}$，也就是 `plane_var_`。

#### 地图点的世界系协方差

`plane_var_` 的输入是每个地图点自己的 $3\times3$ 协方差 `pv.var`。`BuildVoxelMap()` 和 `handleLIO()` 都会填写它：先用 `calcBodyCov()` 得到雷达系测量协方差 $\Sigma_{L,j}$，再按当前位姿转到世界系，并叠加上姿态、位置不确定性。$\Sigma_{L,j}$ 的测距和波束模型见第 4.3 节。下面从世界坐标出发，推导实现里实际累加的三项。

##### 世界坐标与误差来源

第 $j$ 个点从雷达系到世界系经过

$$
q_{I,j}=R_{IL}q_{L,j}+t_{IL},\qquad
q_{W,j}=R q_{I,j}+p.
$$

$R=R_{WI}$、$p=t_{WI}$ 是当前 IMU 位姿，$R_{IL}$、$t_{IL}$ 是固定外参。世界点因此同时依赖三组量：雷达测量 $q_{L,j}$、姿态 $R$ 和位置 $p$。外参在这里当作已知常量。

记这三组量的一阶误差为 $\delta q_{L,j}$、$\delta\theta$、$\delta p$。测量协方差 $\Sigma_{L,j}=\operatorname{Cov}(\delta q_{L,j})$ 由 `calcBodyCov()` 给出。姿态和位置协方差取状态协方差的对角块：

$$
\Sigma_R=P_{0:2,\,0:2},\qquad
\Sigma_p=P_{3:5,\,3:5}.
$$

代码没有使用 $P$ 中姿态与位置的交叉块，也把测量误差、姿态误差和位置误差按相互独立处理。于是世界点协方差等于三项各自传播后再相加。

##### 测量误差转到世界系

外参和位姿固定时，雷达系的小扰动只经过两次旋转：

$$
\delta q_{W,j}=R R_{IL}\,\delta q_{L,j}.
$$

协方差按相似变换传播：

$$
\operatorname{Cov}(R R_{IL}\,\delta q_{L,j})
=(R R_{IL})\Sigma_{L,j}(R R_{IL})^\top.
$$

这就是公式的第一项。`BuildVoxelMap()` 和 `handleLIO()` 都写成

```cpp
var = (state.rot_end * extR) * var * (state.rot_end * extR).transpose() + ...
```

测量噪声的主轴跟着传感器姿态一起转到世界系。沿视线的距离误差仍大致沿当前视线方向，横向误差仍垂直于视线。

##### 位置误差

$q_{W,j}=R q_{I,j}+p$ 对位置的导数是单位阵：

$$
\frac{\partial q_{W,j}}{\partial p}=I.
$$

因此位置扰动原样加到世界点上，$\delta q_{W,j}=\delta p$，对应协方差就是 $\Sigma_p$。这一项与点的远近无关，代码直接加上 `state.cov.block<3, 3>(3, 3)`。

##### 姿态误差

状态用右乘更新姿态：$R\leftarrow R\operatorname{Exp}(\delta\theta)$。小角度下

$$
R\operatorname{Exp}(\delta\theta)\,q_{I,j}
\approx R\bigl(I+[\delta\theta]_\times\bigr)q_{I,j}
=R q_{I,j}+R(\delta\theta\times q_{I,j}).
$$

又因为 $\delta\theta\times q_{I,j}=-q_{I,j}\times\delta\theta=-[q_{I,j}]_\times\delta\theta$，所以完整的世界系一阶变化是

$$
\delta q_{W,j}=-R[q_{I,j}]_\times\delta\theta.
$$

若按这个雅可比传播，姿态项应为

$$
R[q_{I,j}]_\times\Sigma_R[q_{I,j}]_\times^\top R^\top.
$$

它的含义是：姿态抖动先在 IMU 系里把点绕原点拨动，再由 $R$ 把这段位移转到世界系。点离 IMU 原点越远，$[q_{I,j}]_\times\delta\theta$ 越大。

实现里的姿态项没有再乘 $R$。`handleLIO()` 在写回地图时使用

```cpp
(-point_crossmat) * state.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose()
```

其中 `point_crossmat` 来自 `cross_mat_list_`，而 `StateEstimation()` 在构造该列表时已经把点变到 IMU 系：

```cpp
point_this = extR_ * point_this + extT_;
point_crossmat << SKEW_SYM_MATRX(point_this);
```

因此后续建图用的是 $q_j=q_{I,j}$。两个负号相乘后，代码实际累加的是

$$
[q_{I,j}]_\times\Sigma_R[q_{I,j}]_\times^\top.
$$

这相当于把 IMU 系里的位移 $-q_{I,j}\times\delta\theta$ 直接当作世界系位移，省去了左边的 $R$。当世界系与 IMU 系接近，或只关心这项的数量级时，结果仍随距离和 $\Sigma_R$ 增大；按右乘扰动的完整传播，还应再做一次 $R(\cdot)R^\top$。

首帧 `BuildVoxelMap()` 更早，叉乘矩阵直接由雷达系坐标构成：

```cpp
V3D point_this(feats_down_body_->points[i].x, ...);
...
point_crossmat << SKEW_SYM_MATRX(point_this);
var = (state_.rot_end * extR_) * var * (state_.rot_end * extR_).transpose() +
      (-point_crossmat) * state_.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose()
      + state_.cov.block<3, 3>(3, 3);
```

所以首帧姿态项里的 $q_j$ 是 $q_{L,j}$。Avia 配置中 $R_{IL}=I$、$t_{IL}$ 接近零，$q_{L,j}$ 与 $q_{I,j}$ 接近；外参旋转不为单位阵时，这两处使用的杠杆臂会不同。

##### 三项相加得到实现公式

把测量项、实现中的姿态项和位置项按独立误差相加，就得到文档里的

$$
\Sigma_j
=(R R_{IL})\Sigma_{L,j}(R R_{IL})^\top
+[q_j]_\times\Sigma_R[q_j]_\times^\top
+\Sigma_p.
$$

其中 $q_j$ 在首帧取雷达系坐标，在后续 `handleLIO()` 写回时取 IMU 系坐标。点越远，或位姿越不准，$\Sigma_j$ 越大。随后 `init_plane()` 用每个点的这个协方差计算

$$
\Sigma_{\mathrm{plane}}=\sum_j J_j\Sigma_j J_j^\top,
$$

所以地图点自身越不确定，拟合出的平面也越不可信。

#### 中心对单个点的导数

中心是节点内 $N$ 个点的平均：

$$
c=\frac{1}{N}\sum_{k=1}^{N}q_k.
$$

只扰动第 $j$ 个点时，

$$
\frac{\partial c}{\partial q_j}=\frac{1}{N}I.
$$

这就是 `init_plane()` 里的 `J_Q`，后面放进 $J_j$ 的下三行。

#### 散布矩阵对单个点的导数

散布矩阵可写成

$$
S=\frac{1}{N}\sum_{k=1}^{N}q_k q_k^\top-cc^\top.
$$

对 $q_j$ 求微分，并代入 $\delta c=\delta q_j/N$：

$$
\begin{aligned}
\delta S
&=\frac{1}{N}\bigl(\delta q_j\,q_j^\top+q_j\,\delta q_j^\top\bigr)
-\delta c\,c^\top-c\,\delta c^\top\\
&=\frac{1}{N}\Bigl[
\delta q_j(q_j-c)^\top+(q_j-c)\delta q_j^\top
\Bigr].
\end{aligned}
$$

记 $v_j=q_j-c$，则

$$
\delta S=\frac{1}{N}\bigl(\delta q_j\,v_j^\top+v_j\,\delta q_j^\top\bigr).
$$

点沿平面切向移动时，$S$ 的主方向会转；点沿法向移动时，厚度和法向都会变。后面的特征向量扰动正是把这种变化传到 $n$ 上。

#### 法向作为最小特征向量的一阶扰动

$S$ 对称，记其特征对为 $Su_m=\lambda_m u_m$，并取单位正交特征向量。法向是最小特征值对应的向量：$n=u_{\min}$，$\lambda_{\min}=\lambda_1$。对称矩阵的一阶特征向量扰动为

$$
\delta n
=\sum_{m\neq\min}
u_m\frac{u_m^\top(\delta S)\,n}{\lambda_{\min}-\lambda_m}.
$$

$\delta n$ 落在另外两个特征方向上，因此一阶上仍与 $n$ 正交，符合单位法向的约束。把前面的 $\delta S$ 代入：

$$
u_m^\top(\delta S)\,n
=\frac{1}{N}\Bigl[
(u_m^\top\delta q_j)(v_j^\top n)
+(u_m^\top v_j)(n^\top\delta q_j)
\Bigr].
$$

于是

$$
\frac{u_m^\top(\delta S)\,n}{\lambda_{\min}-\lambda_m}
=\frac{v_j^\top(u_m n^\top+n u_m^\top)\delta q_j}{N(\lambda_{\min}-\lambda_m)}.
$$

源码中的 `F_m` 就是这个 $1\times3$ 行向量：

$$
F_m
=\frac{v_j^\top}{N(\lambda_{\min}-\lambda_m)}
(u_m n^\top+n u_m^\top),
\qquad m\neq\min,
$$

而最小特征值那一行取 $F_{\min}=0$。把各行叠成 $3\times3$ 矩阵 $F$，再用特征向量矩阵 $U=[u_0\ u_1\ u_2]$ 变回世界坐标：

$$
\frac{\partial n}{\partial q_j}=UF.
$$

这对应 `J.block<3, 3>(0, 0) = evecs.real() * F`。`EigenSolver` 给出的列顺序按求解结果排列，代码用 `evalsMin` 记录最小特征值所在的列，再取该列作为法向。

分母 $\lambda_{\min}-\lambda_m$ 说明：平面越“扁”，$\lambda_1$ 越小于 $\lambda_2,\lambda_3$，法向越稳定；若 $\lambda_1$ 接近 $\lambda_2$，同样的点扰动会让法向转得更多，$\partial n/\partial q_j$ 变大。

#### 累加得到 plane_var_

把法向和中心的导数拼成 $6\times3$ 雅可比：

$$
J_j
=\begin{bmatrix}
\partial n/\partial q_j\\
\partial c/\partial q_j
\end{bmatrix}
=\begin{bmatrix}
UF\\
I/N
\end{bmatrix}.
$$

`init_plane()` 先把 `plane_var_` 清零，再按点独立的假设做一阶协方差传播：

$$
\Sigma_{\mathrm{plane}}
=\sum_{j=1}^{N}J_j\Sigma_j J_j^\top.
$$

对应代码是 `plane->plane_var_ += J * points[i].var * J.transpose()`。每次重新拟合都会整表重算，输入始终是该节点当前保存的全部 `temp_points_`。这个求和按点独立累加，共享的位姿误差也按同样方式进入各项，因此它是实现中的一阶近似。

#### 再投影回残差

有了 $\Sigma_{\mathrm{plane}}$，查询点 $q_W$ 固定时，平面参数误差引起的残差方差就是开头的投影：

$$
\sigma_{\mathrm{plane}}^2
=J_{nc}\Sigma_{\mathrm{plane}}J_{nc}^\top
=\begin{bmatrix}(q_W-c)^\top & -n^\top\end{bmatrix}
\Sigma_{\mathrm{plane}}
\begin{bmatrix}q_W-c\\ -n\end{bmatrix}.
$$

展开后可以看到三项来源：法向协方差、中心协方差，以及法向与中心的交叉协方差。查询点离中心越远，$(q_W-c)^\top$ 越大，法向误差被放大得越多。

`build_single_residual()` 在得到 $\sigma_{\mathrm{plane}}^2$ 之后，还会加上当前点自己的法向方差，得到完整的 $\sigma_r^2$，再用于 `sigma_num` 门限。`StateEstimation()` 计算权重时，`sigma_l` 只保留平面项，点的测量噪声另用 $n^\top\Sigma_m n$ 加入。视觉更新参考块时，`updateReferencePatch()` 使用同一套 $J_{nc}$ 和 `plane_var_`，门限固定为 $3\sqrt{\sigma_l}$。

### 4.3 从一束激光得到一个有效残差

`calcBodyCov()` 将量程误差和角度误差分开建模。设点到雷达的距离为 $\rho$，单位方向为 $s$，$B$ 的两列是垂直于 $s$ 的正交单位向量，$A=\rho[s]_\times B$。雷达系测量协方差为

$$
\Sigma_L=\sigma_\rho^2ss^\top+A\left(\sin^2(\sigma_\alpha)I_2\right)A^\top.
$$

`dept_err` 给出 $\sigma_\rho$，`beam_err` 以度配置，计算正弦前转为弧度。相同的角度误差在远距离会产生更大的横向位置误差，因此远处的点不一定和近处的点等权。

`StateEstimation()` 预计算各点的测量协方差和叉乘矩阵。每轮迭代都用当前位姿重新计算 $q_W$，并在 `pv.var` 中合入姿态、位置的不确定性。`BuildResidualListOMP()` 查找所在根体素，`build_single_residual()` 递归检查候选平面。若根体素存在但本次匹配失败，还会按位置尝试一个邻近体素。

对候选平面，定义有符号点面残差及其对平面参数的雅可比：

$$
r_L=n^\top q_W+d=n^\top(q_W-c),\qquad
J_{nc}=\begin{bmatrix}(q_W-c)^\top & -n^\top\end{bmatrix}.
$$

一个匹配要通过两道检查：

1. **平面范围。** 切向距离 $\sqrt{\|q_W-c\|^2-r_L^2}$ 不得超过 `3 * radius_`。即使某点离无限延伸的平面很近，离实际观测区域太远也不接受。
2. **法向距离。** 令 $\Sigma_W$ 为 `pv.var`，并记第 4.2 节得到的平面项为 $\sigma_{\mathrm{plane}}^2=J_{nc}\Sigma_{\mathrm{plane}}J_{nc}^\top$。完整残差方差为

$$
\sigma_r^2=\sigma_{\mathrm{plane}}^2+n^\top\Sigma_W n.
$$

要求 $|r_L|$ 小于 `sigma_num` 倍标准差。

多个平面通过检查时，比较 $\exp(-r_L^2/(2\sigma_r^2))/\sigma_r$，保留得分最高的一个。通过筛选的点面对应关系进入 `ptpl_list_`，同时在点记录中保存法向，供后续视觉补点使用。

### 4.4 从点面残差更新 19 维状态

由第 2 节的右乘扰动，$q_W=Rq_I+p$ 对小旋转的变化为 $-R[q_I]_\times\delta\theta$。因此一个点面约束在 `Hsub` 中只需六列：

$$
H_L=\begin{bmatrix}([q_I]_\times R^\top n)^\top & n^\top\end{bmatrix}.
$$

例如，水平地面的法向沿竖直方向，平移雅可比 $n^\top$ 对水平位移为零。一片这样的地面即使点很多，也不能仅靠点面距离确定沿地面的平移。不同方向的平面和有纹理的图像可提供额外约束。

**筛选用的方差与求解用的权重不同。** 计算 `R_inv` 时，用固定先验位姿 $R^-,p^-$ 重新计算平面雅可比 $J_{nc}^-$，此时 `sigma_l` 仍是 $\sigma_{\mathrm{plane}}^2=J_{nc}^-\Sigma_{\mathrm{plane}}(J_{nc}^-)^\top$。点噪声只保留旋转到世界系的测量部分 $\Sigma_m=(R^-R_{IL})\Sigma_L(R^-R_{IL})^\top$。权重为

$$
w_i=\frac{1}{0.001+\sigma_{\mathrm{plane}}^2+n^\top\Sigma_m n}.
$$

位姿先验的不确定性通过滤波器的 $P$ 参与求解。为便于同时理解视觉更新，可以把六列雅可比补零到 19 列，记叠加后的矩阵为 $H$，残差向量为 $r$，权重矩阵为 $W=\operatorname{diag}(w_i)$。设先验为 $x^-$，第 $j$ 次迭代的状态为 $x_j$，则代码中的 `K_1`、`G`、`vec` 和 `solution` 可概括为：

$$
\begin{aligned}
M&=(H^\top W H+P^{-1})^{-1},\qquad G=M H^\top W H,\\
e_j&=x^-\boxminus x_j,\\
\delta x_j&=-M H^\top W r+(I-G)e_j,\\
x_{j+1}&=x_j\boxplus\delta x_j.
\end{aligned}
$$

第一项减小当前残差，第二项在反复线性化时保留原先验的约束。激光代码把负号放在 `meas_vec = -dis_to_plane_` 中。实际只组装非零的观测块，求逆矩阵的维度取决于状态维数，而非点数。虽然 `Hsub` 只有六列，$M$ 中的交叉项仍能让其他状态分量得到修正。

当旋转增量小于约 0.01° 且平移增量小于 0.015 cm 时，本轮记为收敛。`rematch_num` 累计到 2 或达到最大迭代次数时停止；倒数第二轮若计数仍为零，也会推进一次计数。停止时才用 $P^+=(I-G)P$ 更新协方差，而不是每次重新匹配都把同一批点当成新观测。

### 4.5 写回地图与交给视觉的数据

`handleLIO()` 将激光后验写回 `_state`，用新位姿重算**所有降采样点**的世界坐标和协方差，再调用 `UpdateVoxelMap()`。用于改正位姿的 `ptpl_list_` 只是匹配成功的子集；地图增量和交给视觉的 `_pv_list` 来自更大的 `pv_list_`。这样尚未与旧平面匹配的新区域也能逐渐建图。

`UpdateOctoTree()` 对未初始化节点积累点；对可更新的平面节点，在新增点数超过 5 时重新拟合。增量更新中平面节点达到 `max_points_num` 后释放临时点并停止更新，已拟合的平面仍可查询。若开启 `map_sliding_en`，移动距离达到 `sliding_thresh` 后，`mapSliding()` 删除以当前根体素为中心、各轴范围超出 `half_map_size` 的根体素。这里的半宽单位是**根体素个数**。

## 5. 视觉更新：让已有三维点的图像块对齐

`handleVIO()` 先检查是否有待发布的世界点云，再把图像、`_pv_list` 和激光体素地图交给 [VIOManager::processFrame](FAST-LIVO2-main/src/vio.cpp)。它按需缩放图像，保留彩色副本，把跟踪图像转成灰度，创建 [Frame](FAST-LIVO2-main/src/frame.cpp)，用激光后验初始化世界到相机的位姿，并重置图像栅格。

### 5.1 三种容易混淆的数据

- **激光几何地图** `voxelmap_manager->voxel_map_`：存世界系平面、中心、法向和不确定性。它在 `processFrame()` 的形参中叫 `feat_map`，传入检索和参考块更新函数后叫 `plane_map`。
- **长期视觉地图** `VIOManager::feat_map`：按三维位置索引 [VisualPoint](FAST-LIVO2-main/src/visual_point.cpp)。每个点关联世界坐标、法向、协方差和多次 `Feature` 观测。观测包含图像块、像素位置、观测位姿和逆曝光值。
- **本帧视觉子图** `visual_submap`：只保存本次选中的视觉点、变换后的参考块、搜索尺度、参考曝光和误差等。它是当前求解需要的数据，不是长期地图的副本。

### 5.2 检索、遮挡检查与参考块变换

`retrieveFromVisualSparseMap()` 先用当前激光点确定需要查找的空间体素，同时将点投影成稀疏深度图。随后按以下顺序缩小候选集：

1. 从对应视觉体素中取有历史观测的点，剔除相机后方和图像边界外的点。将其投影到二维栅格，每格优先保留离相机最近的点，限制计算量并改善空间分布。
2. 若开启 `raycast_en`，对未命中且非边缘的格子沿视线采样，尝试找回视觉点；若命中激光平面，可把平面中心和法向放进 `add_from_voxel_map`，供稍后补点。
3. 比较候选点的相机系深度和图像块邻域中的有效激光深度。跳过中心和零深度；若有深度差超过 0.5 m 的邻点，则拒绝此候选。这是深度不连续检查，并不保证检测到所有遮挡。
4. 跳过法向尚未初始化的点。`normal_en` 开启时优先用已有参考块；若只有一次观测，直接用该观测；若有多次观测但没有参考块，则选与其他块平均平方差较小的观测。关闭时通过 `getCloseViewObs()` 查找视角接近的观测。

同一块斜面从不同角度看，图像上的形状会改变。开启 `normal_en` 时，`getWarpMatrixAffineHomography()` 用参考相机系下的平面法向、点位置和两帧相对位姿计算局部变换；关闭时，`getWarpMatrixAffine()` 根据参考视线、深度和相对位姿近似。两条路径都得到局部二维变换 $A$。`warpAffine()` 按逆映射从参考图像采样，为不同尺度生成参考块。

进入求解前，先用曝光校正后的图像块误差筛选。若误差平方和超过 `outlier_threshold * patch_size_total` 就剔除；`ncc_en` 开启时还检查归一化互相关（NCC）。通过的点数记为 `total_points`。该值为零时跳过视觉滤波，**但仍可从本帧激光点建立新的视觉点**，这是视觉地图从空地图启动的关键。

### 5.3 光度残差如何改变位姿

`computeJacobianAndUpdateEKF()` 从 `patch_pyrimid_level - 1` 遍历到第 0 层。粗层以较大的采样步长对齐较大位移，细层再修正小偏差。每层都从上一层的估计继续迭代。以下以 Avia 使用的正向 `updateState()` 为例。

对世界点 $q_W$，先按第 2 节得到它在当前图像上的投影 $u(x)$。设 $\Delta u_k$ 是当前尺度下块内第 $k$ 个像素的偏移，$\widetilde I_{\mathrm{ref},k}$ 是已变换的参考灰度。用双线性插值取当前图像灰度，残差为

$$
r_{V,k}=\tau_{\mathrm{cur}}I_{\mathrm{cur}}(u(x)+\Delta u_k)
-\tau_{\mathrm{ref}}\widetilde I_{\mathrm{ref},k}.
$$

这就是“直接法”：优化的是像素灰度差，不是两个特征描述子的距离。参考曝光来自保存该观测时的状态，当前曝光可以随位姿一同估计。例如同一表面当前灰度变成参考的两倍，在无饱和且亮度变化近似均匀时，当前逆曝光取参考的一半就能抵消这部分变化。

灰度对位姿的导数由链式法则给出：

$$
H_{V,\mathrm{pose}}=
\tau_{\mathrm{cur}}\nabla I_{\mathrm{cur}}\,
\frac{\partial\pi}{\partial q_C}
\frac{\partial q_C}{\partial(\delta\theta,\delta p)},\qquad
\frac{\partial r_{V,k}}{\partial\tau_{\mathrm{cur}}}=I_{\mathrm{cur}}(u(x)+\Delta u_k).
$$

代码中的 `Jimg`、`Jdpi`、`JdR`、`Jdt` 分别对应尺度和曝光校正后的图像梯度、投影雅可比及组合后的旋转和平移导数。均匀白墙上 $\nabla I$ 接近零，灰度几乎不能约束位姿；反过来，地面纹理可以帮助约束第 4 节中单个水平平面难以确定的运动。

正向分支为 `H_sub` 分配七列；关闭 `exposure_estimate_en` 时只填前六列。视觉更新沿用第 4 节的迭代形式，先验换成同一时刻的激光后验。把 `img_point_cov` 记为 $\sigma_{\mathrm{img}}^2$，则等效权重为 $W=I/\sigma_{\mathrm{img}}^2$。若当前层平均平方误差变大，就回退到保存的 `old_state` 并结束该层。正向分支也会在旋转增量小于约 0.001° 且平移增量小于 0.001 cm 时提前停止。

可选的 `inverse_composition_en` 使用 `updateStateInverse()`：每层通过 `precomputeReferencePatches()` 缓存参考侧雅可比，迭代中使用六列位姿约束，残差直接为当前灰度减参考灰度，不包含正向分支的曝光列。所有尺度结束后，`computeJacobianAndUpdateEKF()` 用最终的 `G` 更新一次协方差，并刷新 `Frame` 的位姿。

### 5.4 为什么先跟踪旧点，再生成新点

如果将当前图像刚提取的块立刻与自身对齐，误差再小也不能说明运动估计准确。`processFrame()` 因此先对已有点执行视觉更新，再执行三项地图维护：

1. **`generateVisualMapPoints()` 补点。** 当输入点数大于 10 时，从具有非零法向的当前激光点及可选射线候选中选点。在没有被已有地图点占用的格子内，保留 Shi–Tomasi 得分较高的位置。提取图像块，保存当前观测、三维协方差和方向一致的法向，用 `insertPointIntoVoxelMap()` 写入长期视觉地图。角点评分只用于选点，滤波仍使用灰度残差。
2. **`updateVisualMapPoints()` 增加观测。** 对尚未收敛的跟踪点，若相对所比较的历史观测平移超过 0.5 m、旋转超过 0.3 rad 或像素位移超过 40，就追加新观测。已有观测达到 30 个时先淘汰低分观测；已收敛的点清理非参考观测。
3. **`updateReferencePatch()` 更新法向和参考块。** 对本帧新增过观测、观测数超过 5 且尚未收敛的点，查询激光平面。通过范围和距离检查后统一法向符号并更新法向。当法向变化量小于 0.0001 且观测数超过 10 时标记收敛。参考块评分综合与其他块的 NCC 和视线与法向的夹角余弦，保留最高分观测。

视觉后验会进入下一次 IMU 预测，但 `handleVIO()` 不会再调用 `UpdateVoxelMap()`，也不会用视觉后验重新变换已经写入几何地图的整批点。理解这个先后顺序，才能正确解读同一周期的地图、图像和轨迹。

## 6. 对照示例配置与输出

### 6.1 哪些参数影响哪一步

以下取值来自 [config/avia.yaml](FAST-LIVO2-main/config/avia.yaml)，不是所有数据集通用的默认值。参数读取位置分别是 [LIVMapper::readParameters](FAST-LIVO2-main/src/LIVMapper.cpp) 和 [loadVoxelConfig](FAST-LIVO2-main/src/voxel_map.cpp)。

- **同步与初始化**：`img_time_offset: 0.1`、`exposure_time_init: 0.0` 表示图像切分时间比消息时间晚 0.1 s。`imu_int_frame: 30` 控制初始化样本计数。更换传感器后应先核实时间基准和外参方向。
- **点密度与地图分辨率**：`blind: 0.8` 去除近距离点，`filter_size_surf: 0.1` 是当前帧降采样边长，`voxel_size: 0.5` 是地图根体素边长，单位均为米。`max_layer: 2` 允许根节点再细分两层。视觉检索、插入及部分平面查询直接使用 0.5 m；仅修改 `lio/voxel_size` 不会同步修改这些常量。
- **观测可信度**：`dept_err: 0.02`、`beam_err: 0.05` 分别表示测距误差和角度误差；`min_eigen_value: 0.0025` 用于判平面。`img_point_cov: 100` 影响通过筛选后的视觉权重，`outlier_threshold: 1000` 则决定哪些块能进入求解。增大前者降低视觉权重，增大后者放宽筛选。
- **视觉计算量**：`patch_size: 8` 对应每点每层 64 个像素残差，`patch_pyrimid_level: 4` 对应 3、2、1、0 四层。`lio/max_iterations` 和 `vio/max_iterations` 都为 5，分别限制激光更新和视觉每层的迭代次数。`normal_en` 与 `exposure_estimate_en` 开启，`raycast_en` 和 `inverse_composition_en` 关闭。
- **可选分支**：示例关闭了地图滑窗、重力对齐和高频 IMU 里程计。`dense_map_en` 控制变到世界系供发布的点云密度，不会让滤波器跳过 `downSizeFilterSurf`。

### 6.2 输出对应哪个状态

在 [LIVMapper.cpp](FAST-LIVO2-main/src/LIVMapper.cpp) 中，发布和保存分散在两个阶段。若将第 1 节的 10.065 s 周期与日志对照，需要区分测量时间、状态更新阶段和 ROS 发布时间。

- **激光更新后**：`handleLIO()` 发布 `/aft_mapped_to_init`、对应 TF、`/path` 和 MAVROS 位姿。若启用 `evo/pose_output_en`，还会按 `时间 x y z qx qy qz qw` 保存轨迹。它们已包含此前周期的视觉影响，但都在**本周期视觉校正之前**生成。轨迹文件使用 `last_lio_update_time`，而 `publish_odometry()` 给 ROS 消息写的是 `ros::Time::now()`。
- **视觉更新后**：`handleVIO()` 发布 `/rgb_img`，并通过 `publish_frame_world()` 将激光阶段缓存的世界点投影到当前彩色图像，按视野、距离和发布间隔筛选并着色。`LIVO` 下 `/cloud_registered` 的 RGB 数据在此阶段填充；纯激光或激光惯性模式直接发布带强度的点云。
- **需要更高频率时**：`uav/imu_rate_odom` 开启后，`imu_prop_callback()` 以最近滤波结果为起点，重放其后的 IMU 数据，再随新样本传播，发布 `/LIVO2/imu_propagate`。这是向最新 IMU 时刻外推的结果，不是额外一次地图匹配。

回到 10.065 s 的例子，判断各阶段有没有生效，可以依次查看 `feats_undistort` 是否有点、`ptpl_list_` 有多少通过筛选的点面对应、`total_points` 有多少历史视觉点可跟踪。三者分别反映时间同步与运动补偿、激光几何约束和视觉光度约束。第一张可用图像即使还没有历史视觉点，也能借助本帧的激光几何为下一张图像建立参考。
