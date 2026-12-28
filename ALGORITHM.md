# FAST-LIVO2 算法逻辑详解

FAST-LIVO2 要回答两个问题：传感器现在在哪里？这次看到的表面应放在地图的什么位置？在三传感器模式下，**IMU 预测运动，激光用局部表面修正位姿，相机再用图像亮度修正同一个状态**。激光还给视觉提供三维点和表面法向，视觉不必先从两张图像中恢复深度。

本文以本仓库的 C++ 实现和 [Avia 配置](FAST-LIVO2-main/config/avia.yaml) 为例，跟踪一次融合周期，并展开视觉更新。IMU 预测、激光更新、体素地图和 LIO 公式见 [LIO.md](LIO.md)。文中的“帧末”指本次估计的目标时刻，在融合模式下不一定是激光扫描结束时刻。

## 目录

- [LIO 专项文档](LIO.md)
- [1. 跟踪一次融合周期](#1-跟踪一次融合周期)
  - [1.1 一张图像为什么要分两次处理](#11-一张图像为什么要分两次处理)
  - [1.2 运行模式和当前阶段是两件事](#12-运行模式和当前阶段是两件事)
  - [1.3 时间戳从哪里来](#13-时间戳从哪里来)
- [2. 坐标系与共享状态](#2-坐标系与共享状态)
  - [2.1 先确定变换方向](#21-先确定变换方向)
  - [2.2 为什么是 19 维](#22-为什么是-19-维)
- [3. 视觉更新：让已有三维点的图像块对齐](#3-视觉更新让已有三维点的图像块对齐)
  - [3.1 三种容易混淆的数据](#31-三种容易混淆的数据)
  - [3.2 检索、遮挡检查与参考块变换](#32-检索遮挡检查与参考块变换)
  - [3.3 光度残差如何改变位姿](#33-光度残差如何改变位姿)
  - [3.4 为什么先跟踪旧点，再生成新点](#34-为什么先跟踪旧点再生成新点)
- [4. 对照示例配置与输出](#4-对照示例配置与输出)
  - [4.1 哪些参数影响哪一步](#41-哪些参数影响哪一步)
  - [4.2 输出对应哪个状态](#42-输出对应哪个状态)

## 1. 跟踪一次融合周期

[main.cpp](FAST-LIVO2-main/src/main.cpp) 创建 `LIVMapper`，注册 ROS 回调后进入 [LIVMapper::run](FAST-LIVO2-main/src/LIVMapper.cpp)。回调只负责接收、预处理和缓存数据。主循环每次 `spinOnce()` 后尝试 `sync_packages()`；成功时依次调用 `handleFirstFrame()`、`processImu()` 和 `stateEstimationAndMapping()`。其中 `handleFirstFrame()` 只在第一次记录时间基准，不负责建图。

### 1.1 一张图像为什么要分两次处理

假设系统已初始化，上次更新时间是 **10.000 s**，一包激光覆盖 **10.000～10.100 s**，校正后的图像时刻是 **10.065 s**。此时相机看到的是扫描进行到一半的场景。若把整包点都当成 10.065 s 采集，运动中的传感器会把同一面墙投到不同位置。

1. **等数据。** 若最新 IMU 只到 10.060 s，就保留图像并等待。只有最新激光点和最新 IMU 都覆盖 10.065 s，才能开始本次切分。
2. **第一次同步，返回 `LIO`。** 取时间在 `(10.000, 10.065]` 的 IMU。激光点按严格小于目标时间切分：10.040 s 的点进入 `pcl_proc_cur`，偏移为 40 ms；恰好在切分边界的点和 10.080 s 的点进入 `pcl_proc_next`，相对新起点的偏移分别为 0 和 15 ms。图像仍在队首。切分规则见 [LIO.md 第 1.3 节](LIO.md#13-livo-中的-lio-阶段)。
3. **预测并执行激光更新。** IMU 将状态推进到 10.065 s，并把本段激光点补偿到该时刻。`handleLIO()` 匹配地图平面，得到激光后验，更新几何地图，留下世界系点云和带不确定性的点列表。这一阶段的数据流和公式见 [LIO.md](LIO.md)。
4. **第二次同步，返回 `VIO`。** 下次满足同步入口的队列非空条件时，取出同一张图像。此包不再取一段新 IMU。主循环仍调用 `processImu()`，但不会重复积分这 65 ms；此时 `state_propagat` 保存的是刚得到的激光后验。
5. **执行视觉更新。** `handleVIO()` 用激光后验投影已有视觉点，让参考图像块与当前图像对齐，然后维护视觉地图。修正后的 `_state` 是下一周期的起点。

若下一张图像在 10.125 s，系统先接上上一包留下的后段，再从下一包取 10.125 s 之前的点。于是一次激光更新既可能只用半包点，也可能跨越多包。激光切分与 IMU 取样的边界不同：边界上的激光点留给后段，边界上的 IMU 样本可用于结束当前段。

### 1.2 运行模式和当前阶段是两件事

`initializeComponents()` 选择运行模式 `slam_mode_`；`sync_packages()` 设置本轮要执行的 `lio_vio_flg`。两组枚举和测量包见 [common_lib.h](FAST-LIVO2-main/include/common_lib.h)。

- **`LIVO`**：`img_en && lidar_en` 优先命中此分支。正常使用还需要 IMU，因为同步逻辑会读取 IMU 队列。阶段从 `WAIT` 或上次 `VIO` 进入 `LIO`，再从 `LIO` 进入 `VIO`。这里的 `VIO` 是融合周期内的视觉校正，并非独立的纯视觉惯性运行模式。
- **`ONLY_LIO`**：通常关闭图像、保留激光和 IMU。以整包激光的末点时间为目标，等待 IMU 覆盖后处理整包，不执行图像更新。组包、预测和建图见 [LIO.md](LIO.md)。
- **`ONLY_LO`**：通常同时关闭图像和 IMU。`LO` 和 `LIO` 最终都进入 `handleLIO()`。无 IMU 时的恒速预测见 [LIO.md 第 9 节](LIO.md#9-only_lo)。

### 1.3 时间戳从哪里来

激光点内时间和 IMU 回调的处理见 [LIO.md 第 1.4 节](LIO.md#14-时间戳与点内时间)。融合周期还依赖图像时间：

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

`_state` 是主状态。激光模块和视觉模块共享这份估计结果，却各有自己的迭代起点。三份状态在激光阶段如何分工，见 [LIO.md 第 2 节](LIO.md#2-坐标系与-19-维状态)。视觉模块通过指针直接修改 `_state`。

## 3. 视觉更新：让已有三维点的图像块对齐

`handleVIO()` 先检查是否有待发布的世界点云，再把图像、`_pv_list` 和激光体素地图交给 [VIOManager::processFrame](FAST-LIVO2-main/src/vio.cpp)。它按需缩放图像，保留彩色副本，把跟踪图像转成灰度，创建 [Frame](FAST-LIVO2-main/src/frame.cpp)，用激光后验初始化世界到相机的位姿，并重置图像栅格。`_pv_list` 来自激光阶段的全部降采样点，见 [LIO.md 第 7 节](LIO.md#7-地图写回与发布)。

### 3.1 三种容易混淆的数据

- **激光几何地图** `voxelmap_manager->voxel_map_`：存世界系平面、中心、法向和不确定性。它在 `processFrame()` 的形参中叫 `feat_map`，传入检索和参考块更新函数后叫 `plane_map`。地图如何维护见 [LIO.md](LIO.md)。
- **长期视觉地图** `VIOManager::feat_map`：按三维位置索引 [VisualPoint](FAST-LIVO2-main/src/visual_point.cpp)。每个点关联世界坐标、法向、协方差和多次 `Feature` 观测。观测包含图像块、像素位置、观测位姿和逆曝光值。
- **本帧视觉子图** `visual_submap`：只保存本次选中的视觉点、变换后的参考块、搜索尺度、参考曝光和误差等。它是当前求解需要的数据，不是长期地图的副本。

### 3.2 检索、遮挡检查与参考块变换

`retrieveFromVisualSparseMap()` 先用当前激光点确定需要查找的空间体素，同时将点投影成稀疏深度图。随后按以下顺序缩小候选集：

1. 从对应视觉体素中取有历史观测的点，剔除相机后方和图像边界外的点。将其投影到二维栅格，每格优先保留离相机最近的点，限制计算量并改善空间分布。
2. 若开启 `raycast_en`，对未命中且非边缘的格子沿视线采样，尝试找回视觉点；若命中激光平面，可把平面中心和法向放进 `add_from_voxel_map`，供稍后补点。
3. 比较候选点的相机系深度和图像块邻域中的有效激光深度。跳过中心和零深度；若有深度差超过 0.5 m 的邻点，则拒绝此候选。这是深度不连续检查，并不保证检测到所有遮挡。
4. 跳过法向尚未初始化的点。`normal_en` 开启时优先用已有参考块；若只有一次观测，直接用该观测；若有多次观测但没有参考块，则选与其他块平均平方差较小的观测。关闭时通过 `getCloseViewObs()` 查找视角接近的观测。

同一块斜面从不同角度看，图像上的形状会改变。开启 `normal_en` 时，`getWarpMatrixAffineHomography()` 用参考相机系下的平面法向、点位置和两帧相对位姿计算局部变换；关闭时，`getWarpMatrixAffine()` 根据参考视线、深度和相对位姿近似。两条路径都得到局部二维变换 $A$。`warpAffine()` 按逆映射从参考图像采样，为不同尺度生成参考块。

进入求解前，先用曝光校正后的图像块误差筛选。若误差平方和超过 `outlier_threshold * patch_size_total` 就剔除；`ncc_en` 开启时还检查归一化互相关（NCC）。通过的点数记为 `total_points`。该值为零时跳过视觉滤波，**但仍可从本帧激光点建立新的视觉点**，这是视觉地图从空地图启动的关键。

### 3.3 光度残差如何改变位姿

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

代码中的 `Jimg`、`Jdpi`、`JdR`、`Jdt` 分别对应尺度和曝光校正后的图像梯度、投影雅可比及组合后的旋转和平移导数。均匀白墙上 $\nabla I$ 接近零，灰度几乎不能约束位姿；反过来，地面纹理可以帮助约束单个水平平面难以确定的运动，见 [LIO.md 第 5.6 节](LIO.md#56-点面残差对位姿的雅可比)。

正向分支为 `H_sub` 分配七列；关闭 `exposure_estimate_en` 时只填前六列。视觉更新沿用 [LIO.md 第 6 节](LIO.md#6-迭代误差状态卡尔曼更新) 的迭代形式，先验换成同一时刻的激光后验。把 `img_point_cov` 记为 $\sigma_{\mathrm{img}}^2$，则等效权重为 $W=I/\sigma_{\mathrm{img}}^2$。若当前层平均平方误差变大，就回退到保存的 `old_state` 并结束该层。正向分支也会在旋转增量小于约 0.001° 且平移增量小于 0.001 cm 时提前停止。

可选的 `inverse_composition_en` 使用 `updateStateInverse()`：每层通过 `precomputeReferencePatches()` 缓存参考侧雅可比，迭代中使用六列位姿约束，残差直接为当前灰度减参考灰度，不包含正向分支的曝光列。所有尺度结束后，`computeJacobianAndUpdateEKF()` 用最终的 `G` 更新一次协方差，并刷新 `Frame` 的位姿。

### 3.4 为什么先跟踪旧点，再生成新点

如果将当前图像刚提取的块立刻与自身对齐，误差再小也不能说明运动估计准确。`processFrame()` 因此先对已有点执行视觉更新，再执行三项地图维护：

1. **`generateVisualMapPoints()` 补点。** 当输入点数大于 10 时，从具有非零法向的当前激光点及可选射线候选中选点。在没有被已有地图点占用的格子内，保留 Shi–Tomasi 得分较高的位置。提取图像块，保存当前观测、三维协方差和方向一致的法向，用 `insertPointIntoVoxelMap()` 写入长期视觉地图。角点评分只用于选点，滤波仍使用灰度残差。
2. **`updateVisualMapPoints()` 增加观测。** 对尚未收敛的跟踪点，若相对所比较的历史观测平移超过 0.5 m、旋转超过 0.3 rad 或像素位移超过 40，就追加新观测。已有观测达到 30 个时先淘汰低分观测；已收敛的点清理非参考观测。
3. **`updateReferencePatch()` 更新法向和参考块。** 对本帧新增过观测、观测数超过 5 且尚未收敛的点，查询激光平面。通过范围和距离检查后统一法向符号并更新法向。平面残差方差的计算见 [LIO.md 第 5.4 节](LIO.md#54-平面参数不确定性)。当法向变化量小于 0.0001 且观测数超过 10 时标记收敛。参考块评分综合与其他块的 NCC 和视线与法向的夹角余弦，保留最高分观测。

视觉后验会进入下一次 IMU 预测，但 `handleVIO()` 不会再调用 `UpdateVoxelMap()`，也不会用视觉后验重新变换已经写入几何地图的整批点。理解这个先后顺序，才能正确解读同一周期的地图、图像和轨迹。

## 4. 对照示例配置与输出

### 4.1 哪些参数影响哪一步

以下取值来自 [config/avia.yaml](FAST-LIVO2-main/config/avia.yaml)，不是所有数据集通用的默认值。参数读取位置分别是 [LIVMapper::readParameters](FAST-LIVO2-main/src/LIVMapper.cpp) 和 [loadVoxelConfig](FAST-LIVO2-main/src/voxel_map.cpp)。IMU、降采样和体素地图参数见 [LIO.md 第 8 节](LIO.md#8-参数对照)。

- **同步与初始化**：`img_time_offset: 0.1`、`exposure_time_init: 0.0` 表示图像切分时间比消息时间晚 0.1 s。更换传感器后应先核实时间基准和外参方向。
- **视觉与地图的交界**：视觉检索、插入及部分平面查询直接使用 0.5 m；仅修改 `lio/voxel_size` 不会同步修改这些常量。
- **观测可信度**：`img_point_cov: 100` 影响通过筛选后的视觉权重，`outlier_threshold: 1000` 则决定哪些块能进入求解。增大前者降低视觉权重，增大后者放宽筛选。
- **视觉计算量**：`patch_size: 8` 对应每点每层 64 个像素残差，`patch_pyrimid_level: 4` 对应 3、2、1、0 四层。`vio/max_iterations` 为 5，限制视觉每层的迭代次数。`normal_en` 与 `exposure_estimate_en` 开启，`raycast_en` 和 `inverse_composition_en` 关闭。
- **可选分支**：示例关闭了地图滑窗、重力对齐和高频 IMU 里程计。`dense_map_en` 控制变到世界系供发布的点云密度，不会让滤波器跳过 `downSizeFilterSurf`。

### 4.2 输出对应哪个状态

在 [LIVMapper.cpp](FAST-LIVO2-main/src/LIVMapper.cpp) 中，发布和保存分散在两个阶段。若将第 1 节的 10.065 s 周期与日志对照，需要区分测量时间、状态更新阶段和 ROS 发布时间。激光阶段各话题对应的状态见 [LIO.md 第 7 节](LIO.md#7-地图写回与发布)。

- **激光更新后**：`handleLIO()` 发布 `/aft_mapped_to_init`、对应 TF、`/path` 和 MAVROS 位姿。它们已包含此前周期的视觉影响，但都在**本周期视觉校正之前**生成。
- **视觉更新后**：`handleVIO()` 发布 `/rgb_img`，并通过 `publish_frame_world()` 将激光阶段缓存的世界点投影到当前彩色图像，按视野、距离和发布间隔筛选并着色。`LIVO` 下 `/cloud_registered` 的 RGB 数据在此阶段填充；纯激光或激光惯性模式直接发布带强度的点云。
- **需要更高频率时**：`uav/imu_rate_odom` 开启后，`imu_prop_callback()` 以最近滤波结果为起点，重放其后的 IMU 数据，再随新样本传播，发布 `/LIVO2/imu_propagate`。这是向最新 IMU 时刻外推的结果，不是额外一次地图匹配。

回到 10.065 s 的例子，判断各阶段有没有生效，可以依次查看 `feats_undistort` 是否有点、`ptpl_list_` 有多少通过筛选的点面对应、`total_points` 有多少历史视觉点可跟踪。三者分别反映时间同步与运动补偿、激光几何约束和视觉光度约束。第一张可用图像即使还没有历史视觉点，也能借助本帧的激光几何为下一张图像建立参考。
