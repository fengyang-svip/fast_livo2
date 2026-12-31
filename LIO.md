# FAST-LIVO2 LIO 逻辑与公式推导

本文专门描述本仓库中激光惯性里程计（LIO）的实现。主线是 `ONLY_LIO`：整包激光加 IMU，在扫描末时刻做一次预测、匹配和地图更新。`LIVO` 模式下同一套激光更新仍会执行，只是目标时刻改成图像时刻。关掉 IMU 后的 `ONLY_LO` 见第 9 节。全系统总览见 [ALGORITHM.md](ALGORITHM.md)。

文中公式以 [IMU_Processing.cpp](FAST-LIVO2-main/src/IMU_Processing.cpp)、[voxel_map.cpp](FAST-LIVO2-main/src/voxel_map.cpp) 和 [LIVMapper.cpp](FAST-LIVO2-main/src/LIVMapper.cpp) 为准。实现与常见教科书写法不一致的地方会单独标明。示例参数取自 [config/avia.yaml](FAST-LIVO2-main/config/avia.yaml)。

## 目录

- [1. 入口与运行模式](#1-入口与运行模式)
  - [1.1 主循环](#11-主循环)
  - [1.2 ONLY_LIO 如何组成一包测量](#12-only_lio-如何组成一包测量)
  - [1.3 LIVO 中的 LIO 阶段](#13-livo-中的-lio-阶段)
  - [1.4 时间戳与点内时间](#14-时间戳与点内时间)
- [2. 坐标系与 19 维状态](#2-坐标系与-19-维状态)
- [3. 数据流](#3-数据流)
- [4. IMU 初始化、传播与去畸变](#4-imu-初始化传播与去畸变)
  - [4.1 初始化](#41-初始化)
  - [4.2 名义状态积分](#42-名义状态积分)
  - [4.3 误差状态雅可比 F_x](#43-误差状态雅可比-f_x)
  - [4.4 过程噪声](#44-过程噪声)
  - [4.5 反向去畸变](#45-反向去畸变)
- [5. 激光测量、体素地图与点面残差](#5-激光测量体素地图与点面残差)
  - [5.1 降采样与坐标变换](#51-降采样与坐标变换)
  - [5.2 雷达系测量协方差](#52-雷达系测量协方差)
  - [5.3 首帧建图与平面拟合](#53-首帧建图与平面拟合)
  - [5.4 平面参数不确定性](#54-平面参数不确定性)
  - [5.5 点面匹配](#55-点面匹配)
  - [5.6 点面残差对位姿的雅可比](#56-点面残差对位姿的雅可比)
- [6. 迭代误差状态卡尔曼更新](#6-迭代误差状态卡尔曼更新)
  - [6.1 输入、先验与每轮流程](#61-输入先验与每轮流程)
  - [6.2 匹配方差与求解权重](#62-匹配方差与求解权重)
  - [6.3 残差、雅可比与负号](#63-残差雅可比与负号)
  - [6.4 带先验的高斯牛顿步](#64-带先验的高斯牛顿步)
  - [6.5 源码对应与 19 维间接修正](#65-源码对应与-19-维间接修正)
  - [6.6 收敛、重匹配与协方差更新](#66-收敛重匹配与协方差更新)
- [7. 地图写回与发布](#7-地图写回与发布)
- [8. 参数对照](#8-参数对照)
- [9. ONLY_LO](#9-only_lo)

## 1. 入口与运行模式

### 1.1 主循环

[main.cpp](FAST-LIVO2-main/src/main.cpp) 创建 `LIVMapper` 并进入 [LIVMapper::run](FAST-LIVO2-main/src/LIVMapper.cpp)。ROS 回调只做预处理和入队。主循环每次 `spinOnce()` 后调用 `sync_packages()`；成功时依次执行：

1. `handleFirstFrame()`：只在第一次记录 `_first_lidar_time`，不建图。
2. `processImu()`：调用 `ImuProcess::Process2()`，把 `_state` 预测到本段目标时刻，并在 `LIO` 阶段输出去畸变点云 `feats_undistort`。随后把预测结果复制到 `state_propagat` 和 `voxelmap_manager->state_`。
3. `stateEstimationAndMapping()`：`LIO` 或 `LO` 进入 `handleLIO()`。

`initializeComponents()` 按开关选择运行模式：

```cpp
slam_mode_ = (img_en && lidar_en) ? LIVO : imu_en ? ONLY_LIO : ONLY_LO;
```

因此关掉图像、保留激光和 IMU 时进入 `ONLY_LIO`。`LIVO` 要求图像和激光都打开；同步逻辑还会读取 IMU 队列。

### 1.2 ONLY_LIO 如何组成一包测量

`sync_packages()` 的 `ONLY_LIO` 分支以**整包激光**为单位：

1. 若尚未取出当前包，把队首点云赋给 `meas.lidar` 和 `pcl_proc_cur`。包头时间记为 `lidar_frame_beg_time`，末点时间

$$
t_{\mathrm{end}}=t_{\mathrm{beg}}+\frac{\texttt{curvature}_{\mathrm{last}}}{1000}
$$

记为 `lidar_frame_end_time`，同时作为本段 `lio_time`。
2. 若最新 IMU 时间仍小于 `lidar_frame_end_time`，返回失败并继续等待。
3. IMU 覆盖末点后，取出所有时间戳 $\le t_{\mathrm{end}}$ 的 IMU，弹出该激光包，设置 `lio_vio_flg = LIO`。

这一模式不切分点云，也不进入视觉更新。一次同步对应一次完整的 IMU 预测、激光更新和地图写回。

### 1.3 LIVO 中的 LIO 阶段

`LIVO` 把一次图像周期拆成两次处理。当前阶段是 `WAIT` 或上次 `VIO` 时，`sync_packages()` 先返回 `LIO`：

- 图像切分时刻为消息时间加 `img_time_offset` 后再加 `exposure_time_init`。
- 取出时间落在 `(last_lio_update_time, lio_time]` 的 IMU。
- 激光点按**严格小于**切分时刻分流：更早的点进入 `pcl_proc_cur`，偏移改成相对上次更新时刻的毫秒数；落在边界及之后的点进入 `pcl_proc_next`，偏移改成相对本次切分时刻。
- 图像仍留在队首。激光更新完成后，下一次同步才取出同一张图像进入 `VIO`。

因此 `LIVO` 里的一次激光更新可能只用半包点，也可能跨越多包。激光边界上的点留给后段；IMU 取样则包含等于目标时刻的样本。激光更新本身仍走 `handleLIO()`，与 `ONLY_LIO` 共用匹配、滤波和建图代码。差别只在输入点集和目标时刻。

### 1.4 时间戳与点内时间

[preprocess.cpp](FAST-LIVO2-main/src/preprocess.cpp) 把不同雷达转成统一点类型。以 `avia_handler()` 的非特征提取路径为例，它按线号、`point_filter_num` 和盲区筛点，并处理异常时间跳变。字段 `curvature` 存的是**点相对包头的时间偏移，单位毫秒**。Livox 的 `offset_time` 从纳秒除以 $10^6$ 得到毫秒，之后再除以 1000 与秒制时间戳相加。若相邻点时间跳变超过 1 ms，则改用前一点时间加约 $1/24000$ s。

回调对时间的处理并不对称：

- `standard_pcl_cbk()` 给包头加 `lidar_time_offset`；`livox_pcl_cbk()` 直接使用消息时间。最新点时间按最后一包包头加末点偏移估算。
- `imu_cbk()` 减去 `imu_time_offset`。若 IMU 与激光时间差超过 0.5 s 且未开 `ros_driver_bug_fix`，只报警。开启该开关时按与激光时间的差做整秒校正。
- 第一帧激光到达前，IMU 回调直接丢弃样本。

## 2. 坐标系与 19 维状态

用 $W,I,L$ 分别表示世界、IMU 和激光雷达坐标系。记 $T_{AB}$ 为把 **B 系坐标变为 A 系坐标** 的刚体变换，即 $p_A=R_{AB}p_B+t_{AB}$。状态中的 $R=R_{WI}$、$p=t_{WI}$ 是 IMU 在世界中的位姿。

激光点从雷达系到世界系：

$$
q_I=R_{IL}q_L+t_{IL},\qquad q_W=R q_I+p.
$$

$R_{IL},t_{IL}$ 对应配置中的 `extrinsic_R`、`extrinsic_T`，代码里是 `extR`、`extT`。Avia 示例中 $R_{IL}=I$，$t_{IL}$ 约为 $(0.042,0.023,-0.028)$ m。

[StatesGroup](FAST-LIVO2-main/include/common_lib.h) 用旋转矩阵存姿态，误差状态按零基索引排列：

$$
\delta x=(\delta\theta,\ \delta p,\ \delta\tau,\ \delta v,\ \delta b_g,\ \delta b_a,\ \delta g).
$$

- `0–2`：姿态的局部旋转扰动；`3–5`：世界系位置。
- `6`：逆曝光 $\tau$，LIO 预测里通常保持不变，只在开启曝光估计时注入过程噪声。
- `7–9`：世界系速度；`10–12`、`13–15`：陀螺仪与加速度计零偏。
- `16–18`：世界系重力。`cov` 是 $19\times19$ 协方差 $P$。

`operator+=` 以 $R\leftarrow R\operatorname{Exp}(\delta\theta)$ **右乘**更新旋转，其余分量直接相加。`operator-` 用 $\operatorname{Log}(R_b^\top R_a)$ 表示姿态差。下文用 $\boxplus$、$\boxminus$ 表示这两种运算。外参和地图点不在这 19 维内。

三份状态的分工是：

- `_state`：主状态。激光更新结束后写回这里，下一轮 IMU 预测从这里出发。
- `state_propagat`：本轮固定先验。`processImu()` 在预测后复制 `_state`。`StateEstimation()` 迭代时始终相对这个先验计算 $x^-\boxminus x_j$。
- `voxelmap_manager->state_`：激光模块内部状态。迭代在这份副本上进行，结束后由 `handleLIO()` 赋回 `_state`。

## 3. 数据流

`ONLY_LIO` 一次成功同步后的数据流如下。

```mermaid
flowchart TD
  lidarCbk[livox_pcl_cbk或standard_pcl_cbk] --> lidBuf[lid_raw_data_buffer]
  imuCbk[imu_cbk] --> imuBuf[imu_buffer]
  lidBuf --> sync[sync_packages]
  imuBuf --> sync
  sync --> meas[LidarMeasureGroup]
  meas --> processImu[processImu]
  processImu --> undist[feats_undistort]
  processImu --> prior[state_propagat]
  undist --> handleLIO[handleLIO]
  prior --> handleLIO
  handleLIO --> down[feats_down_body]
  down --> world[feats_down_world]
  world --> firstMap{lidar_map_inited?}
  firstMap -->|否| buildMap[BuildVoxelMap]
  firstMap -->|是| iekf[StateEstimation]
  buildMap --> iekf
  iekf --> post[激光后验写回_state]
  post --> updateMap[UpdateVoxelMap]
  updateMap --> pub[发布里程计与点云]
```

各阶段的输入输出如下。

| 阶段 | 函数 | 主要输入 | 主要输出 |
| --- | --- | --- | --- |
| 接收 | `livox_pcl_cbk()` / `imu_cbk()` | ROS 消息 | `lid_raw_data_buffer`、`imu_buffer` |
| 同步 | `sync_packages()` | 两个队列 | `pcl_proc_cur`、本段 IMU、`lio_time` |
| 预测 | `Process2()` / `UndistortPcl()` | 上次后验、IMU、点云 | 预测 `_state`、`feats_undistort`、`IMUpose` 轨迹 |
| 先验固定 | `processImu()` | 预测后的 `_state` | `state_propagat`、`voxelmap_manager->state_` |
| 降采样 | `handleLIO()` | `feats_undistort` | `feats_down_body`、`feats_down_world` |
| 首帧建图 | `BuildVoxelMap()` | 预测位姿下的世界点 | 根体素哈希表中的八叉树平面 |
| 匹配与滤波 | `StateEstimation()` | 先验、降采样点、地图 | `ptpl_list_`、更新后的 `state_` |
| 写回地图 | `handleLIO()` 后半段 | 激光后验、全部降采样点 | 更新后的 `pv_list_` 与体素地图 |
| 发布 | `publish_odometry()` 等 | `_state`、世界点云 | `/aft_mapped_to_init`、`/path`、`/cloud_registered` |

几个容易混淆的中间量：

- `feats_undistort`：补偿到本段末时刻雷达系的点，尚未降采样。
- `feats_down_body`：体素降采样后仍在末时刻雷达系。匹配和建图都用这批点。
- `pv_list_`：每个降采样点的雷达系、IMU 系、世界系坐标及协方差。
- `ptpl_list_`：通过平面匹配的子集，只用于构造残差。
- `voxel_map_`：`unordered_map<VOXEL_LOCATION, VoxelOctoTree *>`。根层是哈希体素，每个根体素内部是八叉树。

`LIVO` 的 LIO 阶段走同一张图，只是 `sync_packages()` 填入的是切分后的 `pcl_proc_cur`，目标时刻是图像时刻。视觉更新发生在激光写回之后，不在本文展开。

## 4. IMU 初始化、传播与去畸变

入口是 `ImuProcess::Process2()`。有 IMU 且尚未完成初始化时走 `IMU_init()`；之后走 `UndistortPcl()`。没有去畸变点时，`handleLIO()` 直接返回，不会用空云初始化地图。

### 4.1 初始化

`IMU_init()` 对进入系统的 IMU 样本做在线均值。第 $N$ 个样本到来时：

$$
\bar a_N=\bar a_{N-1}+\frac{a_N-\bar a_{N-1}}{N},\qquad
\bar\omega_N=\bar\omega_{N-1}+\frac{\omega_N-\bar\omega_{N-1}}{N}.
$$

若启动时近似静止，加速度计测得的比力主要与重力反向，因此设置

$$
g=-g_0\frac{\bar a}{\|\bar a\|},\qquad g_0=9.81\ \mathrm{m/s^2}.
$$

初始旋转设为单位阵。尽管计算了 `mean_gyr`，当前赋给 `bias_g` 的是零向量。`imu_int_frame` 传给 `MAX_INI_COUNT`，计数器按 **IMU 样本**递增。超过阈值的这次调用仍从初始化分支返回，后续才进入正常传播。

若开启 `gravity_align_en`，`gravityAlignment()` 在初始化完成后一次性左乘旋转 $R_{GI_0}$，使重力指向世界系负 Z 轴，并同样旋转位置、姿态和速度。这只确定竖直方向，不提供绝对航向。Avia 示例默认关闭该开关。

### 4.2 名义状态积分

`UndistortPcl()` 把上一段末样本 `last_imu` 接到队首，用相邻样本的均值作为该区间的常值输入。令 $\omega_m,a_m$ 为平均读数，$\bar a_0$ 为初始化均值，则

$$
\omega=\omega_m-b_g,\qquad
f=a_m\frac{g_0}{\|\bar a_0\|}-b_a.
$$

Livox IMU 的加速度常以 $g$ 为单位，乘 $g_0/\|\bar a_0\|$ 后变到 $\mathrm{m/s^2}$。对时间步 $\Delta t$，代码**先更新旋转，再用更新后的姿态**把比力转到世界系：

$$
\begin{aligned}
R_{k+1}&=R_k\operatorname{Exp}(\omega\Delta t),\\
a_W&=R_{k+1}f+g,\\
p_{k+1}&=p_k+v_k\Delta t+\tfrac12 a_W\Delta t^2,\\
v_{k+1}&=v_k+a_W\Delta t.
\end{aligned}
$$

每个积分节点写入 `IMUpose`，供随后反向去畸变使用。`offset_time` 相对本段传播起点 `prop_beg_time`。

积分步长按样本与目标时刻的关系截断：

- 若区间起点早于上次传播终点，只积分 `last_prop_end_time` 到当前尾样本的剩余部分。
- 中间区间用相邻样本的完整间隔。
- 最后一段积分到 `prop_end_time`。`LIO` 阶段该时刻是 `lio_time`。

传播结束后写回 `rot_end`、`pos_end`、`vel_end`，并把 `last_imu`、`last_prop_end_time` 推进到本段终点。`inv_expo_time` 在 IMU 传播中保持为进入本段时的值。

### 4.3 误差状态雅可比 F_x

协方差按

$$
P_{k+1}=F_x P_k F_x^\top+Q_k
$$

传播。$F_x$ 是离散误差状态转移矩阵。下面按右乘扰动 $R=R_{\mathrm{nom}}\operatorname{Exp}(\delta\theta)$ 推导源码中实际填写的块。未写出的块保持单位阵或零。

#### 姿态对姿态和陀螺零偏

目标是：在右乘扰动下，把当前姿态误差 $\delta\theta_k$ 和陀螺零偏误差 $\delta b_g$ 推进成下一步姿态误差 $\delta\theta_{k+1}$，从而得到 $F_{\theta\theta}$ 与 $F_{\theta b_g}$。

本仓库约定真实姿态等于名义姿态右乘小旋转：

$$
R=R_{\mathrm{nom}}\operatorname{Exp}(\delta\theta).
$$

`StatesGroup::operator+=` 也按此更新姿态。$\operatorname{Exp}(\phi)$ 是 Rodrigues 公式，把旋转向量 $\phi$ 变成旋转矩阵；小角度时

$$
\operatorname{Exp}(\phi)\approx I+[\phi]_\times.
$$

名义姿态按 IMU 积分更新：

$$
R_{k+1}=R_k\operatorname{Exp}(\omega\Delta t),\qquad
\omega=\omega_m-b_g.
$$

这里 $\omega$ 是名义角速度：测量值减去当前估计的陀螺零偏。源码对应 `angvel_avr -= state_inout.bias_g`，再执行 `R_imu = R_imu * Exp_f`。

当前时刻把真实量写成名义量加误差：

$$
R_k^{\mathrm{true}}=R_k\operatorname{Exp}(\delta\theta_k),\qquad
b_g^{\mathrm{true}}=b_g+\delta b_g.
$$

陀螺测量仍是同一个 $\omega_m$，所以真实角速度是

$$
\omega^{\mathrm{true}}=\omega_m-b_g^{\mathrm{true}}=\omega-\delta b_g.
$$

$k+1$ 时刻的真实姿态可以用两条路径分别写出来。后面要把这两条路径的结果对齐，**两边相等是关键一步**：它把“真实状态怎么积分”和“名义状态加误差怎么表示同一姿态”接在一起，才能解出 $\delta\theta_{k+1}$。

**路径一：从真实状态积分。** 用当前真实姿态和真实角速度推进：

$$
R_{k+1}^{\mathrm{true}}
=R_k^{\mathrm{true}}\operatorname{Exp}(\omega^{\mathrm{true}}\Delta t).
$$

代入 $R_k^{\mathrm{true}}=R_k\operatorname{Exp}(\delta\theta_k)$ 和 $\omega^{\mathrm{true}}=\omega-\delta b_g$，得到

$$
R_{k+1}^{\mathrm{true}}
=R_k\operatorname{Exp}(\delta\theta_k)\operatorname{Exp}\bigl((\omega-\delta b_g)\Delta t\bigr).
$$

**路径二：从名义状态加误差表示。** 先把名义姿态积到 $k+1$，再按右乘扰动定义下一步误差 $\delta\theta_{k+1}$：

$$
R_{k+1}=R_k\operatorname{Exp}(\omega\Delta t),\qquad
R_{k+1}^{\mathrm{true}}=R_{k+1}\operatorname{Exp}(\delta\theta_{k+1}).
$$

因此

$$
R_{k+1}^{\mathrm{true}}
=R_k\operatorname{Exp}(\omega\Delta t)\operatorname{Exp}(\delta\theta_{k+1}).
$$

两条路径描述的是同一个 $R_{k+1}^{\mathrm{true}}$，所以右边必须相等：

$$
R_k\operatorname{Exp}(\delta\theta_k)\operatorname{Exp}\bigl((\omega-\delta b_g)\Delta t\bigr)
=R_k\operatorname{Exp}(\omega\Delta t)\operatorname{Exp}(\delta\theta_{k+1}).
$$

左乘 $R_k^\top$ 只消去公共的名义姿态，得到

$$
\operatorname{Exp}(\delta\theta_k)\operatorname{Exp}\bigl((\omega-\delta b_g)\Delta t\bigr)
=\operatorname{Exp}(\omega\Delta t)\operatorname{Exp}(\delta\theta_{k+1}).
$$

再左乘 $\operatorname{Exp}(-\omega\Delta t)$：

$$
\operatorname{Exp}(\delta\theta_{k+1})
=\operatorname{Exp}(-\omega\Delta t)\,
\operatorname{Exp}(\delta\theta_k)\,
\operatorname{Exp}\bigl((\omega-\delta b_g)\Delta t\bigr).
$$

后面的化简都从这一式出发。

SO(3) 上有共轭恒等式：把旋转轴用 $R$ 转过去，等价于先转再旋、再转回来，

$$
R\operatorname{Exp}(v)R^\top=\operatorname{Exp}(Rv).
$$

取 $R=\operatorname{Exp}(\omega\Delta t)$，就得到

$$
\operatorname{Exp}(\omega\Delta t)\,\operatorname{Exp}(\delta\phi)
=\operatorname{Exp}\bigl(\operatorname{Exp}(\omega\Delta t)\,\delta\phi\bigr)\operatorname{Exp}(\omega\Delta t).
$$

它表示：一个小旋转如果先作用、再被 $\operatorname{Exp}(\omega\Delta t)$ 带着转，等价于先做名义增量，再在新坐标系里做一个被转过的小旋转。把该恒等式反过来用，就能把当前误差 $\delta\theta_k$ 穿过名义增量：

$$
\operatorname{Exp}(\delta\theta_k)\operatorname{Exp}(\omega\Delta t)
=\operatorname{Exp}(\omega\Delta t)\,
\operatorname{Exp}\bigl(\operatorname{Exp}(-\omega\Delta t)\,\delta\theta_k\bigr).
$$

也就是说，更新前的右乘误差 $\delta\theta_k$，到了更新后的名义姿态上，会变成

$$
\operatorname{Exp}(-\omega\Delta t)\,\delta\theta_k.
$$

这就是 $F_{\theta\theta}=\operatorname{Exp}(-\omega\Delta t)$ 的几何来源：右乘误差定义在机体系里，机体系自己转了 $\omega\Delta t$，误差向量就要用逆旋转搬到新机体系。

真实增量里还有零偏误差。$\Delta t$ 很小时，用一阶近似

$$
\operatorname{Exp}\bigl((\omega-\delta b_g)\Delta t\bigr)
\approx\operatorname{Exp}(\omega\Delta t)\,\operatorname{Exp}(-\delta b_g\Delta t).
$$

更精确的写法会乘右雅可比 $J_r(\omega\Delta t)$，即 $\operatorname{Exp}(-J_r(\omega\Delta t)\delta b_g\Delta t)$。源码取 $J_r\approx I$，所以后面得到 $F_{\theta b_g}=-I\Delta t$。

把这个近似代回前面的 $\operatorname{Exp}(\delta\theta_{k+1})$：

$$
\operatorname{Exp}(\delta\theta_{k+1})
\approx\operatorname{Exp}(-\omega\Delta t)\,
\operatorname{Exp}(\delta\theta_k)\,
\operatorname{Exp}(\omega\Delta t)\,
\operatorname{Exp}(-\delta b_g\Delta t).
$$

中间三项正是共轭：

$$
\operatorname{Exp}(-\omega\Delta t)\,
\operatorname{Exp}(\delta\theta_k)\,
\operatorname{Exp}(\omega\Delta t)
=\operatorname{Exp}\bigl(\operatorname{Exp}(-\omega\Delta t)\,\delta\theta_k\bigr).
$$

于是

$$
\operatorname{Exp}(\delta\theta_{k+1})
\approx
\operatorname{Exp}\bigl(\operatorname{Exp}(-\omega\Delta t)\,\delta\theta_k\bigr)
\operatorname{Exp}(-\delta b_g\Delta t).
$$

$\delta\theta_k$ 和 $\delta b_g\Delta t$ 都是小量，两个小旋转的乘积一阶上等于旋转向量相加：

$$
\operatorname{Exp}(a)\operatorname{Exp}(b)\approx\operatorname{Exp}(a+b).
$$

因此

$$
\delta\theta_{k+1}
\approx\operatorname{Exp}(-\omega\Delta t)\,\delta\theta_k-\delta b_g\Delta t.
$$

误差状态转移满足

$$
\delta\theta_{k+1}
\approx F_{\theta\theta}\,\delta\theta_k+F_{\theta b_g}\,\delta b_g,
$$

与上式逐项对比，得到

$$
F_{\theta\theta}=\operatorname{Exp}(-\omega\Delta t),\qquad
F_{\theta b_g}=-I\Delta t.
$$

源码对应：

```cpp
F_x.block<3, 3>(0, 0) = Exp(angvel_avr, -dt);
if (ba_bg_est_en) F_x.block<3, 3>(0, 10) = -Eye3d * dt;
```

`Exp(angvel_avr, -dt)` 计算的是 $\operatorname{Exp}(-\omega\Delta t)$。关闭 `ba_bg_est_en` 时，零偏不进入状态估计，姿态块不再耦合 $\delta b_g$。

直观上可以记成两点：当前姿态误差会跟着机体一起转，所以要乘 $\operatorname{Exp}(-\omega\Delta t)$；陀螺零偏估大了，名义角速度就估小了，积分出来的姿态会少转 $\delta b_g\Delta t$，所以是负号。

#### 位置对速度

目标是：把当前的位置误差 $\delta p_k$ 和速度误差 $\delta v_k$ 推进成下一步位置误差 $\delta p_{k+1}$，从而得到 $F_{pp}$ 与 $F_{pv}$。位置和速度都在世界系里，误差按加法定义：

$$
p=p_{\mathrm{nom}}+\delta p,\qquad
v=v_{\mathrm{nom}}+\delta v.
$$

名义位置按第 4.2 节积分：

$$
p_{k+1}=p_k+v_k\Delta t+\tfrac12 a_W\Delta t^2,
$$

其中 $a_W=R_{k+1}f+g$ 是世界系加速度。源码对应 `pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt`。

当前时刻把真实量写成名义量加误差：

$$
p_k^{\mathrm{true}}=p_k+\delta p_k,\qquad
v_k^{\mathrm{true}}=v_k+\delta v_k,\qquad
a_W^{\mathrm{true}}=a_W+\delta a_W.
$$

$\delta a_W$ 来自姿态、加速度零偏和重力的误差，具体形式见下一小节。这里先把它当作已知小量。

$k+1$ 时刻的真实位置可以用两条路径分别写出来。后面要把这两条路径的结果对齐，**两边相等是关键一步**：它把“真实状态怎么积分”和“名义状态加误差怎么表示同一位置”接在一起，才能解出 $\delta p_{k+1}$。

**路径一：从真实状态积分。** 用当前真实位置、速度和加速度推进：

$$
p_{k+1}^{\mathrm{true}}
=p_k^{\mathrm{true}}+v_k^{\mathrm{true}}\Delta t+\tfrac12 a_W^{\mathrm{true}}\Delta t^2.
$$

代入上面的误差定义，得到

$$
p_{k+1}^{\mathrm{true}}
=(p_k+\delta p_k)+(v_k+\delta v_k)\Delta t+\tfrac12(a_W+\delta a_W)\Delta t^2.
$$

**路径二：从名义状态加误差表示。** 先把名义位置积到 $k+1$，再按加法扰动定义下一步误差 $\delta p_{k+1}$：

$$
p_{k+1}=p_k+v_k\Delta t+\tfrac12 a_W\Delta t^2,\qquad
p_{k+1}^{\mathrm{true}}=p_{k+1}+\delta p_{k+1}.
$$

因此

$$
p_{k+1}^{\mathrm{true}}
=p_k+v_k\Delta t+\tfrac12 a_W\Delta t^2+\delta p_{k+1}.
$$

两条路径描述的是同一个 $p_{k+1}^{\mathrm{true}}$，所以右边必须相等：

$$
(p_k+\delta p_k)+(v_k+\delta v_k)\Delta t+\tfrac12(a_W+\delta a_W)\Delta t^2
=p_k+v_k\Delta t+\tfrac12 a_W\Delta t^2+\delta p_{k+1}.
$$

两边减去名义位置 $p_{k+1}$，得到精确关系

$$
\delta p_{k+1}
=\delta p_k+\delta v_k\Delta t+\tfrac12\delta a_W\Delta t^2.
$$

前两项分别是当前的位置误差，以及这一步里速度误差造成的位移。第三项含 $\Delta t^2$，比 $\delta v_k\Delta t$ 高一阶。$\delta a_W$ 本身又依赖 $\delta\theta$、$\delta b_a$ 和 $\delta g$，所以完整的一阶模型里还会出现 $F_{p\theta}$、$F_{pb_a}$、$F_{pg}$。

源码只保留到 $\Delta t$ 的一阶项，丢掉 $\tfrac12\delta a_W\Delta t^2$：

$$
\delta p_{k+1}
\approx\delta p_k+\delta v_k\Delta t.
$$

误差状态转移满足

$$
\delta p_{k+1}
\approx F_{pp}\,\delta p_k+F_{pv}\,\delta v_k,
$$

与上式逐项对比，得到

$$
F_{pp}=I,\qquad
F_{pv}=I\Delta t.
$$

$F_x$ 一开始被设成单位阵，所以 $F_{pp}=I$ 不用再写。源码只补上位置对速度的块：

```cpp
F_x.setIdentity();
F_x.block<3, 3>(3, 7) = Eye3d * dt;
```

位置对姿态的更高阶项在源码里是注释掉的：

```cpp
// F_x.block<3,3>(3,0)  = R_imu * off_vel_skew * dt;
```

因此位置误差在这一步只从速度误差传入。姿态、零偏和重力对位置的影响，要先通过下一小节进入速度，再在后续 IMU 步里由 $F_{pv}$ 传到位置。

直观上可以记成两点：当前速度估大了，这一步就会多走 $\delta v_k\Delta t$；加速度误差要再乘一次 $\Delta t$ 才变成位移，源码把这项留在速度雅可比里，没有直接写进位置块。

#### 速度对姿态、加速度零偏和重力

目标是：把当前速度误差 $\delta v_k$，以及姿态误差 $\delta\theta$、加速度零偏误差 $\delta b_a$、重力误差 $\delta g$，推进成下一步速度误差 $\delta v_{k+1}$，从而得到 $F_{vv}$、$F_{v\theta}$、$F_{vb_a}$ 与 $F_{vg}$。速度、零偏和重力按加法定义误差，姿态仍用右乘扰动：

$$
v=v_{\mathrm{nom}}+\delta v,\qquad
b_a=b_{a,\mathrm{nom}}+\delta b_a,\qquad
g=g_{\mathrm{nom}}+\delta g,\qquad
R=R_{\mathrm{nom}}\operatorname{Exp}(\delta\theta).
$$

名义比力和世界系加速度按第 4.2 节计算：

$$
f=f_m-b_a,\qquad
a_W=R_{k+1}f+g,\qquad
v_{k+1}=v_k+a_W\Delta t.
$$

源码先执行 `R_imu = R_imu * Exp_f`，再用更新后的姿态计算 `acc_imu = R_imu * acc_avr + gravity`，最后 `vel_imu = vel_imu + acc_imu * dt`。

当前时刻把真实量写成名义量加误差。加速度计读数仍是同一个 $f_m$，所以

$$
v_k^{\mathrm{true}}=v_k+\delta v_k,\qquad
b_a^{\mathrm{true}}=b_a+\delta b_a,\qquad
f^{\mathrm{true}}=f_m-b_a^{\mathrm{true}}=f-\delta b_a,
$$

$$
g^{\mathrm{true}}=g+\delta g,\qquad
R_{k+1}^{\mathrm{true}}=R_{k+1}\operatorname{Exp}(\delta\theta_{k+1}).
$$

真实世界系加速度是

$$
a_W^{\mathrm{true}}=R_{k+1}^{\mathrm{true}}f^{\mathrm{true}}+g^{\mathrm{true}}.
$$

$k+1$ 时刻的真实速度可以用两条路径分别写出来。后面要把这两条路径的结果对齐，**两边相等是关键一步**：它把“真实状态怎么积分”和“名义状态加误差怎么表示同一速度”接在一起，才能解出 $\delta v_{k+1}$。

**路径一：从真实状态积分。** 用当前真实速度和真实世界系加速度推进：

$$
v_{k+1}^{\mathrm{true}}=v_k^{\mathrm{true}}+a_W^{\mathrm{true}}\Delta t.
$$

代入误差定义，得到

$$
v_{k+1}^{\mathrm{true}}
=(v_k+\delta v_k)+a_W^{\mathrm{true}}\Delta t.
$$

**路径二：从名义状态加误差表示。** 先把名义速度积到 $k+1$，再按加法扰动定义下一步误差 $\delta v_{k+1}$：

$$
v_{k+1}=v_k+a_W\Delta t,\qquad
v_{k+1}^{\mathrm{true}}=v_{k+1}+\delta v_{k+1}.
$$

因此

$$
v_{k+1}^{\mathrm{true}}=v_k+a_W\Delta t+\delta v_{k+1}.
$$

两条路径描述的是同一个 $v_{k+1}^{\mathrm{true}}$，所以右边必须相等：

$$
(v_k+\delta v_k)+a_W^{\mathrm{true}}\Delta t
=v_k+a_W\Delta t+\delta v_{k+1}.
$$

两边减去名义速度 $v_{k+1}$，得到

$$
\delta v_{k+1}=\delta v_k+\delta a_W\Delta t,\qquad
\delta a_W=a_W^{\mathrm{true}}-a_W.
$$

剩下的工作是把 $\delta a_W$ 展开成 $\delta\theta$、$\delta b_a$ 和 $\delta g$。

先看姿态扰动怎样改变旋转后的比力。小角度时 $\operatorname{Exp}(\delta\theta)\approx I+[\delta\theta]_\times$，因此

$$
\begin{aligned}
R\operatorname{Exp}(\delta\theta)f
&\approx R\bigl(I+[\delta\theta]_\times\bigr)f
=Rf+R(\delta\theta\times f).
\end{aligned}
$$

叉乘反交换：$\delta\theta\times f=-f\times\delta\theta$。又 $[f]_\times y=f\times y$，所以

$$
\delta\theta\times f=-[f]_\times\delta\theta,
$$

从而

$$
R\operatorname{Exp}(\delta\theta)f
\approx Rf-R[f]_\times\delta\theta.
$$

这一项的含义是：姿态多转了 $\delta\theta$，机体系里的比力 $f$ 被转到世界系时方向会偏，速度积分就会跟着偏。

再代入 $f^{\mathrm{true}}=f-\delta b_a$ 和 $g^{\mathrm{true}}=g+\delta g$：

$$
\begin{aligned}
a_W^{\mathrm{true}}
&=R_{k+1}\operatorname{Exp}(\delta\theta_{k+1})(f-\delta b_a)+g+\delta g\\
&\approx R_{k+1}f-R_{k+1}[f]_\times\delta\theta_{k+1}-R_{k+1}\delta b_a+g+\delta g.
\end{aligned}
$$

这里丢掉了 $\delta\theta_{k+1}$ 与 $\delta b_a$ 的二阶乘积。名义加速度是 $a_W=R_{k+1}f+g$，所以

$$
\delta a_W
\approx
-R_{k+1}[f]_\times\delta\theta_{k+1}
-R_{k+1}\delta b_a
+\delta g.
$$

于是一阶速度误差为

$$
\delta v_{k+1}
\approx
\delta v_k
-R_{k+1}[f]_\times\delta\theta_{k+1}\,\Delta t
-R_{k+1}\,\delta b_a\,\Delta t
+\delta g\,\Delta t.
$$

$F_x$ 要把 $k$ 时刻的误差映到 $k+1$ 时刻，因此还要把 $\delta\theta_{k+1}$ 换回 $\delta\theta_k$。前面姿态那一小节已经得到

$$
\delta\theta_{k+1}
\approx\operatorname{Exp}(-\omega\Delta t)\,\delta\theta_k-\delta b_g\Delta t.
$$

若把这一式完全代入，速度还会耦合陀螺零偏，并且 $R_{k+1}[f]_\times\operatorname{Exp}(-\omega\Delta t)$ 会留下 $\Delta t$ 的高阶项。源码采用更粗的离散近似：协方差在名义姿态更新之前计算，此时 `R_imu` 仍是 $R_k$；同时用当前姿态误差 $\delta\theta_k$ 代替 $\delta\theta_{k+1}$，并忽略速度对 $\delta b_g$ 的耦合。于是实现里实际使用的是

$$
\delta v_{k+1}
\approx
\delta v_k
-R_k[f]_\times\delta\theta_k\,\Delta t
-R_k\,\delta b_a\,\Delta t
+\delta g\,\Delta t.
$$

误差状态转移满足

$$
\delta v_{k+1}
\approx
F_{vv}\,\delta v_k
+F_{v\theta}\,\delta\theta_k
+F_{vb_a}\,\delta b_a
+F_{vg}\,\delta g,
$$

与上式逐项对比，得到

$$
F_{vv}=I,\qquad
F_{v\theta}=-R_k[f]_\times\Delta t,\qquad
F_{vb_a}=-R_k\Delta t,\qquad
F_{vg}=I\Delta t.
$$

$F_x$ 一开始被设成单位阵，所以 $F_{vv}=I$ 不用再写。源码填写的是其余三块，并且用的是更新前的 `R_imu`：

```cpp
F_x.block<3, 3>(7, 0) = -R_imu * acc_avr_skew * dt;
if (ba_bg_est_en) F_x.block<3, 3>(7, 13) = -R_imu * dt;
if (gravity_est_en) F_x.block<3, 3>(7, 16) = Eye3d * dt;
```

`acc_avr_skew` 就是 $[f]_\times$。名义积分用的是 $R_{k+1}$，雅可比用的是 $R_k$，这是实现里的离散近似。关闭 `ba_bg_est_en` 时 $F_{vb_a}$ 保持为零；关闭 `gravity_est_en` 时 $F_{vg}$ 保持为零。速度对陀螺零偏的块没有写入 $F_x$。

直观上可以记成三点：姿态误差会把比力转偏，所以速度要乘 $-R[f]_\times\Delta t$；加速度零偏估大了，名义比力就估小了，世界系加速度少了 $R\delta b_a$，所以也是负号；重力误差直接加在世界系加速度上，所以是 $+I\Delta t$。

零偏和重力自身按随机游走处理，$F_x$ 对角线上保持 1。逆曝光 $\tau$ 也不随 IMU 改变，$F_{\tau\tau}=1$。

这一步建立了状态分量之间的相关性。原本的速度误差会变成位置误差；激光随后即使只直接约束位姿，也能通过交叉协方差修正速度、零偏和重力。

### 4.4 过程噪声

源码把离散过程噪声直接加到协方差上，各项按 $\Delta t^2$ 缩放：

```cpp
if (exposure_estimate_en) cov_w(6, 6) = cov_inv_expo * dt * dt;
cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr * dt * dt;
cov_w.block<3, 3>(7, 7) = R_imu * cov_acc.asDiagonal() * R_imu.transpose() * dt * dt;
cov_w.block<3, 3>(10, 10).diagonal() = cov_bias_gyr * dt * dt;
cov_w.block<3, 3>(13, 13).diagonal() = cov_bias_acc * dt * dt;
```

记对角矩阵 $\Sigma_g=\operatorname{diag}(\texttt{cov\_gyr})$、$\Sigma_a=\operatorname{diag}(\texttt{cov\_acc})$，则实现中的非零块是

$$
\begin{aligned}
Q_{\theta\theta}&=\Sigma_g\Delta t^2,\\
Q_{vv}&=R_k\Sigma_a R_k^\top\Delta t^2,\\
Q_{b_gb_g}&=\Sigma_{b_g}\Delta t^2,\\
Q_{b_ab_a}&=\Sigma_{b_a}\Delta t^2,\\
Q_{\tau\tau}&=\sigma_\tau^2\Delta t^2.
\end{aligned}
$$

陀螺噪声直接加在姿态误差上，没有再乘 $R$。加速度噪声先在 IMU 系给出，再转到世界系后加到速度上。位置块不直接注入噪声，位置不确定性由 $F_{pv}$ 从速度传过来。

`initializeComponents()` 把 `imu/gyr_cov`、`imu/acc_cov` 写成三轴相同的向量。零偏过程噪声在代码里固定为 $0.0001$，**不会读取** YAML 中的 `b_gyr_cov`、`b_acc_cov`。Avia 示例里这两组 YAML 值恰好也是 `0.0001`。

### 4.5 反向去畸变

正向积分得到一段轨迹 `IMUpose`。每个激光点是在这段轨迹的不同位置采集的。代码从末点和末段 IMU 位姿开始向前遍历，用所在区间起点的旋转、角速度、位置、速度和加速度插值。点的时间偏移是 `curvature/1000` 秒；在 `LIVO` 切分后，这个偏移已经改成相对本段起点。

设点落在 `IMUpose` 的区间 $[t_h,t_{\mathrm{tail}}]$ 内，相对区间起点的时间为 $\Delta t_i$，则

$$
\begin{aligned}
R_i&=R_h\operatorname{Exp}(\omega_h\Delta t_i),\\
p_i&=p_h+v_h\Delta t_i+\tfrac12 a_h\Delta t_i^2.
\end{aligned}
$$

记本段末 IMU 位姿为 $R_e,p_e$，雷达点 $q_{L_i}$ 先变到 IMU 系再变到世界系：

$$
q_{I_i}=R_{IL}q_{L_i}+t_{IL},\qquad
q_{W_i}=R_i q_{I_i}+p_i.
$$

同一个静态点从末时刻雷达看，应满足

$$
q_{W_i}=R_e\bigl(R_{IL}q_{L_e}+t_{IL}\bigr)+p_e.
$$

解出 $q_{L_e}$：

$$
q_{L_e}=R_{IL}^\top\left[
R_e^\top\bigl(R_i(R_{IL}q_{L_i}+t_{IL})+p_i-p_e\bigr)-t_{IL}
\right].
$$

源码先算常量

```cpp
M3D extR_Ri(Lid_rot_to_IMU.transpose() * state_inout.rot_end.transpose());
V3D exrR_extT(Lid_rot_to_IMU.transpose() * Lid_offset_to_IMU);
...
V3D T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - state_inout.pos_end);
V3D P_compensate = (extR_Ri * (R_i * (Lid_rot_to_IMU * P_i + Lid_offset_to_IMU) + T_ei) - exrR_extT);
```

与上式一致。若这段时间完全静止，$R_i=R_e$、$p_i=p_e$，补偿后退化为原点坐标。它补偿的是传感器自身运动，不能消除行人等独立运动物体。输出仍在**末时刻雷达系**，之后才用估计位姿变到世界系做匹配。

`VIO` 阶段仍会做 IMU 前向传播，但不会进入上述反向遍历，因为此时没有新的激光点需要补偿。

## 5. 激光测量、体素地图与点面残差

`handleLIO()` 在去畸变点云非空时，先降采样，再按需建图，然后调用 `StateEstimation()`。

### 5.1 降采样与坐标变换

`downSizeFilterSurf` 用 `filter_size_surf` 做体素降采样，得到 `feats_down_body`。随后

```cpp
p = (rot * (extR * p + extT) + t);
```

把点变到世界系，供首帧建图使用。`StateEstimation()` 每轮迭代还会用当前位姿重新计算世界坐标。

### 5.2 雷达系测量协方差

`calcBodyCov()` 把量程误差和波束角度误差分开。设雷达系点为 $q_L$，距离 $\rho=\|q_L\|$，单位方向 $s=q_L/\rho$。若 $z$ 分量为 0，实现会先改成一个很小的正数，以便构造切平面基底。

径向误差只沿视线：

$$
\Sigma_\rho=\sigma_\rho^2 ss^\top.
$$

角度误差发生在垂直于 $s$ 的切平面上。代码构造

$$
b_1\propto(1,1,-(s_x+s_y)/s_z),\qquad
b_2=b_1\times s,
$$

再单位化后组成 $3\times2$ 矩阵 $N=[b_1\ b_2]$。叉乘矩阵 $[s]_\times$ 把切向扰动映到三维，再乘距离得到位置扰动：

$$
A=\rho[s]_\times N.
$$

角度标准差 $\sigma_\alpha$ 由 `beam_err` 以度给出，计算时转成弧度，并用 $\sin\sigma_\alpha$ 作为切向无量纲扰动。于是

$$
\Sigma_L=\sigma_\rho^2 ss^\top+A\bigl(\sin^2(\sigma_\alpha)I_2\bigr)A^\top.
$$

`dept_err` 给出 $\sigma_\rho$。相同角度误差在远处会产生更大的横向位置误差，因此远处的点不一定和近处的点等权。`StateEstimation()` 把每个降采样点的 $\Sigma_L$ 存进 `body_cov_list_`，并把 IMU 系坐标的叉乘矩阵存进 `cross_mat_list_`。

### 5.3 首帧建图与平面拟合

第一次获得非空去畸变点云时，`lidar_map_inited` 仍为假，`handleLIO()` 先调用 `BuildVoxelMap()`。此时平面来自当前帧自己。建图后继续执行 `StateEstimation()` 和 `UpdateVoxelMap()`。第一帧的匹配因此来自刚建立的地图。

根体素索引按世界坐标计算：

$$
\ell_j=\frac{q_{W,j}}{\texttt{voxel\_size}},
$$

若某轴为负，再减 1，然后向零截断成整数键。这样负半轴与 `floor` 一致。哈希表找到或新建 `VoxelOctoTree`。根节点中心为 $(\ell+1/2)\cdot\texttt{voxel\_size}$，`quater_length_` 为边长的四分之一。

`init_octo_tree()` 在点数**超过**当前层 `layer_init_num` 后调用 `init_plane()`。对节点内 $N$ 个世界点 $q_j$，

$$
c=\frac1N\sum_j q_j,\qquad
S=\frac1N\sum_j q_j q_j^\top-cc^\top.
$$

`covariance_` 存的就是这个 $3\times3$ 散布矩阵 $S$。将特征值从小到大记为 $\lambda_1,\lambda_2,\lambda_3$。若 $\lambda_1$ 小于 `min_eigen_value`，对应单位特征向量作为法向 $n$，并令

$$
d=-n^\top c,\qquad \texttt{radius\_}=\sqrt{\lambda_3}.
$$

若不满足平面条件且未到 `max_layer`，`cut_octo_tree()` 按点相对中心的正负分到八个子节点，子节点边长减半，再尝试拟合。达到深度上限仍不成面的节点不能直接作为平面约束。墙面通常可以由较大节点近似，墙角附近的点集往往需要继续拆分。

### 5.4 平面参数不确定性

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

`plane_var_` 是平面参数 $\pi=(n,c)$ 的 $6\times6$ 协方差。`init_plane()` 按点把位置误差传到 $\pi$ 上再累加，求解顺序是：

1. 先求每个地图点自己的世界系协方差 $\Sigma_j$，也就是 `pv.var`。它由雷达测量噪声、姿态不确定性和位置不确定性三项合成。
2. 再求平面参数对单个点的导数 $J_j=\partial\pi/\partial q_j$。中心 $c$ 是点的平均，所以先有 $\partial c/\partial q_j$。法向 $n$ 是散布矩阵 $S$ 的最小特征向量，所以还要先求 $\partial S/\partial q_j$，再求特征向量的一阶扰动 $\partial n/\partial q_j$。
3. 把 $\partial n/\partial q_j$ 和 $\partial c/\partial q_j$ 拼成 $6\times3$ 的 $J_j$。
4. 按点独立做一阶传播并累加：$\Sigma_{\mathrm{plane}}=\sum_j J_j\Sigma_j J_j^\top$。

下面按这个顺序展开。

#### 地图点的世界系协方差

求解 `plane_var_` 的第一步是准备每个地图点的 $\Sigma_j$，也就是 `pv.var`。`BuildVoxelMap()` 和 `handleLIO()` 都会填写它：先用 `calcBodyCov()` 得到雷达系测量协方差 $\Sigma_{L,j}$，再按当前位姿转到世界系，并叠加上姿态、位置不确定性。$\Sigma_{L,j}$ 的测距和波束模型见第 5.2 节。下面从世界坐标出发，推导实现里实际累加的三项。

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

这一项只看测量误差，外参 $R_{IL}$、$t_{IL}$ 和位姿 $R$、$p$ 都固定。把上一小节的两步变换合在一起：

$$
\begin{aligned}
q_{W,j}
&=R(R_{IL}q_{L,j}+t_{IL})+p\\
&=R R_{IL}\,q_{L,j}+R t_{IL}+p.
\end{aligned}
$$

此时 $q_{W,j}$ 对 $q_{L,j}$ 是仿射的。只有雷达系坐标发生扰动 $q_{L,j}\mapsto q_{L,j}+\delta q_{L,j}$ 时，

$$
\begin{aligned}
q_{W,j}+\delta q_{W,j}
&=R R_{IL}(q_{L,j}+\delta q_{L,j})+R t_{IL}+p\\
&=R R_{IL}\,q_{L,j}+R R_{IL}\,\delta q_{L,j}+R t_{IL}+p\\
&=q_{W,j}+R R_{IL}\,\delta q_{L,j}.
\end{aligned}
$$

两边减去原来的 $q_{W,j}$，平移项 $t_{IL}$ 和 $p$ 消掉，得到

$$
\delta q_{W,j}=R R_{IL}\,\delta q_{L,j}.
$$

测量误差因此只经过两次旋转：先由 $R_{IL}$ 从雷达系转到 IMU 系，再由 $R$ 从 IMU 系转到世界系。按链式法则也可以写成中间步骤

$$
\delta q_{I,j}=R_{IL}\,\delta q_{L,j},\qquad
\delta q_{W,j}=R\,\delta q_{I,j}=R R_{IL}\,\delta q_{L,j}.
$$

对 $q_{L,j}$ 求偏导，结果同样是

$$
\frac{\partial q_{W,j}}{\partial q_{L,j}}=R R_{IL}.
$$

位姿固定时这个映射是仿射的，所以上式对有限扰动也成立。旋转只改变误差向量的方向，雷达系里沿视线的距离误差、垂直于视线的角度误差，转到世界系后主轴会跟着传感器姿态一起转。

协方差按相似变换传播：

$$
\operatorname{Cov}(\delta q_{W,j})
=\operatorname{Cov}(R R_{IL}\,\delta q_{L,j})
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

这一项只看姿态误差。测量 $q_{L,j}$、位置 $p$ 和外参都固定，因此 IMU 系点

$$
q_{I,j}=R_{IL}q_{L,j}+t_{IL}
$$

也固定。世界点只随姿态变化：

$$
q_{W,j}=R q_{I,j}+p.
$$

本仓库用右乘更新姿态，真实姿态等于名义姿态再转一个小角度：

$$
R_{\mathrm{true}}=R\operatorname{Exp}(\delta\theta).
$$

扰动后的世界点是

$$
q_{W,j}+\delta q_{W,j}
=R\operatorname{Exp}(\delta\theta)\,q_{I,j}+p.
$$

第 4.3 节已经给出小角度近似 $\operatorname{Exp}(\delta\theta)\approx I+[\delta\theta]_\times$。代入后

$$
\begin{aligned}
R\operatorname{Exp}(\delta\theta)\,q_{I,j}
&\approx R\bigl(I+[\delta\theta]_\times\bigr)q_{I,j}\\
&=R q_{I,j}+R\bigl([\delta\theta]_\times q_{I,j}\bigr)\\
&=R q_{I,j}+R(\delta\theta\times q_{I,j}).
\end{aligned}
$$

两边减去名义世界点 $q_{W,j}=R q_{I,j}+p$，位置 $p$ 消掉，得到一阶变化

$$
\delta q_{W,j}=R(\delta\theta\times q_{I,j}).
$$

叉乘反交换：$\delta\theta\times q_{I,j}=-q_{I,j}\times\delta\theta$。又因为 $[q_{I,j}]_\times\delta\theta=q_{I,j}\times\delta\theta$，所以

$$
\delta\theta\times q_{I,j}=-[q_{I,j}]_\times\delta\theta.
$$

代回去，完整的世界系一阶变化是

$$
\delta q_{W,j}=-R[q_{I,j}]_\times\delta\theta.
$$

对 $\delta\theta$ 的雅可比因此是

$$
\frac{\partial q_{W,j}}{\partial\delta\theta}=-R[q_{I,j}]_\times.
$$

几何上，姿态抖动先在 IMU 系里把点绕原点拨动，位移是 $-q_{I,j}\times\delta\theta$，再由 $R$ 转到世界系。点离 IMU 原点越远，$[q_{I,j}]_\times\delta\theta$ 越大。

协方差按这个雅可比做相似变换。两个负号相乘后变成正号：

$$
\begin{aligned}
\operatorname{Cov}(\delta q_{W,j})
&=\bigl(-R[q_{I,j}]_\times\bigr)
\Sigma_R
\bigl(-R[q_{I,j}]_\times\bigr)^\top\\
&=R[q_{I,j}]_\times\Sigma_R[q_{I,j}]_\times^\top R^\top.
\end{aligned}
$$

若按右乘扰动完整传播，姿态项就是上式。

实现里的姿态项少了左右两侧的 $R$。`handleLIO()` 在写回地图时使用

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

把测量项、实现中的姿态项和位置项按独立误差相加，就得到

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

`StateEstimation()` 每轮匹配时填写的 `pv.var` 又有一处差别：测量项只乘了 `state_.rot_end`，没有乘 `extR_`：

```cpp
cov = state_.rot_end * cov * state_.rot_end.transpose()
    + (-point_crossmat) * rot_var * (-point_crossmat.transpose()) + t_var;
```

`cross_mat_list_` 里已经是 IMU 系点。$R_{IL}=I$ 时，这一测量项与 $RR_{IL}$ 一致；外参旋转不为单位阵时，匹配阶段的点协方差与建图阶段不同。该 `pv.var` 用于匹配门限，不直接进入滤波权重。

#### 中心对单个点的导数

有了每个点的 $\Sigma_j$ 之后，下一步是求 $J_j=\partial\pi/\partial q_j$。$\pi$ 的后三块是中心 $c$，先看 $c$ 对单个点的导数。中心是节点内 $N$ 个点的平均：

$$
c=\frac{1}{N}\sum_{k=1}^{N}q_k.
$$

只扰动第 $j$ 个点时，

$$
\frac{\partial c}{\partial q_j}=\frac{1}{N}I.
$$

这就是 `init_plane()` 里的 `J_Q`，后面放进 $J_j$ 的下三行。

#### 散布矩阵对单个点的导数

$\pi$ 的前三块是法向 $n$。$n$ 由散布矩阵 $S$ 的最小特征向量给出，所以在求 $\partial n/\partial q_j$ 之前，先看单个点如何改变 $S$。散布矩阵可写成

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

有了 $\delta S$ 之后，就可以把点的位置误差传到法向 $n$ 上。$S$ 对称，记其特征对为 $Su_m=\lambda_m u_m$，并取单位正交特征向量。三个单位特征向量互相垂直，构成一组坐标轴。法向是最小特征值对应的向量：

$$
S n=\lambda_{\min}n,\qquad
n=u_{\min},\qquad
\lambda_{\min}=\lambda_1,\qquad
\|n\|=1.
$$

点移动后，$S$ 变成 $S+\delta S$，特征值和特征向量也跟着变：

$$
(S+\delta S)(n+\delta n)=(\lambda_{\min}+\delta\lambda)(n+\delta n).
$$

展开得

$$
Sn+S\,\delta n+(\delta S)\,n+(\delta S)\,\delta n
=\lambda_{\min}n+\lambda_{\min}\,\delta n+(\delta\lambda)\,n+(\delta\lambda)\,\delta n.
$$

名义关系 $Sn=\lambda_{\min}n$ 两边抵消。再丢掉二阶小量 $(\delta S)\,\delta n$ 和 $(\delta\lambda)\,\delta n$，得到一阶方程

$$
S\,\delta n+(\delta S)\,n=\lambda_{\min}\,\delta n+(\delta\lambda)\,n.
$$

单位法向的长度一阶不变，所以 $\delta n$ 垂直于 $n$，只在另外两个特征方向上转动：

$$
\delta n=\sum_{m\neq\min}a_m u_m.
$$

把这个展开代回一阶方程：

$$
S\sum_{m\neq\min}a_m u_m+(\delta S)\,n
=\lambda_{\min}\sum_{m\neq\min}a_m u_m+(\delta\lambda)\,n.
$$

因为 $Su_m=\lambda_m u_m$，上式变成

$$
\sum_{m\neq\min}a_m\lambda_m u_m+(\delta S)\,n
=\lambda_{\min}\sum_{m\neq\min}a_m u_m+(\delta\lambda)\,n.
$$

上式仍是三维向量方程，里面同时含有两个切向系数 $a_m$ 和特征值扰动 $\delta\lambda$。为了单独抽出某一个系数，把它投影到对应的特征方向上。取 $k\neq\min$，左乘 $u_k^\top$：

$$
u_k^\top\Biggl(
\sum_{m\neq\min}a_m\lambda_m u_m+(\delta S)\,n
\Biggr)
=
u_k^\top\Biggl(
\lambda_{\min}\sum_{m\neq\min}a_m u_m+(\delta\lambda)\,n
\Biggr).
$$

$u_k^\top$ 是行向量，可以分配进求和。$a_m$、$\lambda_m$ 和 $\lambda_{\min}$ 都是标量，提到内积外面：

$$
\sum_{m\neq\min}a_m\lambda_m\,(u_k^\top u_m)
+u_k^\top(\delta S)\,n
=
\lambda_{\min}\sum_{m\neq\min}a_m\,(u_k^\top u_m)
+(\delta\lambda)\,(u_k^\top n).
$$

三个特征向量取成单位正交，内积就是 Kronecker 符号：

$$
u_k^\top u_m=\delta_{km}
=\begin{cases}
1,&k=m,\\
0,&k\neq m.
\end{cases}
$$

求和里 $m$ 跑遍除 $\min$ 以外的两个方向。当 $m=k$ 时内积为 $1$，当 $m\neq k$ 时内积为 $0$，因此左边第一项只剩下 $a_k\lambda_k$，右边第一项只剩下 $\lambda_{\min}a_k$：

$$
\sum_{m\neq\min}a_m\lambda_m\,(u_k^\top u_m)=a_k\lambda_k,
\qquad
\sum_{m\neq\min}a_m\,(u_k^\top u_m)=a_k.
$$

法向就是最小特征向量，$n=u_{\min}$。又因为 $k\neq\min$，所以 $u_k$ 与 $n$ 正交：

$$
u_k^\top n=0.
$$

于是右边的特征值扰动项整项消失：

$$
(\delta\lambda)\,(u_k^\top n)=0.
$$

把这些结果代回去，得到只含 $a_k$ 的标量方程

$$
a_k\lambda_k+u_k^\top(\delta S)\,n=\lambda_{\min}a_k.
$$

这里 $u_k^\top(\delta S)\,n$ 是散布矩阵扰动在“从法向漏到第 $k$ 个切向”上的分量。投影到 $n$ 本身会得到 $\delta\lambda$ 的方程；一阶上 $\delta n$ 没有沿 $n$ 的分量，所以求法向扰动时只需要 $k\neq\min$ 这两条投影。

把含 $a_k$ 的项移到一边：

$$
a_k\lambda_k-\lambda_{\min}a_k=-u_k^\top(\delta S)\,n,
$$

即

$$
a_k(\lambda_k-\lambda_{\min})=-u_k^\top(\delta S)\,n.
$$

两边同乘 $-1$，分母改成 $\lambda_{\min}-\lambda_k$，解出系数

$$
a_k=\frac{u_k^\top(\delta S)\,n}{\lambda_{\min}-\lambda_k}.
$$

把下标 $k$ 改回 $m$，就得到对称矩阵的一阶特征向量扰动：

$$
\delta n
=\sum_{m\neq\min}
u_m\frac{u_m^\top(\delta S)\,n}{\lambda_{\min}-\lambda_m}.
$$

这个式子可以按零件来读。$\delta S$ 是点移动后点云形状的变化；$u_m^\top(\delta S)\,n$ 是这种变化漏到第 $m$ 个特征方向上的分量；分母 $\lambda_{\min}-\lambda_m$ 衡量法向和那个方向分得开不开。平面越扁，$\lambda_{\min}$ 越小于另外两个特征值，同样的 $\delta S$ 越不容易把法向扳转。求和时去掉 $m=\min$，因为一阶上法向只在另外两个方向里转，长度保持不变。

上式里的 $\delta n$ 还含有 $\delta S$。要把法向变化写成对点位置 $\delta q_j$ 的线性映射，先把前面求出的

$$
\delta S=\frac{1}{N}\bigl(\delta q_j\,v_j^\top+v_j\,\delta q_j^\top\bigr)
$$

代进投影 $u_m^\top(\delta S)\,n$。左乘 $u_m^\top$、右乘 $n$ 之后，

$$
\begin{aligned}
u_m^\top(\delta S)\,n
&=u_m^\top\Biggl[
\frac{1}{N}\bigl(\delta q_j\,v_j^\top+v_j\,\delta q_j^\top\bigr)
\Biggr]n\\
&=\frac{1}{N}\Bigl[
u_m^\top(\delta q_j\,v_j^\top)n
+u_m^\top(v_j\,\delta q_j^\top)n
\Bigr].
\end{aligned}
$$

$\delta q_j\,v_j^\top$ 是外积。先让 $v_j^\top$ 作用在 $n$ 上，得到标量 $v_j^\top n$，于是第一项变成两个标量的乘积：

$$
u_m^\top(\delta q_j\,v_j^\top)n
=(u_m^\top\delta q_j)(v_j^\top n).
$$

第二项同理。先让 $\delta q_j^\top$ 作用在 $n$ 上，得到标量 $\delta q_j^\top n$。标量转置不变，所以 $\delta q_j^\top n=n^\top\delta q_j$，于是

$$
u_m^\top(v_j\,\delta q_j^\top)n
=(u_m^\top v_j)(n^\top\delta q_j).
$$

两项合起来就是

$$
u_m^\top(\delta S)\,n
=\frac{1}{N}\Bigl[
(u_m^\top\delta q_j)(v_j^\top n)
+(u_m^\top v_j)(n^\top\delta q_j)
\Bigr].
$$

右边仍是两个标量乘积之和，$\delta q_j$ 还夹在内积里。为了把 $\delta q_j$ 单独提出来，把每个乘积改写成“行向量乘 $\delta q_j$”。标量可以交换次序，并且 $u_m^\top v_j=v_j^\top u_m$，所以

$$
\begin{aligned}
(u_m^\top\delta q_j)(v_j^\top n)
&=(v_j^\top n)(u_m^\top\delta q_j)
=v_j^\top(n u_m^\top)\delta q_j,\\
(u_m^\top v_j)(n^\top\delta q_j)
&=(v_j^\top u_m)(n^\top\delta q_j)
=v_j^\top(u_m n^\top)\delta q_j.
\end{aligned}
$$

第一行用了 $n u_m^\top\delta q_j=n(u_m^\top\delta q_j)$，再左乘 $v_j^\top$；第二行用了 $u_m n^\top\delta q_j=u_m(n^\top\delta q_j)$。两项相加，

$$
(u_m^\top\delta q_j)(v_j^\top n)
+(u_m^\top v_j)(n^\top\delta q_j)
=v_j^\top(u_m n^\top+n u_m^\top)\delta q_j.
$$

因此

$$
u_m^\top(\delta S)\,n
=\frac{v_j^\top(u_m n^\top+n u_m^\top)\delta q_j}{N}.
$$

再除以分母 $\lambda_{\min}-\lambda_m$，第 $m$ 个特征方向上的系数就变成

$$
a_m
=\frac{u_m^\top(\delta S)\,n}{\lambda_{\min}-\lambda_m}
=\frac{v_j^\top(u_m n^\top+n u_m^\top)\delta q_j}{N(\lambda_{\min}-\lambda_m)}.
$$

右边已经是一个 $1\times3$ 行向量乘上 $\delta q_j$。源码把这个行向量记为 `F_m`：

$$
F_m
=\frac{v_j^\top}{N(\lambda_{\min}-\lambda_m)}
(u_m n^\top+n u_m^\top),
\qquad m\neq\min,
$$

于是 $a_m=F_m\,\delta q_j$。$F_m$ 就是第 $m$ 个特征分量对点 $q_j$ 的导数。代码里

```cpp
(points[i].point_w - plane->center_).transpose()
```

对应 $v_j^\top$，`plane->points_size_` 对应 $N$，`evalsReal[evalsMin] - evalsReal[m]` 对应 $\lambda_{\min}-\lambda_m$，`evecs.real().col(m)` 和 `evecs.real().col(evalsMin)` 分别对应 $u_m$ 和 $n$。

一阶上法向只在切平面内转动，沿 $n$ 的分量保持为零，所以最小特征值那一行取

$$
F_{\min}=0_{1\times3}.
$$

把三行按求解器给出的列顺序叠成 $3\times3$ 矩阵

$$
F=\begin{bmatrix}F_0\\ F_1\\ F_2\end{bmatrix}.
$$

$F$ 的第 $m$ 行给出特征坐标下的分量 $a_m$，因此

$$
\begin{bmatrix}a_0\\ a_1\\ a_2\end{bmatrix}
=F\,\delta q_j.
$$

法向扰动是这些分量沿各特征向量的线性组合：

$$
\delta n
=\sum_{m=0}^{2}a_m u_m
=U\begin{bmatrix}a_0\\ a_1\\ a_2\end{bmatrix},
\qquad
U=[u_0\ u_1\ u_2].
$$

代入后得到世界坐标下的雅可比

$$
\delta n=UF\,\delta q_j,
\qquad
\frac{\partial n}{\partial q_j}=UF.
$$

这对应 `J.block<3, 3>(0, 0) = evecs.real() * F`。`EigenSolver` 给出的列顺序由求解结果决定。代码用 `evalsMin` 记录最小特征值所在的列：该列的 $F$ 行置零，其余两行按上面的公式填写。$U$ 仍用求解器原来的列顺序，所以 $UF$ 会把第 $m$ 个特征分量乘回对应的 $u_m$。

分母 $\lambda_{\min}-\lambda_m$ 说明：平面越“扁”，$\lambda_1$ 越小于 $\lambda_2,\lambda_3$，法向越稳定；若 $\lambda_1$ 接近 $\lambda_2$，同样的点扰动会让法向转得更多，$\partial n/\partial q_j$ 变大。

#### 累加得到 plane_var_

$\partial n/\partial q_j$ 和 $\partial c/\partial q_j$ 都已经得到。把它们拼成 $6\times3$ 雅可比 $J_j$，再按点把 $\Sigma_j$ 传到 $\pi$ 上，就得到 `plane_var_`：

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

### 5.5 点面匹配

每轮迭代都用当前位姿重算 $q_W$ 和 `pv.var`，再调用 `BuildResidualListOMP()`。对每个点：

1. 用与建图相同的规则计算根体素键并查找哈希表。
2. `build_single_residual()` 若当前节点是平面，就检查该平面；否则向子节点递归。
3. 若根体素存在但本次失败，再按点相对体素中心的位置尝试一个邻近根体素。邻近方向由 `quater_length_` 判断，每次各轴最多移动一格。

对候选平面，先算有符号残差 $r_L=n^\top q_W+d$ 和中心距。一个匹配要通过两道检查：

1. **平面范围。** 切向距离 $\sqrt{\|q_W-c\|^2-r_L^2}$ 不得超过 `3 * radius_`。点即使离无限延伸的平面很近，离实际观测区域太远也不接受。
2. **法向距离。** 完整残差方差为

$$
\sigma_r^2=\sigma_{\mathrm{plane}}^2+n^\top\Sigma_W n,
$$

其中 $\Sigma_W$ 是当前的 `pv.var`。要求 $|r_L|<\texttt{sigma\_num}\cdot\sigma_r$。YAML 未给出 `lio/sigma_num` 时，代码默认值为 3。两项各自的含义以及可以直接相加的理由，见本节后面的推导。

多个平面通过检查时，比较

$$
\frac1{\sigma_r}\exp\Bigl(-\frac{r_L^2}{2\sigma_r^2}\Bigr),
$$

保留得分最高的一个。通过筛选的点面对应进入 `ptpl_list_`，并在点记录中保存法向。存进残差列表的 `dis_to_plane_` 是**有符号**距离，匹配门限里用的是绝对值。

#### 残差方差的两项

$\sigma_r^2$ 的两项衡量的是同一个点面距离 $r_L$ 的方差，区别只在于各自固定一方、只考虑另一方的误差：

- $\sigma_{\mathrm{plane}}^2$ 固定查询点 $q_W$，只考虑平面法向 $n$ 和中心 $c$ 的误差。推导见第 5.4 节。
- $n^\top\Sigma_W n$ 固定平面，只考虑查询点 $q_W$ 的误差。

对应源码在 `build_single_residual()` 中，先算出平面项，再累加点项：

```cpp
double sigma_l = J_nq * plane.plane_var_ * J_nq.transpose();
sigma_l += plane.normal_.transpose() * pv.var * plane.normal_;
```

计算 $\sigma_{\mathrm{plane}}^2$ 时也用到了 $q_W$。它在 $J_{nc}$ 中只用来确定在哪个位置量距离：同样的法向误差，离平面中心越远影响越大。$q_W$ 自身的误差全部计入第二项。

#### 点误差在法向上的投影

固定平面，只让查询点偏移 $\delta q_W$。由 $r_L=n^\top q_W+d$，残差的变化就是这个偏移在法向上的分量：

$$
\delta r_L=n^\top\delta q_W.
$$

$\Sigma_W=\operatorname{Cov}(\delta q_W)$ 是 $3\times3$ 协方差。设误差零均值，对上式求方差：

$$
\operatorname{Var}(\delta r_L)
=\mathbb{E}\bigl[n^\top\delta q_W\,\delta q_W^\top n\bigr]
=n^\top\Sigma_W n.
$$

结果是一个标量，表示点的位置误差沿法向 $n$ 的方差。可以把 $\Sigma_W$ 看成包住查询点的误差椭球，$n^\top\Sigma_W n$ 衡量椭球在法向上的厚度。点沿平面切向的误差不改变点面距离，因此不进入这一项。

例如平面是水平地面，$n=(0,0,1)^\top$，并设

$$
\Sigma_W=\operatorname{diag}(0.04,\ 0.04,\ 0.0009).
$$

此时 $n^\top\Sigma_W n=0.0009\,\mathrm{m}^2$，对应标准差 $3\,\mathrm{cm}$。水平两个方向各有 $20\,\mathrm{cm}$ 的标准差，但不影响结果。同一个点若去匹配法向为 $(1,0,0)^\top$ 的墙面，这一项就变成 $0.04\,\mathrm{m}^2$。

#### $\Sigma_W$ 的组成与作用

`StateEstimation()` 在每轮迭代匹配前重算 `pv.var`：

```cpp
cov = state_.rot_end * cov * state_.rot_end.transpose()
    + (-point_crossmat) * rot_var * (-point_crossmat.transpose()) + t_var;
pv.var = cov;
```

两个负号相乘后抵消，写成公式是

$$
\Sigma_W
=R\,\Sigma_L R^\top
+[q_I]_\times\Sigma_R[q_I]_\times^\top
+\Sigma_p.
$$

三项与第 5.4 节地图点协方差 $\Sigma_j$ 的来源相同：

- $R\,\Sigma_L R^\top$：雷达测量噪声，由测距误差和角度误差构成，再转到世界系。
- $[q_I]_\times\Sigma_R[q_I]_\times^\top$：姿态不确定性。姿态稍有偏差，点就绕 IMU 原点摆动，点越远摆动越大。
- $\Sigma_p$：位置不确定性，原样传给查询点。

后两项取自滤波器协方差 $P$ 的姿态块和位置块。这一项越大，门限 $\texttt{sigma\_num}\cdot\sigma_r$ 越宽，离平面稍远的点也能通过检查。位姿估计越不准，或者远处点的杠杆臂越长，通常都会使门限变宽。

进入滤波求解后，权重里改用 $n^\top\Sigma_m n$，$\Sigma_m$ 只保留雷达测量噪声。位姿不确定性已经由先验协方差 $P$ 体现，再写进权重会重复计算，详见第 6.2 节。

实现中有两处简化，第 5.4 节已有说明：

- 测量项少乘了外参旋转 $R_{IL}$。Avia 配置中 $R_{IL}=I$，没有影响。
- 姿态项少了两侧的 $R$，完整写法是 $R[q_I]_\times\Sigma_R[q_I]_\times^\top R^\top$。IMU 系相对世界系转过较大角度时，这部分误差椭球的朝向会有偏差。

#### 为什么可以分开计算再相加

把两项分开计算再相加，依赖两个近似：一阶展开把残差误差拆成两部分之和，再假设这两部分互不相关。

##### 一阶展开拆开误差

从 $r_L=n^\top(q_W-c)$ 出发，让法向、中心和查询点同时带上误差：

$$
r_L+\delta r_L=(n+\delta n)^\top\bigl(q_W+\delta q_W-c-\delta c\bigr).
$$

全部展开并减去名义值 $r_L$，得到精确的变化量

$$
\delta r_L
=\underbrace{(q_W-c)^\top\delta n-n^\top\delta c}_{\varepsilon_{\mathrm{plane}}}
+\underbrace{n^\top\delta q_W}_{\varepsilon_{\mathrm{point}}}
+\underbrace{\delta n^\top(\delta q_W-\delta c)}_{\varepsilon_2}.
$$

$\varepsilon_{\mathrm{plane}}$ 只含平面误差，$\varepsilon_{\mathrm{point}}$ 只含点误差。把两类误差耦合在一起的只有二阶项 $\varepsilon_2$，它是两个小误差的乘积。例如法向偏 $0.01\,\mathrm{rad}$、点偏 $2\,\mathrm{cm}$ 时，乘积最多为 $0.2\,\mathrm{mm}$，通常可以忽略。

丢掉二阶项后，

$$
\delta r_L\approx\varepsilon_{\mathrm{plane}}+\varepsilon_{\mathrm{point}}
=J_{nc}\,\delta\pi+n^\top\delta q_W.
$$

此时单独固定一方求出的 $\varepsilon_{\mathrm{plane}}$ 或 $\varepsilon_{\mathrm{point}}$，与一起展开的结果相同。

##### 互不相关时方差相加

两项之和的完整方差是

$$
\operatorname{Var}(\varepsilon_{\mathrm{plane}}+\varepsilon_{\mathrm{point}})
=\operatorname{Var}(\varepsilon_{\mathrm{plane}})
+\operatorname{Var}(\varepsilon_{\mathrm{point}})
+2\operatorname{Cov}(\varepsilon_{\mathrm{plane}},\varepsilon_{\mathrm{point}}).
$$

假设平面误差与点误差互不相关，交叉项为零，就得到

$$
\sigma_r^2=\sigma_{\mathrm{plane}}^2+n^\top\Sigma_W n.
$$

写成联合形式也一样。记平面参数与查询点之间的交叉协方差为 $\Sigma_{\pi q}=\operatorname{Cov}(\delta\pi,\delta q_W)$：

$$
\begin{aligned}
\sigma_r^2
&=\begin{bmatrix}J_{nc} & n^\top\end{bmatrix}
\begin{bmatrix}\Sigma_{\mathrm{plane}} & \Sigma_{\pi q}\\ \Sigma_{\pi q}^\top & \Sigma_W\end{bmatrix}
\begin{bmatrix}J_{nc}^\top\\ n\end{bmatrix}\\
&=J_{nc}\Sigma_{\mathrm{plane}}J_{nc}^\top
+n^\top\Sigma_W n
+2J_{nc}\Sigma_{\pi q}\,n.
\end{aligned}
$$

令 $\Sigma_{\pi q}=0$，剩下的正是实现中相加的两项。

##### 互不相关假设的局限

只看雷达测量噪声时，这个假设比较合理。平面由之前各帧的点拟合，查询点来自新的一帧，两次测量的随机噪声基本独立。

计入位姿误差后，两者就有了关联。当前位姿靠匹配这张地图估计，地图又由过去的位姿建立，平面和查询点往往会一起偏移。例如两者同时沿法向移动 $1\,\mathrm{cm}$，真实的点面距离不变，此时 $\varepsilon_{\mathrm{plane}}$ 与 $\varepsilon_{\mathrm{point}}$ 大小相等、符号相反，交叉项为负；直接相加会把这份共同误差算两次，高估残差方差。首帧是最极端的情况，因为地图就由当前帧自己建立。

工程上仍这样处理，是因为精确维护每个平面与当前位姿之间的交叉协方差，计算和存储开销都很大。忽略交叉项后，每个平面只需保存 $6\times6$ 的 `plane_var_`，每个查询点算一个 $3\times3$ 的 `pv.var`，匹配时再组合。对匹配门限而言，这种近似通常够用。

### 5.6 点面残差对位姿的雅可比

当前迭代位姿下

$$
q_W=R q_I+p,\qquad r_L=n^\top q_W+d.
$$

右乘扰动 $R\leftarrow R\operatorname{Exp}(\delta\theta)$ 给出

$$
\delta q_W=-R[q_I]_\times\delta\theta+\delta p,
$$

因此

$$
\delta r_L=n^\top\delta q_W
=-\,n^\top R[q_I]_\times\delta\theta+n^\top\delta p.
$$

又因为 $n^\top R= (R^\top n)^\top$，且 $[q_I]_\times^\top=-[q_I]_\times$，

$$
-n^\top R[q_I]_\times
=\bigl([q_I]_\times R^\top n\bigr)^\top.
$$

所以一个点面约束对 19 维误差状态的雅可比只有前六列非零：

$$
H_L=\begin{bmatrix}([q_I]_\times R^\top n)^\top & n^\top & 0_{1\times13}\end{bmatrix}.
$$

源码为：

```cpp
V3D A(point_crossmat * state_.rot_end.transpose() * ptpl_list_[i].normal_);
Hsub.row(i) << VEC_FROM_ARRAY(A), ptpl_list_[i].normal_[0], ptpl_list_[i].normal_[1], ptpl_list_[i].normal_[2];
```

`Hsub` 因此是 $N_{\mathrm{eff}}\times6$ 矩阵。水平地面的法向沿竖直方向时，平移雅可比 $n^\top$ 对水平位移为零。一片这样的地面即使点很多，也不能仅靠点面距离确定沿地面的平移。

## 6. 迭代误差状态卡尔曼更新

激光更新把 IMU 预测当作固定先验 $x^-$，协方差为预测后的 $P$。`StateEstimation()` 在当前状态处反复线性化点面残差，迭代修正 19 维名义状态。协方差等到迭代结束才改一次。实现见 [voxel_map.cpp](FAST-LIVO2-main/src/voxel_map.cpp) 中的 `VoxelMapManager::StateEstimation()`。

### 6.1 输入、先验与每轮流程

`processImu()` 把状态预测到本段目标时刻后，复制出两份：

- `state_propagat`：本轮固定先验 $x^-$，迭代中保持不变。
- `voxelmap_manager->state_`：激光模块内部状态，从同一份预测出发。迭代在这份副本上进行。

`StateEstimation()` 的输入是预测状态、预测协方差 $P$、降采样点，以及已经建好的体素平面地图。输出是修正后的位姿、速度、零偏、重力，以及后验协方差。`handleLIO()` 随后把这份后验写回 `_state`。

状态仍是第 2 节的 19 维：

$$
\delta x=(\delta\theta,\ \delta p,\ \delta\tau,\ \delta v,\ \delta b_g,\ \delta b_a,\ \delta g).
$$

点面残差只直接观测姿态和位置，所以后面的 $H$ 只有前六列非零。速度、零偏和重力靠 $P$ 里的交叉协方差被间接拉动。

Avia 示例里 `max_iterations: 5`。第 $j$ 轮大致做五件事：

1. 用当前位姿把降采样点变到世界系，重算每个点的 `pv.var`。
2. 调用 `BuildResidualListOMP()` 重新匹配，得到本轮 `ptpl_list_`。
3. 在当前状态 $x_j$ 处线性化残差，组装 $r$、$H$ 和 $W=\operatorname{diag}(w_i)$。
4. 解一次带先验的高斯牛顿步，得到 $\delta x_j$，再用 $x_{j+1}=x_j\boxplus\delta x_j$ 更新名义状态。
5. 检查旋转、平移增量；满足停止条件时才更新 $P$。

第 1 轮开始时，当前状态就是先验 $x_0=x^-$，因此 $e_0=x^-\boxminus x_0=0$。之后状态离开先验，先验回拉项才会重新起作用。

### 6.2 匹配方差与求解权重

筛选用的方差与求解用的权重走两条不同的计算路径。

#### 匹配门限使用当前迭代的 `pv.var`

每轮开头，实现用当前姿态和当前协方差填写世界系点协方差：

```cpp
M3D rot_var = state_.cov.block<3, 3>(0, 0);
M3D t_var = state_.cov.block<3, 3>(3, 3);
...
cov = state_.rot_end * cov * state_.rot_end.transpose()
    + (-point_crossmat) * rot_var * (-point_crossmat.transpose()) + t_var;
pv.var = cov;
```

这里的 `pv.var` 就是 $\Sigma_W$，包含三项：雷达测量噪声转到世界系、姿态不确定性经杠杆臂 $[q_I]_\times$ 放大、以及位置不确定性。三项的含义和 $n^\top\Sigma_W n$ 的推导见第 5.5 节。该节的匹配门限使用

$$
\sigma_r^2=\sigma_{\mathrm{plane}}^2+n^\top\Sigma_W n,\qquad
|r_L|<\texttt{sigma\_num}\cdot\sigma_r.
$$

位姿越不确定，门限越宽，更多点能进入 `ptpl_list_`。这一步回答的是：按当前位姿和当前不确定性，这个点是否仍像落在这块平面上。

#### 求解权重固定在先验位姿，点噪声只留测量项

进入滤波后，权重不再读取当前迭代的 `pv.var`。计算 `R_inv` 时，用固定先验位姿 $R^-,p^-$ 重新计算查询点：

$$
q_W^-=R^-q_I+p^-,\qquad
J_{nc}^-=\begin{bmatrix}(q_W^--c)^\top & -n^\top\end{bmatrix}.
$$

源码对应为：

```cpp
V3D point_world = state_propagat.rot_end * point_this + state_propagat.pos_end;
J_nq.block<1, 3>(0, 0) = point_world - ptpl_list_[i].center_;
J_nq.block<1, 3>(0, 3) = -ptpl_list_[i].normal_;
...
var = state_propagat.rot_end * extR_ * ptpl_list_[i].body_cov_
    * (state_propagat.rot_end * extR_).transpose();
double sigma_l = J_nq * ptpl_list_[i].plane_var_ * J_nq.transpose();
R_inv(i) = 1.0 / (0.001 + sigma_l + ptpl_list_[i].normal_.transpose() * var * ptpl_list_[i].normal_);
```

此时 `sigma_l` 仍是

$$
\sigma_{\mathrm{plane}}^2=J_{nc}^-\Sigma_{\mathrm{plane}}(J_{nc}^-)^\top.
$$

点噪声只保留旋转到世界系的测量部分：

$$
\Sigma_m=(R^-R_{IL})\Sigma_L(R^-R_{IL})^\top.
$$

权重为

$$
w_i=\frac1{0.001+\sigma_{\mathrm{plane}}^2+n^\top\Sigma_m n}.
$$

这套权重有三层含义：

1. 查询点固定在先验位姿。先验在整轮迭代中不变，因此 $\sigma_{\mathrm{plane}}^2$ 也不跟着当前位姿漂移。
2. $\Sigma_m$ 只含雷达协方差转到世界系后的测量部分。位姿先验的不确定性通过滤波器的 $P$ 参与求解；若再写入 $W$，同一份不确定性会被计入两次。
3. 分母中的 `0.001` 是数值地板，避免方差过小、权重过大。

因此，匹配门限使用当前迭代的 `pv.var`，其中含有姿态和位置协方差；滤波权重则衡量这块平面和这次激光测量本身有多可信。

### 6.3 残差、雅可比与负号

第 5.6 节已经给出单个点面约束。当前迭代位姿下

$$
r_i=n_i^\top q_{W,i}+d_i,\qquad
H_i=\begin{bmatrix}([q_I]_\times R^\top n_i)^\top & n_i^\top\end{bmatrix}.
$$

`Hsub` 是 $N_{\mathrm{eff}}\times6$ 矩阵。雅可比使用当前迭代姿态 `state_.rot_end`，因为线性化点是 $x_j$。把有效残差叠成向量 $r$，雅可比叠成 $H$。

源码把负号放进测量向量：

```cpp
meas_vec(i) = -ptpl_list_[i].dis_to_plane_;
```

后面实际计算的是 $H^\top W(-r)$。残差为正，表示点位于法向一侧；这一项会把状态推向残差减小的方向。下文公式中的 $-H^\top Wr$ 与代码中的 `HTz` 是同一件事。

#### 加权平方范数如何写成 $r^\top Wr$

第 6.4 节的测量代价用到加权平方范数 $\|r\|_W^2$。它就是各点残差平方按权重相加：

$$
\|r\|_W^2:=\sum_{i=1}^{N_{\mathrm{eff}}}w_i r_i^2.
$$

把权重排成对角阵 $W=\operatorname{diag}(w_i)$。先算 $Wr$，每个分量乘上自己的权重：

$$
Wr=\begin{bmatrix}w_1 r_1\\ w_2 r_2\\ \vdots\\ w_{N_{\mathrm{eff}}} r_{N_{\mathrm{eff}}}\end{bmatrix}.
$$

再左乘 $r^\top$，得到

$$
r^\top Wr=\sum_{i=1}^{N_{\mathrm{eff}}}w_i r_i^2=\|r\|_W^2.
$$

因此 $\|r\|_W^2$ 与 $r^\top Wr$ 是同一件事：左边是加权平方和，右边是矩阵乘积。$W=I$ 时退回普通平方长度 $\|r\|^2=r^\top r$。

$\tfrac12$ 来自求导约定，不改变范数定义。加权代价可以直接写成 $r^\top Wr$。平方项对状态求导会多出因子 $2$；写成 $\tfrac12 r^\top Wr$ 后，梯度正好是 $H^\top Wr$。整项代价同乘一个正常数，极小点的位置不变。第 6.4 节沿用 $\|r(x)\|_W^2$。

用两个点核对：

$$
r=\begin{bmatrix}0.10\\-0.04\end{bmatrix},\qquad
W=\operatorname{diag}(100,25).
$$

加权平方和为 $100\cdot(0.10)^2+25\cdot(-0.04)^2=1.04$。同时 $Wr=(10,-1)^\top$，于是 $r^\top Wr=0.10\cdot10+(-0.04)\cdot(-1)=1.04$。

#### $-H^\top Wr$ 如何把残差折回状态空间

$-H^\top Wr$ 是测量梯度对应的下降方向。它把当前点面残差按雅可比和权重折回状态空间，指出误差状态该往哪边改，才能让加权残差变小。

残差 $r$ 的每个分量是一个有符号点面距离，长度是 $N_{\mathrm{eff}}$。滤波器真正要改的是 $(\delta\theta,\delta p)$，一共 6 个数。二者不在同一个空间：点偏了若干厘米，不能直接加到位姿上，因为位姿一动，点的世界坐标和残差都会跟着变。雅可比 $H$ 是这座桥。

正向映射是 $\delta r\approx H\,\delta x$：状态怎么改，每个点的残差会怎么变。反向映射是 $H^\top$：每个点现在偏了多少，合起来希望状态往哪边改。$H^\top$ 把“每个点一个距离”翻译成姿态 3 个数加位置 3 个数，再按点加总。

对单个点，第 5.6 节给出

$$
H_i=\begin{bmatrix}([q_I]_\times R^\top n_i)^\top & n_i^\top\end{bmatrix}.
$$

后三项 $n_i^\top$ 表示位置沿法向移动时残差直接变化。前三项是姿态杠杆臂：点离 IMU 越远，同样的转角越能把点从平面上撬开。同一个残差，近处点和远处点折回后的姿态修正并不相同。

$W$ 给每个点的这一票加权。平面拟合稳、激光点噪声小，$w_i$ 就大；平面很毛、测距很晃，即使残差不小，对 $-H^\top Wr$ 的拉动也弱。完整顺序是：先用 $W$ 给残差加权，再用 $H^\top$ 折回状态空间，最后加负号改成下降方向。

地面例子：法向朝上，$n=(0,0,1)$，某点当前 $z=0.1\,\mathrm{m}$，于是 $r=0.1$。该点平移雅可比是 $(0,0,1)$，表示 IMU 沿世界系 $z$ 轴升高时残差增大。点在平面上方，要让残差从 $0.1$ 变到 $0$，位置应往下走。对应

$$
H^\top r=\begin{bmatrix}0\\0\\0.1\end{bmatrix}
\quad\Rightarrow\quad
-H^\top r=\begin{bmatrix}0\\0\\-0.1\end{bmatrix}.
$$

真实系统里许多点的票加在一起：地面点主要约束高度和横滚俯仰，墙面点主要约束水平位置和偏航。

$-H^\top Wr$ 给出方向和原始拉力。真正加上去的测量修正是第 6.4 节的 $-MH^\top Wr$。$M$ 还会按点面信息 $H^\top WH$ 和先验信息 $P^{-1}$ 缩放这一步走多远。

源码把负号放进 `meas_vec`，因此 `HTz = Hsub_T_R_inv * meas_vec` 直接等于 $-H^\top Wr$。视觉更新里 `HTz = H_sub_T * z` 仍是 $H^\top r$，修正项写成 `-K_1 * HTz`。两边数学上等价，负号放置位置不同。

### 6.4 带先验的高斯牛顿步

迭代误差状态卡尔曼滤波可看成带先验的高斯牛顿步，目标是同时压低先验偏差和点面残差：

$$
\|x\boxminus x^-\|_{P^{-1}}^2+\|r(x)\|_W^2.
$$

第一项把状态拉回 IMU 先验，第二项把点面残差压小。第二项按第 6.3 节展开为 $r^\top Wr$。第一项按同样方式写成二次型，求导后得到先验回拉 $P^{-1}e_j$。

#### 先验偏差如何写成 $e^\top P^{-1}e$

先验代价 $\|x\boxminus x^-\|_{P^{-1}}^2$ 是误差状态在先验协方差下的加权平方长度。记先验偏差

$$
e=x\boxminus x^-.
$$

$P$ 对称正定，因此 $P^{-1}$ 也对称。与第 6.3 节把 $\|r\|_W^2$ 写成 $r^\top Wr$ 同一套写法，

$$
\|e\|_{P^{-1}}^2=e^\top P^{-1}e.
$$

$W$ 是对角阵，测量项能拆成各点独立的 $w_i r_i^2$。$P$ 在 IMU 传播后通常已有姿态–速度、速度–位置等交叉项，$P^{-1}$ 一般不是对角阵。先验代价因此同时惩罚各分量自己的偏差，以及这些分量一起偏离先验的组合。

实现里用的是当前迭代点相对先验的差。第 $j$ 轮定义

$$
e_j=x^-\boxminus x_j.
$$

源码是 `vec = state_propagat - state_`。`operator-` 对姿态计算 $\operatorname{Log}(R_j^\top R^-)$，其余分量做 $x^--x_j$。右乘更新下，$e_j$ 正好是把当前状态送回先验的增量：

$$
x_j\boxplus e_j=x^-.
$$

核对姿态：把 $e_j$ 的前三维记为 $\operatorname{Log}(R_j^\top R^-)$，则

$$
R_j\operatorname{Exp}\bigl(\operatorname{Log}(R_j^\top R^-)\bigr)=R_j(R_j^\top R^-)=R^-.
$$

位置等加法分量则是 $p_j+(p^--p_j)=p^-$。平方代价对符号不敏感，所以

$$
\|x_j\boxminus x^-\|_{P^{-1}}^2=\|e_j\|_{P^{-1}}^2.
$$

当前状态再叠加一个待求增量 $\delta x$，变成 $x_j\boxplus\delta x$。新的先验偏差要重新计算。位置、速度等加法分量满足

$$
x^--(x_j+\delta x)=e_j-\delta x.
$$

姿态用右乘 $R_j\operatorname{Exp}(\delta\theta)$。新的姿态偏差是

$$
\operatorname{Log}\Bigl(\bigl(R_j\operatorname{Exp}(\delta\theta)\bigr)^\top R^-\Bigr)
=\operatorname{Log}\bigl(\operatorname{Exp}(-\delta\theta)\,R_j^\top R^-\bigr)
=\operatorname{Log}\bigl(\operatorname{Exp}(-\delta\theta)\,\operatorname{Exp}(e_{j,\theta})\bigr).
$$

$e_{j,\theta}$ 和 $\delta\theta$ 都小时，两个小旋转的对数一阶上等于旋转向量相减，因此

$$
\operatorname{Log}\bigl(\operatorname{Exp}(-\delta\theta)\,\operatorname{Exp}(e_{j,\theta})\bigr)
\approx e_{j,\theta}-\delta\theta.
$$

合在一起，一阶近似给出

$$
x^-\boxminus(x_j\boxplus\delta x)\approx e_j-\delta x.
$$

直观上：已经知道从 $x_j$ 走到先验需要 $e_j$；现在先走了 $\delta x$，剩下的路程就是 $e_j-\delta x$。因此，在 $x_j$ 附近，先验代价线性化成

$$
\|e_j-\delta x\|_{P^{-1}}^2
=(e_j-\delta x)^\top P^{-1}(e_j-\delta x).
$$

#### 先验项如何给出 $P^{-1}e_j$

把上式乘开。$P^{-1}$ 对称，所以 $e_j^\top P^{-1}\delta x=\delta x^\top P^{-1}e_j$，交叉项可以合并：

$$
\begin{aligned}
(e_j-\delta x)^\top P^{-1}(e_j-\delta x)
&=e_j^\top P^{-1}e_j
-e_j^\top P^{-1}\delta x
-\delta x^\top P^{-1}e_j
+\delta x^\top P^{-1}\delta x\\
&=e_j^\top P^{-1}e_j
-2\,\delta x^\top P^{-1}e_j
+\delta x^\top P^{-1}\delta x.
\end{aligned}
$$

对 $\delta x$ 求导。第一项与 $\delta x$ 无关。第二项的导数是 $-2P^{-1}e_j$。第三项的导数是 $2P^{-1}\delta x$。因此先验代价对 $\delta x$ 的梯度是

$$
-2P^{-1}e_j+2P^{-1}\delta x.
$$

当前迭代点对应 $\delta x=0$，先验梯度就是 $-2P^{-1}e_j$。沿负梯度走，先验项要求状态朝 $P^{-1}e_j$ 的方向改。这就是 $P^{-1}e_j$ 的来源：它是先验偏差 $e_j$ 经过先验信息矩阵 $P^{-1}$ 加权后，在状态空间里把当前估计拉回 $x^-$ 的方向。

第 6.3 节已经说明，$\tfrac12$ 只改变梯度前面的系数，不改变下降方向。下文与测量项对齐，把先验梯度写成 $-P^{-1}e_j$，把回拉方向写成 $P^{-1}e_j$。

$P^{-1}$ 在这里的作用与测量项里的 $W$ 相同。不确定性大的方向，$P$ 大、$P^{-1}$ 小，同样的偏差产生的回拉弱；IMU 预测很有把握的方向，回拉强。交叉项还会把一个分量上的偏差传到相关分量上。

若暂时不管测量，只压先验，令梯度为零得到 $P^{-1}\delta x=P^{-1}e_j$，即 $\delta x=e_j$。状态会一步走回先验。有测量时，这一步要和点面残差的拉力一起求解。

#### 测量项的梯度

在 $x_j$ 处线性化 $r(x_j\boxplus\delta x)\approx r+H\,\delta x$，加权测量代价变成

$$
\|r+H\,\delta x\|_W^2=(r+H\,\delta x)^\top W(r+H\,\delta x).
$$

$W$ 对称，交叉项可以合并：

$$
(r+H\,\delta x)^\top W(r+H\,\delta x)
=r^\top Wr+2\,\delta x^\top H^\top Wr+\delta x^\top H^\top WH\,\delta x.
$$

对 $\delta x$ 求导，当前迭代点处的测量梯度是 $2H^\top Wr$。沿负梯度走，测量项要求状态朝 $-H^\top Wr$ 的方向改。若只保留测量、并且暂时不管先验，线性化后令导数为零，得到法方程

$$
H^\top WH\,\delta x=-H^\top Wr.
$$

有先验时，两项代价加在一起。按 $\tfrac12$ 约定，当前迭代点处的总梯度是测量梯度减去先验回拉：

$$
H^\top Wr-P^{-1}e_j.
$$

线性化后，测量梯度变成 $H^\top W(r+H\,\delta x)$，先验梯度变成 $P^{-1}(\delta x-e_j)$。令总梯度为零：

$$
H^\top W(r+H\,\delta x)+P^{-1}(\delta x-e_j)=0.
$$

把含 $\delta x$ 的项移到左边，得到带先验的法方程

$$
(H^\top WH+P^{-1})\,\delta x=-H^\top Wr+P^{-1}e_j.
$$

左边是测量信息加先验信息，右边是测量下降方向加先验回拉。记

$$
M=(H^\top WH+P^{-1})^{-1},\qquad
G=MH^\top WH,\qquad
e_j=x^-\boxminus x_j,
$$

则

$$
\delta x_j=M(-H^\top Wr+P^{-1}e_j)=-MH^\top Wr+MP^{-1}e_j.
$$

源码把先验回拉实现为 $(I-G)e_j$。因为 $M^{-1}=H^\top WH+P^{-1}$，所以

$$
\begin{aligned}
I-G
&=I-MH^\top WH
=M\bigl(M^{-1}-H^\top WH\bigr)\\
&=M\bigl(H^\top WH+P^{-1}-H^\top WH\bigr)
=MP^{-1}.
\end{aligned}
$$

于是先验回拉进入增量的那一项满足

$$
MP^{-1}e_j=(I-G)e_j,
$$

高斯牛顿步写成

$$
\begin{aligned}
\delta x_j&=-MH^\top Wr+(I-G)e_j,\\
x_{j+1}&=x_j\boxplus\delta x_j.
\end{aligned}
$$

两项分工如下。

- **测量修正** $-MH^\top Wr$。$H^\top WH$ 是点面约束提供的信息，$P^{-1}$ 是先验信息。两者相加再求逆，得到后验协方差形状 $M$。残差越大、权重越高，这一项越大。
- **先验回拉** $(I-G)e_j$。$e_j$ 表示先验相对当前迭代点还差多少。$G$ 表示测量已经解释了多少状态变化：测量信息越强，$G$ 越接近在可观测方向上的投影，先验被保留得越少。反复线性化时，这一项继续保留原先验的约束。

$e_j$ 的实现是 `vec = state_propagat - state_`。`StatesGroup::operator-` 对旋转使用 $\operatorname{Log}(R_j^\top R^-)$，其余分量直接相减。这与右乘更新 $R\leftarrow R\operatorname{Exp}(\delta\theta)$ 配套。

#### 与卡尔曼滤波公式的对应

上面的高斯牛顿步就是迭代误差状态卡尔曼更新。源码在求解前也标了 `Iterative Kalman Filter Update`。下面把它和教科书里的卡尔曼公式逐项对上。

线性卡尔曼滤波把预测写成先验 $x^-$、$P$，把观测写成 $z=Hx+v$、$v\sim\mathcal N(0,R)$。增益、状态和协方差更新是

$$
K=PH^\top(HPH^\top+R)^{-1},\qquad
x^+=x^-+K(z-Hx^-),\qquad
P^+=(I-KH)P.
$$

$z-Hx^-$ 叫新息：观测减去当前预测。点面约束的目标是残差为 0，因此可把“观测”看成 $z=0$，把“预测”看成当前残差 $r$。新息就是

$$
z-h(x)=-r.
$$

源码把负号放进 `meas_vec(i) = -dis_to_plane_`，后面的 `HTz` 乘上的正是这个新息。

记测量权重 $W=R^{-1}$。点数 $N_{\mathrm{eff}}$ 通常远大于状态维数 19，直接求 $N_{\mathrm{eff}}\times N_{\mathrm{eff}}$ 的 $(HPH^\top+R)^{-1}$ 不划算。信息形式把同一增益改写成

$$
M=(H^\top WH+P^{-1})^{-1},\qquad
K=MH^\top W,\qquad
G=KH=MH^\top WH.
$$

$M$ 就是后验协方差 $P^+$。先核对增益。信息形式给出的 $MH^\top W$ 作用到 $(HPH^\top+R)$ 上：

$$
\begin{aligned}
MH^\top W(HPH^\top+R)
&=MH^\top WHPH^\top+MH^\top WR\\
&=MH^\top WHPH^\top+MH^\top\\
&=M(H^\top WHP+I)H^\top\\
&=M(H^\top WH+P^{-1})PH^\top\\
&=PH^\top.
\end{aligned}
$$

两边再右乘 $(HPH^\top+R)^{-1}$，得到

$$
MH^\top W=PH^\top(HPH^\top+R)^{-1}.
$$

左边是信息形式的增益，右边是教科书里的 $K$。因此

$$
-MH^\top Wr=K(-r)
$$

就是卡尔曼增益乘新息。

协方差更新放到下一小节推导。这里先记下代数关系：前面已经得到 $I-G=MP^{-1}$，而 $G=KH$，所以

$$
(I-KH)P=(I-G)P=MP^{-1}P=M.
$$

因此后验协方差的三种写法 $M$、$(I-G)P$、$(I-KH)P$ 在数值上相同。第 6.6 节停止时用的是 $(I-G)P$。同一批点面约束只在迭代结束后更新一次协方差，对应一次卡尔曼协方差更新。

第 1 轮 $x_0=x^-$，$e_0=0$，高斯牛顿步退化成

$$
\delta x_0=-MH^\top Wr=K(-r),\qquad
x_1=x^-\boxplus K(-r).
$$

这与 $x^+=x^-+K(z-Hx^-)$ 相同。旋转用 $\boxplus$，是因为姿态存在流形上。

后面各轮在新的 $x_j$ 处重新计算 $H$ 和 $r$，先验仍是原来的 $x^-$。把更新式改写：

$$
\begin{aligned}
\delta x_j
&=-Kr+(I-KH)e_j\\
&=e_j-KHe_j-Kr\\
&=e_j+K(-r-He_j).
\end{aligned}
$$

$e_j=x^-\boxminus x_j$，因此 $x_j\boxplus e_j=x^-$。再叠加上面的增量，一阶上有

$$
x_{j+1}
=x_j\boxplus\bigl(e_j+K(-r-He_j)\bigr)
\approx x^-\boxplus K(-r-He_j).
$$

括号里的 $-r-He_j$ 是当前线性化下的新息。线性化点已经离开先验，要把测量模型推回 $x^-$：

$$
h(x^-)\approx r+H(x^-\boxminus x_j)=r+He_j,
$$

所以相对先验的新息是 $0-h(x^-)\approx -r-He_j$。迭代卡尔曼做的就是这件事：每轮在新的 $x_j$ 处重算 $H$ 和 $r$，更新仍相对同一个 IMU 先验 $x^-$。

对应关系可以收成下面几条。

- $M=(H^\top WH+P^{-1})^{-1}$ 是后验协方差 $P^+$，源码里的 `K_1` 存的是它。
- $K=MH^\top W$ 是卡尔曼增益。实现先算 $H^\top W(-r)$，再左乘 $M$，不显式形成 $19\times N_{\mathrm{eff}}$ 的 $K$。
- $G=KH$。测量修正 $-MH^\top Wr$ 等于 $K(-r)$。
- $(I-G)e_j$ 把更新从当前迭代点搬回先验 $x^-$。第 1 轮 $e_0=0$，这一项消失，公式退回标准卡尔曼更新。
- 停止时 $P^+=(I-G)P$ 等于 $(I-KH)P$。推导见下一小节。

#### 为什么后验协方差是 $(I-G)P$

状态更新只改正名义状态。协方差要另外回答：这次测量之后，误差还散得有多开。实现里用的是

$$
P^+=(I-G)P.
$$

下面从误差传播推到这一式。为了和标准卡尔曼写法对齐，先用加法状态。旋转在收敛附近是小量，一阶上同样适用。

先验误差记为 $\delta x^-$，协方差是 $P$：

$$
x=x^-+\delta x^-,\qquad
\operatorname{Cov}(\delta x^-)=P.
$$

线性观测是 $z=Hx+v$，测量噪声 $v$ 的协方差是 $R$，并且与先验误差独立。把真值代入观测：

$$
z=H(x^-+\delta x^-)+v=Hx^-+H\delta x^-+v.
$$

新息因此同时含有先验误差和测量噪声：

$$
\nu=z-Hx^-=H\delta x^-+v.
$$

卡尔曼更新把新息乘增益后加回先验：

$$
x^+=x^-+K\nu=x^-+K(H\delta x^-+v).
$$

后验误差是真值减去后验估计：

$$
\begin{aligned}
\delta x^+
&=x-x^+
=\bigl(x^-+\delta x^-\bigr)-\bigl(x^-+K(H\delta x^-+v)\bigr)\\
&=\delta x^--KH\delta x^--Kv
=(I-KH)\delta x^--Kv.
\end{aligned}
$$

先验误差经过矩阵 $I-KH$ 传到后验，测量噪声经过 $-K$ 传到后验。$\delta x^-$ 与 $v$ 独立，交叉协方差为零，所以后验协方差是两项各自传播后再相加：

$$
P^+=(I-KH)P(I-KH)^\top+KRK^\top.
$$

这叫 Joseph 形式。它对任意增益都成立，并且始终保持对称半正定。$K$ 取最优卡尔曼增益时，它可以收成更短的 $(I-KH)P$。实现使用的是这个化简式。

最优增益是

$$
K=PH^\top(HPH^\top+R)^{-1}.
$$

$P$ 和 $R$ 对称，所以

$$
K^\top=(HPH^\top+R)^{-1}HP.
$$

于是

$$
KHP=PH^\top(HPH^\top+R)^{-1}HP=PH^\top K^\top.
$$

$KHP$ 与 $PH^\top K^\top$ 是同一个对称矩阵。把 Joseph 形式乘开：

$$
\begin{aligned}
(I-KH)P(I-KH)^\top+KRK^\top
&=(P-KHP)(I-H^\top K^\top)+KRK^\top\\
&=P-PH^\top K^\top-KHP+KHPH^\top K^\top+KRK^\top.
\end{aligned}
$$

代入 $PH^\top K^\top=KHP$，中间两项合并成 $-2KHP$：

$$
P^+=P-2KHP+K(HPH^\top+R)K^\top.
$$

再看最后一项。由增益定义，

$$
K(HPH^\top+R)=PH^\top,
$$

因此

$$
K(HPH^\top+R)K^\top=PH^\top K^\top=KHP.
$$

代回去，$-2KHP+KHP=-KHP$，得到

$$
P^+=P-KHP=(I-KH)P.
$$

最优增益让 Joseph 形式里多出来的 $KRK^\top$ 与 $(I-KH)P(I-KH)^\top$ 的展开项互相抵消一部分，最后只留下 $(I-KH)P$。若增益不是最优的，就必须保留 Joseph 形式。

本仓库里 $G=KH$，所以

$$
P^+=(I-KH)P=(I-G)P.
$$

这就是第 6.6 节和源码使用的公式。它与信息矩阵的关系也一致：前面已经得到 $(I-G)P=M$，而 $M=(H^\top WH+P^{-1})^{-1}$ 正是后验协方差。

状态更新式里 $e_j$ 的系数也是 $I-G$。这两处出现同一个矩阵，是因为后验对先验的灵敏度就是 $I-KH$。先验挪动一个小量 $\delta$，新息跟着变 $H\delta$，后验的变化是

$$
\delta+K(-H\delta)=(I-KH)\delta=(I-G)\delta.
$$

均值更新里，$(I-G)$ 表示先验偏差 $e_j$ 经过测量修正后还剩多少。协方差更新里，同一个矩阵表示先验不确定性 $P$ 还剩多少。$e_j$ 是这一轮算出来的确定向量，$P$ 才是误差协方差；公式形状相同，对象不同。

源码在迭代停止后按第 6.6 节执行 `(I_STATE - G) * state_.cov`，对应 $P^+=(I-G)P$。迭代过程中保持 $P$ 不变，同一批观测只收缩一次协方差。

### 6.5 源码对应与 19 维间接修正

核心更新代码是：

```cpp
auto &&HTz = Hsub_T_R_inv * meas_vec;
H_T_H.block<6, 6>(0, 0) = Hsub_T_R_inv * Hsub;
MD(DIM_STATE, DIM_STATE) &&K_1 =
    (H_T_H.block<DIM_STATE, DIM_STATE>(0, 0) + state_.cov.block<DIM_STATE, DIM_STATE>(0, 0).inverse()).inverse();
G.block<DIM_STATE, 6>(0, 0) = K_1.block<DIM_STATE, 6>(0, 0) * H_T_H.block<6, 6>(0, 0);
auto vec = state_propagat - state_;
solution = K_1.block<DIM_STATE, 6>(0, 0) * HTz
         + vec.block<DIM_STATE, 1>(0, 0)
         - G.block<DIM_STATE, 6>(0, 0) * vec.block<6, 1>(0, 0);
state_ += solution;
```

对应关系是：

- `Hsub_T_R_inv` 即 $H_{\mathrm{sub}}^\top W$，形状为 $6\times N_{\mathrm{eff}}$。
- `HTz` 即 $H^\top W(-r)$，长度为 6。
- `K_1` 即 $M$。实现先算 $H^\top WH+P^{-1}$ 再求逆。
- `H_T_H` 只在左上 $6\times6$ 填入 $H_{\mathrm{sub}}^\top W H_{\mathrm{sub}}$，其余观测块为零。
- `G.block<19,6>(0,0) = K_1.block<19,6>(0,0) * H_T_H.block<6,6>(0,0)`。
- `vec = state_propagat - state_` 即 $e_j$。
- `solution = K_1.block<19,6> * HTz + vec - G.block<19,6> * vec.block<6>`。

把 `solution` 拆开，就是

$$
\delta x_j
=
M_{:,0:6}\,H^\top W(-r)
+
e_j-G_{:,0:6}\,e_{j,0:6}.
$$

因为 $H$ 只有前六列，$H^\top WH$ 只填左上 $6\times6$，$G$ 也只填前六列。先验差 `vec` 仍是完整 19 维：速度、零偏、重力如果已经偏离先验，回拉项会把它们拉回去。

虽然 `Hsub` 只有六列，$M$ 中的交叉项仍能让速度、零偏和重力得到修正。点面距离 $r=n^\top(Rq_I+p)+d$ 对速度、零偏、重力和曝光的直接导数为零。实现求的是完整 $19\times19$ 矩阵的逆：

$$
M=\left(
\begin{bmatrix}
H_{\mathrm{sub}}^\top W H_{\mathrm{sub}} & 0 \\
0 & 0
\end{bmatrix}
+P^{-1}
\right)^{-1}.
$$

IMU 传播后，$P$ 通常已有姿态–速度、速度–位置、零偏–姿态等交叉项。点面约束一旦修正了 $\delta\theta,\delta p$，交叉协方差会把修正传到 $\delta v,\delta b_g,\delta b_a,\delta g$。

计算量也因此和点数解耦：先把 $N_{\mathrm{eff}}$ 个标量约束压成 $6\times6$ 信息块，再对固定的 19 维矩阵求逆。求逆矩阵的维度是 19，与点数无关。

### 6.6 收敛、重匹配与协方差更新

当旋转增量小于约 $0.01^\circ$ 且平移增量小于 $0.015\,\mathrm{cm}$ 时，本轮记为收敛：

```cpp
if ((rot_add.norm() * 57.3 < 0.01) && (t_add.norm() * 100 < 0.015)) { flg_EKF_converged = true; }
```

`rot_add.norm() * 57.3` 把弧度转成度，`t_add.norm() * 100` 把米转成厘米，因此平移阈值是 $0.015\,\mathrm{cm}=0.15\,\mathrm{mm}$。

`rematch_num` 从 0 开始。本轮收敛，或者“尚未重匹配且已经到达倒数第二轮”时，计数加一：

```cpp
if (flg_EKF_converged || ((rematch_num == 0) && (iterCount == (config_setting_.max_iterations_ - 2)))) { rematch_num++; }
```

停止条件是 `rematch_num >= 2`，或已经到达最大迭代次数的最后一轮。常见路径是：

1. 位姿增量足够小，记一次收敛，`rematch_num` 变为 1，本轮先不退出。
2. 下一轮用新位姿重新匹配并再更新一次。位姿变化后，最近平面也可能改变。
3. 再次收敛后 `rematch_num` 变为 2，停止。

若一直未收敛，倒数第二轮也会把 `rematch_num` 推到 1，最后一轮强制结束。这样至少会用更新后的位姿再关联一次平面。

停止时才更新协方差：

$$
P^+=(I-G)P.
$$

$G=KH$，所以上式就是第 6.4 节的卡尔曼协方差更新 $P^+=(I-KH)P$。Joseph 形式如何在最优增益下收成这一式，见第 6.4 节“为什么后验协方差是 $(I-G)P$”。

对应代码是

```cpp
state_.cov.block<DIM_STATE, DIM_STATE>(0, 0) =
    (I_STATE.block<DIM_STATE, DIM_STATE>(0, 0) - G.block<DIM_STATE, DIM_STATE>(0, 0))
    * state_.cov.block<DIM_STATE, DIM_STATE>(0, 0);
```

同一批点面约束只在停止时更新一次协方差。迭代过程中 $P$ 保持为预测协方差，每轮都用同一个 $P^{-1}$ 做先验约束，只更新名义状态。若每轮都按同一批观测收缩一次 $P$，同一观测会被重复计入，后验会过于自信。

第 6 节改的是状态。地图写回要等 `StateEstimation()` 返回、后验位姿确定之后，才在第 7 节进行。

## 7. 地图写回与发布

`StateEstimation()` 返回后，`handleLIO()` 把激光后验写回 `_state`，然后用**新位姿**重算所有降采样点的世界坐标和协方差，再调用 `UpdateVoxelMap()`。用于改正位姿的 `ptpl_list_` 只是匹配成功的子集；地图增量和交给视觉的 `_pv_list` 来自更大的 `pv_list_`。尚未与旧平面匹配的新区域也能逐渐建图。

写回时的协方差与首帧不同：测量项使用 `_state.rot_end * extR`，姿态杠杆臂使用 IMU 系叉乘矩阵。

`UpdateOctoTree()` 的规则是：

- 未初始化节点继续积累点，超过当前层阈值后调用 `init_octo_tree()`。
- 已判定为平面且仍允许更新的节点，新增点数超过 5 时用节点内全部临时点重新 `init_plane()`。
- 临时点数达到 `max_points_num` 后释放点并停止更新，已拟合平面仍可查询。
- 非平面节点把新点插入对应子节点；到达 `max_layer` 后按同样的“新增超过 5 再拟合”规则尝试更新。

若开启 `map_sliding_en`，移动距离达到 `sliding_thresh` 后，`mapSliding()` 删除以当前根体素为中心、各轴超出 `half_map_size` 的根体素。半宽单位是根体素个数。Avia 示例默认关闭滑窗。

发布发生在地图更新之后：

- `/aft_mapped_to_init` 和 TF `camera_init` $\to$ `aft_mapped` 使用激光后验的 `_state`。消息时间戳写的是 `ros::Time::now()`。
- `/path`、`/mavros/vision_pose/pose` 同样使用该后验。
- `dense_map_en` 为真时，`/cloud_registered` 发布去畸变后的稠密世界点；否则发布降采样点。`ONLY_LIO` 下点云带强度，不做 RGB 着色。
- 若启用 `evo/pose_output_en`，按 `时间 x y z qx qy qz qw` 追加轨迹，时间使用 `last_lio_update_time`。

`LIVO` 模式下，上述里程计在本周期视觉校正之前发布，因此不含本帧图像更新。

## 8. 参数对照

以下取值来自 Avia 示例。参数读取位置分别是 `LIVMapper::readParameters()` 和 `loadVoxelConfig()`。

- **模式与同步**：`img_en: 1`、`lidar_en: 1`、`imu_en: true` 时实际运行 `LIVO`。要跑本文主线的 `ONLY_LIO`，需要关闭图像。`imu_int_frame: 30` 控制初始化样本数。
- **点密度**：`blind: 0.8` 去掉近距离点，`point_filter_num: 1` 表示预处理几乎不抽点，`filter_size_surf: 0.1` 是当前帧降采样边长，单位米。
- **IMU 噪声**：`gyr_cov: 0.3`、`acc_cov: 0.5` 进入 $Q_k$。`gravity_est_en`、`ba_bg_est_en` 未在该 YAML 写出时，代码默认开启。
- **地图分辨率**：`voxel_size: 0.5` 是根体素边长，`max_layer: 2` 允许再细分两层，`layer_init_num: [5,5,5,5,5]` 是各层开始拟合平面的点数阈值，判断条件是点数大于该值。
- **观测可信度**：`dept_err: 0.02`、`beam_err: 0.05` 分别是测距误差（米）和角度误差（度）。`min_eigen_value: 0.0025` 用于判平面。`max_iterations: 5` 限制激光迭代次数。
- **外参**：`extrinsic_R` 为单位阵时，第 5.4 节中雷达系与 IMU 系杠杆臂的差别最小。更换传感器后应先核实外参方向和时间基准。

## 9. ONLY_LO

同时关闭图像和 IMU 时，`Process2()` 走 `Forward_without_imu()`。点云先按 `curvature` 排序。目标时刻取排序后末点时间。相邻两帧起点的时间差作为 $\Delta t$；第一帧固定用 $0.1\,\mathrm{s}$。

此时没有独立角速度状态，`bias_g` 槽位被当作恒定角速度 $\omega$。名义预测退化为

$$
R\leftarrow R\operatorname{Exp}(\omega\Delta t),\qquad
p\leftarrow p+v\Delta t.
$$

协方差传播只保留

$$
F_{\theta\theta}=\operatorname{Exp}(-\omega\Delta t),\qquad
F_{\theta,10:12}=I\Delta t,\qquad
F_{pv}=I\Delta t,
$$

过程噪声只注入 `bias_g` 槽位和速度：

$$
Q_{10:12}=\Sigma_g\Delta t^2,\qquad
Q_{vv}=\Sigma_a\Delta t^2.
$$

除 `L515` 外，还会按恒定角速度和恒定速度把各点补偿到末时刻。对相对末点提前 $\Delta t_j$ 的点：

$$
q_L'\approx\operatorname{Exp}(-\omega\Delta t_j)\,q_L-R^\top v\Delta t_j.
$$

这是无 IMU 时的近似去畸变，轨迹由恒速模型给出。之后 `LO` 与 `LIO` 一样进入 `handleLIO()`，平面匹配和迭代更新保持不变。长时间运行更依赖几何约束是否足够。
