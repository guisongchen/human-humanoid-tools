# hhtools Retarget 流程技术文档

> **项目**: human-humanoid-tools (hhtools)
> **版本**: 2026-07
> **概述**: 将人体动作捕捉数据（SMPL / BVH / GLB 等）重映射到人形机器人 URDF 的完整技术流程。

---

## 目录

1. [方案总览](#1-方案总览)
2. [核心数据结构](#2-核心数据结构)
3. [标定系统 (Calibration)](#3-标定系统-calibration)
4. [Backend A: Newton IK（mimic 模式）](#4-backend-a-newton-ikmimic-模式)
5. [Backend B: Interaction Mesh MPC/SQP（intermimic / meshmimic 模式）](#5-backend-b-interaction-mesh-mpcsqpintermimic--meshmimic-模式)
6. [Robot-to-Robot (R2R) 重映射](#6-robot-to-robot-r2r-重映射)
7. [机器人模型与配置体系](#7-机器人模型与配置体系)
8. [输出格式](#8-输出格式)
9. [CLI 与批量处理](#9-cli-与批量处理)
10. [算法来源与许可](#10-算法来源与许可)

---

## 1. 方案总览

hhtools 采用 **两套互补的 retarget 后端**，共享标定与缩放基础设施：

| 模式 | 场景 | 后端 | 求解器 | 模块 |
|------|------|------|--------|------|
| **mimic** | 纯人体骨架（跳舞、行走、LAFAN 等） | Newton IK | NVIDIA Warp GPU (LM) | `retarget/newton_basic/` |
| **intermimic** | 人体 + 刚性交互物体（OMOMO 等） | Laplacian + MPC/SQP | OSQP / L-BFGS-B | `retarget/interaction_mesh/` |
| **meshmimic** | 人体 + 地形高度场（跑酷障碍） | 同上 + 地形碰撞 | 同上 | `retarget/interaction_mesh/` |

**选择逻辑**：Web UI 根据动作是否携带 `objects` / `terrain` 自动推荐后端；CLI 通过 `--backend` 参数手动指定。

### 端到端数据流

```
原始输入                    统一中间表示              重映射输出
─────────                  ────────────              ──────────
BVH / GLB  ──┐
SMPL 参数序列    ──┼──►  Motion (NPZ)  ──►  RetargetedMotion  ──►  robot CSV / PKL
公开数据集目录   ──┘         │                      ▲
                            │                      │
                            ▼                      │
                     Web UI 可视化            calibration
                     (three.js)               + scaler
                                              + IK / SQP
```

**关键不变量**：

| 字段 | 约定 |
|------|------|
| `Motion.positions` | 米，世界坐标，`up_axis="Z"`，`forward="+X"` |
| `Motion.quaternions` | 全局四元数，**xyzw** 顺序 |
| 机器人 CSV | `time, root_x, root_y, root_z, root_qx, root_qy, root_qz, root_qw, dof_<j1>, …` |

---

## 2. 核心数据结构

### 2.1 Motion（统一动作表示）

```python
@dataclass
class Motion:
    name: str
    hierarchy: Hierarchy          # 骨骼拓扑
    positions: NDArray            # (F, B, 3) 全局关节位置
    quaternions: NDArray          # (F, B, 4) 全局关节朝向 (xyzw)
    framerate: float
    up_axis: UpAxis = "Z"
    source_format: SourceFormat   # "bvh" | "glb" | "smpl" | ...
    objects: list[SceneObject]    # 交互物体（intermimic）
    terrain: TerrainHeightfield   # 地形高度场（meshmimic）
```

### 2.2 RetargetedMotion（重映射输出）

```python
@dataclass
class RetargetedMotion:
    name: str
    joint_q: NDArray              # (F, 7+D) — root(xyz + quat_xyzw) + 驱动 DOF
    sample_rate: float
    dof_names: tuple[str, ...]
    root_coord_count: int = 7
    meta: dict
```

### 2.3 Skeleton（静止姿态）

```python
@dataclass
class Skeleton:
    hierarchy: Hierarchy
    reference_local_transforms: NDArray  # (B, 7) 局部静止变换
    up_axis: str = "Z"
    forward_axis: str = "X"
```

---

## 3. 标定系统 (Calibration)

### 3.1 设计哲学

**最小持久化状态 + 每次新鲜推导**：标定 YAML 只存储关节角度，所有缩放/偏移参数在每次 retarget 时从 URDF 实时推导（<1 ms），确保 URDF 编辑立即生效。

### 3.2 标定流程

```
┌─────────────────────────────────────────────────────────────────┐
│  一次性标定（per robot × per reference format）                    │
│                                                                 │
│  1. 用户在 Web UI 中调整机器人关节，匹配参考 T-pose               │
│  2. save_calibration() → retarget_calibration_<ref>.yaml         │
│     存储: robot, reference, calibrated_joint_q                   │
└─────────────────────────────────────────────────────────────────┘
```

### 3.3 参数推导算法 (`derive_calibration_params`)

给定标定的关节角度和 URDF：

1. **机器人 FK**：在 `calibrated_joint_q` 处运行前向运动学，提取每个 URDF link 的世界变换
2. **加载人体参考姿态**（如 SMPL T-pose）
3. **对每个 ik_map 中的规范关节**：
   - `robot_disp = robot_link_pos − robot_root_pos`
   - `human_disp = ref_joint_pos − ref_root_pos`
   - **Scale** = `‖robot_disp‖ / ‖human_disp‖`（人体测量学尺寸比）
   - **Orientation offset** = 标定姿态下 link 的世界四元数
   - **Translation offset** = 标量缩放后的残差，在 link 局部坐标系中表达

### 3.4 ScalerConfig 构建 (`build_scaler_config_soma_style`)

1. 调用 `derive_calibration_params` 获取机器人侧几何
2. 通过 yaw 保持四元数对齐源骨架到机器人身体朝向
3. 对每个源骨骼计算：
   - `scale[j]`：来自标定规范关节的推导缩放
   - `q_offset[j] = conj(q_src_aligned[j]) · q_rest_target[j]`
   - `t_offset[j]`：闭合位置间隙
4. 向未映射的后代骨骼传播缩放
5. 计算 `root_z_offset`：对齐缩放后的骨盆高度与机器人骨盆高度

### 3.5 支持的参考格式

| Reference | 来源 | 关节数 |
|-----------|------|--------|
| `smpl` | SMPL 引擎前向（或硬编码 T-pose 回退） | 17 |
| `smplx` | SMPL-X 引擎 | 22+ |
| `gvhmr` | 同 SMPL | 17 |
| `lafan_bvh` | 内置 `lafan_zero_frame0.bvh` 第 0 帧 | 17 |
| `mocap_bvh` | 内置 `mocap_zero_frame0.bvh` | 17 |
| `soma_bvh` | 内置 `soma_zero_frame0.bvh` | 17 |
| `xsens_mocap` | 内置 Xsens 站立姿态 BVH | 17 |
| `glb` | **逐片段**：从第 0 帧提取骨架 | 完整 |

### 3.6 标定文件发现

```
retarget_calibration_<ref>.yaml   ← 首选
retarget_calibration.yaml         ← 旧版回退
```

---

## 4. Backend A: Newton IK（mimic 模式）

> 改编自 NVIDIA [SOMA-Retargeter](https://github.com/NVlabs/SOMA-Retargeter)（Apache-2.0）

### 4.1 管线总览

```
Motion (F frames, B bones)
  │
  ├─① HumanToRobotScaler ──────────► (F, M, 7) 效应器目标
  │     • 逐关节缩放（身高比修正）
  │     • 根锚定位移缩放
  │     • 四元数偏移 (q_out = q_src · q_offset)
  │     • 身体朝向预旋转 (source_body_quat)
  │     • 轨迹缩放 + root_z_offset
  │
  ├─② FeetStabilizer (可选) ───────► (F, M, 7) 约束后目标
  │     • 落脚锁定（水平位置固定）
  │     • 最小横向间距
  │     • 地面接触强制
  │     • 手部地面接触（俯卧撑/趴下）
  │     • 身体地面间隙
  │     • 修正平滑（速率限制）
  │
  ├─③ 规范关节名映射 + 朝向对齐
  │     • auto_source_to_canonical（源骨骼名 → 规范名）
  │     • 逐帧 yaw 推导（纯位置数据）
  │
  ├─④ Newton IK 求解器 (逐帧) ────► (F, 7+D) joint_q
  │     • IKObjectivePosition（位置跟踪）
  │     • IKObjectiveRotation（朝向跟踪）
  │     • IKObjectiveJointLimit（硬关节限位）
  │     • IKSmoothJointFilter（软中点拉拽）
  │     • IKObjectiveGroundCollision（胶囊体 vs 地面）
  │     • CUDA Graph 捕获/重放
  │     • 前帧暖启动
  │
  ├─⑤ 后处理 ─────────────────────► 清洁 joint_q
  │     • JointLimitClamper（硬裁剪到 URDF 限位）
  │     • 脚高夹钳（防浮空、防穿透）
  │     • Clip Floor Snap（全局 root-Z 平移）
  │     • 速度速率限制器（SLERP 根 + DOF delta 裁剪）
  │
  └─⑥ 输出 ──────────────────────► RetargetedMotion
```

### 4.2 Scaler（人体 → 机器人尺度）

`HumanToRobotScaler` 是纯 NumPy 的 Stage-1 模块：

```python
# scale_anchor == "root"（默认，SOMA 兼容）:
scaled_root_t = root_pos × scale[root]
geo_scaled = (joint_pos - root_pos) × scale[joint]
t_out = geo_scaled + scaled_root_t + rotate(q_out, t_offset)
q_out = normalize(q_src · q_offset)

# 轨迹修正:
t_out += (root_disp_from_frame0) × (trajectory_scale - current_root_scale)

# 垂直偏移（所有关节）:
t_out[:, :, up_axis] += effective_root_z_offset
```

**运行时身高修正**：`effective_scale[j] = scale[j] × (actual_height / assumption_height)`

### 4.3 Newton IK 求解

基于 [Newton Physics](https://github.com/newton-physics/newton) + [NVIDIA Warp](https://github.com/NVIDIA/warp)：

**优化目标**（加权残差平方和）：

```
min_q  Σ_i  w_pos_i × ‖FK_pos(link_i, q) - target_pos_i‖²
     + Σ_i  w_rot_i × ‖FK_rot(link_i, q) ⊖ target_rot_i‖²
     + w_jl × Σ_d  hinge(q_d, lower_d, upper_d)²
     + w_sjf × Σ_d  mask_d × (q_d - mid_d) × smoother(q_d)²
     + w_gc × Σ_b  max(0, floor + margin - capsule_min_z_b)²
```

**求解方式**：Levenberg-Marquardt，解析 Jacobian，`λ_initial = 0.1`，前帧暖启动。

**为何快**：单帧 IK 问题规模小（~20 DOF、~14 效应器），GPU 批处理 + CUDA Graph 使 30s 级片段可在数秒内完成。

### 4.4 IKSmoothJointFilter（软正则化）

```
residual[dof] = (q - midpoint) × smoother(error) × weight × mask
smoother(x) = 1 - exp(-(|x|^6.5))   # 限位附近平滑上升
```

- 与硬限位 `IKObjectiveJointLimit` 不同，此项目标在**全范围**内生效
- 为冗余 DOF（肩 yaw、髋 yaw）提供稳定偏好姿态
- `smooth_joint_filter_masks` 允许逐 link 选择性正则化

### 4.5 FeetStabilizer（预 IK 约束链）

按序执行：

1. **落脚锁定** — 脚速度 < 阈值且高度 < 边距时锁定水平位置
2. **最小横向间距** — 推开左右脚对维持最小间隙
3. **地面接触** — 脚浮空时整体下移效应器
4. **手部地面接触** — 下拉躯干/肩使手能触地（俯卧撑）
5. **平滑** — 速率限制逐效应器修正增量
6. **身体地面间隙** — 探测关节穿透地面时整体抬升

### 4.6 后处理步骤

| 步骤 | 作用 |
|------|------|
| JointLimitClamper | 硬 `np.clip` 到 URDF 关节限位 |
| Foot Height Clamps | 防穿透（脚踝低于地面则抬升 root）、防浮空 |
| Clip Floor Snap | 全片段最小脚底 = 0 的全局 Z 平移 |
| Velocity Rate Limiter | SLERP 裁剪根旋转 + DOF delta 裁剪 |

### 4.7 关键配置参数 (`PipelineConfig`)

| 参数 | 默认值 | 作用 |
|------|--------|------|
| `ik_iterations` | 24 | 每帧 LM 迭代次数 |
| `joint_limit_weight` | 10.0 | 硬限位铰链惩罚 |
| `smooth_joint_filter_weight` | 5.5 | 软中点拉拽（零空间正则化） |
| `max_joint_velocity` | 0.0 (关) | 后 IK DOF 速率限制 (rad/s) |
| `apply_feet_stabilizer` | False | 启用预 IK 脚约束 |
| `ground_collision_weight` | 0.0 | 胶囊体 vs 地面惩罚 |
| `post_ik_foot_clamps` | True | 逐帧脚高修正 |
| `clip_floor_snap` | True | 全局 root-Z 地面对齐 |
| `ik_use_cuda_graph` | True | CUDA Graph 捕获/重放 |

---

## 5. Backend B: Interaction Mesh MPC/SQP（intermimic / meshmimic 模式）

> 参考 [holosoma](https://github.com/NVIDIA-Omniverse/holosoma) interaction-mesh retargeting（Apache-2.0）

### 5.1 为何需要第二套引擎

纯 IK 只跟踪骨架效应器，**无法保证**：
- 人体与交互物体之间的相对空间关系（搬箱子、推椅子）
- 脚/手与地形的非穿透约束（跑酷越障）

交互网格后端把人体关节、物体采样点、地形采样点拼成一张 **Delaunay 四面体网格**，用拉普拉斯坐标保持局部几何关系，再用 SQP 在 MuJoCo 关节空间中求解。

### 5.2 管线总览

```
Motion + objects/terrain
  │
  ├─① 均匀缩放 (robot_height / human_height)
  │     保持人体比例，减去脚底 z_min 做地面归一化
  ▼
ScaledMotionScene
  │
  ├─② 关节映射解析
  │     源骨骼 → 规范名 → 机器人 link (ik_map)
  ▼
(source_indices, robot_links, canonical_names)
  │
  ├─③ MuJoCo 场景构建
  │     URDF → MJCF + 注入 freejoint（浮动基座）
  ▼
MujocoScene
  │
  ├─④ 接触感知 MPC 点
  │     碰撞几何派生接触顶点（脚趾/脚跟/指尖）
  ▼
List[RobotMpcPoint]
  │
  ├─⑤ 预计算目标拉普拉斯坐标
  │     中间帧 Delaunay 剖分 → 共享邻接 → 逐帧 δ*
  ▼
List[FrameLaplacianTarget]
  │
  ├─⑥ 碰撞场景构建
  │     启用地形 hfield + 地面 + 碰撞几何
  ▼
Collision MjModel
  │
  ├─⑦ MPC-SQP 逐帧求解 (iterate_mpc_rti)
  │     ┌─ 构造二次子问题
  │     │   目标: 位置跟踪 + 平滑 + home-pose
  │     │   约束: 关节盒 + 非穿透(OSQP) + 脚粘附
  │     └─ MuJoCo FK + Jacobian 线性化
  ▼
(F, 7+D) qpos trajectory
  │
  ├─⑧ 后处理
  │     脚横向夹钳 + 因果低通平滑 + 地形 Z-snap
  ▼
RetargetedMotion
```

### 5.3 拉普拉斯交互网格

对每帧 f：

1. 取缩放后的人体关节位置 {h_i}
2. 对交互物体/地形采样 {o_j}，拼成顶点集 V_f
3. 以中间帧为 pivot 做 Delaunay 四面体剖分，得到**共享邻接表**
4. 计算目标拉普拉斯坐标 δ*_f = L · V_f（umbrella 权重）

求解时，机器人对应 body 上的点通过 MuJoCo Jacobian J_V 线性化：

```
J_L = kron(L, I₃) · J_V
min_dq ‖ J_L · dq - (δ* - δ₀) ‖²
```

**关键设计**：共享邻接（中间帧一次剖分）确保目标平滑变化；逐帧重新剖分会翻转邻域导致 δq 尖峰。

### 5.4 SQP/MPC 子问题

**外层结构** (`iterate_mpc_rti`)：
- `mpc_horizon=1`（默认）：逐帧 SQP，前帧暖启动
- `horizon>1`：滑动窗口 Gauss-Seidel 迭代

**内层 SQP** (`sqp_step_laplacian`)，每次迭代：

1. `mj_forward` 计算当前机器人点位置
2. 组装当前顶点 + 固定邻接上的 Laplacian 矩阵 L
3. 构建 Jacobian：`J_V = [J_robot; 0]`，`J_L = kron(L, I₃) · J_V`
4. **目标组装**（所有项对 δq 二次）：
   - **位置跟踪**：`pw · Σ‖pos_robot_i − target_i‖²`（主驱动，weight=200）
   - **时间平滑**：`sw · ‖q_new − q_prev‖²`（weight=24）
   - **Home-pose Tikhonov**：`hw · ‖q − q_home‖²`（消除零空间漂移）
   - **Laplacian 形状**：`lw · ‖J_L δq − (δ* − δ₀)‖²`（默认 weight=0）
5. **盒信任域 + 关节限位**：`|δq| ≤ step_size`
6. **约束**：
   - 硬非穿透行（MuJoCo 有符号距离）
   - 硬脚粘附 XY 行
   - 根朝向锁定到源骨盆四元数
7. **求解**：OSQP（有不等式）或 L-BFGS-B（纯盒约束）
8. 更新 `q += δq`，重复

### 5.5 碰撞与非穿透

- **碰撞模型**：启用凸包碰撞 + 地面 + 地形 hfield
- **非穿透约束**：对每个 robot↔scene geom 对（距离 < 5cm），`mj_geomDistance` 提供有符号距离 φ 和见证点；解析 Jacobian `n̂ᵀ(J_p1 − J_p2)·T` 形成硬行 `J·δq ≥ −φ − tol`
- **行去重**：每 body 最多保留 4 对最深行，消除 hfield 单元边界抖动

### 5.6 地形高度场

- **光栅化**：OBJ → `TerrainHeightfield`（规则网格，max-Z，重心坐标评估）
- **作为 Laplacian 锚点**：~96 个地形表面采样点注入为静态顶点，编码人体关节**相对于地形**的位置
- **作为碰撞几何**：编译为 MuJoCo 原生 `<hfield>`
- **Z-snap**：MPC 后全局 root-Z 平移使最小脚↔地形间隙 = 0

### 5.7 关键配置参数 (`InteractionMeshPipelineConfig`)

| 参数 | 默认值 | 作用 |
|------|--------|------|
| `mpc_horizon` | 1 | MPC 窗口长度 |
| `position_weight` | 200.0 | 绝对位置跟踪（主驱动） |
| `smooth_weight` | 24.0 | 时间平滑 |
| `laplacian_weight` | 0.0 | 形状保持（默认禁用） |
| `home_pose_weight` | 1.0 | Home-pose Tikhonov |
| `sqp_step_size` | 0.2 | L∞ 信任域 |
| `sqp_inner_iters` | 3 | 每帧 SQP 内迭代 |
| `enable_collision` | True | 碰撞开关 |
| `collision_threshold` | 0.05 m | 约束激活距离 |
| `activate_foot_sticking` | True | 硬脚 XY 固定 |
| `lock_root_orientation_to_source` | True | 锁定根朝向到源 |
| `terrain_surface_samples` | 96 | 地形锚点顶点数 |

### 5.8 两套后端对比

| | Newton IK | MPC/SQP |
|---|-----------|---------|
| 输入 | 骨架效应器目标 | 人体 + 物体/地形顶点 |
| 约束 | 关节限位 + 脚稳定 | 拉普拉斯 + 碰撞 + 接触 |
| 速度 | 极快（GPU IK graph） | 较慢（逐帧 SQP + MuJoCo FK） |
| 适用 | mimic（平地动作） | intermimic / meshmimic（交互/地形） |
| 依赖 | NVIDIA Warp + Newton | MuJoCo + OSQP |

---

## 6. Robot-to-Robot (R2R) 重映射

### 6.1 用途

将**已有机器人轨迹**（如 Unitree G1 导出）重映射到**另一个**机器人。

### 6.2 数据流

```
Source robot CSV/PKL/NPZ
    → load_source_trajectory()
    → source_trajectory_to_motion()     # 逐帧 FK → 规范关键点 → Motion
    → build_source_reference_pose()     # 零位 FK → HumanReferencePose
    → _build_scaler_config()            # 以源机器人为"参考"的标定数学
    → retarget_robot_to_robot()         # Newton IK 或 Interaction Mesh
    → RetargetedMotion
```

### 6.3 标定

- 独立 YAML：`r2r_calibration_<source>.yaml`
- 目标机器人对源机器人静止姿态做一次标定
- 源 FK 零位充当"参考骨架"

---

## 7. 机器人模型与配置体系

### 7.1 URDF 加载流程

```
load_robot(preset) → URDFRobotModel
  1. 验证 URDF 存在
  2. 解析 mesh 搜索路径
  3. yourdfpy 解析 URDF
  4. 收集 links, joints, base_link, actuated_joints
  5. 编译 MJCF (mujoco.MjModel)
  6. 打包为 URDFRobotModel
```

### 7.2 robot.yaml 配置结构

```yaml
name: unitree_g1__g1_29dof
urdf: g1_29dof.urdf

ik_map:                          # 规范人体关节 → URDF link
  hips: pelvis_link
  left_hip: left_hip_roll_link
  left_knee: left_knee_link
  left_ankle: left_ankle_link
  # ...

weights:                         # IK 优先级
  left_ankle:
    t_weight: 1.0               # 位置权重
    r_weight: 0.5               # 朝向权重

smooth_joint_filter_masks:       # 软正则化掩码 [0,1]
  left_shoulder_roll_link: 0.1  # 低值 = 更大自由度
  left_hip_yaw_link: 1.0       # 高值 = 强正则化

dof_order:                       # CSV 导出关节顺序
  - left_hip_pitch_joint
  - left_hip_roll_joint
  # ...

retarget:
  joint_scale_multipliers:       # 手动比例微调
    left_shoulder: 0.5
  apply_feet_stabilizer: true
  feet_stabilizer:
    ground_contact_z: 0.02
  references:
    lafan_bvh:
      scaler_config: bundled_lafan.yaml
```

### 7.3 ik_map 自动推断

`robot/kinematics.py` 提供拓扑优先的 `ik_map` 推断：
- 基于 URDF 树结构 + token 匹配 + 深度排序
- 选择远端肢体端点（腕、肘、肩、踝、膝、髋）+ 躯干（髋、胸、颈、头）
- 自动验证侧一致性、深度排序、重复槽位

---

## 8. 输出格式

### 8.1 机器人 CSV

```csv
time,root_x,root_y,root_z,root_qx,root_qy,root_qz,root_qw,dof_left_hip_pitch,...
0.000,0.012,0.003,0.742,0.001,0.002,0.003,1.000,-0.12,...
0.033,0.015,0.004,0.741,0.001,0.002,0.004,1.000,-0.11,...
```

### 8.2 导出 Bundle

Web UI / 批量脚本导出：
- `<clip>/<clip>.csv` — 机器人轨迹
- 地形/物体 sidecar（机器人坐标系）
- 可选 PKL 格式

---

## 9. CLI 与批量处理

### 9.1 单片段 CLI

```bash
# Newton IK（平地 / AMASS 风格 NPZ）
uv run hhtools retarget run path/to/clip.npz \
  --robot unitree_g1__g1_29dof -o /tmp/out.csv \
  --calibration-reference smpl --limit-frames 30

# Interaction-mesh（OMOMO / 地形片段）
uv run hhtools retarget interaction-mesh run path/to/clip.pkl \
  --robot unitree_g1__g1_29dof -o /tmp/out_im.csv \
  --calibration-reference smpl --limit-frames 30
```

### 9.2 大批量离线处理

```bash
# mimic（平地动捕 → Newton IK）
python scripts/batch_mimic_retarget.py \
  --robot rp1 --dataset amass \
  --in /path/to/AMASS --out /path/to/AMASS_rp1 \
  --skip-existing --limit 5

# intermimic（人体-物体交互）
python scripts/batch_intermimic_retarget.py \
  --robot rp1 --dataset omomo \
  --in /path/to/OMOMO --out /path/to/OMOMO_rp1 \
  --skip-existing

# meshmimic（地形跑酷）
python scripts/batch_meshmimic_retarget.py \
  --robot rp1 --dataset parc_ms \
  --in /path/to/parc_ms --out /path/to/parc_ms_rp1 \
  --skip-existing --failure-log failures.jsonl

# robot→robot
python scripts/batch_r2r_retarget.py \
  --source-robot rp1 --target-robot unitree_g1__g1_29dof \
  --in /path/to/rp1_exports --out /path/to/g1_from_rp1 \
  --profile auto --skip-existing
```

### 9.3 批量处理特性

- **子进程隔离**：每个片段独立进程，原生崩溃不影响整批
- **可恢复**：`--skip-existing` 跳过已完成片段
- **失败日志**：`--failure-log failures.jsonl` 记录失败原因
- **帧数限制**：`--limit-frames` 用于冒烟测试
- **时间窗口**：`--t-start` / `--t-end` 导出子片段

### 9.4 数据集 → 参考格式映射

| 数据集 | 默认参考 |
|--------|----------|
| amass | smpl |
| motion_x | smplx |
| lafan | lafan_bvh |
| omomo | smplx |
| parc_ms | smpl |
| meshmimic_holosoma | smplx |
| gvhmr | gvhmr |
| phuma | smpl |
| glb | glb |

---

## 10. 算法来源与许可

| 上游 | 许可 | 本仓库使用 |
|------|------|-----------|
| [SOMA-Retargeter](https://github.com/NVlabs/SOMA-Retargeter) | Apache-2.0 | Newton IK 管线、Scaler、FeetStabilizer |
| [holosoma](https://github.com/NVIDIA-Omniverse/holosoma) | Apache-2.0 | 拉普拉斯交互网格、MPC/SQP 公式 |
| [Newton](https://github.com/newton-physics/newton) | Apache-2.0 | IK 求解器 |
| [NVIDIA Warp](https://github.com/NVIDIA/warp) | Apache-2.0 | GPU 加速 |
| [MuJoCo](https://github.com/google-deepmind/mujoco) | Apache-2.0 | 交互场景 FK / 碰撞 |
| [smplx](https://github.com/vchoutas/smplx) | Apache-2.0 | SMPL 前向 |

---

## 附录 A: 模块索引

```
hhtools/retarget/
├── __init__.py                    # 懒加载调度
├── calibration/
│   ├── calibration.py             # 标定核心逻辑
│   └── reference.py               # 人体参考姿态
├── newton_basic/
│   ├── pipeline.py                # Newton IK 编排器
│   ├── config.py                  # ScalerConfig / FeetStabilizerConfig
│   ├── scaler.py                  # HumanToRobotScaler
│   ├── robot_model.py             # Newton 模型构建
│   ├── ik_objectives.py           # IKSmoothJointFilter
│   ├── ik_collision_objective.py  # 地面碰撞目标
│   ├── feet_stabilizer.py         # 预 IK 脚约束
│   ├── rest_pose.py               # 源静止姿态提取
│   ├── human_aliases.py           # 关节名翻译
│   ├── heading_align.py           # 朝向反旋转
│   ├── joint_limit_clamper.py     # 硬 DOF 限位裁剪
│   ├── ground_collision_bodies.py # 胶囊体定义
│   ├── batch_limits.py            # GPU 批大小守卫
│   └── _warp_config.py            # Warp 缓存配置
├── interaction_mesh/
│   ├── pipeline.py                # MPC/SQP 编排器
│   ├── config.py                  # InteractionMeshPipelineConfig
│   ├── mpc_loop.py                # MPC 循环 + SQP 步骤
│   ├── qp_step.py                 # QP 原语（OSQP / L-BFGS-B）
│   ├── mujoco_scene.py            # MuJoCo 场景构建
│   ├── mujoco_jacobians.py        # Jacobian 工具
│   ├── contact_points.py          # 接触点派生
│   ├── laplacian_geometry.py      # Delaunay + Laplacian
│   ├── collision.py               # 非穿透约束
│   ├── motion_bridge.py           # 缩放运动场景
│   └── heightfield.py             # 地形光栅化
├── robot_to_robot.py              # R2R 重映射
├── retarget_result.py             # RetargetedMotion
└── clip_ground_snap.py            # 全局地面对齐

hhtools/robot/
├── base.py                        # RobotPreset / RobotModel
├── loader.py                      # URDF 加载 + MJCF 编译
├── kinematics.py                  # ik_map 推断与验证
├── retarget_profile.py            # 逐机器人管线配置
├── dof_schema.py                  # CSV 列头
├── joint_scales.py                # 缩放推断与覆盖
├── registry.py                    # preset 扫描
└── scaffold.py                    # URDF → robot.yaml 生成
```

---

## 附录 B: 设计决策摘要

1. **最小持久化**：标定只存关节角度，缩放/偏移每次实时推导 → URDF 编辑零延迟生效
2. **URDF 优先于 MJCF**：MuJoCo 导入器会焊接根（破坏浮动基座）并折叠固定关节子节点
3. **CUDA Graph**：IK 求解器步骤一次捕获、逐帧重放 → 消除 kernel 启动开销
4. **共享 Delaunay 拓扑**：中间帧一次剖分 → 避免逐帧邻域翻转导致的 δq 尖峰
5. **Laplacian weight=0**：位置代价 + 平滑在人体/机器人比例不匹配时跟踪更好
6. **硬非穿透约束**：软惩罚让浮动基座"穿越"地形；只有硬不等式才能迫使脚弯曲
7. **子进程批量隔离**：原生 CUDA/MuJoCo 崩溃不中断整批处理
