# PRD: Understudy — 人体→人形机器人动作重定向系统（从零重建）

> **项目代号**: Understudy（替角演员 —— 机器人逐帧复刻人体"主角"的动作）
> **文档类型**: Product Requirements Document
> **版本**: v1.0
> **日期**: 2026-08-01
> **状态**: Draft
> **参考**: `docs/retarget_pipeline.md`（hhtools 现有实现技术文档）

---

## 1. 背景与动机

hhtools 已实现一套完整的人体动作捕捉数据（SMPL / BVH / GLB）到人形机器人 URDF 的重定向流程，包含两套互补后端（Newton IK 与 Interaction Mesh MPC/SQP）、标定系统、批量处理与多机器人配置体系。

**Understudy** 项目的目标是从零重建该系统。命名寓意：动捕演员是台上的"主角"，机器人是台下逐帧复刻其动作的"替角"（understudy）——这正是 retargeting 的本质。包名为 `understudy`，CLI 命令为 `understudy`，两套后端对应子模块 `understudy.ik`（mimic）与 `understudy.mpc`（intermimic / meshmimic）。重建达到以下目的：

1. 获得一个结构清晰、可测试、可独立演进的干净实现；
2. 将 hhtools 演进过程中沉淀的设计决策（见 §6）作为**初始需求**而非事后补丁；
3. 通过分阶段里程碑交付，使每个阶段都有独立可用价值。

## 2. 目标与非目标

### 2.1 目标（Goals）

| # | 目标 | 验收标准 |
|---|------|---------|
| G1 | 统一动作中间表示，支持 BVH / SMPL NPZ 输入 | 任意来源加载后可过 `validate_motion()` 断言 |
| G2 | 标定系统：per robot × per reference，最小持久化 | URDF 编辑后无需重新标定即生效 |
| G3 | mimic 后端：平地动作重定向（CPU 先行，GPU 后置） | LAFAN 走路片段脚不滑、不穿地、关节不超限 |
| G4 | CLI + 可恢复批量处理 | 100 片段批跑，单片段崩溃不中断整批 |
| G5 | interaction mesh 后端：人机交互 + 地形 | OMOMO 搬箱子片段保持人机相对位置；跑酷片段脚不穿地形 |
| G6 | 黄金回归集 + CI | 每个里程碑输出误差范数进入 CI，数值漂移可被发现 |

### 2.2 非目标（Non-Goals）

- **交互式 Web UI**：首版不做。标定通过自动求解（FR-24）+ YAML 手写 + 静态渲染验证（FR-25）完成；交互式 UI 推迟到 M4，且有明确触发条件（见 §4.2 FR-23）。
- **GPU 加速（Warp / CUDA Graph）**：属于性能优化而非正确性来源，推迟到 CPU 版回归基准确立之后。
- **多机器人广度**：首版只保证 1 个参考机器人（如 Unitree G1 29DOF）全链路跑通；配置体系设计上兼容多机器人，但不追求覆盖。
- **R2R（robot-to-robot）重映射**：作为 M4 可选增量，不阻塞主流程。
- **实时/在线重定向**：仅离线批处理。

## 3. 用户与使用场景

| 角色 | 场景 |
|------|------|
| 机器人学习研究员 | 将 AMASS / LAFAN 等公开动捕数据集批量转成目标机器人轨迹，用于模仿学习训练 |
| 机器人工程师 | 为新机器人（新 URDF）快速建立标定与重定向配置 |
| 算法开发者 | 在清晰模块化代码基上替换/实验新的求解器或约束 |

## 4. 功能需求

### 4.1 需求总览（按优先级）

| ID | 需求 | 优先级 | 里程碑 |
|----|------|--------|--------|
| FR-1 | 统一 `Motion` 数据结构与不变量校验 | P0 | M0 |
| FR-2 | BVH 加载器 | P0 | M0 |
| FR-3 | SMPL NPZ 加载器 | P0 | M0 |
| FR-4 | URDF 机器人模型加载（yourdfpy FK 为主，MJCF 为派生） | P0 | M0 |
| FR-5 | 标定系统（最小持久化 + 实时参数推导） | P0 | M0 |
| FR-6 | Scaler（人体→机器人尺度变换，SOMA 风格） | P0 | M1 |
| FR-7 | 逐帧 IK 求解器（CPU，LM 或 L-BFGS-B） | P0 | M1 |
| FR-8 | FeetStabilizer（IK 预约束链） | P0 | M1 |
| FR-9 | IK 后处理（限位裁剪 / 脚高夹钳 / floor snap / 速率限制） | P0 | M1 |
| FR-10 | 机器人 CSV 输出 | P0 | M1 |
| FR-11 | 单片段 CLI | P0 | M2 |
| FR-12 | 批量处理（子进程隔离、skip-existing、failure-log） | P0 | M2 |
| FR-13 | 黄金回归集 + CI 集成 | P0 | M2 |
| FR-14 | MuJoCo 场景构建（freejoint 注入） | P1 | M3 |
| FR-15 | MPC/SQP 逐帧求解（OSQP 硬约束） | P1 | M3 |
| FR-16 | 碰撞非穿透约束（硬不等式） | P1 | M3 |
| FR-17 | 交互物体支持（intermimic） | P1 | M3 |
| FR-18 | 地形高度场支持（meshmimic） | P1 | M3 |
| FR-19 | Laplacian 交互网格项（默认关闭） | P2 | M3 |
| FR-20 | ik_map 自动推断 | P2 | M4 |
| FR-21 | GPU IK 后端（Warp + CUDA Graph） | P2 | M4 |
| FR-22 | R2R 重映射 | P2 | M4 |
| FR-23 | 可视化标定工具（交互式 Web UI） | P2 | M4（触发条件见 §4.2 FR-23） |
| FR-24 | 自动标定求解器（calibration-as-IK） | P0 | M0 |
| FR-25 | 标定静态渲染验证（三视角 PNG） | P0 | M0 |
| FR-26 | 标定数值校验（方向余弦残差，CI 断言） | P0 | M0 |

### 4.2 关键功能详述

#### FR-1 统一 `Motion` 表示

```python
@dataclass
class Motion:
    name: str
    hierarchy: Hierarchy          # 骨骼拓扑
    positions: NDArray            # (F, B, 3) 全局关节位置，米
    quaternions: NDArray          # (F, B, 4) 全局四元数，xyzw
    framerate: float
    up_axis: str = "Z"            # 固定 Z-up, +X forward
    source_format: str            # "bvh" | "smpl" | "glb" | ...
    objects: list[SceneObject]    # 交互物体（M3）
    terrain: TerrainHeightfield   # 地形（M3）
```

**验收**：`validate_motion()` 校验单位、轴向、四元数顺序、数组形状；所有加载器出口强制调用。这些约定一经冻结不得变更（下游全部依赖）。

#### FR-5 标定系统

- YAML 只持久化 `calibrated_joint_q`（机器人关节角度），**不存推导结果**；
- 每次 retarget 时从 URDF 实时推导 scale / orientation offset / translation offset（<1 ms）；
- 推导算法（SOMA 风格）：
  - 机器人 FK @ `calibrated_joint_q` → 各 link 世界变换；
  - 加载人体参考姿态（T-pose）；
  - 逐规范关节：`scale = ‖robot_disp‖ / ‖human_disp‖`，offset 在标定姿态下求取并表达于局部系；
  - 缩放向未映射后代骨骼传播；计算 `root_z_offset` 对齐骨盆高度。

**验收**：修改 URDF（如调整 link 长度）后无需重新标定，下次 retarget 自动生效。

#### FR-7 CPU IK 求解器

目标函数（加权残差平方和，逐帧）：

```
min_q  Σ w_pos·‖FK_pos(link) − target_pos‖²
     + Σ w_rot·‖FK_rot(link) ⊖ target_rot‖²
     + w_jl·Σ hinge(q, lower, upper)²
     + w_sjf·Σ mask·(q − mid)·smoother(q)²
```

- 求解器：LM 或 L-BFGS-B，解析/自动 Jacobian；
- **前帧暖启动**：逐帧求解必须设计为有状态迭代器（初值 = 前帧解）；
- 默认参数沿用 hhtools：`ik_iterations=24, joint_limit_weight=10, smooth_joint_filter_weight=5.5`。

**验收**：静止 T-pose 输入 → 输出 ≈ 静止关节角，残差 ≈ 0。CPU 版作为后续 GPU 版的 golden reference，**不允许跳过**。

#### FR-8 FeetStabilizer（预约束，非后处理）

按序作用于 IK 输入的效应器目标：

1. 落脚锁定（脚速度 < 阈值且高度 < 边距 → 锁定水平位置）
2. 最小横向脚间距
3. 地面接触强制（脚浮空时整体下移）
4. 手部地面接触（俯卧撑/趴下）
5. 修正速率限制平滑
6. 身体地面间隙

**约束**：必须位于 IK **之前**作用于目标，而非 IK 之后修补关节角。

#### FR-12 批量处理

- 每片段独立**子进程**（原生崩溃不扩散）；
- `--skip-existing` 断点续跑；
- `--failure-log failures.jsonl` 记录失败片段与原因；
- `--limit-frames` 冒烟测试；`--t-start/--t-end` 子片段导出。

#### FR-15/16 MPC/SQP 与硬非穿透

- 逐帧 SQP（`mpc_horizon=1`，前帧暖启动）；
- 内层子问题：位置跟踪 (w=200) + 时间平滑 (w=24) + home-pose Tikhonov (w=1) + 可选 Laplacian (默认 w=0)；
- 盒信任域 `|δq| ≤ 0.2`，每帧 3 次内迭代；
- **碰撞约束必须是硬不等式**（OSQP 行 `J·δq ≥ −φ − tol`），软惩罚会导致浮动基座穿越地形——不接受软约束版本作为交付；
- 每 body 最多保留 4 对最深约束行去抖；
- 硬脚粘附 XY 行；根朝向锁定到源骨盆四元数。

#### FR-19 Laplacian 交互网格

- 人体关节 + 物体/地形采样点 → **中间帧一次 Delaunay 剖分，逐帧共享邻接**；
- `J_L = kron(L, I₃)·J_V`，目标 `‖J_L·δq − (δ* − δ₀)‖²`；
- 逐帧重新剖分会导致邻域翻转和 δq 尖峰——共享拓扑**写死，不做成可选项**；
- 默认 weight=0，位置项调通前不启用。

#### FR-24/25/26 免交互标定工作流（替代交互式 UI）

设计动机：标定是 per robot × per reference 一次的低频操作，且其本质是几何问题（机器人各肢体指向与参考姿态语义一致），可以被**求解**而非"手调"。M0 交付三步工作流：

1. **FR-24 自动标定求解器**：`understudy calibrate auto --robot <preset> --reference <ref>`
   - 将标定建模为 IK 问题：`min_q Σ_j ‖FK_link_j(q) − align(scale·ref_joint_j)‖²`，s.t. 关节限位；
   - 输出 `calibrated_joint_q` 初值写入标定 YAML；大多数人形机 T-pose 标定只涉及 ≤10 个 DOF，初值大概率即终值。
2. **FR-25 静态渲染验证**：`understudy calibrate render`
   - 一张 PNG，前/侧/顶三视角，机器人 FK 骨架与人体参考骨架叠加；一条命令、秒级迭代循环。
3. **FR-26 数值校验**：`validate_calibration()`
   - 输出逐关节方向余弦误差（机器人肢体方向 vs 参考肢体方向），超阈值报错，进 CI 断言。

#### FR-23 交互式标定 UI（M4，触发式启动）

交互式 Web UI 保持 M4 可选增量，**触发条件**（满足任一即提前启动）：

- 接入第 3 个及以上机器人（标定操作开始变频繁）；
- 支持 GLB per-clip 参考姿态（非标准姿态，数值校验不易确认方向语义）；
- 自动标定 + 静态渲染工作流在实际使用中失败 ≥2 次。

## 5. 技术架构

### 5.1 分层结构

```
输入层      loaders/      BVH / SMPL NPZ / GLB → Motion
中间表示    motion.py     Motion / Hierarchy / validate_motion()
标定层      calibration/  YAML (joint_q only) + derive_calibration_params()
机器人层    robot/        URDF 加载 (yourdfpy FK 主链路) / robot.yaml / ik_map
后端 A      ik/           Scaler → FeetStabilizer → IK → 后处理      (mimic)
后端 B      mpc/          ScaledScene → MuJoCo → SQP + 碰撞          (intermimic/meshmimic)
输出层      export/       robot CSV / PKL
接口层      cli/ + batch/ 单片段 CLI + 子进程隔离批量脚本
```

包结构为 `understudy.{loaders, motion, calibration, robot, ik, mpc, export, cli, batch}`；CLI 入口 `understudy retarget run`（mimic）与 `understudy retarget interaction-mesh run`（M3）。

### 5.2 依赖选型

| 组件 | 首版选型 | 备选/后置 |
|------|---------|----------|
| URDF 解析 + FK | yourdfpy | — |
| MJCF / Jacobian / 碰撞 | MuJoCo | — |
| QP 求解 | OSQP（含不等式）/ scipy L-BFGS-B（纯盒约束） | — |
| GPU IK | —（M4 再做） | NVIDIA Warp + Newton |
| Delaunay | scipy.spatial | — |
| 数值 | NumPy | — |

**原则**：首版用 MuJoCo 一个依赖覆盖两个后端的 FK/Jacobian，避免过早引入 Warp/Newton；性能成为瓶颈后再加 GPU 路径，并以 CPU 输出为回归基准。

### 5.3 机器人配置（robot.yaml）

沿用"规范人体关节名 → URDF link"的中间抽象层：

```yaml
name: unitree_g1__g1_29dof
urdf: g1_29dof.urdf
ik_map:        # canonical joint → URDF link
weights:       # per-link t_weight / r_weight
smooth_joint_filter_masks:
dof_order:     # CSV 导出列序
retarget:      # joint_scale_multipliers / feet_stabilizer / per-reference 覆盖
```

M0–M2 手写一份 G1 配置即可；ik_map 自动推断（FR-20）后置。

## 6. 继承的设计决策（硬需求）

以下来自 hhtools 的踩坑教训，在 Understudy 中作为**初始需求**，不得以"后续优化"为由推迟：

| # | 决策 | 理由 |
|---|------|------|
| D1 | 标定最小持久化，参数每次实时推导 | URDF 编辑零延迟生效 |
| D2 | URDF 为唯一事实来源，MJCF 仅派生 | MuJoCo 导入器焊接浮动基座、折叠固定关节 |
| D3 | FeetStabilizer 作用于 IK 输入目标 | IK 后修脚会破坏解的全局一致性 |
| D4 | 逐帧求解全部暖启动 | 收敛速度与稳定性 |
| D5 | Delaunay 共享拓扑（中间帧剖分一次） | 逐帧剖分 → 邻域翻转 → δq 尖峰 |
| D6 | 碰撞非穿透用硬不等式 | 软惩罚下浮动基座穿越地形 |
| D7 | Laplacian weight 默认 0 | 人/机比例不匹配时纯位置跟踪更好 |
| D8 | 批量处理子进程隔离 | 原生 CUDA/MuJoCo 崩溃不中断整批 |

## 7. 里程碑计划

| 里程碑 | 内容 | 交付物 | 验收标准 |
|--------|------|--------|---------|
| **M0** 地基 | Motion + 校验、BVH/SMPL 加载器、URDF 加载、标定（含自动求解 FR-24 / 渲染 FR-25 / 校验 FR-26） | 库 + 单测 | 脚本可视化并排显示人体骨架与机器人；标定残差 CI 断言通过 |
| **M1** mimic 后端 | Scaler、FeetStabilizer、CPU IK、后处理、CSV | 可跑通 LAFAN 单片段 | 脚不滑、不穿地、关节不超限；T-pose 残差≈0 |
| **M2** 工程化 | CLI、批量脚本、黄金回归集 + CI | `understudy retarget run` + `batch_retarget.py` | AMASS 子集 100 片段批跑，崩溃隔离、可续跑 |
| **M3** interaction mesh | MuJoCo 场景、MPC/SQP、硬碰撞、物体、地形 | intermimic + meshmimic 模式 | OMOMO 人机相对位置保持；地形片段非穿透 |
| **M4** 增量（可选） | ik_map 推断、GPU IK、R2R、交互式标定 UI（触发条件见 FR-23） | — | GPU 输出与 CPU 基准误差范数 < 阈值 |

**关键路径约束**：
- GPU IK（FR-21）必须在 CPU IK 回归基准存在后才能开始；
- Laplacian 项（FR-19）必须在位置跟踪项调通后才允许开启；
- M3 依赖 M0 的 Motion/标定/robot 层，与 M2 可部分并行。

## 8. 测试与质量策略

### 8.1 黄金回归集（自 M0 起持续积累）

- 固定 fixture：30 帧左右的 BVH/NPZ 小片段 + 固定 URDF + 固定标定 YAML；
- 每里程碑记录输出 `joint_q` 误差范数 / checksum 进 CI；
- 动机：retarget 系统的典型故障是**数值缓慢漂移**而非崩溃，无回归基准无法发现。

### 8.2 分级验证用例

| 级别 | 用例 | 验证点 |
|------|------|--------|
| L1 | 静止 T-pose | 标定 + IK 残差 ≈ 0 |
| L2 | 原地踏步 | 根位移缩放、脚锁定 |
| L3 | 直线行走 | 轨迹缩放、长时间不漂移 |
| L4 | 下蹲 / 俯卧撑 | 手-地接触链 |
| L5 | 搬箱子（M3） | 人机相对位置保持 |
| L6 | 跑酷上台阶（M3） | 地形非穿透 + Z-snap |

### 8.3 单元测试重点

- `validate_motion()` 不变量；
- 标定推导的数学正确性（构造已知几何验证 scale/offset）；
- Scaler 公式（root 锚定、轨迹修正、z-offset）；
- IK 单帧收敛性；
- 后处理各步骤独立可测。

## 9. 风险与缓解

| 风险 | 影响 | 缓解 |
|------|------|------|
| 四元数/坐标系约定中途混淆 | 全链路返工 | 不变量写入类型 + 断言，M0 冻结 |
| 无 GPU 时 IK 性能不足 | 批处理慢 | CPU 版先行验证正确性；M4 引入 GPU，回归基准兜底 |
| MuJoCo URDF 导入行为差异 | 浮动基座/关节丢失 | D2：URDF 主链路，MJCF 仅派生；导入后断言 DOF 数 |
| 数值漂移无感知 | 结果质量缓慢劣化 | 黄金回归集 CI（FR-13，P0） |
| 标定静默错误（恒定偏移贯穿每帧，且被黄金回归集固化） | 全部输出带系统性偏差 | 三重确认：自动求解（FR-24）+ 数值残差 CI 断言（FR-26）+ 静态渲染人工过目（FR-25） |
| SQP 碰撞约束数值抖动 | 地形片段失败 | 行去重（每 body ≤4 对）、硬约束 + 信任域 |
| 范围膨胀（Web UI / 多机器人） | 里程碑延期 | 非目标显式列出（§2.2），M4 均为可选 |

## 10. 成功度量

1. **正确性**：L1–L6 用例全部通过；黄金回归集 CI 无未解释漂移。
2. **覆盖**：AMASS / LAFAN / OMOMO / 地形跑酷四类数据各至少一个数据集批量跑通，失败率 < 2%（记录于 failure-log）。
3. **工程**：单条命令（`understudy retarget run`）完成单片段 retarget；批量任务崩溃隔离 + 可恢复。
4. **可扩展**：新增一个机器人仅需 URDF + 一份 robot.yaml + 一次标定，无代码改动。

## 11. 开放问题

1. SMPL-X（22+ 关节）参考是否在 M0–M2 内需要，还是随 OMOMO 在 M3 引入？（倾向后者）
2. GLB 逐片段骨架提取的优先级？（当前判为 P2）
3. CPU IK 的 FK/Jacobian 用 MuJoCo 还是 yourdfpy 自动微分？需在 M1 前做一次 spike 验证性能。
4. 输出除 CSV/PKL 外是否需要直接对接下游 RL 框架（如 IsaacGym/IsaacLab 格式）？
