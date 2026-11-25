# 集群智能空间赛道项目说明

> 整理范围：当前工作区 `大二下/` 中的主算法源码与课程作业实现。
> 用途：沉淀可复用的技术路线与算法，作为 GitHub 仓库的项目说明文档。

---

## 一、项目全景

### 1.1 赛题背景

项目对应 **全国集群智能技术挑战赛·空间分赛道（主题"千簇智弈-协同破阵"）**：10 枚高速飞行器在 `4000 km × 500 km` 空域内，从随机初始位置出发，规避不超过 5 个圆柱形禁飞区（半径 ≤ 100 km），最终协同进入半径 5 km 的目标区域。

**评分指标（四项的加权和，满分 100）：**

| 指标 | 含义 | 计分方式 | 代码对应 |
|---|---|---|---|
| s1 | 进入目标区的飞行器数量 | `40 × s1 / 10` | 仿真统计 |
| s2 | 与目标中心距离 | `30 × 命中数/(距离和+1)` | `compute_performance_metrics` 中的 `s2_precision` |
| s3 | 落速大小 | `20 × 平均落速/500` | `s3_landing_speed` |
| s4 | 落地时间差 | `10 × 1/(时间差+1)` | `s4_time_difference`（用期望到达时间标准差近似） |

### 1.2 文件地图（按价值分类）

| 目录/文件 | 内容 | 价值 |
|---|---|---|
| `git/integrated_rrt_consensus.py` | Informed RRT* + 一致性控制器完整集成，PyVista 3D 仿真主程序 | ★★★ 主成果 |
| `git/yizhixing.py` | `ConsensusController`：位置/速度/时间一致性、APF、边界、路径跟随接口 | ★★★ 核心算法 |
| `git/apf_utils.py` | 人工势场力函数 | ★★★ |
| `git/simulation_3d.py` | 3D 场景：飞行器/禁飞区/目标/边界建模与可视化 | ★★ |
| `上半学期赛题/demo_integration.py`、`simulation_cli.py` | 集成演示与无界面数值仿真 | ★★ |
| `couzin/couzin_demo_3d.m` | Couzin 3D 群体行为模型（ZOR/ZOO/ZOA + 视野角 + 转向约束） | ★★ 独立算法 |
| `HW/auction/auction_task_allocation.m` | 拍卖式多智能体任务分配（两种竞价机制） | ★★ |
| `HW/boids/HW_boid.py` | Boids 三规则完整实现（环面拓扑） | ★★ |
| `HW/LF/HW_LF.py` | Leader-Follower 三种定位控制律 + 编队生成 | ★★ |
| `HW/graph_swarm_homework.m` | 图论一致性：邻接矩阵、Laplacian、连通分量、控制律 | ★ |
| `HW/voronoi/Plot_Voronoi.m` | Voronoi 分割可视化沙丁鱼轨迹 | ★ |

---

## 二、主项目端到端流程

```mermaid
flowchart TD
    A[场景初始化 create_simulation_scene] --> B[禁飞区生成: 随机圆柱 + 不重叠检测]
    A --> C[飞行器初始位置/速度/目标区/边界]
    B --> D[格式转换: no_fly_zones → RRT 障碍列表]
    C --> E[Informed RRT* 为每个智能体规划全局路径]
    E --> F[等距重采样 resample: 路径点间隔 = expand_dis]
    F --> G[ConsensusController.integrate_with_rrt_path]
    G --> H[PyVista 场景: 禁飞区/目标/飞行器/彩色规划路径]
    H --> I[控制循环 5000 帧, dt=0.1s]
    I --> I1[update_waypoint_index: 到达阈值切换路径点]
    I --> I2[compute_path_following_force: 指向当前路径点]
    I --> I3[compute_total_control: 一致性 + APF + 边界]
    I1 --> J[total_force = consensus_force + path_force]
    I2 --> J
    I3 --> J
    J --> K[速度 += force·dt → 限幅 max_speed=10]
    K --> L[位置 += 速度·dt → 边界反弹 + clip]
    L --> M[更新点云 / 每 50 帧打印距目标距离]
    M --> I
    L --> N[compute_performance_metrics: s2/s3/s4]
```

**关键调用顺序（每帧不能颠倒）：**

1. `update_waypoint_index(positions, threshold)` —— 先判断是否切换到下一路径点；
2. `compute_path_following_force(positions)` —— 用新路径点计算跟踪力；
3. `compute_total_control(...)` —— 内部依次更新通信拓扑 → 时间一致性 → 一致性力 → APF → 边界力；
4. 合力叠加 → 速度积分 → **速度限幅** → 位置积分 → 边界反弹。

**参数要点：**

- 大场景：`expand_dis=50`、`max_iter=500`、`communication_range=1000`、`desired_spacing=100`、`boundary_buffer=0`（改用反弹逻辑）；
- 小场景演示：`expand_dis=5`、`max_iter=200`、`communication_range=500`、`desired_spacing=50`、`boundary_buffer=50`；
- 控制频率 10 Hz（dt=0.1），速度上限 10 m/s，路径点阈值 50 m（大场景）/ 10 m（小场景）。

---

## 三、核心算法梳理

### 3.1 Informed RRT*（3D 全局路径规划）

**目的**：为每架飞行器生成绕开静态禁飞区的全局最优路径；直线可达时跳过规划。

**步骤：**

1. **初始化**：`cBest = ∞`，`cMin = ‖goal − start‖`，起点为唯一树节点。
2. **坐标变换**：由起点→终点方向构造旋转矩阵 `C = Rz(θ)·Ry(−β)`，将后续采样椭球对准起终点连线。
3. ** informed 采样**：
   - `cBest = ∞` 时全局均匀采样（带 20% 目标偏置）；
   - 找到可行路径后，在椭球 `diag(cBest/2, √(cBest²−cMin²)/2, √(cBest²−cMin²)/2)` 内采样单位球 → 缩放 → 旋转 → 平移。
4. **扩展**：找最近节点，按球坐标 `(θ, β)` 以 `expand_dis` 步长生成新节点。
5. **碰撞检测**：`distance_squared_point_to_segment` 计算线段到圆柱轴线投影距离，**仅检查 XY 平面**（禁飞区为无限高圆柱假设）；`check_segment_collision` 对新边和"新节点→目标"边各检查一次。
6. **R* 优化**：`find_near_nodes` 采用自适应半径 `r = 50·√(ln n / n)`；`choose_parent` 在近邻中选代价最小的可行父节点；`rewire` 对可降代价的近邻重连父节点。
7. **路径更新**：新路径长度 `cBest` 变小时保存路径，并收缩采样椭球；迭代结束返回路径。
8. **后处理**：`resample(path, h)` 等距插值成均匀路径点序列，供路径跟随使用。

**工程经验**：路径规划失败时降级为直线路径；障碍物随机生成时做两两不重叠检测（`check_cylinder_overlap`）；`Obstacle()` 保证禁飞区不与起点/终点重叠。

### 3.2 多智能体一致性控制器（局部协同）

`ConsensusController` 是主成果，采用**分布式协议**：每个智能体只利用通信范围内邻居的信息更新自身状态。

| 控制项 | 数学形式 / 逻辑 | 作用 |
|---|---|---|
| 通信拓扑 | `A[i,j]=1` 当 `‖pᵢ−pⱼ‖ < R_comm`；权重 `w[i,j] = (1/dᵢⱼ)/Σ(1/d)` | 距离越近权重越大，动态更新 |
| 位置一致性 | `u_pos = k_p·(Σwᵢⱼpⱼ − pᵢ)` | 向邻居加权质心靠拢 |
| 速度一致性 | `u_vel = k_v·(Σwᵢⱼvⱼ − vᵢ)` | 速度对齐 |
| 间距保持 | `‖pᵢ−pⱼ‖ < d_des` 时 `(d_des−d)·(pᵢ−pⱼ)/d²` | 防碰撞 |
| 时间一致性 | `tᵢ ← tᵢ + k_t·(Σwᵢⱼtⱼ − tᵢ)` | 期望到达时间收敛，最小化 s4 |
| 目标吸引 | 进入目标半径后强度线性衰减；`required_speed = dist/tᵢ` 不足时放大引力 | 兼顾 s2/s3 |
| 障碍排斥 | 水平 `1.5R` 内、`vertical_dist < 250 m` 时产生径向斥力；进入圆柱内部斥力加倍；高度差 < 50 m 时附加垂直斥力 | 禁飞区绕飞 |
| 边界排斥 | 距边界 50 m 缓冲区内线性增大的反向力 | 防越界 |
| APF | 见 3.3 | 近距离避障与平滑 |
| 路径跟随 | `u_path = min(k_target, k_target·d/100)·(waypoint−p)/d` | 跟踪 RRT* 路径点 |

**总控制力**：`u = u_consensus + u_apf + u_boundary`（路径力在控制器外叠加）。

**初始化技巧**：`current_times=None` 时按 `距离/当前速度` 估计各飞行器到达时间（速度为 0 时给默认值 10 s）。

### 3.3 人工势场法 APF

`calc_apf_force(pos, target, obstacles, k_att, k_rep, rep_range, random_force)`

- 引力：`F_att = k_att · (target − pos)`（3D 欧氏）；
- 斥力：对每个圆柱禁飞区，`d_edge = ‖pos.xy − obs.xy‖ − r`，当 `0.1 < d_edge < rep_range` 时
  `F_rep = k_rep · (1/d_edge − 1/rep_range) / d_edge² · 径向单位向量`（只在 XY 平面）；
- 随机扰动：`N(0, random_force²)` 三维噪声，帮助跳出局部极小；
- **输出归一化**：`F = (F_att + F_rep + noise) / ‖·‖`，保证方向稳定、幅值恒定。

**当前参数**（`git/apf_utils.py`，大场景）：`k_att=4.0593, k_rep=49128.9, rep_range=500, random_force=0.01`。

### 3.4 Informed RRT* + 一致性 的分层集成

```
上层  Informed RRT*   → 全局最优路径、静态禁飞区/边界约束 → 路径点序列
中层  一致性算法        → 位置/速度/时间协同、路径点跟随    → 协同控制力
下层  人工势场 + 边界力 → 动态避障、轨迹平滑、安全兜底      → 局部修正力
```

**三种集成接口**（`yizhixing.py`）：
- `integrate_with_rrt_path(paths)`：保存路径、初始化每个智能体的 `current_waypoint_indices`、开启路径跟随模式；
- `update_waypoint_index(positions, threshold)`：距离当前路径点小于阈值即前进（各智能体独立推进，保持整体协同）；
- `compute_path_following_force(positions)`：把当前路径点作为临时目标。

---

## 四、课程作业中的可复用算法

### 4.1 Boids 群体行为（`HW/boids/HW_boid.py`，已完整实现）

三条局部规则在**环面拓扑**下运行（跨越边界取最短位移 `vec2_diff_torus`）：

- **分离**：对 `d < sep_dist` 的邻居累加 `unit(pᵢ−pⱼ)/d`，再除以邻居数；
- **对齐**：`avg_vel(neighbors) − velᵢ`；
- **凝聚**：邻居相对自身的平均位移 `mean(vec2_diff_torus(pⱼ, pᵢ))`；

力加权求和后限幅 `max_force`，速度限幅 `max_speed`，实现鸟群自发编队。

### 4.2 Leader-Follower 编队控制（`HW/LF/HW_LF.py`）

- 三种定位方式：**距离+角度**（PD 控制）、**三距离**（三个非共线锚点径向误差反馈）、**角度+角度**（两条方位线交点，切向误差反馈 + 阻尼）；
- 编队生成：固定三角阵（`row_gap = spacing·√3/2`）、环绕轨道（`angle = ωt + 2πi/n`）、自定义编队；
- 关键技巧：局部坐标→全局坐标旋转 `local_to_global`，环面最短误差，力限幅 `vec2_limit`。

### 4.3 拍卖式任务分配（`HW/auction/auction_task_allocation.m`，已完整实现）

- 任务按 **紧急优先 + 创建时间** 排序，每轮拍卖一个任务；
- 机制 1（距离竞价）：仅空闲代理投标，`cost = ‖pos_agent − pos_task‖`；
- 机制 2（加权竞价）：忙碌且无排队的代理也可投标，`cost = 当前任务位置到新任务距离 + busy_penalty`；
- 最低成本者获胜：空闲代理直接分配，忙碌代理进入 `queued_task`；任务状态 `pending → assigned → completed`；
- 支持鼠标点击生成紧急任务、自动拍卖周期、完成记录清理。

### 4.4 Couzin 3D 群体模型（`couzin/couzin_demo_3d.m`，已完整实现）

- 邻居按距离和视野角分为三层：**ZOR**（`d<rr`，排斥）、**ZOO**（`rr≤d<ro`，对齐）、**ZOA**（`ro≤d<ra`，吸引）；
- 决策优先级：`ZOR ≠ ∅ → 排斥`；否则 `对齐+吸引` 取平均；只有一类时单独作用；无邻居则保持航向；
- 视野判断 `acos(dir·unit(to)) ≤ α/2`；
- 噪声沿垂直方向罗德里格旋转扰动；转向约束 `rotate_towards(dir, desired, θ_max, τ)`；同步更新位置 `pos += dir·speed·τ`。

### 4.5 图论一致性作业（`HW/graph_swarm_homework.m`）

- 邻接矩阵：kNN（对称化）或 radius graph；度矩阵、Laplacian `L = D − A`；
- BFS 计算连通分量数；一致性误差：位置用环面相对质心的二阶矩，速度用相对平均速度的偏差；
- 控制律：位置/速度一致性 + 分离力 + 领航者引导，限幅输出。

---

## 五、仓库内容

仓库只包含**精选源码**与**本份项目说明（README.md）**，原有的说明文档、赛题 PDF、视频、压缩包等均不推送。

```
swarm-intelligence-space-track/          # 私有仓库
├── README.md                            # 项目说明（本文档）
├── .gitignore
├── src/                                 # 主项目精选源码
│   ├── yizhixing.py                     # 一致性控制器（核心）
│   ├── apf_utils.py                     # 人工势场
│   ├── simulation_3d.py                 # 3D 场景与可视化
│   ├── integrated_rrt_consensus.py      # Informed RRT* + 一致性集成主程序
│   ├── demo_integration.py              # 集成演示（matplotlib）
│   └── simulation_cli.py                # 无界面数值仿真
└── assignments/                         # 已完成的课程作业算法
    ├── boids/HW_boid.py
    ├── leader_follower/HW_LF.py
    ├── auction/auction_task_allocation.m
    └── couzin/couzin_demo_3d.m
```

---

## 六、运行说明

**Python 依赖**：`numpy`、`matplotlib`、`pyvista`（3D 主程序）、`pygame`（作业可视化）。

```bash
# 主算法演示（无需 pyvista）
cd src && python demo_integration.py

# 完整 3D 集成仿真（需要 pyvista，含交互窗口）
cd src && python integrated_rrt_consensus.py

# 无界面数值仿真，输出 simulation_data.json
cd src && python simulation_cli.py

# 课程作业（需 pygame）
cd assignments/boids && python HW_boid.py
cd assignments/leader_follower && python HW_LF.py
```

**MATLAB**：在 MATLAB 中分别运行 `assignments/auction/auction_task_allocation.m` 与 `assignments/couzin/couzin_demo_3d.m`。

---

*项目说明版本：1.0 · 更新时间：2026-11-25*
