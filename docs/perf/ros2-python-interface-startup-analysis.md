# ROS2 Python Interface 启动性能系统分析

> 测量日期：2026-12-04  ·  测量对象：`ros2_robot_interface`（submodule `ros2_robot_interface`）、`ros2-viser`、`fasim-motrix` Control tab
> 机器环境：ROS 2 Jazzy / Python 3.12 / RMW=`rmw_cyclonedds_cpp` / `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
> 实测图规模：用户正在运行 `fasim-motrix + OCS2 WBC` 全栈时采集 = **78–90 topics / 22–25 nodes / 121 services / 3–4 action servers**（同一场景重复 3 次，方差 < 0.05 s）
> 复现工具：`scripts/profile_ros2_interface_startup.py`（见附录 A）

---

> **状态**：§0–§8 是改动前的基线分析与优化方案；**P0 与 P1 均已落地**，实测对比与改动清单见 [§10](#10-p0-实施记录2026-12-04) / [§11](#11-p1-实施记录单节点--事件驱动--共享快照)。

## 0. 结论速览

**现状（同一份稳态图、同一台机器）：**

| 入口 | 用户可感知的等待 | 实测 |
|---|---|---|
| `ROS2RobotInterface.connect()`（viser 与 fasim 共用） | 接口可用 | **7.40 s** |
| `ros2-viser` | 浏览器能打开页面 | **≈5.2 s** |
| `ros2-viser` | 机器人出现在画面 | **≈13.7 s** |
| `ros2-viser`（先开 viser、后起仿真） | 空场景就绪 | **≈18.5 s** |
| `fasim-motrix` Control tab | 面板从 connecting → 可用 | **7.4 s 起**（与控制器栈启动竞争时可到 12–17 s+） |

**核心结论：**

1. `connect()` 的 7.4 s 里，**约 7.0 s 是库内的固定 sleep / 计数轮询 / 临时 DDS 节点开销**，真正必要的处理（建节点、订阅、一次图快照、等 latched URDF、参数服务调用）在实测中只要 **60–100 ms**（见 §3.5 的 ideal 原型：0.063 s）。
2. 三个最贵的环节都是同一个模式——**用固定节拍 sleep 轮询代替“事件 / 谓词”**：
   - `discover_topics_with_types` 的“稳定性”循环：最少 **2.7 s**，空图时 30 次尝试 **17.0 s**；
   - `discover_actions` 固定 **1.5 s**（实际 action 列表快照只需 0.2 ms）；
   - `list_node_parameters` 每次查询固定 **1.5 s**（实际三次服务调用只需 ~2 ms）。
3. 额外的结构性问题：
   - `connect()` 尾部无条件 `time.sleep(1.0)`；
   - 每次查询都新建临时 DDS participant（真实图上单个 participant 的销毁耗时 **0.19–0.35 s**），viser 启动一次要建 **6 个**；
   - viser **先做一遍 3.45 s 的发现、再建 ViserServer**，且随后 `connect()` 又重复发现一遍；
   - 参数分类、Nav2 探测等非关键工作放在阻塞路径上；
   - 默认配置 `nav_enabled=None` 会把 Nav2 自动探测（临时节点 + 1.5 s）也塞进 `connect()`。

**优化后（不改调用方 API 的前提下，分两档）：**

| 指标 | 现状 | P0：只删固定等待（最小改动） | P1：单节点 + 事件驱动（结构改） |
|---|---|---|---|
| `connect()` 稳态 | 7.40 s | **1.0–1.6 s** | **0.06–0.15 s** |
| `connect()` 空图/先开 UI | 19.58 s | **≤1.5 s** | **0.1–0.3 s** |
| viser 页面可打开 | 5.2 s | **1.7–2.0 s** | **≈1.4 s** |
| viser 机器人出现 | 13.7 s | **3.5–4.5 s** | **1.8–2.5 s**（加 mesh 缓存可到 ~1.5 s） |
| fasim Control tab | 7.4 s+ | **1.0–1.6 s** | **0.1–0.4 s** |

---

## 1. 测量方法

- **进程内分阶段计时**：对 `ConnectionMixin` / `NavigationMixin` / `JointCategoryMixin` 的每个阶段方法打包装饰器，再对内层 `discover_topics` / `discover_actions` / `_list_node_parameters` 单独计时，保证各阶段之和 + 残差 = `connect()` 总时长。
- **微基准**：单独测 DDS `Node` 创建/销毁、图快照到达延迟、latched 消息延迟、参数服务 RTT、`ViserServer()` 构造、import 时间。
- **场景对照**：稳态全栈 / 显式配置 / 控制器节点缺失 / 空图（隔离 `ROS_DOMAIN_ID`）/ 图持续变化（churn）/ 本机 ideal 原型。
- **未修改库代码**：所有“优化后”数字来自进程内 monkeypatch 原型（`--fast-all`）或独立的 ideal 脚本，现有库文件未改动。

---

## 2. 现状启动路径解剖

### 2.1 `ROS2RobotInterface.connect()`（`ros2_robot_interface/ros2_robot_interface/interface/connection.py:52`）

```
connect()
├─ ensure_rclpy_context()                        # ~0（context 初始化延迟到首个 Node）
├─ _discover_and_configure()                     # 4.65 s  ← 瓶颈 1
│  ├─ discover_topics()  → 临时节点 A            #   2.94 s（固定 2.7 s + 建/毁节点）
│  └─ discover_actions() → 临时节点 B            #   1.71 s（固定 1.5 s + 建/毁节点）
├─ _load_joint_category_config() → 临时节点 C    # 1.71 s  ← 瓶颈 2（读控制器参数）
├─ _resolve_core_topics()                        # ~0（纯字符串处理）
├─ _create_interface_node()                      # ~0.002 s（正式节点）
├─ _subscribe_core() / _create_body_head_io()    # ~0.003 s
├─ _create_action_clients()                      # ~0.005 s
├─ _subscribe_wbc_and_force()                    # ~0.001 s
├─ _create_handlers()（Arm/Gripper/Tactile+TF）  # ~0.005 s
├─ _create_joint_publishers()                    # ~0.002 s
├─ _start_executor()                             # ~0.0006 s（后台 spin 线程）
├─ _try_init_nav2()                              # 0（viser/fasim 显式关闭）；默认配置 0.25–1.8 s
└─ time.sleep(1.0)                               # 1.00 s  ← 瓶颈 3（connection.py:71）
```

关键事实：

- **话题/动作发现是无条件执行的**：即使调用方把所有 topic 都显式配置好（实测 `explicit` 变体），仍然会花 4.65 s 做同一套发现。
- **临时节点是串行创建、用完即销毁**：一次 `connect()` 建 **4 个 participant**（A/B/C + 正式节点），viser 全链路建 **6 个**（前面还有 2 个用于 robot 列表扫描）。
- 真正创建全部运行时实体（~50 个 pub/sub、ActionClient、`TransformListener`、handlers）只花 **~20–30 ms**——订阅/发布器本身完全不是瓶颈。

### 2.2 `ros2-viser` 启动（`ros2-viser/ros2_viser/visualizer.py:2688` `start()`）

```
launch.py 进程启动
├─ import（rclpy / viser / yourdfpy / ros2_robot_interface）   ~0.9–1.3 s
├─ _scan_robot_description_topics()                          # 3.45 s  ← 与 connect() 重复的发现
│  └─ discover_robot_description_topics() → 临时节点 D/E     #   2.94 s + 0.3 s 轮询 + 销毁
├─ _ensure_viser_server()                                    # 0.54 s
│  ├─ viser.ViserServer()                                    #   0.020 s
│  └─ get_viser_server_port() → time.sleep(0.5)              #   0.500 s ← 纯冗余（network_utils.py:124）
├─ _switch_robot()                                           # 8.47 s
│  ├─ interface.connect()                                    #   7.36 s（同 §2.1）
│  ├─ _wait_for_robot_description()                          #   ~0（connect 的 1 s sleep 已等到 latched URDF）
│  ├─ _load_urdf_model()（yourdfpy 解析）                    #   0.38 s
│  ├─ _create_urdf_scene()（ViserUrdf 载入 mesh）            #   0.54 s
│  └─ time.sleep(0.2)（visualizer.py:1283）                  #   0.20 s
└─ start() 返回                                               # 合计 12.46 s
```

时间线（稳态）：**0 s 启动 → ≈5.2 s 页面才能打开（服务器此时才建好）→ ≈13.7 s 机器人出现在画面**。
若先开 viser、后起仿真：robot 扫描阶段 3.45 s → **17.05 s**，`start()` 合计 **17.6 s**，页面 ≈18.5 s 才可打开。

### 2.3 `fasim-motrix` Control tab（外部仓库；`fasim-motrix/src/fasim_motrix/ui_ros2_backend.py:164`）

- `Ros2ControlPanelAttach` 在应用启动时创建，**在后台线程**调 `Ros2ControlBackend.connect()`（`ui_ros2_panels.py:311`，注释里也写明 “Discovery / connect() can take many seconds”）。
- 因此 fasim 的 UI/物理能先跑起来（这个后台线程设计是对的），但 Control 面板从 “connecting” 到可用要等 **connect 的 7.4 s + 面板首帧**；如果 connect 正好赶上 ros2_control/OCS2 控制器还在启动（图持续变化），发现时间会从 2.9 s 恶化到 9.5–17 s（见 §3.2）。
- fasim 自己的 `[startup]` 汇总里 `load 5.5 s`、`ros2 X s`（起控制栈）是另一条路径，与本文分析的 interface connect 是相加关系。

---

## 3. 实测数据

### 3.1 `connect()` 分阶段（稳态 WBC 全栈，重复 3 次）

| 阶段 | 实测 | 构成拆解 |
|---|---|---|
| `_discover_and_configure` | **4.65 s** | 见下两行 |
| ↳ `discover_topics` | 2.94 s | `sleep(0.5)` + **4 次**轮询 ×（5×`spin_once(0.05)` + `sleep(0.3)`）= 2.70 s + 节点建/毁 ≈0.24 s |
| ↳ `discover_actions` | 1.71 s | `sleep(0.5)` + 10×`spin_once(0.1)` = 1.50 s + 节点建/毁 ≈0.2 s |
| `_load_joint_category_config` | **1.71 s** | 临时节点 + `sleep(0.5)` + 10×`spin(0.1)` + 3 次参数服务（实际 ~5 ms）+ 销毁 ≈0.2 s |
| 节点/订阅/发布/action/TF/handlers | **~0.03 s** | ~50 个实体，全部必要 |
| 尾部 `time.sleep(1.0)` | **1.00 s** | 无条件固定等待 |
| `_try_init_nav2` | 0 s | viser/fasim 均 `nav_enabled=False` |
| **合计** | **7.40 s** | ≈7.36 s 发现/参数/固定 sleep + ≈0.03 s 必要实体（余为日志等） |

### 3.2 场景敏感性（同一个 `connect()`）

| 场景 | 实测 | 说明 |
|---|---|---|
| 稳态 WBC 全栈（78 topics） | **7.40 s** | 上表 |
| 所有 topic 都显式配置（`explicit`） | **7.38 s** | 证明发现不可跳过，配置完整也躲不掉 |
| 话题残留、控制器节点已退出 | **9.37 s** | 参数服务不可用 → `wait_for_service(2.0)` 失败，多付 2 s |
| 空图（先开 UI、后起机器人） | **19.58 s** | 17.06 s（30 次稳定性尝试）+ 1.51 s actions + 1.00 s |
| 图持续变化（控制器栈正在启动） | **12.26 s** | 发现 9.54 s + actions 1.71 s + 1.0 s |
| 理论最坏 | **~29 s** | 发现 30 次失败 17 s + 参数 3 节点×2 s 超时（split 栈）+ 1 s |

> **为什么空图要 17 s**：`discover_topics_with_types` 的收敛条件是 `计数连续 3 次相同且 > 2`。空图里只有本临时节点自己的 2 个话题（`/rosout`、`/parameter_events`），`> 2` 永远不成立，于是 30 次尝试全部跑满：`0.5 + 30 × 0.55 = 17.0 s`。
> **为什么 churn 会慢**：控制器栈启动时每 0.2–1 s 就有新 topic 出现，计数一直变化 → `stable_count` 反复清零 → 接近跑满 30 次。

### 3.3 viser 分阶段（稳态）

| 阶段 | 实测 | 备注 |
|---|---|---|
| 进程 import（rclpy/viser/yourdfpy/interface） | 0.9–1.3 s | 发生在 `start()` 之前 |
| `_scan_robot_description_topics`（重复发现） | **3.45 s** | 空图 17.05 s |
| `_ensure_viser_server` | **0.54 s** | 其中 **0.50 s 是 `get_viser_server_port` 里的 sleep**；`ViserServer()` 本身 0.02 s |
| `interface.connect()` | **7.36 s** | 见 §3.1 |
| URDF parse（yourdfpy，47 KB Galbot URDF） | 0.38 s | 可用缓存 |
| URDF scene（ViserUrdf 加载 mesh） | 0.54 s | 可用缓存 |
| `_create_session` 内 `sleep(0.2)` | 0.20 s | 纯冗余 |
| **`start()` 合计** | **12.46 s**（空图 17.60 s） | 进程 elapsed 13.7 s |
| 其中**重复发现**合计 | 3.45 + 4.65 = **8.1 s** | 同一张图被查了两遍 |

### 3.4 微基准（决定“必要成本”的量级）

| 操作 | 实测 |
|---|---|
| 第一个 `Node()`（初始化 DDS participant） | 0.027–0.039 s |
| 后续 `Node()` 创建 | 0.0015–0.002 s |
| `Node.destroy_node()`（**真实 busy 图**） | **0.19–0.35 s / 个** |
| `Node.destroy_node()`（隔离空 domain） | 0.002–0.006 s |
| 图快照：首次看到非空 topic 列表 | **0.005 s** |
| 图快照：计数稳定（40 ms 窗口） | **0.05 s** |
| 动作列表快照（图已就绪） | **0.0002 s** |
| latched `/robot_description` 首帧 | **0.0017 s** |
| `/joint_states` 首帧（100 Hz 仿真） | 0.018 s |
| 参数服务 RTT（list+describe+get） | **~2 ms**（7 个参数） |
| `list_node_parameters` 现有实现 | **1.505 s**（其中固定等待 1.5 s） |
| `ViserServer()` 构造 | 0.020 s |
| `import ros2_robot_interface`（懒加载后取类） | 0.12–0.18 s |
| source ROS（`setup.bash`×2，run.sh 启动时） | ≈0.39 s |

### 3.5 “必要工作”的理想下限（单节点 + 事件等待原型）

| 场景 | 实测 |
|---|---|
| 单节点 → 一次快照 → 建 ~40 实体 → 起 executor → 等 latched URDF → 参数查询 | **0.063 s**（busy WBC 图） |
| 同上，空图（有界等待 0.25 s + 0.5 s 超时） | 0.79 s（超时可配到 0.1–0.2 s） |

### 3.6 最小改动原型（保留现有临时节点结构，只删固定等待）

| 场景 | 现状 | 原型 | 倍数 |
|---|---|---|---|
| 稳态 WBC 图 | 7.40 s | **1.33 s** | 5.6× |
| 图 churn | 12.26 s | **0.72 s** | 17× |
| 话题残留（无参数服务） | 9.37 s | ~1.2 s | ~8× |

---

## 4. 哪些是**必要**的处理机制

这些机制如果直接删掉会引入正确性问题，应保留，但实现方式需要改：

| # | 机制 | 现状位置 | 为什么必要 | 合理成本 |
|---|---|---|---|---|
| N1 | rclpy context + 1 个正式 Node/participant | `connection.py:_create_interface_node` | 一切通信的前提 | 0.03 s（一次） |
| N2 | **一次** ROS 图快照用于 auto-detect | `discovery.discover_topics_with_types` | 调用方只给少量配置，末端/夹爪/控制器/action/WBC 全靠图反推；缺失会降级成单臂/split 模式 | 0.005–0.05 s（有界等待谓词） |
| N3 | **publisher 过滤**（`filter_topics_with_publishers`） | `discovery.py:102` | 防止“上一轮仿真残留、只有订阅者”的 robot 出现在下拉框（commit `766b19a` 的实际修复） | 每 topic < 1 ms，保留 |
| N4 | latched 数据等待（`/robot_description`、`/fsm_state`、WBC state，`TRANSIENT_LOCAL`） | `connection.py:_subscribe_core` / `_subscribe_wbc_and_force` | 不等待就拿不到 URDF/FSM，属控制器可靠性设计 | 事件驱动 1.7 ms；超时可配 |
| N5 | 控制器参数读取（`joints`/`head_joints`/…） | `joint_categories.py:21` | WBC 分类、`_controller_joint_order` 顺序、腰升降判定的依据；影响控制指令顺序 | 服务 RTT ~2 ms（走已运行节点） |
| N6 | 正确的 QoS | `connection.py` | joint_states=BEST_EFFORT、robot_description/fsm/WBC=TRANSIENT_LOCAL | 0 |
| N7 | `TransformListener` + 时钟回退看门狗 | `connection.py:_create_handlers` / `clock_watch.py` | 仿真重启后 TF 时间跳变处理，实际踩过的坑 | 几 ms |
| N8 | 执行器后台线程 / 幂等 disconnect | `connection.py:_start_executor` / `disconnect` | 运行期刷新数据、Ctrl+C 干净退出 | < 1 ms |
| N9 | fasim 的后台 connect 线程 | `ui_ros2_panels.py:311` | 不阻塞渲染线程，设计正确，应保留 | — |
| N10 | Nav2 支持 | `navigation.py:19` | 只对需要导航的用户必要 | 应 opt-in / 异步（默认关闭） |

---

## 5. 哪些是**冗余瓶颈**

### 5.1 固定 sleep / 计数轮询（固定等待约 6.7 s + 临时 participant 约 0.6 s ≈ connect 7.4 s 的绝大部分）

| # | 冗余点 | 位置 | 实测成本 | 为什么冗余 | 替换方式 |
|---|---|---|---|---|---|
| R1 | topic 发现“稳定性”循环（固定 0.5 s 起始 + ≥4 次、最多 30 次 ×0.55 s） | `discovery.py:63–82` | 2.70–16.5 s | 计数稳定 ≠ 图可用；空图永远不满足 `>2`；真正防残留的是 N3 的 publisher 过滤。图快照 5 ms 就有、50 ms 就稳定 | 有界谓词等待：需要的话题出现即返回，deadline 100–300 ms |
| R2 | action 发现固定 0.5 s + 10×0.1 s | `discovery.py:150–156` | 1.50 s | 图就绪时 `get_action_names_and_types` 只需 0.2 ms；且 action 全显式配置时仍无条件执行 | 同一次快照 + 短 settle（≤50 ms）；或惰性发现 |
| R3 | 参数查询固定 0.5 s + 10×0.1 s（每个控制器节点） | `discovery.py:321–326` | 1.50 s/节点（split 栈最多 3 节点 ≈4.5 s） | 服务本身 2 ms；temp 节点只是为了让 executor 转起来，节点已在 connect 内 | 走正式节点/短超时 `wait_for_service`；异步或缓存 |
| R4 | `connect()` 尾部 `time.sleep(1.0)` | `connection.py:71` | 1.00 s | 不是“等数据到齐”，只是无条件让出 1 s；viser 反而还要再轮询一遍 | 事件驱动 `wait_ready(timeout)`，默认 0 |
| R5 | Nav2 自动探测用临时节点 `list_nodes()`（0.5 s + 10×0.1 s） | `navigation.py:43` | 0.25–1.8 s | viser/fasim 都关掉了；默认配置用户白付（nav2_msgs 在 Jazzy 桌面版默认安装） | 用同一份快照判断 `controller_server`；默认 False |
| R6 | `list_nodes()` 自带 0.5 s + 1.0 s（temp）/0.1 s（已有节点） | `discovery.py:220–233` | 0.1–1.5 s/次 | 图快照是本地缓存读，无需 sleep | 直接 `get_node_names_and_namespaces()` |
| R7 | `get_viser_server_port()` 内 `sleep(0.5)` | `ros2-viser/ros2_viser/network_utils.py:124` | 0.50 s | `ViserServer` 构造完成时端口已可用（实测 0.02 s 建好） | 直接读 `_websock_server._port` |
| R8 | viser `_create_session` / `_parse_urdf_string` 的 `sleep(0.2)` | `visualizer.py:1283/408` | 0.2 s（×2） | 与可见状态无关 | 删除 |

### 5.2 结构性冗余

| # | 冗余点 | 实测成本 | 说明 |
|---|---|---|---|
| S1 | **viser 重复发现**：先 `_scan_robot_description_topics()`（2 个临时节点），`connect()` 又发现一遍（3 个临时节点） | **3.45 + 4.65 = 8.1 s** | 同一张图查两遍。快照可由一份 `GraphSnapshot` 共享，robot 列表与接口 auto-detect 共用 |
| S2 | **临时 DDS participant**：viser 链路一次启动建 6 个、毁 6 个 | 0.19–0.35 s/次销毁 × 6 ≈ **1.2–2 s** | 隔离 domain 里销毁只要 2–6 ms，说明真实图上代价被严重放大；全部改用 1 个正式节点即可 |
| S3 | **发现 + 建服务器顺序反了**：`start()` 先发现（3.45 s）再建 `ViserServer` | 页面延迟 ≈3.45 s | 应“先建服务器（0.02 s）→ 页面立刻可开 → 后台发现/加载” |
| S4 | **同步 auto-load**：`start()` 在返回前同步加载机器人 | 机器人延迟 | 可在后台 session 线程加载，面板就绪后再启用 |
| S5 | **默认配置过重**：`nav_enabled=None` 自动探测 + 同步参数读取 + 无条件发现 | 默认 `connect()` ≈7.3–9.4 s | 对“显式配置全部 topic”的高级调用方没有 fast path |
| S6 | **非关键工作进关键路径**：参数分类（UI 排序/控制顺序）在建立订阅之前阻塞执行 | 1.5–3.7 s | 视觉化场景只需按名字启发式分组，参数可异步补上 |
| S7 | import 顺序：launch.py 先 import 全套（viser/yourdfpy/rclpy/interface，~0.9–1.3 s）再建服务器 | 页面延迟 ~1 s | P2：先起服务器再懒加载重依赖 |

> 注：`ros2-viser` 里对 `/robot_description` 的 `_wait_for_robot_description` 0.1 s 轮询、`update_rate` 100 Hz 主循环不属于本次瓶颈，不动。

---

## 6. 根因归纳

1. **用固定 sleep 做“同步”**：发现、参数、就绪都靠 `sleep` 拍脑袋给时长，而不是“直到某条件成立或超时”。这既慢（稳态多付 6 s），又不可靠（栈启动时仍可能错过，空图时反而等 30 次）。
2. **一次查询一个 participant**：把 `Node` 当无成本的查询句柄用；在 CycloneDDS + 大图下单个 participant 销毁 0.19–0.35 s，叠加成秒级开销。
3. **没有“就绪契约”**：`connect()` 返回即代表“可读数据”的语义靠尾部 1 s sleep 兜底，因此没有“异步重试/刷新”机制；调用方只能靠更长的等待或更大的 timeout 兜底。
4. **关键路径与非关键路径未分层**：图发现（必要）、参数分类（可延迟）、Nav2 探测（可选）、动作发现（可延迟）全部同步串行。
5. **调用方重复劳动**：viser 不知道接口还会再发现一次，多花 3.45 s；fasim 已有后台线程但仍受 7.4 s 的 connect 限制。
6. **默认配置偏“重”**：`nav_enabled=None`、同步参数、无条件发现，对所有用户一视同仁，没有提供显式配置的 fast path。

---

## 7. 优化方案

### P0 — 删除固定等待（1–2 天，改动小、风险低，约 5–7×）

1. **`discover_topics_with_types` → 有界谓词快照**
   - 参数：`settle_s=0.05`、`deadline_s=0.30`、`required=()`；
   - 逻辑：`spin_once` 小步进 → 快照；`required` 全出现或计数在 `settle_s` 内不再变化即返回；到 deadline 无论如何返回；
   - 空图从 17.0 s → 0.1–0.3 s；稳态从 2.9 s → 0.05–0.1 s。
2. **`discover_actions` 删除固定 1.5 s**：同一短 settle（≤50 ms）；当 action 名都已显式配置时直接跳过。
3. **`list_node_parameters` 删除固定 1.5 s**：`wait_for_service(0.2)` + `call_async` + 短超时轮询；建议改为走正式节点（`connection.py` 里把节点提前创建），并加进程级缓存（key=控制器节点名）。
4. **删除 `connect()` 尾部 `time.sleep(1.0)`**；新增可选 `connect(wait_ready_timeout=0.0)`：按需等待首帧 `/robot_description`/`/joint_states`（事件回调 + deadline）。
5. **`_try_init_nav2`**：改用同一份图快照；`nav_enabled` 默认 `False`（或只在 `None` 时惰性/后台探测）。
6. **`list_nodes`**：删除固定 sleep；已有节点时直接读图。
7. **viser**：`start()` 先 `_ensure_viser_server()` 再发现；删除 `get_viser_server_port` 的 0.5 s 与两处 0.2 s；发现结果缓存给后续 session 使用。
8. **验证**：`--variant explicit` 应 ≈0.1–0.3 s；`viser`/`fasim` 的 auto-detect 结果需与现状一致。

预期：`connect()` 7.4 s → **1.0–1.6 s**；viser 机器人出现 13.7 s → **3.5–4.5 s**；空图 19.6 s → **~1.5 s**。

### P1 — 单节点 + 事件驱动（3–5 天，10–100×）

1. **重排 `connect()`**：`ensure_rclpy_context()` → 建正式 Node（唯一 participant）→ 用该节点做一次快照（临时起 `SingleThreadedExecutor` 手动 spin）→ `detect_configuration()` → 建订阅/发布/action → 起 executor → 参数读取异步（或 `sync_categories=True` 时同步）→ 事件驱动等就绪。
2. **共享 `GraphSnapshot`**：`ros2_robot_interface.utils.discovery` 提供 `GraphSnapshot(node, settle_s, deadline_s, required=())`；viser 的 robot 列表、`connect()` auto-detect、`list_nodes`、`nav2` 检测共用一份，删除 5 个临时 participant。
3. **参数读取异步/缓存**：`_load_joint_category_config()` 拆成 `_read_controller_params_async()` + 事件；首次控制指令前 `ensure_joint_categories()`。可视化场景不需要阻塞。
4. **就绪/重试**：`connect_async()` / `refresh_detection()`；如果快照里没有 WBC 特征话题，允许后续 refresh 重新检测（避免 connect 正好赶上控制器启动导致降级）。
5. **viser 异步加载**：页面先开 → 后台 `_create_session`（connect+URDF+scene）→ 完成后 scene 可见；URDF parse/mesh 结果按 `(urdf_hash, mesh_mtime)` 缓存到 `~/.cache/ros2_viser/`。
6. **fasim**：`Ros2ControlBackend.connect()` 无需改动即可受益；建议加失败重试与“未就绪时面板可见”的状态。

预期：`connect()` **0.06–0.15 s**；viser 页面 ≈1.4 s、机器人 ≈1.8–2.5 s；空图 ≈1.4 s。

### P2 — 可选

- launch 入口懒加载：先起 `ViserServer`（0.02 s）再 import 重依赖，页面 ≈0.4 s 可开。
- 面板按 client 懒绑定（`_reinitialize_client_panels` 里的 `list_nodes` 0.1 s 可去掉）。
- 采集启动指标（各阶段 p50/p95）进日志，防止回退。

---

## 8. 风险与兼容性

| 风险 | 说明 | 缓解 |
|---|---|---|
| 去掉“等图稳定”后，栈未起完时 auto-detect 可能漏检 | 例如 `/ocs2_wbc_controller/target_joint_position` 尚未出现 → 误判 split/单臂 | 有界谓词等待必需话题 + `refresh_detection()` + 失败重试；关键字段缺失时再等一轮 |
| `connect()` 返回后立刻读数据可能为空 | 现在靠 1 s sleep 隐性保证；用户脚本可能依赖 | 提供 `connect(wait_ready_timeout=...)`，默认保持语义（如 0.3 s 等待首帧且提前返回）；文档注明 |
| 参数读取异步后，首次 WBC 命令顺序可能未就绪 | `_controller_joint_order` 暂为空 → 按名字分组 | 首次发送前同步 `ensure_joint_categories()`；或默认 `sync_categories=True`（仅 WBC 时 ~5 ms） |
| publisher 过滤依赖 DDS 及时清理崩溃进程 | 如果上一轮仿真被 kill -9，残留可能仍显示 | 保留现有 `prune_stale_robots_after` 逻辑（5 s 后复查 publisher） |
| 现有测试无 timing 断言 | 纯函数测试为主（`test_discovery_filter.py` 等） | 新增 mock 快照的单测；`profile_ros2_interface_startup.py` 做回归对比 |

---

## 9. 附录

### A. 复现 / 回归工具

```bash
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
cd /tmp   # 避免仓库根目录同名目录遮蔽 editable install

# connect() 分阶段（同样支持 --variant fasim / default）
/home/fiveages/libraries/fa-py-libraries/.venv/bin/python \
  /home/fiveages/libraries/fa-py-libraries/scripts/profile_ros2_interface_startup.py connect --variant viser

# 发现辅助函数 / DDS 节点代价 / 参数服务 RTT
.../profile_ros2_interface_startup.py discovery --param-node /ocs2_wbc_controller

# ros2-viser start() 分阶段（自动加载 robot，headless，不连浏览器）
.../profile_ros2_interface_startup.py viser --port 8097

# 回归单测（P0 新增 tests/test_discovery_snapshot.py）
cd ros2_robot_interface && ../.venv/bin/python -m pytest tests -q

# 说明：本次分析还用了一批一次性原型脚本（fast-all 去 sleep、ideal 单节点、
# 空图/churn 对照）。它们只做 monkeypatch、未改库代码，结论已固化在上面各表；
# 需要复测时用仓库内本脚本即可。
```

### B. 关键代码索引

| 问题 | 文件:行 |
|---|---|
| `connect()` 主流程 / 尾部 sleep | `ros2_robot_interface/ros2_robot_interface/interface/connection.py:52`、`:71` |
| topic 稳定循环 | `ros2_robot_interface/ros2_robot_interface/utils/discovery.py:45`、`:63`、`:69` |
| action 固定等待 | `ros2_robot_interface/ros2_robot_interface/utils/discovery.py:141`、`:152` |
| robot_description 扫描（含第二个临时节点） | `ros2_robot_interface/ros2_robot_interface/utils/discovery.py:122` |
| `list_nodes` / `list_node_parameters` 固定等待 | `ros2_robot_interface/ros2_robot_interface/utils/discovery.py:220`、`:323`、`:351` |
| 控制器参数读取 | `ros2_robot_interface/ros2_robot_interface/interface/joint_categories.py:21`、`:77` |
| Nav2 自动探测 | `ros2_robot_interface/ros2_robot_interface/interface/navigation.py:19`、`:43` |
| `nav_enabled=None` 默认 | `ros2_robot_interface/ros2_robot_interface/config.py:222` |
| viser 启动顺序 / 重复发现 | `ros2-viser/ros2_viser/visualizer.py:2688`、`:2703`、`:416` |
| viser 端口 sleep | `ros2-viser/ros2_viser/network_utils.py:124` |
| viser session / URDF 解析 | `ros2-viser/ros2_viser/visualizer.py:1230`、`:1048`、`:1085`、`:1143` |
| viser 0.2 s sleep ×2 | `ros2-viser/ros2_viser/visualizer.py:408`、`:1283` |
| fasim Control tab 后台 connect | `fasim-motrix/src/fasim_motrix/ui_ros2_backend.py:164`、`ui_ros2_panels.py:311`（外部仓库） |

### C. 备注

- 本次测量时机器上正在跑 `fasim-motrix + OCS2 WBC` 全栈，且图里还有 5–6 个历史遗留的 `robot_description`/`arms_target_manager` participant；这正是“真实、偏脏”的环境，数字可以直接代表现场。
- 节点销毁耗时（0.19–0.35 s）是 CycloneDDS + 大图下的经验值；换 RMW 或换机器会变化，但“临时节点越多越慢”的结构性问题不变。
- 本文所有“优化后”数字均来自进程内原型；未修改 `ros2_robot_interface` / `ros2-viser` 源码。

---

## 10. P0 实施记录（2026-12-04）

### 10.1 改动清单

| 文件 | 改动 |
|---|---|
| `ros2_robot_interface/utils/discovery.py` | 固定 sleep / 计数稳定循环 → 有界图快照 `settle_graph(settle_s, deadline_s, required)`；topic、action、robot_description 发现、`list_nodes`、参数查询全部去掉固定等待；新增 `create_temp_node` / `destroy_temp_node` 供一次连接复用同一个 DDS participant |
| `ros2_robot_interface/interface/connection.py` | `connect()` 用 **1 个临时发现节点**完成 topics + actions + 控制器参数读取（再销毁），之后才创建正式接口节点；删除尾部 `time.sleep(1.0)`；新增 `wait_ready_timeout`（首帧 `joint_states`/`robot_description` 事件）；用 `joint_states` 做有界必需话题等待；Nav2 探测复用正式节点 |
| `ros2_robot_interface/ros_interface.py` | 新增 `_ready_event`（joint_states / robot_description 回调置位）；`_graph_node()` 在有接口节点时直接复用（含 connect 过程中） |
| `ros2_robot_interface/interface/joint_categories.py` | `_load_joint_category_config` 接受共享的 `node/executor`；新增 `reload_joint_categories()` 运行时刷新 |
| `ros2_robot_interface/config.py` | 新增 `discovery_settle=0.05`、`discovery_timeout=1.0`、`connect_ready_timeout=0.2` |
| `ros2-viser/ros2_viser/visualizer.py` | `start()` 先创建 `ViserServer` 再做图发现（浏览器可先打开）；删除启动路径两处 `time.sleep(0.2)`；启动后刷新已在线的浏览器面板 |
| `ros2-viser/ros2_viser/network_utils.py` | 删除 `get_viser_server_port()` 内 0.5 s sleep（`ViserServer()` 构造完成即端口可用） |
| `ros2_robot_interface/tests/test_discovery_snapshot.py` | 新增 6 个无 ROS 图的快照行为单测（required 立即返回、后缀匹配、deadline 上限、settle 窗口、旧参数兼容） |
| `ros2_robot_interface/API_REFERENCE.md` | 新增 `connect()` 启动语义章节；更新 `list_nodes` / `list_node_parameters` 说明 |
| `scripts/profile_ros2_interface_startup.py` | 测量脚本适配新 API（快照策略、imports 计时） |

### 10.2 实测对比

环境同 §1（ROS Jazzy / CycloneDDS / LOCALHOST）。"真机栈"= 实测时正在运行的 `fasim-motrix + OCS2` 全栈（88 topics / 18 nodes）。

| 指标 | 改动前 | 改动后 |
|---|---|---|
| `connect()` 稳态（真机栈，viser 配置） | 7.40 s | **0.34 s** |
| `connect()` 稳态（真机栈，fasim 配置） | 7.37 s | **0.57 s** |
| `connect()` 稳态（真机栈，默认配置含 Nav2 探测） | 7.63 s | **0.64 s** |
| `connect()` 空图 / 无关图 | 19.58 s | **1.29 s** |
| `connect()` 控制器栈启动中（churn） | 12.26 s | **1.50 s** |
| `connect()` 参数服务缺失（stale 图） | 9.37 s | **0.80 s** |
| viser `start()`（真机栈，含发现/连接/URDF/场景） | 12.46 s | **1.27 s** |
| viser 页面可打开（进程 imports ≈1.0 s + 服务器） | ≈5.2 s | **≈1.04 s** |
| viser 机器人出现（imports + start） | ≈13.7 s | **≈2.3 s** |
| viser 空工作区（无机器人，隔离 domain） | ≈18.5 s | **≈0.86 s**（imports 0.76 + start 0.11） |
| `discover_topics()` | 2.91 s（空图 17.05 s） | **0.21 s（真机图）/ 0.066 s（空图）** |
| `discover_actions()` | 1.71 s | **0.22 s（真机图）/ 0.067 s（空图）** |
| `discover_robot_description_topics()` | 3.42 s（空图 17.03 s） | **0.21 s / 0.066 s** |
| `list_node_parameters()` 独立调用 | 1.71 s | **0.51 s**（含临时节点建/销毁；已连接接口内调用 **7 ms**） |
| `set_node_parameters()` | 1.5 s+ | **7 ms**（已连接接口内） |
| `list_nodes()`（已连接） | 0.1 s（固定 sleep） | **< 1 ms** |

> 剩余 0.2–0.35 s 的主要来源：真实 busy 图上**一个临时 DDS participant 的销毁**（隔离图仅 2–6 ms）。这是 P1 要消掉的最后一块。

### 10.3 行为一致性验证

用隔离 domain 的确定性 fake stack（WBC 控制器 + 参数 + action server + 全部话题）在改动前后各采一次自动发现快照：

- `connect()`：7.36 s → **0.32–0.33 s**
- 自动发现结果**逐字段一致**：`is_wbc`、`_wbc_has_body/head_joint_topic`、双臂/单臂配置、末端位姿/目标话题、夹爪控制器、FT/触觉、全部 action 名、`_joint_category_of`、`_controller_joint_order`、`_category_joint_order`、handler 创建情况；
- 唯一差异是新增的 3 个 config 字段（`discovery_*` / `connect_ready_timeout`）。
- 同进程 `connect → disconnect → connect` 3 次循环正常（0.22–0.33 s）；`connect(wait_ready_timeout=0)` 立即返回、数据随后到达。

### 10.4 测试

| 测试集 | 结果 |
|---|---|
| `ros2_robot_interface/tests` | **31 passed**（原 25 + 新增 6） |
| `ros2-viser/tests` | **101 passed, 6 failed**；6 个失败与改动前完全相同（`test_tf_clock_watchdog` / `test_shutdown` 依赖旧版 `ros_interface._ClockWatchTfBuffer` / 旧 API，已用 `git stash` 在改动前复现，与本次无关） |
| `scripts/profile_ros2_interface_startup.py` | `connect` / `discovery` / `viser` 三种模式在真机栈、fake stack、空图下均通过 |

### 10.5 行为变化 / 注意事项

1. `connect()` 返回时不再“保证有数据”：默认最多等 `connect_ready_timeout=0.2s` 的首帧（`joint_states` 或 `robot_description` 任一即返回）。需要旧语义可 `connect(wait_ready_timeout=1.0)`；需要最快可传 `0`。
2. `discovery_timeout`（1.0 s）内等不到 `joint_states` 仍会继续连接（与旧版最终行为一致，但不再阻塞 17 s）。如果接口启动早于控制器，自动发现可能按部分图降级；随后可 `disconnect()/connect()` 重连或调用 `reload_joint_categories()`。fasim 的后台 connect 若与控制器启动竞争，建议 P1 加“发现校验 + 重试”。
3. 参数服务不可用时 0.5 s 快速失败，关节分类回退为名字启发式（旧版同样回退，只是耗时 2 s+3.5 s）。
4. `discover_*` 的 `max_attempts` / `settle_spins` 参数保留但不再使用，旧调用方无需改动。
5. `nav_enabled=None` 的 Nav2 自动探测保留（改用已连接节点，≈0.2 s，主要是 `nav2_msgs` import）。

### 10.6 剩余瓶颈（P1 已落地，见 §11）

| # | 剩余成本 | 现状 | P1 方向 |
|---|---|---|---|
| 1 | 临时发现 participant 的建/毁 | 真实 busy 图 0.2–0.35 s，是 connect 最大固定成本 | 先建正式节点，topic/action/参数共用该节点（单 participant），目标 0.06–0.15 s |
| 2 | 参数服务在全新 participant 上首次发现偶尔 0.2–0.3 s | 真机图偶发 | 走长期存活的接口节点 + 进程级参数缓存 |
| 3 | viser 重复发现（预扫 + connect） | 各 ≈0.2–0.3 s | 共享 `GraphSnapshot`；robot 列表与接口探测复用同一份 |
| 4 | viser URDF parse + scene | ≈0.65 s | URDF/mesh 缓存（按 urdf hash + mesh mtime） |
| 5 | viser imports | ≈1.0 s，页面首开主要剩余成本 | launch 入口先起 server 再懒加载 viser/yourdfpy/rclpy |
| 6 | fasim Control tab 与控制器启动竞争 | 无自动重试（外部仓库） | 发现结果校验 + 重试/刷新（需改 fasim-motrix） |

---

## 11. P1 实施记录（单节点 + 事件驱动 + 共享快照）

P0 落地后剩余的最大固定成本是「临时发现 participant 的建/毁」（真实 busy 图 ~0.2–0.35 s），
P1 已按 §10.6 的清单实现，结果如下。

### 11.1 改动清单

| 文件 | 改动 |
|---|---|
| `ros2_robot_interface/interface/connection.py` | **接口节点即发现节点**：`connect()` 先创建唯一 Node，再用一次性 `SingleThreadedExecutor` 在它上面做有界图快照 + 参数读取，之后才创建订阅/发布器；不再创建/销毁临时 discovery participant。新增 `refresh_detection()`。 |
| `ros2_robot_interface/utils/discovery.py` | 新增 `GraphSnapshot`（一个临时节点回答 topics/actions/robot_description/nodes 多个查询），供 viser 等调用方复用并把结果传给接口。 |
| `ros2_robot_interface/config.py` | 新增 `prefetched_topics` / `prefetched_actions`（跳过重复发现）、`sync_controller_params`（默认 True；False = 后台异步）、`category_params_cache_ttl`（默认 30 s 进程缓存）。 |
| `ros2_robot_interface/interface/joint_categories.py` | 参数读取支持进程级缓存；新增 `_start_async_category_params()` / `ensure_joint_categories()`；`reload_joint_categories(force=...)`。 |
| `ros2_robot_interface/interface/joint_commands.py` | 依赖控制器关节顺序的命令在异步模式下先 `ensure_joint_categories()`。 |
| `ros2_robot_interface/ros_interface.py` | 异步参数事件初始化；disconnect 时释放等待。 |
| `ros2-viser/ros2_viser/visualizer.py` | `_scan_robot_description_topics()` 改为一次 `GraphSnapshot` 并缓存 topics/actions，各 `_create_ros2_interface` 通过 `prefetched_*` 跳过重复发现、`sync_controller_params=False`；`start()` 的机器人自动加载改为**后台线程**（页面先可用），`stop()` 等待在途加载。 |
| `scripts/profile_ros2_interface_startup.py` | viser 模式新增 `robot_ready(after start)` 计时（异步加载）。 |

### 11.2 实测对比（同一台机器；真实栈 = 当时运行的 fasim-motrix+OCS2 全栈，91 topics / 23 nodes）

| 指标 | P0 后 | **P1 后** | 相对最初 |
|---|---:|---:|---:|
| `connect()` DDS participant 数 | 2（临时+接口） | **1** | 4–6 |
| `connect()`（viser 配置） | 0.34 s | **0.114 s** | 7.40 s |
| `connect()`（fasim 配置） | 0.57 s | **0.142 s** | 7.37 s |
| 同进程重连（sync，第 2 次） | ~0.22 s | **0.073 s** | — |
| `connect()`（默认配置含 Nav2 探测） | 0.64 s | **0.289 s** | 7.63 s |
| `refresh_detection()` | 无 | **0.063 s** | — |
| `reload_joint_categories()` | ~1.7 s（临时节点） | **0.014 s** | — |
| 异步参数模式 connect | 无 | **0.126 s**（参数后台完成，`ensure_joint_categories` 保证命令前就绪） | — |
| viser `start()`（阻塞部分） | 1.27 s | **0.33 s**（页面可打开 ≈ imports+0.02 s） | 12.46 s |
| viser 机器人出现（imports+start+后台加载） | ≈2.3 s | **≈2.6 s**（后台，不阻塞页面；其中 URDF 解析 0.38 + 场景 0.97） | 13.7 s |
| viser 页面可打开 | ≈1.04 s | **≈0.91 s**（imports 0.89 + server 0.02） | 5.2 s |
| 空图/无机器人 | 1.29 s（P0） | **≈0.9 s**（发现 deadline 0.3 + 启动开销） | 19.58 s |

> 说明：viser 的 `start()` 现在只做「起服务器 + 一次图快照 + 启动后台加载」，因此返回值不再
> 代表机器人已出现在画面；机器人就绪时间由后台线程决定（真实机器人主要是 URDF 解析 +
> mesh 场景构建）。页面可打开时间不受机器人加载影响。

### 11.3 行为变化与兼容性

1. 默认节点名：未显式配置 `node_name` 时统一为 `ros2_robot_interface`（此前双臂自动检测会命名为
   `…_dual_arm`）。显式声明 `right_end_effector_pose_topic` 或设置 `node_name` 时行为不变。
2. `refresh_detection()` 只刷新检测结果（模式标志/话题/action/关节名单），不会重挂订阅；
   需要新订阅时仍应重连。
3. `sync_controller_params=False` 时，依赖控制器关节顺序的命令会先最多等 2 s 参数就绪；
   参数服务不可用时退化为按名字分组的启发式（与旧行为一致）。
4. 参数缓存默认 30 s，可通过 `category_params_cache_ttl=0` 关闭；
   `reload_joint_categories(force=True)` 或 `refresh_detection()` 会强制重读。
5. viser `stop()` 会等待在途的后台加载（≤10 s）再拆卸，Ctrl+C 退出更安全。

### 11.4 验证

- `ros2_robot_interface/tests`：**38 passed**；`ros2-viser/tests`：**104 passed, 6 failed**
  （6 个失败为 P0 之前就存在的旧测试漂移，与 P1 无关；全程用 `git stash` 对照验证）。
- 真实栈功能测试：sync connect 0.073–0.114 s、async connect 0.126 s（`ensure_joint_categories`
  True、分类 4 组）、`refresh_detection` 0.063 s、`reload_joint_categories` 0.014 s、
  重连 2 次均无 temp participant 残留。
- 假栈（隔离 domain）验证 prefetched 快照路径：connect **0.004 s**（命中参数缓存）、
  viser start 0.23 s、robot_ready 0.25 s。

### 11.5 剩余（P2，已落地见 §12）

- 页面首开仍受 imports（≈0.89 s）限制 → 已在 §12 用「先起 server + 懒加载」解决。
- 机器人出现仍受 URDF parse + mesh 场景构建限制 → 已在 §12 用「碰撞网格懒加载」降低；
  完整磁盘缓存经实测否决（pickle 108 MB）。
- `API_REFERENCE.md` 生成化 → §12 已生成签名/默认值索引并接入测试；语义部分仍手写。


---

## 12. P2 实施记录（页面首开 / 碰撞网格懒加载 / 生成式 API 索引）

### 12.1 改动清单

| 文件 | 改动 |
|---|---|
| `ros2-viser/launch.py` | 入口改为「先起服务器、后加载重依赖」：只 import `viser` + 轻量 `network_utils`，创建 `ViserServer` 并打印 URL，再 import 可视化模块并把 server 交给 `start()`。新增 `--collision-meshes`、`--robot-timeout` 参数。 |
| `ros2-viser/ros2_viser/__init__.py` | 改为 lazy `__getattr__`（`from ros2_viser import …` API 不变），使 launch 入口不被 `yourdfpy/rclpy` 阻塞。 |
| `ros2-viser/ros2_viser/network_utils.py` | `qrcode` 改为函数内 import（页面首开路径不再加载二维码库）。 |
| `ros2-viser/ros2_viser/visualizer.py` | 构造函数接受预创建 `server=`；`_ensure_viser_server()` 复用预创建 server（跳过重复公告）并在注册 hooks 后补绑「提前连上的浏览器」；`ROS2_VISER_STARTUP_LOG=1` 时输出 server/scan/session 分段耗时。 |
| `ros2-viser/ros2_viser/config.py` + `visualizer.py` | 新增 `load_collision_meshes`（默认 **False**）：启动解析不带碰撞网格；「显示 Collision」开关仍按 URDF 声明的碰撞几何显示，首次勾选时在后台重新解析并重建场景（`_reload_session_scene(load_collision_meshes=True)`）。 |
| `ros2_robot_interface/ros2_robot_interface/api_index.py` + `scripts/gen_api_index.py` + `API_INDEX.generated.md` | AST 生成公开类/方法签名、默认值、config 字段、常量（26 个模块，584 行 / ≈38 KB）；`--check` 模式 + `tests/test_api_index.py` 保证不漂移。`API_REFERENCE.md` 保留语义/原理/示例并链接生成索引。 |
| `ros2_robot_interface/interface/connection.py` | 新增 `ROS2_INTERFACE_STARTUP_LOG=1`：输出 total/discovery/params/participants/ready_timeout。 |

### 12.2 实测（真实机器人栈；启动入口 `python ros2-viser/launch.py`）

| 指标 | 最初 | P1 后 | **P2 后** |
|---|---:|---:|---:|
| 浏览器页面可打开（进程启动 → 端口可连） | ≈5.2 s | ≈0.91 s | **0.19 s** |
| `visualizer.start()` 返回（含重依赖 import + 图扫描 + 调度后台加载） | 12.46 s | 0.33 s | **1.30 s**（页面此时早已可开） |
| 机器人 session 完成（连接+URDF+场景，后台） | 13.7 s | ≈1.75 s（warm） | **冷启动 ≈2.5 s / profiler warm ≈1.6 s** |
| 碰撞网格解析（样例 Galbot URDF） | 0.24 s（总 parse 0.29） | 同左 | **0.09 s** |
| `_create_urdf_scene`（同一次真实测量，无碰撞） | — | 0.97 s | **0.76 s** |

> 页面可打开时间用「子进程启动 → TCP 端口可连接」实测；`start()` 返回变慢到 1.3 s 是因为
> 它现在仍要 import 重依赖（但发生在页面已可打开之后）。机器人出现仍以 URDF 解析 + 场景构建
> 为主（这次真实 URDF 60 KB，冷启动 parse 0.78 + scene 1.67）。

### 12.3 磁盘 URDF 缓存的结论（否决）

实现前先实测：把 `yourdfpy.URDF` 对象直接 pickle 需要自定义 `reducer_override`
（对象内部含 `dict_keys`），序列化体积 **108 MB/台机器人**，反序列化与 IO 时间都不优于
重新解析（0.1–0.3 s）。因此**没有**加入磁盘缓存；改为「默认不加载碰撞网格 + 按需加载」，
只用 0.09 s 的视觉网格解析，收益/复杂度比更好。

### 12.4 验证

- `ros2_robot_interface/tests`：**41 passed**（含新增 `test_api_index.py` 3 项）
- `ros2-viser/tests`：**107 passed, 6 failed**（6 个为既有旧测试漂移，与 P2 无关；新增
  `test_urdf_collision_loading.py` 3 项）
- 根测试：**8 passed**
- 真实启动（launch.py）：端口 0.19 s 可连、URL 打印正常、后台 session 正常完成、Ctrl+C 正常退出。
- 空图（无机器人）：页面仍可用、不等待机器人（`robot_ready=n/a`）。

### 12.5 仍可继续（收益递减）

1. `start()` 的 1.3 s 主要是 import `yourdfpy/rclpy`；可把「import 重依赖」与「图扫描」并行，
   或把 `yourdfpy` 延迟到收到 URDF 后（页面/扫描不需要它）。
2. 机器人出现仍受冷启动 trimesh/mesh 加载限制（本次真实机器人 scene_build 1.67 s）；
   若需要，可做**按 mesh 文件**的进程级缓存（不是整 URDF pickle）。
3. `API_REFERENCE.md` 仍有手写的语义部分（生成索引只覆盖签名/默认值）；完整生成化按 §8 方案。


---

## 13. 会话生命周期修复（“老连接清理 / 新连接载入”）

### 13.1 现象

日志序列（真实使用）：`Client 1 disconnected` → `Client 2 connected` → `Switching robot ...` →
面板报 `ROS2RobotInterface not connected` / `Failed to list nodes: rcl node's context is invalid` →
`Activated robot session` → 1 s 后 `Hiding ... no joint_states/TF` → FSM 面板报未连接。
表现为「新机器人加载后自己断开/面板不可用」。

### 13.2 根因

1. **并发析构与绑定竞争**：update 线程的 stale-prune / root-prune 会在另一线程调用
   `_destroy_session()`（断开 interface、销毁 node），而 switch/浏览器绑定线程可能刚取到
   同一 session 并正在初始化面板 → 面板拿到已断开的 interface（`not connected` /
   `context is invalid`）。
2. **浏览器重连重复触发全局 switch**：`_setup_client_view()` 对已加载的机器人仍调用
   `_request_robot_switch()`，与后台自动加载并发，造成重复激活。
3. **销毁 session 未清理所有 client 面板**：`_destroy_session()` 只清理“当前 active”的 UI，
   其它浏览器面板仍指向被销毁的 interface。
4. **`joint_state_timeout=3.0` 把数据短暂中断当成“未连接”**，面板/`is_connected` 误判。
5. **新 session 复用旧图快照**：仿真重启后 topic/控制器集合可能变化；`connect()` 用启动时的
   `prefetched_topics` 会订阅到旧图，表现为“connected but silent”。
6. **刚激活的 session 可能在替换数据到达前被 stale-prune 隐藏**（旧 `created_ts` 已过宽限期）。

### 13.3 修复

| 修复 | 位置 |
|---|---|
| 会话健康检查 + 一次自动重连；不可用则丢弃重建，面板只在接口可用时绑定 | `_ensure_session_connected()`、`_activate_session()`、`_reinitialize_client_panels()`、`_switch_robot()` |
| `_destroy_session()` 先解除**所有**浏览器面板（清 selected/controls/queued + 重置 picker） | `_destroy_session()` |
| 浏览器重连时若 session 已加载且健康 → **直接绑定**，不再触发全局 switch | `_setup_client_view()` |
| `_session_lock` 串行化 session 创建/激活/销毁与 prune；`_client_views_lock` 串行化浏览器视图增删；late-bind 逐 client 容错 | `_switch_robot()`、`_destroy_session()`、`_setup_client_view()`、`_teardown_client_view()` |
| viser 的 `joint_state_timeout` 改为 `0`：`is_connected` 只表示 ROS 连接状态；数据过期由消息时间戳/隐藏策略判断 | `_create_ros2_interface()` |
| 新 session 创建前按需刷新图快照（超过 2 s 或未知该 robot 才扫描，避免启动重复扫描） | `_create_session()`、`_scan_robot_description_topics()` |
| 刚激活的 session 在宽限期内不被 stale-prune 隐藏；消失/不可用后的旧 session 会被替换 | `last_activation_ts` + `_maybe_prune_stale_sessions()` |
| 面板绑定失败时不置 `controls_bound=True`，避免后续永久跳过 | `_activate_session()` |

### 13.4 验证

- 新增 `tests/test_session_lifecycle.py`（4 项）：连接健康/重连失败、销毁 session 解除所有
  浏览器绑定。
- 隔离补丁机器人仿真（旧仿真停止 → 新仿真启动）：
  - 正常重启：旧 session 被释放，新 session `connected=True / joint_state_ok=True /
    stale_hidden=False / 收到新数据`；
  - 并发压力（prune 线程 + 连续 10 次 switch）：无异常、无“not connected / context is invalid”，
    新 session 健康。
- `ros2-viser/tests`：**112 passed, 6 failed**（6 个为既有旧测试漂移，与本次修复无关；新增 `test_session_lifecycle.py` 5 项）。
- 启动性能未回退：假栈 viser `robot_ready` 0.25 s（条件刷新图快照，避免重复扫描）；
  真实入口页面仍 ≈0.19 s 可打开。


---

## 14. 空闲期自动发现机器人（无会话时定时扫描 → 自动连接）

### 14.1 需求

打开 viser 时机器人还没起来（或仿真重启后会话已被释放）：viser 应自己定时扫描 ROS 图，
一旦在默认工作空间（根命名空间）发现机器人，就自动建连、加载模型并绑定面板，无需手动刷新。

### 14.2 实现

| 项 | 说明 |
|---|---|
| 配置 | `auto_discover_interval`（默认 **1.5 s**，`0` 关闭）、`auto_load_discovered_robot`（默认 `True`）、`auto_load_settle`（默认 **0.5 s**） |
| 扫描线程 | `start()` 启动 `ros2-viser-auto-discover` 守护线程；`stop()` 先停线程、关闭扫描节点，再拆会话/ROS context |
| 扫描开销 | **一个常驻 GraphSnapshot 节点**（仅 1 个 DDS participant）复用多次扫描；每次 `topics(settle_s=0.02)` + publisher filter，避免每 3 秒新建/销毁 participant |
| 触发条件 | 仅当：无任何 session、无 switch 在途、用户未显式选择「空工作空间」（`_auto_load_suppressed`）、配置开启 |
| 选择规则 | `pick_auto_load_topic()`：根 `/robot_description`（默认工作空间）优先；只有一个命名空间机器人也自动加载；多个命名空间时等用户选择（同时刷新 picker 选项） |
| 自动连接 | 复用 `_request_robot_switch()`（后台线程）→ 接口 connect → URDF/场景 → `_bind_waiting_clients` 绑定已连接浏览器 |
| 用户手动「空工作空间」 | 暂停自动加载，直到点「刷新机器人列表」或手动选择机器人（`_auto_load_suppressed`） |
| 仿真重启 | 旧 session 被 prune 释放后，扫描线程自动发现新发布的机器人并重新加载 |

### 14.3 实测（隔离 domain + 假机器人栈）

| 场景 | 结果 |
|---|---|
| 先开 viser（无机器人）→ 3 s 后启动机器人 | 3 s 内扫描到 `/robot_description`，自动加载：`connected=True / joint_state_ok=True / stale_hidden=False` |
| 用户显式选择空工作空间 → 机器人才出现 | 5 s 内不自动加载（保持空场景）；清除抑制（等价「刷新」）后自动加载 |
| 无人为操作、仿真重启 | 旧会话释放后自动发现并连接新会话（见 §13 生命周期测试） |

### 14.4 测试

- 新增 `ros2-viser/tests/test_auto_discovery.py`（8 项）：选择规则（根/单命名空间/多命名空间/
  prefer 开关）、配置默认值、tick 去重刷新、抑制/已加载/切换中跳过。
- 全套：`ros2-viser/tests` **127 passed, 6 failed**（6 个为既有旧测试漂移；§16 后总数）。


---

## 15. WBC 模式识别修复（早期连接导致的“非 WBC”误判）

### 15.1 现象

启动多款带 WBC 的机器人时，viser 里 WBC 面板/全身控制不出现（FSM 面板只有基础状态）。

### 15.2 根因

P1/P2 后 viser 会在 `/robot_description` 出现时**尽快自动连接**（页面优先 + 自动发现）。但控制器栈
通常晚于 `robot_state_publisher` 广告话题：

- 连接时的图快照里还没有 `/ocs2_wbc_controller/target_joint_position`（以及 body/head 子话题、
  WBC action），`auto_detect` 于是判定 `is_wbc=False`；
- 非 WBC 会话不会创建 `wbc_state/wbc_capabilities` 订阅，也不会创建 body/head target 发布器；
- 之后控制器话题出现也没有任何重检测机制 → WBC 面板永远缺失。

另外旧逻辑只在启动/手动刷新时扫描一次，仿真重启、控制器晚启动都容易错过。

### 15.3 修复

| 修复 | 说明 |
|---|---|
| 自动加载 settle | `auto_load_settle`（默认 1 s）：发现机器人后先观察一段时间，再强制刷新图快照并连接，尽量把已就绪的 WBC/action 话题一起带入 |
| **WBC 模式监视（升级重载）** | 加载后 `wbc_mode_reload_timeout`（默认 30 s）内，每 `wbc_mode_watch_interval`（默认 2 s）检查图；若出现 `ocs2_wbc_controller` 模式话题（含 body/head 子话题）而当前会话不是 WBC → 自动销毁并重载该会话，建立完整 WBC 订阅/发布器 |
| 作用域正确 | `graph_mode_signature()` 同时识别 `/{prefix}/ocs2_wbc_controller/...` 命名空间话题与全局回退，多个机器人各自按 `topic_prefix` 判定 |
| 防止重载风暴 | 每个会话只安排一次模式重载；切换在途时进入 pending 队列，在一次 switch 结束后统一应用 |
| 失败降级 | 若重载后仍检测不到，不再重复重载（`mode_reload_scheduled`），保持普通模式 |

配置项（`ROS2ViserConfig`）：`auto_load_settle`、`wbc_mode_reload_timeout`、`wbc_mode_watch_interval`。

### 15.4 实测（假机器人：先发 robot_description/joint_states，3 s 后才启动 WBC 话题）

| 阶段 | 结果 |
|---|---|
| 初始自动加载 | `is_wbc=False`、无 `wbc_state` 订阅（复现用户现象） |
| 3 s 后 WBC 控制器话题出现 | 监视器检测到迟到的 WBC 模式并重载会话 |
| 重载后 | `is_wbc=True`、`wbc_state/wbc_capabilities` 均收到、`body/head` 子话题识别为 True、body target 发布器存在、控制器关节分类 4 组 |

验证脚本：`/tmp/wbc_test/wbc_late_test.py`（隔离 domain 101），输出 `WBC_UPGRADE_OK`。

### 15.5 测试

- 新增 `tests/test_auto_discovery.py` 中 5 项：`graph_mode_signature`（命名空间/全局/无 WBC）、
  迟到 WBC 触发重载、已是 WBC 不重载。
- `ros2-viser/tests`：**124 passed, 6 failed**（6 个为既有旧测试漂移）。


---

## 16. 旧连接清理 / 新连接发现提速

### 16.1 问题

15:05:50 第一次激活，15:06:25 才打印 `Removing robot ... no publisher`（约 35 s），之后才开始找新机器人。
两个拖慢点：

1. **清理节流与宽限期绑定**：旧逻辑每 `prune_stale_robots_after`（默认 5 s）才检查一次，
   且要先等满 5 s 静默才去看 publisher；最坏要 ~10 s 才能释放一个已经停止的仿真。
2. **多机器人共享 `/tf` 导致误判存活**：`tf_last_msg_time` 是接口级时间戳，同一根命名空间下
   其它机器人的 `/tf` 消息会不断刷新它，已停止的机器人看起来一直“有数据”，进一步延迟清理
   （用户同时跑了多款 WBC 机器人，正是这个场景）。
3. 新机器人发现依赖清理完成后的 3 s 扫描 + 1 s settle，串联后更慢。

### 16.2 修复

| 修复 | 说明 |
|---|---|
| 清理检查独立节拍 | 新增 `prune_check_interval`（默认 **0.5 s**），不再与 5 s 宽限期绑定 |
| “publisher 消失”快速释放 | 新增 `prune_remove_missing_after`（默认 **1.5 s**）：publisher 没了只需 1.5 s 静默就释放会话，不再等 hide 宽限 |
| publisher 检查提前 | 每次检查先查 publisher；新鲜数据直接跳过图查询（保持 100 Hz 更新循环开销不变） |
| **按 frame 的 TF 存活** | 接口记录 `tf_frame_last_time[child_frame_id]`，新增 `get_last_tf_time(frames)`；viser 只用本机器人 URDF link 的 TF 时间判断存活，其它机器人的 `/tf` 不再“续命” |
| 发现间隔加快 | `auto_discover_interval` 3→**1.5 s**、`auto_load_settle` 1→**0.5 s**、`wbc_mode_watch_interval` 2→**1 s**；WBC 迟到升级仍由模式监视兜底 |

### 16.3 实测（隔离 domain + 假机器人栈，全部默认配置）

| 动作 | 耗时 |
|---|---|
| 首次启动机器人 → 自动发现并连接 | **2.13 s** |
| 仿真停止（publisher 消失）→ 旧会话释放 | **1.16 s** |
| 新仿真启动 → 新机器人自动连接 | **1.59 s** |

对比旧逻辑：释放最坏 ~10 s（5 s 检查节拍 + 5 s 静默），且串联 `3 s 扫描 + 1 s settle`，
新机器人通常要 10–15 s 才出现；多机器人共享 `/tf` 时可能更久（用户日志里的 35 s）。

### 16.4 测试

- `test_stale_robot_pruning.py` 新增：publisher 消失快速释放（不等 hide 宽限）、
  检查节拍、共享 `/tf` 下其它机器人不“续命”。
- `ros2_robot_interface/tests/test_tf_liveness.py` 新增 2 项：按 frame 记录/查询 TF 时间。
- 全套：`ros2-viser/tests` **127 passed, 6 failed**（6 个为既有旧测试漂移）；
  `ros2_robot_interface/tests` **43 passed**；根测试 8 passed。


---

## 17. HUD 同步：RViz 误差 / 遥操 HUD → viser

### 17.1 viser 本身支持 HUD 吗？

- **没有 RViz 那种直接画在 3D 视口上的 Ogre Overlay**。
- viser **1.0.x** 只有一个主控制面板，无法把 HUD 与功能面板拆成两个窗口。
- viser **1.1.x 起提供官方 Standalone panels**（`gui.add_panel()`）：独立、可拖动 /
  停靠 / 浮动的面板，可用 `add_tab()` 添加内容，用 `dock_left()/dock_right()/float()` 摆位。
  这正是 HUD 需要的“和功能面板分开”的能力；
- 因此已把 venv 的 viser 从 1.0.30 升级到当前最新 **1.1.1**（`pyproject.toml` 固定
  `viser>=1.1.1`），HUD 使用独立面板：**默认悬浮在左上角**（16/16 px，宽 330 px），
  功能面板仍在主控制面板；比把 HUD 塞进主面板更接近 RViz 的 HUD 体验。
- 仍不是“画在视口上”的 overlay：独立面板是浏览器窗口；若需要严格视口叠加，需要自定义
  client 侧渲染（当前未做）。

### 17.2 迁移内容

新增 `ros2_viser/hud.py`（每机器人一份共享 telemetry + 每浏览器渲染）：

| RViz Display | viser 实现 |
|---|---|
| `TargetErrorDisplay` | `ErrorHudTelemetry`：订阅 `left/right/body/head_current_pose` 与对应 `current_target`、`mpc_timing`；用 `fsm_state` 门控（仅 OCS2=3）；按 WBC `current_state` 判断哪些末端启用；位置误差 mm（绿 ≤5、黄、红 ≥20）、姿态误差 deg（绿 ≤1、黄、红 ≥5）、1 s 超时/无效灰显、frame 不一致提示、最近 5 s unicode 趋势线；MPC 卡显示 solve ms、`OK`/`OVER PERIOD`、Waiting |
| `TeleopModeDisplay` | `TeleopHudTelemetry`：订阅 `teleop/mode_state`、`teleop/optical_r0_caps`、`teleop_mode`、`control_input`；事件总线卡（TELEOP/MIRROR/L/R RUN-PAUSE/STICK 或 CHASSIS/GRIP）+ control_input 卡（TARGET、MIRROR、SPD）；颜色与 RViz 一致；按 enabled/active 显示 |
| 腰部遥操语义 | `BODY_TRACKING` 时小摇杆控制腰部：左右两列显示 `WAIST L` + `XY`/`ROLL`（`body_stick_plane`）和 `WAIST R` + `ZYAW`/`PYAW`（`body_right_stick_plane`）；底盘模式 `CHASSIS`（`XY`/`YAW`），普通 `STICK L/R`；渲染时同步 WBC state，晚到的 transient-local 状态也能补上语义 |
| 对称布局 | 遥操行改成左右等宽两列（L/R、WAIST L/R、GRIP L/R），control_input 改成 TARGET/MIRROR/SPD 三等宽列，不再全部挤在左侧或被裁切 |
| TELEOP OFF 隐藏 | `teleop/mode_state` 有效但 `enabled=false` 或 `update_mode=false`（TELEOP OFF）时，整块遥操 HUD 返回空并隐藏，不再显示灰色 OFF 卡片；重新 ON 后恢复 |
| `Scale` | 由浏览器缩放/`hud_rate` 控制；不单独提供比例属性 |
| 独立面板 | `client.gui.add_panel()` + `HUD` tab；默认 `float(x=16,y=16)` 悬浮左上角，可用 `hud_panel_dock` 改为 `right`/`left`/`float`；面板仅在 HUD 激活时显示 |
| 浅色 HUD | 白底卡片 + 细边框 + 柔和阴影，深色文字；卡片 `min-width:300px`，面板初始宽 340 px；`TRACKING ERROR` 标题单独一行，**MPC 行放在标题下一行**，再下面是 `POS/ANG/5S` 列与误差行 |
| 左右留白一致 | viser 的 markdown 容器原生是 `max-width:95%` + `padding-inline`，导致卡片右侧比左侧多一截；HUD 用 `div:has(> .rv-hud-card){max-width:100%!important;padding-inline:10px!important}` 覆盖为左右各 10 px（CDP 实测卡片 26..346，面板 16..356，两侧各 10 px） |
| 半透明玻璃面板 | `hud_transparent=True`（默认）：`div.mantine-Paper-root:has(.rv-hud-card)` 把**仅 HUD 的独立面板**改为 `rgba(255,255,255,.34)` + `backdrop-filter:blur(14px)`，卡片 `rgba(255,255,255,.50)`；主控制面板保持不透明。CDP 实测 HUD Paper `bg=rgba(255,255,255,0.34)`、`bf=blur(14px) saturate(1.15)`，其它 Paper 仍为 `rgb(255,255,255)` |
| HUD 点击（事件发布） | 暂未迁移（浏览器侧边 GUI 没有视口命中测试）；需要时可在 cards 下加按钮发布 `teleop/controller_state` |

实现细节：

- 订阅用**相对话题名**建在机器人 interface 节点上（节点已在机器人 namespace），多机器人
  自动跟随各自 namespace，与 RViz 的“同 namespace”约定一致。
- telemetry 按 session 创建/销毁；每个浏览器只创建/销毁自己的 markdown handle，10 Hz 刷新，
  内容不变时不写 websocket。
- WBC state / FSM 复用接口已有订阅缓存，不重复订阅。
- 新增配置：`enable_error_hud`（默认开）、`enable_teleop_hud`（默认开）、`hud_rate`（默认 10 Hz）、
  `hud_panel_dock`（默认 `float`，可选 `left`/`right`/空）、`hud_panel_float_x/y`（默认 16 px）、
  `hud_panel_width`（默认 340 px）、`hud_transparent`（默认开，半透明玻璃面板）。
- 依赖：`ros2-viser/pyproject.toml` 固定 `viser>=1.1.1`；若运行环境仍是 1.0.x，代码会退化为
  主面板内的独立 markdown 折叠块（不会崩）。

### 17.3 验证

- 单元测试 `ros2-viser/tests/test_hud.py`（10 项）：颜色阈值、误差公式（mm/deg）、趋势线、
  OCS2 门控、WBC 启用行过滤、stale/超时、遥操两卡显隐与颜色、SessionHud 组合/清理、
  每浏览器 HUD handle 创建/刷新/清理。
- 隔离 domain + 假机器人栈（发布 pose/target/fsm/WBC/mpc/teleop 话题）：
  `SessionHud` 实收数据并渲染出 `MPC 2.50 ms OK`、`LEFT/RIGHT ARM POS 4.00 mm`、
  `TELEOP ON / MIRROR ON / SPD HIGH`，输出 `HUD_INTEGRATION_OK`。
- 无头 Chrome 打开升级后的 viser 1.1.1 页面并截图：独立 `HUD` 浮动面板（左上角）显示深色
  卡片——`TRACKING ERROR` + `MPC 2.50 ms OK`、`LEFT/RIGHT ARM/BODY/HEAD` 的 `POS/ANG/5s`
  列、`TELEOP ON / MIRROR ON / L RUN / R RUN / STICK / GRIP`、`CONTROL INPUT ARM R /
  MIRROR ON / SPD HIGH`；与主控制面板分离，原始 HTML/CSS 卡片渲染正常。
- 全套：`ros2-viser/tests` **150 passed, 6 failed**（6 个为既有旧测试漂移）；
  `ros2_robot_interface/tests` 43 passed；根测试 8 passed。


---

## 18. 会话销毁后的“空工作空间”回显阻塞自动发现

### 18.1 现象

浏览器连着的 viser 在机器人/仿真断开后，会话被 stale-prune 释放；随后 picker 显示“空工作空间”，
`_auto_load_suppressed` 被置真，下一次仿真启动后不会自动加载，必须手动点“刷新机器人列表”。

### 18.2 根因

1. `_destroy_session()` 清理浏览器时调用 `_set_client_robot_dropdown(view, None)`；
2. 该函数原本只对**非空**写入设置 `snap_guard`（3 s 防回显），空写入没有防回显保护；
3. 浏览器把空值回显给 `_on_client_robot_dropdown_changed()`；此时 `view.controls_bound` 已被清空，
   于是被当成“用户主动选择空工作空间”→ `_auto_load_suppressed = True`，并请求切换到空工作空间；
4. 自动发现循环在 `_auto_load_suppressed` 为真时不再加载新机器人。

### 18.3 修复

| 修复 | 说明 |
|---|---|
| 程序化空值回显保护 | `ClientView.empty_echo_guard_until`：重置为空的**写入前**就设置 3 s guard（在 `_destroy_session` 开始和 `_set_client_robot_dropdown` 开头都 arm）；
handler 在 guard 内收到空值回显直接忽略（不切换、不置 `_auto_load_suppressed`） |
| 竞态修复 | viser 1.1 的 picker 回调在 worker 线程分发，回显可能在 options/value 写入过程中就到达；guard 必须在第一次 GUI 写之前 arm，否则回显会抢跑 |
| 用户主动选空仍有效 | guard 过期后的空选择仍按原语义处理（抑制自动加载，直到刷新/手动选择）；stale-prune 不会覆盖用户的显式选择 |

### 18.4 验证

- 回归测试（3 项）：
  - `test_programmatic_empty_reset_echo_does_not_suppress_auto_load`；
  - `test_genuine_empty_pick_still_suppresses_auto_load`；
  - `test_pruning_does_not_override_an_explicit_empty_workspace_choice`。
- **端到端**：真实无头 Chrome 连接 viser（有浏览器 picker 回显）→ 启动仿真自动加载 → 停止仿真：
  会话释放后 `_auto_load_suppressed=False`、`_switching_robot=False`；再启动仿真，**自动加载第二个机器人**，
  输出 `ECHO_TEST_OK`。
- 全套：`ros2-viser/tests` **150 passed, 6 failed**（6 个为既有旧测试漂移）；
  `ros2_robot_interface/tests` 43 passed；根测试 8 passed。
