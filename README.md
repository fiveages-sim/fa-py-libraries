# fa-py-libraries

聚合并快速启动以下 ROS2 相关 Python 包（均为 git 子模块，由 `./init.sh submodules` 拉取）：

- `ros2_robot_interface` — 机器人接口 / 关节录放
- `ros2-viser` — 可视化
- `vr_pose_publisher` — VR 遥操位姿发布（Vuer / XRoboToolkit）
- `xr_hand_retarget` — 灵巧手映射（XHand1 / Wuji / Linker O6·L6·O7）
- `ros2_stereo_view_synthesis` — 无 ROS 依赖的标定 RGB-D → 虚拟双眼算法库（CPU 参考 + OpenGL GPU 后端，支持透视/等距柱状；由 `vr_pose_publisher` 在视频子进程内调用，不发布合成图像话题）

## 目录结构

- `init.sh`：初始化（子模块、按 backend 建环境、依赖安装）
- `run.sh`：快速启动（按配置激活环境后启动常用入口）
- `configs/local.yaml`：本机换手与遥操白名单参数（从 `local.yaml.example` 复制；已 gitignore）
- `configs/local_xr.sh`：`run.sh` 读取的本地 XR 路径 / 手型映射
- `scripts/vr-bag.sh`：VR `/teleop/*` ros2 bag 录制 / 回放 / 清理
- `release.sh`：发布打包（更新子模块后生成 zip → `dist/`）
- `.fa-env.toml`：选择 `run.sh` / `install` 使用 **conda** 还是 **uv**
- `scripts/fa-env.sh`：环境配置与激活（供上述脚本共用）

## 环境配置

编辑仓库根目录 `.fa-env.toml`：

```toml
backend = "conda"   # conda | uv

[conda]
name = "fa-ros2"

[uv]
venv = ".venv"

[ros2]
workspace = "~/ros2_ws"   # 配置后 run.sh 激活时会 source
```

| 方式 | 说明 |
|------|------|
| `./init.sh set-backend uv` | 写入 `backend`，之后 `run.sh` 走 uv |
| `.fa-env.local.toml` | 个人覆盖（已 gitignore），优先级高于 `.fa-env.toml` |
| `FA_ENV_BACKEND=uv ./run.sh viser` | 单次临时覆盖 |

`init.sh env` 会按 `backend` 创建环境；切换 backend 后可再次执行，不会主动删除已存在环境。

## 快速开始

### 1) 初始化

```bash
./init.sh all
```

等价于：

1. 初始化子模块并切到各子模块最新 `main`
2. 按 `backend` 创建环境（默认 Python `3.12`）
3. 激活环境后按顺序安装：`ros2_robot_interface` → `ros2-viser` → `vr_pose_publisher` → `xr_hand_retarget`

灵巧手额外步骤（按需）：

```bash
cp configs/local.yaml.example configs/local.yaml   # 改 hands.type
# XRoboToolkit（Pico App + PC Service）：
./init.sh install-xrobotoolkit-pc-service
./init.sh install-xrobotoolkit
```

### 2) 启动

```bash
./run.sh
```

进入交互菜单；也可直接传子命令（见下）。光学腕 + 灵巧手：

```bash
./run.sh vr-xrt-service
./run.sh vr-xrt wrist          # 交互选手型，或事先设好 local.yaml
# 临时换手 / 仅光学腕（无灵巧手）：
FA_HAND=o6 ./run.sh vr-xrt wrist
FA_HAND=none ./run.sh vr-xrt wrist
# 等价：./run.sh vr-xrt wrist --no-hands
```

## 本地 XR / 换手配置

**本机只改** `configs/local.yaml`（已 gitignore；无则从 `local.yaml.example` 复制）。优先级：`FA_HAND` / `FA_HAND_CONFIG` 环境变量 > `local.yaml`。

```yaml
hands:
  source: xrt
  type: xhand1         # xhand1 | wuji | o6 | l6 | o7

teleop:
  publish_hz: 120
  retarget_hz: 80

command:
  max_velocity: 6.0
  filter_cutoff_hz: 10.0
  allowed_fsm_states: [3, 4]
```

| `type` | 算法 | 说明 |
|--------|------|------|
| `xhand1` | `vector` | AnyDex KeyVector |
| `o6` / `l6` / `o7` | `curl` | Linker 手套 curl |
| `wuji` | `official` | `wuji-sdk`（随 `./init.sh install`） |
| `none`（仅 env / `--no-hands`） | — | 只发光学腕 EE，不启灵巧手；不写入 `local.yaml` |

完整白名单与顺畅度旋钮见 [xr_hand_retarget/docs/user/SWITCH.md](xr_hand_retarget/docs/user/SWITCH.md)。

## 命令入口

`./run.sh --help` 是启动命令的唯一来源（`run.sh` 的 `usage()`，由 `tests/test_repo_contract.py` 保证文档不重复维护命令表）；不带参数进入交互菜单。


### XRoboToolkit 后端（可选）

与默认的 Vuer/WebXR 并列，可用 Pico **XRoboToolkit App + PC Service** 作为输入，发布同一套 `/teleop/*` 话题。官方组件说明见 [XR-Robotics](https://github.com/XR-Robotics)。

```bash
./init.sh install-xrobotoolkit-pc-service
./init.sh install-xrobotoolkit

./run.sh vr-xrt-service
./run.sh vr-xrt controller   # 手柄 6DoF 控臂 + 扳机夹爪
./run.sh vr-xrt wrist        # 光学腕 6DoF 控臂 + 灵巧手（空手手势）

./run.sh vr-xrt-service stop
```

| 对比 | `./run.sh vr` | `./run.sh vr-xrt controller` | `./run.sh vr-xrt wrist` |
|------|---------------|------------------------------|-------------------------|
| 输入 | 头显浏览器 WebXR（Vuer） | XRT 手柄 | XRT 光学腕 + 手势 |
| 头显 App | 浏览器 | XRoboToolkit Unity App | 同左 |
| 末端 | 位姿 + 夹爪（扳机） | 位姿 + 夹爪 | 位姿 + 灵巧手 `q_des` |
| 发布话题 | `/teleop/*` | `/teleop/*`（相同契约） | 同左 + 手命令 |

#### 体感追踪器（可选，仅 `vr-xrt`）

用 Pico 体感追踪器（Tracker Independent Tracking）时：

1. 在头显内完成追踪器**配对与校准**；
2. 打开 XRoboToolkit App 控制面板，**开启 Motion / Tracker 追踪开关**（未开启时 SDK 数据里不含
   `Motion` 字段，节点不会发布对应话题）；
3. 启动 `./run.sh vr-xrt` 后，追踪器数据一到话题就按序列号**自动注册并出现**（最多 3 个，
   无需任何开关；运行中随时在头显里开关追踪都会实时反映）：

```bash
ros2 topic list | grep '/teleop/tracker_'
ros2 topic echo /teleop/tracker_<SN>_pose
```

某个追踪器连续 **5 秒**无数据时，节点会自动销毁其话题；重新开启追踪后自动恢复。

位姿与头显/手柄处于同一世界坐标系（`geometry_msgs/Pose`，单位米）；详细契约见
`vr_pose_publisher/docs/PROTOCOL_CN.md` 的「体感追踪器位姿话题」一节。

#### 将 ROS 图像接入头显画面（可选，仅 `vr-xrt`）

把任意 ROS2 图像话题（仿真相机、RealSense 等）实时显示到头显 **XRoboToolkit App →
Remote Vision** 面板。基于官方 `XRoboToolkit-Orin-Video-Sender` 的 H.264 TCP 协议，
单目画面会自动复制成左右两半以复用内置的 ZEDMINI 立体视频源（无需改头显配置）。

```bash
# 安装编码依赖（PyAV，自带 ffmpeg/libx264）
./init.sh install-video

# 视频传输只能通过命令行显式启用：交互菜单不会询问，未设置时只跑姿态遥操
XR_IMAGE_TOPIC=auto ./run.sh vr-xrt                # 自动搜索 RGB 话题
XR_IMAGE_TOPIC=/head_camera/rgb ./run.sh vr-xrt    # 直接指定话题
XR_IMAGE_TOPIC= ./run.sh vr-xrt                    # 留空 = 不启用

# 双目沉浸式全景：再给一路右眼话题（两路可同名做伪立体）
XR_IMAGE_TOPIC=/cam/left XR_IMAGE_TOPIC_RIGHT=/cam/right ./run.sh vr-xrt
XR_IMAGE_TOPIC=auto XR_IMAGE_TOPIC_RIGHT=auto ./run.sh vr-xrt

# 不确定话题名时，先列出候选（编号仅用于人工查看，启动时直接写话题名）
python vr_pose_publisher/launch_xrobotoolkit.py --list-image-topics
```

也可把节点参数直接透传：`./run.sh vr-xrt wrist --video-topic /head_camera/rgb`
（`--video-topic-right` 开启双目，`--no-video` 强制关闭）。

图像桥由 `XRTargetNode` 拉起的**独立子进程**承载，图像订阅、H.264 编码、TCP
推流全在子进程内完成：视频链路的崩溃或卡顿不会影响 `/teleop/*` 姿态发布，
反之姿态遥操也不会被编码拖累。详见
[`vr_pose_publisher/docs/ROS_IMAGE_TO_VR_CN.md`](vr_pose_publisher/docs/ROS_IMAGE_TO_VR_CN.md)。

头显端：XRoboToolkit App → **Remote Vision** → 视频源选 **ZEDMINI** → **Listen** →
输入 PC 的 IP → **Confirm**。双目沉浸式全景则改选 **PANORAMA_SBS_2560x640**
（或 `PANORAMA_TOP_BOTTOM_1280x1280` / `PANORAMA_MONO_1280x640`）；头显版本过低时
会报错并自动回退为平面左右分屏。

无头显时可用模拟客户端验证：

```bash
python vr_pose_publisher/tests/fake_headset_client.py --port 13579 --frames 60 --save /tmp/out.h264
ffplay /tmp/out.h264
```

完整说明（参数、环境变量、自动搜索规则、布局、排障）见
[`vr_pose_publisher/docs/ROS_IMAGE_TO_VR_CN.md`](vr_pose_publisher/docs/ROS_IMAGE_TO_VR_CN.md)。

若有一台或多台已标定、深度已注册到彩色图的相机，视频子进程还可以通过
`XR_STEREO_RIG` 直接调用 `ros2_stereo_view_synthesis`，在内存中生成左右虚拟眼并
送入现有编码链路；这条路径不发布任何合成图像话题，标定、内参、外参和深度单位
全部来自显式相机组配置。默认由相机标定自动推导透视视场，并可按头显协商结果输出等距柱状全景；只做保守小范围填补，不做生成式补洞，详见
[`vr_pose_publisher/docs/ROS_IMAGE_TO_VR_CN.md`](vr_pose_publisher/docs/ROS_IMAGE_TO_VR_CN.md)
的“6.3 标定 RGB-D 直接合成（透视 / 等距柱状）”和
[`ros2_stereo_view_synthesis/README.md`](ros2_stereo_view_synthesis/README.md)。

### VR 遥操录包 / 回放

将 VR 发布的 `/teleop/*` 话题录制为 ros2 bag，之后可离线回放以模拟 VR 输入。底层脚本为 `scripts/vr-bag.sh`，推荐通过 `run.sh` 调用。

**前置条件**

- **录制**：另一终端已运行 `./run.sh vr` 或 `./run.sh vr-xrt …`，且 VR 设备已连接
- **回放**：**不要**同时运行 VR 发布节点（避免 `/teleop/*` 冲突）；控制栈与 `VRInputHandler` 需已运行；回放前建议机器人置于 HOLD

**录制**

```bash
./run.sh vr-record
./run.sh vr-record --name grasp_demo
```

操作：输入会话名（可选）→ Enter 开始 → 遥操 → 再 Enter 停止。bag 默认在 `xr_bags/`（可用 `XR_BAG_DIR` 覆盖）。

录制话题：`/teleop/head_pose`、`/teleop/left_ee_pose`、`/teleop/right_ee_pose`、`/teleop/controller_state`、`/teleop/thumbstick_axes`、`/teleop/trigger_values`

体感追踪器话题（`/teleop/tracker_<SN>_pose`）名字带序列号，**录制时会按当前 ROS 图自动追加**；回放「核心范围」时也会自动带上该 bag 里实际录到的追踪器话题。未开启追踪器时不会追加，不影响原有流程。

**回放 / 清理**

```bash
./run.sh vr-playback
./run.sh vr-playback --file xr_bags/grasp_demo_20260707_150930 --rate 1.0 --count 3
./scripts/vr-bag.sh playback --no-stub   # 不启虚拟 xr_target_node

./run.sh vr-bag-clean              # 交互选择
./run.sh vr-bag-clean --all        # 删全部（需确认）
```

> 回放仅重放 VR 输入层。手臂是否跟随还取决于 FSM / UPDATE 等控制逻辑，详见 `vr_pose_publisher/README_CN.md`。

## 发布打包

使用 `release.sh` 将精简源码打成 zip（临时目录 staging，不改动工作区）。默认**不**打入 `dependencies/`、本地环境与录包数据；现场再按需安装。

```bash
./release.sh
./release.sh --package-no-git
./release.sh --package
./release.sh -o /path/to/fa-py-libraries.zip
./release.sh --package-no-git --skip-submodules   # 离线：按当前检出打包
```

- 默认输出：`dist/fa-py-libraries-<时间戳>[_nogit].zip`（`dist/` 已 gitignore）
- **始终排除**：`.venv/`、`venv/`、`dist/`、`**/dependencies/`、`xr_bags/`、`joint_records/`、`*.pem`、`__pycache__/`、`*.egg-info/`、`.fa-env.local.toml`
- **`--package-no-git` 额外排除**：`.git/`
- **包含**：根脚本、`configs/`、`.fa-env.toml`、`README.md`、`.gitmodules`，以及 `ros2_robot_interface` / `ros2-viser` / `vr_pose_publisher` / `xr_hand_retarget`（不含其 `dependencies/`）

现场解压后：

```bash
./init.sh install
cp configs/local.yaml.example configs/local.yaml
# 可选：./init.sh install-xrobotoolkit-pc-service && ./init.sh install-xrobotoolkit
```

## 说明

- `run.sh` 根据 `.fa-env.toml` 的 `backend` 激活 conda 或 `.venv`；若配置了 `[ros2].workspace` 会 source 对应 `install/setup.bash`。
- **uv 与 ROS2**：`rclpy`、`*-msgs` 不在 PyPI；安装时用 `--no-deps` + 单独装 PyPI 依赖。当 `backend=uv` 时，`./init.sh env` 会优先用系统解释器并加 `--system-site-packages`，与 [uv+ROS2 常见做法](https://www.cnblogs.com/yzcat/p/19960512) 一致。执行 `./init.sh ros2-workspace` 后，手动 `source .venv/bin/activate` 也会自动 source ROS2 工作空间（找不到则回退 `/opt/ros/jazzy`）。
- VR（Vuer）需要 SSL 证书，安装时会自动生成，详见 `vr_pose_publisher` README。

## 文档入口

| 文档 | 内容 |
|------|------|
| [xr_hand_retarget/docs/user/](xr_hand_retarget/docs/user/) | 换手 · 安装 · 标定（用户） |
| [SWITCH.md](xr_hand_retarget/docs/user/SWITCH.md) | 用户层参数与执行 |
| [SMOOTHNESS.md](xr_hand_retarget/docs/user/SMOOTHNESS.md) | 顺畅度 fc / vmax |
| [vr_pose_publisher/README_CN.md](vr_pose_publisher/README_CN.md) | VR 发布协议与控制流程 |
| [xr_hand_retarget/docs/dev/](xr_hand_retarget/docs/dev/) | 配置分层 / 发布安全（开发） |
