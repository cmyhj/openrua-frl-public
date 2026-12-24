# NERO × OpenRUA 实机作业参考配置

面向 **AgileX NERO 7 自由度机械臂 + 平行夹爪** 的真实机器人实验配置：一台固定的 Orbbec DaBai DCW RGB-D 相机负责场景观测，一只腕部 JR0002 RGB 相机负责近端观察。内容涵盖 OpenRUA 机器人配置、ROS 2 驱动适配、相机标定与核验、确定性的抓取/翻转任务流程，以及配套离线测试。

> **定位与状态**：这是从一套已经实跑过的工作区中整理出的**公开参考配置**，不是开箱即用的驱动发行版，也不是经过认证的安全系统。本轮只完成了脱敏、路径参数化和离线检查，没有重新上机验证。换一台机器、换一个相机支架或换一种夹爪，都需要重新标定和评估。

## 仓库包含什么

| 路径 | 内容 |
|---|---|
| [`robot.yaml`](robot.yaml) | OpenRUA 实机 profile：接口、规划、夹爪、相机与标定快照 |
| [`driver/up_nero.sh`](driver/up_nero.sh) | 前台启动 ROS 2 图的入口；读取 `config/motion.env` 与可选标定文件 |
| [`driver/stereo.launch.py`](driver/stereo.launch.py) | 读取已安装的外部 NERO 描述，注入标定 TF、夹爪超时和腕部图像中继 |
| [`config/stereo.json`](config/stereo.json) | 参考装置 14 视角联合标定的外参快照（不是通用标定） |
| [`config/motion.env`](config/motion.env) | 较保守的参考速度设定；显式环境变量优先 |
| [`cameras/`](cameras/) | 底座相机与腕部相机的设备描述 |
| [`scripts/`](scripts/) | 安装/构建参考脚本、标定工具、任务运行器与离线测试；见 [scripts/README.md](scripts/README.md) |
| [`.agents/procedures/`](.agents/procedures/) | 可执行的任务状态机，不是对话记录或模型提示配置 |
| [`docs/RESULTS.md`](docs/RESULTS.md) | 参考装置上的实测结果、故障记录与适用边界 |
| [`docs/IMPROVEMENTS.md`](docs/IMPROVEMENTS.md) | 实跑记录中落地的流程改动、前后观测、回退项与未验证假设 |

公开包有意不包含：个人笔记和逐次实验日志、对话/模型配置、运行中的 `.openrua` 状态、原始图像/轨迹数据、私有临时补丁、虚拟环境和机器专属的应用安装目录。`.agents/procedures/` 保留，因为运行器和测试会直接加载其中的任务模块。

## 外部前提

本仓库**不附带**以下组件，也不会自动安装完整控制器栈：

- **机械臂工作站**：AgileX NERO 及 Encos EtherCAT 网关；`~/NERO-arm` 中的固件/工具与已构建的 `ethercat_probe`；可独占访问设备的驱动环境。
- **ROS 2 Jazzy + MoveIt**：以及已编译的 NERO 桥接包 `nero_ethercat_ros`（位于 `~/nero_ros_ws/src`）。`driver/stereo.launch.py` 读取该包安装后的 `launch/nero.launch.py`，缺失时启动必然失败。
- **相机驱动**：底座 DaBai DCW 的 RGB-D 需要匹配的 OrbbecSDK_ROS2 v1 叠加工作区（默认查找 `~/orbbec_v1_ws`）；提示中的通用 apt 驱动版本并不能保证识别这只旧型号。腕部 JR0002 走 USB 视频设备。
- **OpenRUA 0.33.3 或兼容版本**：独立安装；本仓库不包含 OpenRUA 本体或 CLI。

参考硬件是 Encos 网关接在 `enp86s0`、相机和桥接工作区采用上述默认目录。**这些是参考配置值，不是自动发现结果**：换主机前请同步检查 [`robot.yaml`](robot.yaml)、相机设备路径、网络接口及校准默认路径。相机标定文件（内参、手眼外参）和完整机械描述也没有随包提供，需从你自己的硬件导出或标定。

## 开始使用

### 1. 获取代码并运行离线测试

代码可放在任意目录；下文命令均从仓库根目录执行。以下离线测试不需要机械臂、相机或 ROS：

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install numpy scipy opencv-python-headless PyYAML
python -m unittest discover -s scripts/tests -p 'test_*.py' -v
```

测试使用合成场景、假探针与静态解析检查驱动启动文件；若某个本地采集样本不在公开包中，相应用例会显示 `skipped`，其余逻辑仍会运行。测试通过只说明这些逻辑在离线条件下符合预期，不代表真机安全或控制性能。

### 2. 准备外部 ROS/NERO 环境

先按硬件供应方和 OpenRUA 的安装说明装好依赖，并在参考主机的约定位置（或你自己的路径）保存 ROM/URDF、控制器、标定文件。典型参考路径：

```text
~/NERO-arm/.build/ethercat/ethercat_probe
~/nero_ros_ws/install/setup.bash
~/nero_ros_ws/src/nero_ethercat_ros/launch/nero.launch.py
~/nero_ros_ws/calibration/...
~/orbbec_v1_ws/install/setup.bash      # 可选：Orbbec v1 叠加工作区
```

[`scripts/README.md`](scripts/README.md) 列出了可选的下载、编译、相机与标定脚本。它们假设 Ubuntu 24.04、`apt`、systemd 和上述目录；部分脚本会修改软件源、停止自动更新服务或结束占用 apt 锁的进程。**先逐行阅读，再决定是否执行**；本轮没有执行这些 Linux 安装脚本。更推荐按自己的环境手工准备。

### 3. 检查 profile，再从仓库根目录启动

`robot.yaml` 的 `backend.cwd` 为 `.`，表示由 OpenRUA 进程的当前目录解析相对启动命令。因此启动 OpenRUA 时请先 `cd` 到本仓库根目录。CLI 是外部安装的，不在本树内：

```bash
source /opt/ros/jazzy/setup.bash
# 按实际安装位置设置，例如：
export NERO_ROS_WS="$HOME/nero_ros_ws"
source "$NERO_ROS_WS/install/setup.bash"

openrua doctor ./robot.yaml    # 外部 OpenRUA CLI
```

在机械臂上直接前台启动 ROS 图的参考入口如下。**它会按默认 `NERO_AUTO_ENABLE=true` 使能机械臂**；仅在完成急停、限位、供电、线缆与工作空间检查后使用，并始终保持对设备的控制：

```bash
# 只观察：不自动使能
NERO_AUTO_ENABLE=false bash driver/up_nero.sh

# 完整启动：使能机械臂、MoveIt、相机（仅供受监督实验）
bash driver/up_nero.sh
```

主脚本以前台方式运行；正常停止时由 OpenRUA 或操作者发送 `SIGINT`/`SIGTERM`，让探针释放 EtherCAT 设备。

## 路径与参数化

标定和核验脚本的默认路径都从用户主目录与 `NERO_ROS_WS` 推导，不再绑定某个用户名。可在命令前用环境变量覆盖：

| 变量 | 作用 | 默认值 |
|---|---|---|
| `NERO_ARM_ROOT` | `NERO-arm` 工具/源码目录 | `~/NERO-arm` |
| `NERO_PROBE` | `ethercat_probe` 可执行文件 | `<NERO_ARM_ROOT>/.build/ethercat/ethercat_probe` |
| `NERO_CORE` | 运动学 Python 模块目录 | `<NERO_ARM_ROOT>/core` |
| `NERO_ROS_WS` | 桥接、控制与标定工作区 | `~/nero_ros_ws` |
| `NERO_INTERFACE` | 标定探针使用的 EtherCAT 网卡 | `enp86s0` |
| `NERO_WRIST_INTRINSICS` | 腕部相机内参 YAML | `<NERO_ROS_WS>/calibration/jr0002/20261216-043024/jr0002.yaml` |
| `NERO_BASE_INTRINSICS` | 底座彩色相机内参 YAML | `<NERO_ROS_WS>/calibration/orbbec_base/orbbec_base_color.yaml` |
| `NERO_CALIBRATION_JSON` | 手眼标定 JSON | `<NERO_ROS_WS>/pick_place/calibration.json` |
| `NERO_BASE_OUT_DIR` | 标定结果与日志输出目录 | `<NERO_ROS_WS>/calibration/orbbec_base` |
| `NERO_LAUNCH_FILE` | 标定结果可写回的 launch 文件 | `<NERO_ROS_WS>/src/nero_ethercat_ros/launch/nero.launch.py` |
| `NERO_BASE_EXTRINSICS` | 待核验的底座相机外参 JSON（仅核验脚本） | `<NERO_BASE_OUT_DIR>/base_camera_extrinsics.json` |

`config/motion.env` 给出的是参考装置的较慢速度，不等同于出厂参数或安全认证。显式环境变量（如 `NERO_TELEOP_SPEED=10 NERO_SPEED_PERCENT=30`）优先于文件。任何碰撞、掉件或相机异常后，先停机排查并把速度降回保守值，不要用调参掩盖故障。

## 可复用的任务流程

运行器把特定任务表达为确定性的状态机；它只校验观测并输出下一步动作，**本身不直接发送电机命令，也不代替急停或物理防护**。

```bash
python3 scripts/task_procedure.py list
python3 scripts/task_procedure.py reset pick-place-block-face-up \
  --params '{"target_face":"barcode"}'
```

状态默认写入被 `.gitignore` 忽略的 `logs/tasks/`。`next` 查看动作，`done --ok|--fail --obs JSON` 上报阶段结果；其他任务与参数以 `list` 输出和对应模块为准。新增任务可用 `scripts/new_procedure.py` 生成模块及测试骨架，再填入经过验证的常量与分支。

参考任务包括方块翻面（`pick-place-block-face-up`）、胶带操作（`stand-tape`）与双目标标定流程（`stereo-calibration`）。其常量和阈值只对参考装置负责。

## 参考结果摘要

在参考装置、受监督的条件下，曾记录到：

- 两次翻面任务 `blank → R → barcode` 的一次连续运行耗时 **71.685 s**；末次抓取稳定宽度约 46.6–48.4 mm，结束张开约 77.7 mm。更早的受控程度较低记录从约 126.7 s 降到 99.43 s。都是选定记录，**不是平均吞吐率或统计基准**。
- 14 视角联合手眼标定快照的留出中心 RMS 为 **3.254 mm**，桌面拟合倾角约 **2.334°**；绝对桌面高度没有独立真值验证，因此深度只用于诊断，不能把平面拟合当成精度证书。
- 一次执行途中腕部相机出现 V4L2 `ENODEV`，在机械臂保持位置、没有收到松开命令的情况下方块滑落。根因未完全确定；之后增加了相机新鲜度检查和停止条件，但不构成“不会掉件”的保证。

完整数值、口径和限制见 [`docs/RESULTS.md`](docs/RESULTS.md)。

哪些代码改动确实在实机上缩短了等待、哪些只是单个任务的可行性成功或后来回退的尝试，见 [`docs/IMPROVEMENTS.md`](docs/IMPROVEMENTS.md)；其中的改进前后数字同样是选定记录，不是平均提速。

## 安全与适用边界

- 仅用于有机械限位、急停和现场监督的研究/教学实验；不要直接用于无人值守、医疗、工业安全或未经评估的负载。
- 判断夹爪成败应以实测开口宽度为主；不要只看命令完成、堵转或力反馈。禁止从高处释放夹持物；下降位置、夹持宽度、释放阶段和避障空间必须在你的装置上重新验证。
- 视觉模型或启发式检查会受遮挡、反光、相机位移、光照和深度伪影影响。相机数据过期、遮挡、目标误检或出现人员时，流程应中止并保持/关闭安全状态；软件中止不一定能阻止已失摩的物体滑落。
- `config/stereo.json` 与 `motion.env` 是实验快照，不要复制到另一台设备上直接当真值。

## 许可证

本整理包尚未附 `LICENSE`。在权利人选择并添加明确的许可证之前，不应假设代码可被任意复制、修改或再分发；若计划公开发布，请先确认各文件的版权归属并补齐许可证。
