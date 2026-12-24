# 脚本索引

除特别说明外，命令都在仓库根目录执行，脚本会从自身位置定位仓库。Python 脚本中的 ROS 客户端只在真正运行时导入；纯数学/流程部分可以离线测试。安装、使能、相机启动和运动控制脚本只适用于参考 Ubuntu 24.04 + ROS 2 Jazzy 工作站，**本公开包没有执行过它们，也没有在其他机型上验证可移植性**。

## 安装与构建（会改动系统；执行前先读脚本）

| 脚本 | 作用与边界 |
|---|---|
| `install_host_deps.sh` | 以 root 安装构建工具、Docker、ROS 2 Jazzy、MoveIt、`camera_calibration` 等。会写入 `/etc/apt/sources.list.d/ros2.list`、把调用用户加入 `docker` 组；默认使用 TUNA ROS 镜像，可用 `ROS_MIRROR` 覆盖。不会安装 NERO 桥接源码、Orbbec v1 叠加工作区或 OpenRUA 本体。 |
| `install_orbbec.sh` | 以 root 安装 apt 的 `ros-jazzy-orbbec-camera` 和 udev 规则。为避开 apt 锁，会停止 `apt-daily`/`unattended-upgrades` 相关单元并结束仍持锁的进程；`--restore-updates` 可重新启用更新定时器。该 apt 版本**不一定支持参考型号的深度**，仍需要自己的 v1 叠加工作区；不建议在正在更新系统的机器上直接运行。 |
| `setup_urdf.sh` | 从 AgileX 的公开 URDF 仓库逐个下载 NERO 的 URDF、夹爪描述与碰撞 STL，处理后写入 `~/nero_ros_ws/src/nero_ethercat_ros`，并把视觉 DAE 引用改为 STL。临时下载目录退出时清理，可用 `AGX_ARM_URDF_DOWNLOAD_DIR` 指定保留目录，用 `AGX_ARM_URDF_BASE` 指定镜像。需要外网，且目标桥接源码目录已存在。 |
| `build_ros_ws.sh` | 在 `~/nero_ros_ws` 中对 `nero_ethercat_ros` 执行 `colcon build --symlink-install`。依赖外部桥接源码、URDF 资产和 ROS 环境。 |

`99-ethercat-unmanaged.conf` 与 `enp86s0-up.service` 是参考主机的 NetworkManager/systemd 片段：让 EtherCAT 网卡不被 DHCP 重试打断，并在重启后置为 up。接口名和安装位置因主机而异，不要盲目复制到正在用该网卡上网的机器。

## 相机与标定

| 文件 | 作用与边界 |
|---|---|
| `start_orbbec_camera.sh` | 通过 OrbbecSDK_ROS2 v1 叠加工作区启动固定的 DaBai DCW，发布彩色与硬件对齐深度。依赖外部 overlay。 |
| `calibrate_orbbec_intrinsics.sh` | 在标准 ROS 2 环境启动 `cameracalibrator` 图形工具，采集棋盘格以标定底座相机彩色内参。需安装 `ros-jazzy-camera-calibration`、在图形桌面运行，并让驱动与工具使用同一 `ROS_DOMAIN_ID`（默认 0，可用 `CAMERA_ROS_DOMAIN_ID` 对齐）；可用 `CAMERACALIBRATOR_BIN` 指定已构建的工具。不是无人值守脚本。 |
| `install_orbbec_calibration.sh` | 把官方工具生成的 `/tmp/calibrationdata.tar.gz` 解包为 `orbbec_base_color.yaml` / `orbbec_base_ir.yaml` 别名，放到 `~/nero_ros_ws/calibration/orbbec_base`。 |
| `calibrate_base_camera_extrinsics.py` | 固定底座相机外参（方案 A）：同时拍摄 8×11 内角点棋盘（9×12 格、30 mm），用腕部相机 PnP、手眼外参和当前关节 URDF FK 求底座相机相对机器人基座的外参；用黑白极性解决棋盘 180° 平面歧义。默认只读关节 (`ethercat_probe --check-j`)，但 EtherCAT 是独占设备。 |
| `calibrate_base_camera_extrinsics.sh` | 以上标定的一键入口：检查/启动相机、采集、计算并保存 JSON 和调试图。**默认会回写外部 `nero.launch.py` 的 TF**；只想出结果不改外部文件时加 `--no-apply`。可用 `--samples N` 等参数。 |
| `verify_base_camera_extrinsics.py` | 不依赖棋盘的外参核验：读取底座深度点云，拟合桌面/地面主平面，变换到 `base_link` 检查是否水平。只使用底座相机与已保存标定，不触碰 EtherCAT 或机械臂。 |
| `verify_base_camera_extrinsics.sh` | 核验入口：相机未运行时先启动并等待，再调用上面的 Python。退出码 `0`=水平检查通过，`1`=可能倾斜/外参过期，`2`=采不到深度。通过只表示平面倾角在阈值内，**不证明绝对高度正确**。 |

标定输入与输出默认落在 `~/nero_ros_ws/calibration/`；路径和默认值见根 [README](../README.md#路径与参数化)。参考装置上经过验证的手眼内参、桌面平面与手眼外参关系仅对应当时的安装；相机碰撞、支架松动、换机后必须重新标定，不应直接把参考数值复制到新机器。

参考命令（需要 ROS 2、EtherCAT 和两路相机，当前包未在本地重新执行）：

```bash
# 标定底座相机外参，不自动修改外部 launch 文件
bash scripts/calibrate_base_camera_extrinsics.sh --no-apply --samples 7

# 可选：回写 launch 文件（确认路径与备份后再用）
bash scripts/calibrate_base_camera_extrinsics.sh

# 用深度平面核验已保存的外参
bash scripts/verify_base_camera_extrinsics.sh --tilt-warn-deg 1.5
```

## 任务状态机与离线工具

| 脚本 | 作用与边界 |
|---|---|
| `task_procedure.py` | 通用确定性状态机运行器：`list`、`reset <task> --params JSON`、`next`、`status`、`done --ok\|--fail --obs JSON`。只输出下一步动作与校验结果，不直接驱动电机。 |
| `nero_procedure.py` | 方块的 `pick-place-block-face-up` 兼容入口，把 `--target-face` / `--max-retries` 转成通用运行器参数。 |
| `new_procedure.py` | 生成 `.agents/procedures/<task>.py` 与 `scripts/tests/test_<task>_procedure.py` 骨架；新常量必须经实测后填入并补测试。 |
| `nero_geometry.py` | 参考相机射线、倾斜桌面与几何关系，无 ROS 依赖。 |
| `nero_review.py` | 只读视觉一致性检查：翻转/抬升/释放阶段的图像与测量证据、边界条件等；可离线用合成场景测试。 |
| `nero_timeline.py` | 与 ROS 解耦的阶段计时、时钟与交接记录，用于区分运动、等待和阻塞时间。 |
| `nero_stereo.py` | 用同时拍摄的底座/腕部图像与关节 FK 做离线标定，导出外参 JSON；参考标定快照在 `config/stereo.json`。 |
| `nero_lowering.py` | 对已记录的下降深度做本地回放/计算辅助，导入时不连接 ROS 或运动。 |
| `nero_practice.py` | 受监督的双翻面/胶带练习交互入口，需要 ROS 2、NumPy、SciPy、OpenCV 和真实硬件；包含运动命令，**不要把它当离线演示运行**。 |
| `nero_record.py` | 从练习中录制轨迹为 `nero-joint-raw/1` 格式；记录本身不产生运动。 |
| `nero_calibration_capture.py` | 为交互式练习采集关节/图像标定样本的 ROS 辅助函数，不是独立后台服务。 |
| `nero_wrist_relay.py` | ROS 2 节点，把 `/wrist/image_raw` 重发布为压缩图像 `/wrist/image_raw/compressed`；`driver/stereo.launch.py` 在文件存在时自动启动它。 |

任务模块位于 `../.agents/procedures/`，状态默认写 `logs/tasks/`（不入版本控制）。`scripts/tests/` 使用假探针、合成图像与 AST 静态检查；4 个依赖私有录制样本/观测的用例在公开树会按设计跳过。测试命令见根 README。
