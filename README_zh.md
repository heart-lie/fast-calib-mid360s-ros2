# 双 MID-360S 外参标定：FAST-Calib 一代板 / ROS2

用途：两台 MID-360S 上下固定、朝向基本一致，使用 FAST-Calib 一代四圆孔板，
离线求两台雷达之间的完整六自由度外参。六自由度指三个方向的平移和三个转角。
不需要相机。每次改变两台雷达的相对安装位置，都必须重新标定。

本目录是基于 FAST-Calib 雷达检测流程改写的独立 Python ROS2 包，使用 NumPy/SciPy，
并非已经实测的官方 ROS2 移植版。原 C++/ROS1 项目保留在仓库根目录。
上游版本和许可见 [UPSTREAM.md](UPSTREAM.md)。

**已验证：Windows Python 下的算法测试、模拟 ROS2 数据包接口测试、合成点云完整流程。
未验证：Ubuntu 的 colcon 构建、真实 ROS2 bag 读取、两台真实 MID-360S 的现场标定。**
目标环境为 Ubuntu 22.04 + ROS2 Humble；其他 ROS2 发行版需要另外验证。

## 1. 在 Ubuntu 安装本包

先在 Ubuntu 安装 ROS2 Humble；在新终端执行：

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install python3-numpy python3-scipy python3-setuptools python3-colcon-common-extensions \
  ros-humble-ament-index-python ros-humble-rclpy \
  ros-humble-sensor-msgs-py ros-humble-rosbag2-py ros-humble-rosbag2-storage-default-plugins \
  ros-humble-tf2-ros
```

把压缩包解压后的 `fast_calib_mid360s` 文件夹放到 `~/ros2_ws/src/`。
文件结构应为 `~/ros2_ws/src/fast_calib_mid360s/package.xml`，不要多嵌套一层。

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select fast_calib_mid360s
source install/setup.bash
ros2 run fast_calib_mid360s calibrate --help
```

如果你复制的是整个 FAST-Calib 仓库，请明确限定 ROS2 包路径，避免 colcon 去构建
原来的 ROS1 包：

```bash
cd ~/ros2_ws
colcon build --base-paths /实际位置/FAST-Calib/ros2/fast_calib_mid360s --symlink-install
source install/setup.bash
```

无需 colcon 也可以从源码目录运行算法：

```bash
cd ~/ros2_ws/src/fast_calib_mid360s
python3 -m fast_calib_mid360s.cli --help
```

## 2. 先跑合成示例，检查本机环境

```bash
cd ~/ros2_ws/src/fast_calib_mid360s
python3 -m fast_calib_mid360s.demo --output demo_data
python3 -m fast_calib_mid360s.cli --config demo_data/demo_config.json
python3 -m unittest discover -s tests -v
```

成功时显示 `[PASS]`，结果保存在 `demo_data/result/`。
`synthetic_ground_truth.json` 是生成数据所用的已知外参，可和结果比较。
合成示例有意不模拟所有真实雷达的混合像素、孔壁遮挡和距离偏差。
不要把合成结果用作实机外参，也不要把合成误差当成硬件精度。

程序要求结果目录为空；重复运行可加 `--output demo_data/result_02`。
合成数据生成目录也要求为空，避免覆盖已有实验数据。

## 3. 准备两台 MID-360S 的驱动

另行安装官方 [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2)
及它要求的 Livox-SDK2，确认你使用的版本包含 `MID360s_config.json` 和
`rviz_MID360s_launch.py`。旧版本只支持 MID-360 时不能直接照搬。
本包不修改驱动、不修改设备 IP，也不自动安装 SDK。

一台主机、一张网卡连接交换机和两台雷达时，可以生成驱动配置：

```bash
# 以下 IP 只是示例，请替换为电脑、下方雷达、上方雷达的真实 IP。
ros2 run fast_calib_mid360s make_driver_config \
  --host-ip 192.168.1.5 --lower-ip 192.168.1.12 --upper-ip 192.168.1.13 \
  --output ~/mid360s_driver_config

ros2 launch ~/mid360s_driver_config/dual_mid360s_driver.launch.py
```

生成文件使用官方当前 `Mid360s` 配置结构，启动一个驱动进程：

- `xfer_format=0`：发布标准 `sensor_msgs/msg/PointCloud2` 点云。
- `multi_topic=1`：两台雷达分别发往不同话题，不提前混合。
- 两台设备的 `extrinsic_parameter` 全部设为零：采集各自坐标系中的点。
- 10 Hz 发布，之后在静止板位累积数秒。

默认话题通常形如 `/livox/lidar_192_168_1_12`，但应以你的实际输出为准：

```bash
ros2 topic list -t
ros2 topic info /livox/lidar_192_168_1_12
ros2 topic info /livox/lidar_192_168_1_13
```

分别遮挡/移动板，结合 IP 与接线确认上下雷达和话题的对应关系，不能靠列表顺序猜。
如果你的网络有多个网卡，应按官方驱动文档配置，生成器不覆盖这种情况。

**坐标名称说明：** 官方驱动的一个进程可能给两台原始点云都填写同一个 `frame_id`，
本生成器填写的是 `livox_raw`。这不表示两台原始点云已经在同一物理坐标系。
本标定器按不同话题分开读取，并在结果中定义独立的
`mid360s_lower` 和 `mid360s_upper` 坐标系。

## 4. 采集静止板位

先实测板的孔半径、左右圆心间距、上下圆心间距。模板对应：

| 参数 | 模板值 | 含义 |
|---|---:|---|
| `circle_radius_m` | 0.12 | 孔半径，不是直径 |
| `width_m` | 0.50 | 左右圆心间距，不是板宽 |
| `height_m` | 0.40 | 上下圆心间距，不是板高 |

开始时把板放在两台雷达共同能完整看到四个孔的位置，约 2～3 m 试采。
同一面朝向两台雷达，板后留出空间，支架不要遮孔。录制期间雷达和板都不动。
两台固定后只移动板，不要在同一组标定数据内改变两雷达高度差。

建议先用 5 个训练板位和 2 个独立验证板位：正面、左侧偏转、右侧偏转、较高、较低，
以及另外两个位置做验证。部分板位改变朝向约 15°～25°，避免所有板位相同。
每次记录约 8～10 秒，默认取第 2～5 秒的静止点云。

```bash
cd ~/ros2_ws/src/fast_calib_mid360s
mkdir -p data
# 把两个话题替换成实际设备话题。
ros2 bag record -o data/front \
  /livox/lidar_192_168_1_12 /livox/lidar_192_168_1_13
# 保持静止，约 8～10 秒后按 Ctrl+C 正常结束。
```

其他板位依次记录到：`data/left_tilt`、`data/right_tilt`、`data/high`、`data/low`、
`data/validation_near`、`data/validation_far`。
一个板位对应一个文件夹，其中应有 `metadata.yaml` 和 `.db3`/`.mcap` 数据文件。
不要仅把一个 `.db3` 文件路径填入配置。

本流程估计的是静态空间外参，不估计时间偏移。静止窗口内两台应持续有数据；
若之后在运动平台上融合，还需另行处理时间同步与运动畸变。

## 5. 修改配置

```bash
cd ~/ros2_ws/src/fast_calib_mid360s
cp config/dual_mid360s.json config/my_rig.json
```

必须按实际情况修改以下字段：

1. `sensors.lower.topic` 和 `sensors.upper.topic`：真实的两个原始点云话题。
2. `calibration.initial_translation_m`：上方雷达原点在下方雷达坐标系的大致位置。
   模板为 `null`，故意要求填写；例如高度差约 30 cm 且朝向相同时填 `[0, 0, 0.30]`。
   如果上方雷达不在正上方，也填写大致 x/y 偏移。不要照抄示例高度。
3. `calibration.initial_rpy_deg`：上方雷达相对下方的大致 roll/pitch/yaw，单位度。
   两台朝向一致可先填 `[0,0,0]`。若翻转或旋转安装，须据真实安装填写。
4. 两台各自的 `roi_m`：标定板所在的坐标范围，格式为
   `[[xmin,xmax],[ymin,ymax],[zmin,zmax]]`，单位米。它叫 ROI，即“只处理这块空间”。
   上下两台的 z 范围通常不同，因为各自原点高度不同。
5. 三个板尺寸和 `scenes` 的数据包路径。

所有相对路径都相对于配置文件所在目录解释，和启动命令的当前目录无关。
模板位于 `config/`，因此 `../data/front` 对应本包下的 `data/front`。

不同板位需要不同 ROI 时，在该板位添加覆盖值，例如：

```json
{
  "name": "left_tilt",
  "role": "train",
  "bag": "../data/left_tilt",
  "start_sec": 2,
  "duration_sec": 3,
  "roi_m": {
    "lower": [[1.5, 4.0], [-1.5, 0.5], [-0.5, 1.2]],
    "upper": [[1.5, 4.0], [-1.5, 0.5], [-1.0, 0.8]]
  }
}
```

默认允许外参相对安装先验偏差不超过 20° 和 0.15 m，这是用于消除四孔对称配对歧义的
候选筛选条件，不会强制最终结果只有 z 平移。先验错了应改先验，不要盲目放宽到 180°。

## 6. 先检查检测，再正式标定

只试采了一个板位时，可以先把配置的 `scenes` 列表保留该一个板位，运行
`--extract-only`。这个模式不要求安装高度先验，也不要求训练/验证数量；
正式求解前恢复完整板位列表并填写高度先验。

```bash
ros2 run fast_calib_mid360s calibrate \
  --config ~/ros2_ws/src/fast_calib_mid360s/config/my_rig.json \
  --extract-only --output ~/mid360s_results/detection_01
```

检查 `extraction_report.json` 和每个板位的 `scenes/<名字>/`：

- `lower_roi.pcd` / `upper_roi.pcd`：裁剪后的原始点云；检测失败时也尽可能保存。
- `lower_plane.pcd` / `upper_plane.pcd`：识别出的板平面。
- `lower_edges.pcd` / `upper_edges.pcd`：识别出的边缘。
- `lower_centers.pcd` / `upper_centers.pcd`：四个圆心。
- `detection.json`：点数、圆半径、拟合误差、圆周覆盖和几何检查。
- `centers.json`：两台雷达测得的圆心坐标。

PCD 可用 CloudCompare 打开。分别检查每台点云中的板和孔，不要在未标定时把原始点云
当成已经重合。检测失败的细节写入 `extraction_report.json`。

确认检测后，使用一个新的结果目录重新运行：

```bash
ros2 run fast_calib_mid360s calibrate \
  --config ~/ros2_ws/src/fast_calib_mid360s/config/my_rig.json \
  --output ~/mid360s_results/calibration_01
```

## 7. 理解结果

`result.json` 中统一使用这个方向：

```text
p_lower = R_lower_upper * p_upper + t_lower_upper
```

也就是把上方雷达的点转换到下方雷达坐标系。
`T_lower_upper` 是这个 4×4 变换；`T_upper_lower` 是逆变换。
平移单位米；`rpy_deg` 单位度；四元数顺序为 `[qx,qy,qz,qw]`。
假设同朝向、z 轴向上，上方高 30 cm，那么 t 的 z 分量应大致为正 0.30 m。

状态为 `PASS` 表示独立验证数据满足当前误差门槛：默认圆心 RMSE≤2 cm、
最大圆心误差≤4 cm，且配对有足够间隔。RMSE 是“误差平方平均后再开方”的汇总值。
这些门槛是初步排查参数，可按需求调整；通过不代表已经得到毫米级真实精度。

`training` 只统计参与拟合的训练板位，`validation` 单独统计未参与拟合的板位。
`excluded_train_scenes` 和 `failed_extractions` 会列出被剔除或检测失败的训练数据。
训练不足 3 个有效板位或任何验证板位检测失败时，程序报错，不默默丢掉验证数据。
验证误差不通过时，保留 `result.json`，但不输出可直接发布的 TF 脚本。

独立验证板位中的 `upper_plane_in_lower.pcd` 和 `lower_plane.pcd` 可以一起打开检查重合；
`upper_centers_in_lower.pcd` 则用于对应圆心检查。还应另用墙面、地面和远处目标检查外参，
并保持支架不动重复采集 3 次，看结果是否稳定。

通过后额外生成 `extrinsics.yaml` 和 `publish_tf.sh`：

```bash
source /opt/ros/humble/setup.bash
bash ~/mid360s_results/calibration_01/publish_tf.sh
```

TF 的 parent=`mid360s_lower`，child=`mid360s_upper`。
**发布 TF 只定义坐标关系，不会自动修改原始消息的 frame_id，也不会自动变换点云。**
如果要在 RViz 实时叠加，需让下游分别把两路原始消息标注为对应的两个坐标系，再通过
该 TF 变换；不要直接把都叫 `livox_raw` 的两路数据叠在一起当成验证。
如果你的驱动已经为两台发布不同的正确 frame_id，应把配置中的两个输出名称改成对应值。

## 8. 检测失败时按什么顺序调整

| 现象 | 先做什么 |
|---|---|
| ROI 中没有板或点很少 | 核对话题、上下雷达对应关系、XYZ 范围；查看 ROI 文件 |
| 提取到墙面而不是板 | 缩紧该板位 ROI，让板在候选区域中占主要部分 |
| 不足四孔 | 确保两台都看到完整四孔；减小距离；比较静止累积 1/3/5 s |
| 孔边缘断裂、不能聚成圆 | 先改善密度和遮挡，再适当调整 boundary_radius_m / cluster_tolerance_m |
| 孔形扭曲、只有小段圆弧 | 减小入射角，检查板厚、孔壁和拖尾；不要只降低阈值凑四孔 |
| 圆心几何不符 | 实测孔径/孔距；检查圆周是否被误识别，或是否用错二代板 |
| 无一致外参 | 检查高度先验、朝向、上下话题是否反了，以及支架是否移动 |
| 训练通过但验证失败 | 检查验证板位质量、板位覆盖和安装重复性，不要只放宽验证门槛 |

`boundary_gap_deg=100` 比原版 π/4 更保守，用来减少平面内部稀疏点被误识别为边缘。
检测参数已集中在配置文件，仍需按真实 MID-360S 数据调整。
当前算法是局部邻域与 RANSAC 的离线 Python 实现，不承诺原 FAST-Calib 的运行速度。

## 9. 已有点云或圆心时

点云文件支持 NPY、XYZ/TXT、CSV，每行至少有 x、y、z 三列，单位米。输入 PCD 不在
当前范围内，可先转换；本程序的调试输出使用 PCD，便于查看。
在场景中用 `clouds` 代替 `bag`：

```json
{"name":"pose1","role":"train","clouds":{"lower":"../data/pose1_lower.npy","upper":"../data/pose1_upper.npy"}}
```

如果已经人工确认四个孔的圆心，也可使用 `centers` JSON：

```json
{"name":"pose1","role":"train","centers":"../data/pose1_centers.json"}
```

圆心文件结构为 `{"lower":[[x,y,z],...四个点],"upper":[[x,y,z],...四个点]}`。
无需提前排序，但必须是同一静止板位的四个真实孔中心。
至少三个训练板位和一个独立验证板位的要求仍然适用。

## 10. 验证范围与来源

- 原项目：https://github.com/hku-mars/FAST-Calib
- 原雷达流程：`src/lidar_detect.hpp::detect_solid_lidar`、`workflow.md`。
- ROS2 接口核对：ros2/rosbag2 的 humble 分支 `_reader.cpp`、`_storage.cpp`；
  ros2/common_interfaces 的 humble 分支 `sensor_msgs_py/point_cloud2.py`。
- 驱动结构核对：Livox-SDK/livox_ros_driver2 的 `config/MID360s_config.json`、
  `launch_ROS2/rviz_MID360s_launch.py`、`src/lddc.cpp`。

合成测试的数值与执行环境见 [TEST_REPORT.md](TEST_REPORT.md)。真实硬件精度需要以你自己的
数据、独立场景与重复实验确认。首次使用时先跑合成示例，然后试一个静止板位的检测。
