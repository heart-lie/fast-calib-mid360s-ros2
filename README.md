# FAST-Calib dual MID-360S ROS2

基于 [hku-mars/FAST-Calib](https://github.com/hku-mars/FAST-Calib) 改造的双 MID-360S 外参标定工具：使用 FAST-Calib 一代四圆孔板，在 Ubuntu + ROS2 下从两台静止雷达的 PointCloud2/rosbag2 数据中提取四个圆心，并求解两台雷达之间的六自由度外参。

## 来源与引用

本仓库不是 FAST-Calib 官方仓库。圆孔检测流程基于 FAST-Calib 提交 `1018ecfdf9deda51b91a8a11bd11972a0b159008` 的 `src/lidar_detect.hpp` 和 `workflow.md` 改写。原项目作者为 Chunran Zheng 及 FAST-Calib 贡献者；原项目采用 GPLv2，本仓库继续采用 GPLv2。详细改动见 [UPSTREAM.md](fast_calib_mid360s/UPSTREAM.md)，引用信息见 [CITATION.cff](CITATION.cff)。

如果本仓库帮助了你的研究，请同时引用原 FAST-Calib 项目和本适配项目。原项目论文信息以其仓库 README 为准：

> Chunran Zheng et al. FAST-Calib: LiDAR-Camera Extrinsic Calibration in One Second. 2025. See the upstream repository for the paper record.

## 主要内容

- 两台 MID-360S 的独立 ROS2 PointCloud2 读取
- FAST-Calib 一代圆孔板的平面、边缘和圆心提取流程
- 四孔对称情况下基于安装先验的圆心配对
- 多板位联合 SVD 外参求解
- 独立验证集、残差报告和 TF 发布脚本
- Livox 官方 `livox_ros_driver2` 的双 MID-360S 配置生成器

## 快速开始

完整中文说明在 [README_zh.md](README_zh.md)。

```bash
cd fast_calib_mid360s
python3 -m fast_calib_mid360s.demo --output demo_data
python3 -m fast_calib_mid360s.cli --config demo_data/demo_config.json
python3 -m unittest discover -s tests -v
```

合成测试仅验证算法流程，不代表真实 MID-360S 的现场精度。真实实验前请先阅读说明，填写实际话题、高度差、坐标范围，并先做单板位检测。

## 许可

GPL-2.0。请保留原作者声明、此引用说明和 [LICENSE](LICENSE)。
