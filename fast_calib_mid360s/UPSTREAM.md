# 来源和改动

- 基础仓库：https://github.com/hku-mars/FAST-Calib
- 核对版本：1018ecfdf9deda51b91a8a11bd11972a0b159008
- 原作者：Chunran Zheng 及 FAST-Calib 贡献者。
- 原许可：GPL version 2，本目录继续采用同一许可，见 LICENSE。
- 移植日期：2026-11-03。

`fast_calib_mid360s/detection.py` 按原仓库 `src/lidar_detect.hpp` 中
`detect_solid_lidar` 和 `workflow.md` 的算法流程改写为 NumPy/SciPy：
ROI、体素降采样、RANSAC 平面、平面坐标、角度空隙边缘检测、聚类、圆拟合。
不是直接编译原 C++ 代码，也未保留机械雷达分支。

本适配增加：双雷达输入；ROS2 PointCloud2 数据包读取；无相机运行；可配置
阈值；有限安装先验约束下的圆孔排列搜索；多板位联合 SVD；整板位异常剔除；
独立验证集；正反变换、误差报告、PCD 调试文件和验证通过后的 TF 发布命令。
使用平面正交基替代轴角旋转，避免法向量平行坐标轴时的数值问题。

使用条件与原版不同：需要粗略安装先验来消除对称孔歧义；至少三个训练板位和
一个独立验证板位。配置参数不是 MID-360S 厂商精度承诺。
不涉及雷达内参、IMU 外参或时间偏移标定。Windows 合成数据测试不等于
Ubuntu/ROS2、真实数据或设备验证。
