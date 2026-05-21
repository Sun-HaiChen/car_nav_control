# car_nav_control

本项目基于 `origin_car` 的 SLAM 能力与 Nav2 的 Ackermann（阿克曼）控制器进行开发与整合，面向小车自主导航控制场景。

## 项目内容

- `car_akm_nav2`: Nav2 相关配置、地图、启动与控制逻辑。
- `car_control_system`: 阿克曼控制器及控制系统相关实现。
- `Car_Slam_tool`: SLAM 工具与相关模块。

## 说明

- 以 `origin_car` 的 SLAM 方案为基础完成定位建图能力。
- 结合 Nav2 阿克曼控制器实现路径跟踪与导航控制。
