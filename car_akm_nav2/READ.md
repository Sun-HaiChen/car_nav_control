# car_akm_nav2

`car_akm_nav2` 是一个独立的 ROS 2 阿克曼导航包，目标是把原来的三套导航链路统一收口到一个包里使用：

- `AMCL + Nav2`
- `lidar_loc + Nav2`
- `Cartographer + Nav2`

同时保留 `car_control_system` 作为阿克曼控制器接入。

## 当前结构

- `src/lidar_loc.cpp`
- `src/lidar_filter_node.cpp`
- `src/costmap_cleaner.cpp`
- `launch/bringup.launch.py`
- `launch/amcl_backend.launch.py`
- `launch/lidar_backend.launch.py`
- `launch/cartographer_backend.launch.py`
- `launch/car_navigation2.launch.py`
- `launch/car_lidar_nav2.launch.py`
- `launch/car_cartographer.launch.py`
- `config/amcl_nav2_params.yaml`
- `config/lidar_nav2_params.yaml`
- `config/cartographer_nav2_params.yaml`
- `config/cartographer.lua`
- `config/car_*_racing_planner.yaml`
- `config/car_*_ackermann_controller.yaml`
- `maps/room.yaml`
- `maps/room.pgm`

## 说明

这次重构做了两件关键事：

1. 将 `car_lidar_nav2` 的本地定位源码物理复制进 `car_akm_nav2`
2. 将 `car_cartographer` / `car_navigation2` 使用到的 launch 与参数逻辑收口到 `car_akm_nav2`

因此 `car_akm_nav2` 现在不再只是一个外部适配层，而是一个真正能独立构建和启动的包。

## 启动方式

### 1. AMCL 模式

```bash
ros2 launch car_akm_nav2 car_navigation2.launch.py
```

### 2. 纯激光定位模式

```bash
ros2 launch car_akm_nav2 car_lidar_nav2.launch.py
```

### 3. Cartographer 模式

```bash
ros2 launch car_akm_nav2 car_cartographer.launch.py
```

### 4. 统一入口

```bash
ros2 launch car_akm_nav2 bringup.launch.py nav_backend:=amcl
ros2 launch car_akm_nav2 bringup.launch.py nav_backend:=lidar
ros2 launch car_akm_nav2 bringup.launch.py nav_backend:=cartographer
```

## 阿克曼控制器

默认会同时拉起 `car_control_system`：

- `use_car_control:=true`
- `start_base:=false`

如果你希望 `car_control_system` 负责顺带启动底盘串口：

```bash
ros2 launch car_akm_nav2 bringup.launch.py nav_backend:=lidar start_base:=true
```

## 重要参数

- `map`
- `params_file`
- `cartographer_config`
- `waypoint_file`
- `odom_topic`
- `drive_topic`
- `use_car_control`
- `start_base`

## 构建

```bash
colcon build --packages-select car_control_system car_akm_nav2
```

## 注意

- `maps/room.pgm` 现在是一个占位图，主要用于让包自包含可启动。实车请用你自己的地图文件替换，或者在 launch 时显式传 `map:=...`。
- `car_control_system` 当前是独立阿克曼控制器，不是 Nav2 controller plugin。也就是说它适合作为阿克曼实验控制链路，但如果你要和 Nav2 局部控制完全融合，还需要继续做控制接口统一。
