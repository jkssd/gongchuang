# 智能搬运小车 V7.0.2

第一批物料搬运工程。STM32F407VETx 负责定位、分区规划、麦轮运动和机械臂控制，MaixCAM2 负责扫码与工位视觉。

## 工程入口

- 用 Keil µVision 打开 [ST-LINK 工程](gcs/MDK-ARM-STLINK/gcs.uvprojx)。本工程使用 Arm GNU 工具链及 Keil.STM32F4xx_DFP 2.17.1。原 [MDK-ARM 工程](gcs/MDK-ARM/gcs.uvprojx) 与它共用源码。
- [相机程序](gcs_maixcam/main.py) 和 [部署清单](gcs_maixcam/app.yaml) 位于 gcs_maixcam。使用当前清单中的模型。dist 内的旧归档仅供历史版本使用。
- [Keil 下载和分区选路说明](gcs/MDK-ARM-STLINK/Keil下载与分区选路.md) 包含地图、算法和参数位置。下载前请隔离执行器动力，上电或复位后会自动动作。

## 当前配置

初赛启停区 1，车头朝地图上方。第一批流程依次为扫码、原料抓取、粗加工、暂存、返回。夹爪张开、校准和闭合分别为 400、80、510，见 [bus_servo.h](gcs/BSP/Inc/chassis/bus_servo.h)。三个环位的平推目标为 115、286、198，见 [rings_pose](gcs/Application/Src/app_stationary_transfer.c)。

[障碍物配置](gcs/Application/Inc/v7_config.h) 默认使用 11 和 17 区。可在 Keil 的 Map Config 分组修改两个区号后重新构建。运动版采用预设障碍物，雷达静态联调代码独立。STM32 用 OPS 实测位姿和四个正交航向搜索路线。

![默认分区与参考路线](V7_zones.png)

[路点示例](V7_ARM.csv) 仅用于说明默认配置。固件在车端计算实际路线。车身外廓按 305 × 280 mm 计算，装车后需核实尺寸。

## 验证

[Verification](Verification/README.md) 提供编译和函数测试入口。Keil 编译、程序下载、实车运行是独立的验证步骤。
