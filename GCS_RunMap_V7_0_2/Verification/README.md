# 当前 V7.0.2 跑图测试

当前结论见 [格心导航与闭环验证](格心导航与闭环验证.txt)。在本目录执行 `python -B verify.py`，ARM 工具链和 Python 依赖见 build.py、bench.py。工作台模拟传感器、时钟和执行机构，未连接实车。

- station702.py 用故障记录中的 P4 停车位姿和模拟 PnP 数据验证工位判定、收臂后回位、回位中障碍更新、OPS 丢失及底盘卡住。覆盖前进、倒退、左转、右转、掉头、转到一半重新定向和退路新增障碍。在 4 组布局中抽测 588 个起点，覆盖第 2 至 6 阶段的普通直道，不含库内专用动作。起点扫描只检查规划，另外用动态底盘模型验证代表性工况。
- feedback702.py 检查失能帧和显示、模拟 UART5 DMA 收发与错误回退、四轮坐标、整数转速方向、偏航和横漂纠偏、空爪上位转场及三轴异常。统计从第一次非零四轮输出至终点制动，验证沿线速度始终同向。
- test_plan.py、point702.py 检查两种模式的双格组合、矩形投影、工位与动态重规划。默认只有 04 内的第一段能改变两个坐标。endpoint702.py 对普通直线注入 ±4° 航向波动，检查巡航期间不插入停机或反向，并在去原料区时模拟新增 12 封锁。
- recovery702.py 检查确认、退回和退路异常，edge702.py 检查起步和轮比例误差，ops_screen.py 拦截串口屏坐标与故障。workfix702.py 用合成转盘轮廓和模拟 OPS 偏差检查相对修正，protocol.py 检查相机协议与重复包。accept702.py 覆盖丢 ACK、实际缺圆提示格式、重试不移动、R2 恢复后连续校准和障碍变化。板上故障证据与对照试验见 [W20 诊断](W20_R24_现场与修复.md)。

build.py 分别编译两种模式。runmap_point 和 runmap_point_route 对应 Firmware/V7_OPS_FirstBatch 和 V7_OPS_Slow。runmap 和 runmap_route 对应 Firmware/V7_Zones_FirstBatch 和 V7_Zones_Slow。默认 Keil 项目使用 v7_config.h 的配置。另运行 python -B ../Planner/test_viewer.py 验证当前发布的 ELF 和界面。见 [恢复测试](导航恢复验证.txt)。下方旧版本说明与日志仅作历史记录，以当前源码和本节为准。

# V7.0.2 夹爪指令测试

在 Verification 目录下，确保 gcc 在 PATH 中，执行 python claw_unit.py。该测试从生产源文件提取舵机帧生成和夹爪校准代码，在本机用测试桩检查发送顺序、位置、协议帧和指令等待时间。结果见 [本次验证](V702验证记录.txt)。

# V7.0.1 编译与函数测试

本版结果见 [V701验证记录](V701验证记录.txt)。在 Verification 目录运行 build.py 构建 ARM 版本，随后使用本机 MinGW GCC 做函数测试。motion_unit.py 直接从源文件提取执行函数和横向控制公式，在主机上用测试桩替代驱动接口。下方 V7 全车仿真脚本保留作历史参考，未按 V7.0.1 的行为更新或运行。

```powershell
New-Item -ItemType Directory -Path _build -Force
gcc -std=c11 -Wall -Wextra -Werror -I../gcs/Application/Inc recovery_test.c ../gcs/Application/Src/v7_nav.c -o _build/recovery_test.exe
& ./_build/recovery_test.exe
python motion_unit.py
```

# V7 离线验证

本机使用 Python 3.12、arm-none-eabi-gcc 14.3.1、pyelftools、Unicorn、NumPy、OpenCV 和 Pillow。以下命令从工创赛目录运行，无需串口和 ST-LINK。

```powershell
$py = "$env:USERPROFILE\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
$env:PYTHONPATH = "$PWD\tmp\pnp_deps;$PWD\tmp\s4test"
Set-Location GCS_RunMap_V7/Verification
& $py -B -X utf8 verify.py
& $py -B -X utf8 route_plot.py
```

- build.py 从 uvprojx 读取 69 个编译单元，构建运动版、雷达静态版和四个分站测试。构建产物写入 _build，不覆盖交付的 Firmware。静态联调版额外检查向量、链接符号和无行驶任务。主工程附加警告 55 条，和上一版数量相同。脚本按默认 11、17 和 V7_RADAR_BENCH=0 回归。
- test_plan.py 在已链接的 Cortex-M4 ELF 中遍历所有 300 种不同编号组合，包含工作区和永久障碍，验证无路时不提交残缺路线。另对指定组合运行导航与运动学，检查正交性、转向、几何净空、重试和工位计数。300 组是搜索覆盖，未逐组做完整动力学验证。
- test_radar.py 向静态联调 ELF 输入合成串口字节，检查厂家测试向量、两路默认 ID、握手、序号配对、坐标旋转、盲区保留和重连。模拟雷达 2 的旧参考及未标定雷达 1。实际引脚、安装角、测量延迟、识别质量和视野待验证。
- stations_test、home_wire、home_timing、clawtests、checks、extra、speed_trial、qrtests、v614、ring_screen 检查上一版的工位和恢复逻辑。姿态和速度测试使用仿真，不代表物理测量。
- route_plot.py 运行运动版 ELF，在理想位姿回调下读取其输出，用于生成示意图和 CSV。它从不向固件发送路径。field.json 只为离线几何检查提供场地，gcs_route 字段属于历史数据。
