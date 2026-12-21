# 编译与测试

在本目录执行。先准备 Python 3、pyelftools 和可从 PATH 调用的 arm-none-eabi-gcc 与 binutils。执行 `python build.py` 从 gcs/MDK-ARM/gcs.uvprojx 读取编译参数，输出到 _build，不下载程序。

以下本机函数测试还需要 GCC。先创建 _build 目录，或先完成上述构建。

```powershell
New-Item -ItemType Directory -Path _build -Force
gcc -std=c11 -Wall -Wextra -Werror -I../gcs/Application/Inc recovery_test.c ../gcs/Application/Src/v7_nav.c -o _build/recovery_test.exe
& ./_build/recovery_test.exe
python motion_unit.py
python claw_unit.py
```

其余回归脚本沿用开发过程中的测试环境，部分依赖 Unicorn、NumPy、OpenCV 或 Pillow，可能含早期路线和标定预期。请分别核对运行结果。测试桩仅检查控制指令，无法测量实际舵机开度。
