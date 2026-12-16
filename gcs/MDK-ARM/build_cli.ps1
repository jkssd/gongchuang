# gcs 工程命令行构建（避开 UV4 崩溃与 cmd 中文路径问题）
# 用法： powershell -NoProfile -ExecutionPolicy Bypass -File "<此文件>"
#
# 编译选项与 gcs.uvprojx 对齐：
#   --cpu Cortex-M4 --fpu FPv4-SP --apcs=interwork   ← 必须是单精度！
#   -O0               （uvprojx <Optim>0</Optim>，不做优化，跟 Keil 一致）
#   FPv4-SP           （F407 的 FPU 只支持单精度；写成 VFPv4 会让编译器生成
#                      VMOV.F64 这类双精度指令，一执行就 UNDEFINSTR 直接 HardFault）
#   --split_sections  （Keil 的 "One ELF Section per Function"，让链接器丢掉没用的函数）
#   --c99             （uvprojx <uC99>）
# 换成 -O2 也能编译，但镜像会从 ~50KB 涨到 ~92KB（HAL 被大量内联），没必要。
$ErrorActionPreference = 'Continue'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$armdir = 'D:\Keil C51\ARM\ARMCC\bin'
$armcc = Join-Path $armdir 'armcc.exe'
$armlink = Join-Path $armdir 'armlink.exe'
$armasm = Join-Path $armdir 'armasm.exe'
$fromelf = Join-Path $armdir 'fromelf.exe'
$objdir = Join-Path $root 'MDK-ARM\_fw_obj'
if (-not (Test-Path $objdir)) { New-Item -ItemType Directory -Path $objdir | Out-Null }

$incs = @(
  (Join-Path $root 'Core\Inc'),
  (Join-Path $root 'Drivers\STM32F4xx_HAL_Driver\Inc'),
  (Join-Path $root 'Drivers\STM32F4xx_HAL_Driver\Inc\Legacy'),
  (Join-Path $root 'Drivers\CMSIS\Device\ST\STM32F4xx\Include'),
  (Join-Path $root 'Drivers\CMSIS\Include'),
  (Join-Path $root 'BSP\Inc'),
  (Join-Path $root 'Application\Inc'),
  (Join-Path $root 'Algorithm\Inc'),
  (Join-Path $root 'BSP\Inc\chassis'),
  (Join-Path $root 'Middlewares\Third_Party\FreeRTOS\Source\CMSIS_RTOS_V2'),
  (Join-Path $root 'Middlewares\Third_Party\FreeRTOS\Source'),
  (Join-Path $root 'Middlewares\Third_Party\FreeRTOS\Source\portable\RVDS\ARM_CM4F'),
  (Join-Path $root 'Middlewares\Third_Party\FreeRTOS\Source\include'),
  (Join-Path $root 'Middlewares\Third_Party\FreeRTOS\Source\portable\MemMang')
)
$incArgs = @()
foreach ($i in $incs) { $incArgs += "-I$i" }

$flags = @('--cpu','Cortex-M4','--fpu','FPv4-SP','--apcs=interwork','-O0','--split_sections','--c99',
           '-DUSE_HAL_DRIVER','-DSTM32F407xx') + $incArgs

$srcs = @(
  'Core/Src/main.c','Core/Src/gpio.c','Core/Src/can.c','Core/Src/dma.c','Core/Src/i2c.c',
  'Core/Src/tim.c','Core/Src/usart.c','Core/Src/stm32f4xx_it.c','Core/Src/stm32f4xx_hal_msp.c',
  'Core/Src/stm32f4xx_hal_timebase_tim.c','Core/Src/freertos.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c',
  'Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c',
  'Core/Src/system_stm32f4xx.c',
  'Algorithm/Src/alg_angle.c',
  'BSP/Src/bsp_imu.c','BSP/Src/bsp_screen.c','BSP/Src/bsp_vision.c',
  'BSP/Src/bsp_hecal.c','BSP/Src/bsp_fault.c',
  'BSP/Src/bsp_raw_track.c',
  'BSP/Src/bsp_claw.c','BSP/Src/bsp_wheel_odom.c',
  'BSP/Src/chassis/Base_motor.c','BSP/Src/chassis/map_contol.c',
  'BSP/Src/chassis/ops.c','BSP/Src/chassis/tower_cal.c',
  'BSP/Src/chassis/tower_lite.c','BSP/Src/chassis/X_V2.c',
  'BSP/Src/chassis/X_V2_TLL.c',
  'BSP/Src/chassis/tower_axis.c','BSP/Src/chassis/tower_arm.c',
  'BSP/Src/chassis/bus_servo.c','BSP/Src/chassis/servo.c',
  'BSP/Src/chassis/pid.c',
  'Application/Src/app_chassis_task.c',
  'Application/Src/app_tower_measure.c',
  'Application/Src/app_stationary_transfer.c',
  'Middlewares/Third_Party/FreeRTOS/Source/croutine.c',
  'Middlewares/Third_Party/FreeRTOS/Source/event_groups.c',
  'Middlewares/Third_Party/FreeRTOS/Source/list.c',
  'Middlewares/Third_Party/FreeRTOS/Source/queue.c',
  'Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c',
  'Middlewares/Third_Party/FreeRTOS/Source/tasks.c',
  'Middlewares/Third_Party/FreeRTOS/Source/timers.c',
  'Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c',
  'Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/port.c',
  'Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c'

)

$objs = @()
foreach ($s in $srcs) {
  $src = Join-Path $root $s
  if (-not (Test-Path $src)) { Write-Host "SKIP(缺失) $s"; continue }
  $name = [IO.Path]::GetFileNameWithoutExtension($s)
  $obj = Join-Path $objdir ($name + '.o')
  Write-Host "CC $s"
  $out = & $armcc -c @flags $src -o $obj 2>&1
  if ($LASTEXITCODE -ne 0) { $out | ForEach-Object { Write-Host $_ }; Write-Error "compile failed: $s"; exit 1 }
  $out | Where-Object { $_ -match 'Error:|error:' } | ForEach-Object { Write-Host $_ }
  $objs += $obj
}

Write-Host 'Assembling startup...'
$startupObj = Join-Path $objdir 'startup.o'
& $armasm --cpu Cortex-M4 --fpu FPv4-SP (Join-Path $root 'MDK-ARM\startup_stm32f407xx.s') $startupObj 2>&1 | Where-Object { $_ -match 'Error|error' } | ForEach-Object { Write-Host $_ }
if ($LASTEXITCODE -ne 0) { Write-Error 'assemble failed'; exit 1 }
$objs = @($startupObj) + $objs

Write-Host 'Linking...'
$scatter = Join-Path $root 'MDK-ARM\gcs\gcs.sct'
$axf = Join-Path $objdir 'gcs.axf'
& $armlink --cpu Cortex-M4 --fpu FPv4-SP --scatter $scatter --output $axf @objs 2>&1 | ForEach-Object { Write-Host $_ }
if ($LASTEXITCODE -ne 0) { Write-Error 'link failed'; exit 1 }

$hex = Join-Path $objdir 'gcs.hex'
& $fromelf --i32combined --output $hex $axf 2>&1 | ForEach-Object { Write-Host $_ }
if ($LASTEXITCODE -ne 0) { Write-Error 'fromelf failed'; exit 1 }
Write-Host "BUILD OK: $hex"
Get-Item $hex | Select-Object FullName,Length,LastWriteTime
