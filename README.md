# 车载平衡滚球运动控制系统

本项目是面向车载平衡滚球运动控制的软硬件工程，包含 MSPM0、STM32（大疆 C 板）以及 MaixCAM Pro 视觉识别相关代码。

## 目录结构

- `maixcam/`：MaixCAM Pro 视觉识别程序。
- `stm32/`：STM32 / 大疆 C 板控制程序与 Keil 工程。
- `xunji_imu963ra/`：MSPM0 巡迹与 IMU 控制工程。
- `H题_车载平衡滚球运动控制系统.pdf`：题目说明文档。

## 开发环境

- STM32 工程：Keil MDK-ARM
- MSPM0 工程：TI Code Composer Studio
- 视觉程序：MaixCAM Pro / Python

构建输出、Python 虚拟环境和本地 IDE 配置已通过 `.gitignore` 排除。
