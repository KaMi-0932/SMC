# SMC

基于 LibXR 的滑模控制算法集合。各控制器是独立的头文件类，可同时包含。
本仓库收录各源工程现有控制律；类名和模块入口统一，参数、死区、限幅及积分逻辑沿用源实现。

| 头文件 / 类名 | 算法 | 来源工程 | 状态 |
| --- | --- | --- | --- |
| `ESMC.hpp` / `ESMC` | 线性滑模面 + 指数趋近律 | SMC1.0 | 无积分状态 |
| `EISMC.hpp` / `EISMC` | PI 滑模面 + 指数趋近律 | SMC1.0 | 误差积分 |
| `TSMC.hpp` / `TSMC` | 终端/线性滑模面分段切换 + 指数趋近律 | SMC2.0 | 无积分状态 |
| `STSMC.hpp` / `STSMC` | 超螺旋趋近律（Super-Twisting） | SMC3.0 - 副本 | 超螺旋积分 |
| `VGESMC.hpp` / `VGESMC` | 线性滑模面 + 状态相关变增益指数趋近律 | SMC4.0 | 无积分状态 |

缩写作为本仓库的类名约定，具体实现以对应头文件为准。来源及原文件校验值见 [SOURCES.md](SOURCES.md)。

## 集成

依赖 LibXR 的 `cycle_value.hpp`、`libxr_def.hpp`，使用 C++20。
本版本已适配 XRobot 1.0.1 / LibXR 2 的普通 C++ 模块接口，
不再依赖旧版 `app_framework.hpp` 或硬件容器。

仓库地址：<https://github.com/KaMi-0932/SMC>，开发分支为 `dev`。
BSP 可通过本地索引保留 `QDU-Robomaster/SMC` 模块标识，并将来源指向本仓库：

```yaml
# Modules/smc-index.yaml
modules:
- id: QDU-Robomaster/SMC
  repo: https://github.com/KaMi-0932/SMC.git
```

在 `Modules/sources.yaml` 的 `sources` 列表加入
`{url: smc-index.yaml, priority: -100}`，然后执行：

```sh
xrobot module add QDU-Robomaster/SMC@dev
xrobot setup
```

XRobot 安装到 `Modules/QDU-Robomaster/SMC/`，生成构建集成，并在
`xrobot.lock` 固定实际提交。`SMC.hpp` 的 `standalone: false` 表示源代码库，
不需要在机器人 YAML 中添加 SMC 实例。

```cpp
#include "SMC.hpp"  // 汇总五个控制器；也可单独包含对应头文件

// 参数由实际机构确定；零初始化只演示接口，不代表可用于电机控制的调参。
EISMC::Param param{};
EISMC controller(param);
```

五种控制器均使用 `explicit Controller(const Param& param)` 构造。
调用方分别创建所需实例，积分状态由各控制器保存。
现有 `Calculate`、`Reset`、限幅和死区逻辑保持上游实现。

本版本由 `QDU-Robomaster/SMC` 的
`d59fc49ad405c2db6324e092c0d8ffda6748edde` 迁移，保留上游提交历史。
来源工程和原始校验值见 [SOURCES.md](SOURCES.md)。
使用原版 `Gimbal_SMC` 的工程还需要将其旧版硬件容器构造调用迁移到
`EISMC(const Param&)`；仅加入本库不会切换正在运行的云台控制器。

## 接口与参数

误差约定为 `e = pos - target`，角速度误差为 `vol - target_vol`。
`CycleValue` 接口会环绕位置误差。调用方传入目标角度、反馈角度、反馈角速度、目标角速度及目标角加速度。
EISMC 还提供非循环浮点角度接口，适用于限位后的 Pitch。

| 类名 | Param 字段（按声明顺序） | Calculate 是否需要 dt |
| --- | --- | --- |
| ESMC | J, K, c, eta, phi, pos_eps | 否 |
| EISMC | J, K, c1, c2, eta, phi, pos_eps, integral_limit, output_limit | 是 |
| TSMC | J, K, c, eta, phi, u_max, pos_eps, q, p, e_lin | 否 |
| STSMC | J, c, lambda, alpha, phi, u_max, pos_eps | 是 |
| VGESMC | J, K, c, eta, phi, u_max, pos_eps | 否 |

- EISMC、STSMC 在失能或重新对齐目标时调用 `Reset()`，清除内部积分状态。
- ESMC 本身不限制输出；其余控制器的限幅语义见对应头文件。
- TSMC、STSMC、VGESMC 的 `u_max` 是直接输出限幅，需要显式设置正值。
- 控制律已包含 `J * target_ddot` 前馈；重力、摩擦等额外补偿由调用方按模型叠加。

## 实现说明

TSMC 保留源实现的终端/线性面硬切换。STSMC 保留源实现的饱和边界层、输出饱和停积和位置死区清积分行为。
VGESMC 的切换增益按 `eta * (abs(e) + abs(e_dot))` 计算。
本次整理不改变这些实验实现，也不额外声称有限时间收敛、无抖振或跨机构参数可直接复用。
参数应根据目标机构和驱动接口选取。
