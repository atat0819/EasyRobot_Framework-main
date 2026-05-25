<p align="center">
  <h1 align="center">EasyRobot Framework</h1>
  <p align="center">
    配置驱动 · 代码生成 · 数据流解耦<br>
    RoboMaster 嵌入式机器人控制框架
  </p>
</p>

---

## 概述

EasyRobot Framework 是由 RCIA 战队开发，面向 RoboMaster 竞赛的嵌入式机器人控制框架，运行于 STM32F427/F407 + FreeRTOS 平台，采用 C++17 开发。

核心设计理念：

- **配置驱动** — 用 YAML 声明机器人的硬件组件、算法模块、Topic 绑定，无需手写胶水代码
- **代码生成** — Jinja2 模板自动生成工厂函数、Topic 枚举、硬件池、桥接配置等 C++ 代码
- **数据流解耦** — 无锁双缓冲 FastTopic 实现模块间零拷贝通信，模块完全解耦

## 特性

| 特性 | 说明 |
|------|------|
| 无锁 FastTopic | 双缓冲 + 原子索引，读写完全分离，零拷贝订阅 |
| 分组调度 | 1kHz / 500Hz / 100Hz / 50Hz / 10Hz / 1Hz 六级频率分组 |
| 模块生命周期 | UNINIT → RUNNING → ERROR/STOPPED，统一状态机管理 |
| 事件系统 | 无锁队列 + 编译期 trait 分派，模块只需声明 `on_xxx()` 即可接收事件 |
| 配置继承 | YAML `extends` 多级继承，深度合并，一套基础配置多型号复用 |
| 双板通信 | CAN/UART 桥接自动生成，主控板与云台板数据透传 |
| 运行时调参 | SEGGER RTT 通道实时修改 PID 参数，无需重新烧录 |
| 日志系统 | EasyLog 抽象层，LOG_D / LOG_I / LOG_W / LOG_E 分级输出 |

## 支持的硬件

**电机**

| 驱动 | 型号 | 接口 |
|------|------|------|
| DJI_M3508 | 大疆 M3508 | CAN |
| DJI_GM6020 | 大疆 GM6020 | CAN |
| DJI_M2006 | 大疆 M2006 | CAN |
| DM_Motor | 达妙 J4310 / J4340 / S2325 | CAN |
| LK_Motor | 龙科 4010 / 4005 | CAN |

**传感器 / 其他**

| 驱动 | 型号 | 接口 |
|------|------|------|
| HI12_IMU | 慧虹 12 轴 IMU | CAN |
| HI14_IMU | 慧虹 14 轴 IMU | UART |
| DT7_Remote | 大疆遥控器 | UART |
| RMRefereeSystem | 裁判系统 | UART |

## 算法模块

| 模块 | 说明 |
|------|------|
| PIDController | 增量式 PID，抗积分饱和，运行时调参 |
| UniversalChassis | 通用底盘，支持麦克纳姆轮 / 全向轮 / 差速 / 舵轮 / VMC |
| GimbalModule | 三轴云台，位置/速度/级联控制，正弦波扫频测试 |
| Commander | 底盘行为管理，自由/跟随/小陀螺/停止四种模式 |
| ADRC | 自抗扰控制器（开发中） |

## 项目结构

```
EasyRobot_Framework/
├── config/                   # YAML 机器人配置
│   ├── system/               #   系统基础配置（电机/传感器/硬件/默认值）
│   └── user/                 #   用户配置（hero / infantry / test）
├── tools/                    # 代码生成工具
│   ├── codegen.py            #   YAML → C++ 代码生成器
│   └── templates/            #   Jinja2 模板
├── EasyRobot/                # 框架源码
│   ├── Core/                 #   核心基础设施（FastTopic, Scheduler, EventDispatcher...）
│   ├── Algorithms/           #   算法实现（PID, 运动学, 前馈, 滤波...）
│   ├── Modules/              #   业务模块（GimbalModule, Commander, Chassis...）
│   ├── Drivers/              #   硬件驱动（DJI/DM/LK 电机, IMU, 遥控器...）
│   ├── Common/               #   公共工具（FSM, 状态监控, 蜂鸣器...）
│   ├── Providers/            #   数据提供者
│   ├── Controllers/          #   控制器
│   ├── Examples/             #   示例代码
│   └── Tests/                #   测试代码
├── BSP/                      # 板级支持包（STM32 HAL + FreeRTOS）
│   ├── Board_A_F427/         #   A 板 (STM32F427)
│   └── Board_C_F407/         #   C 板 (STM32F407)
├── docs/                     # 开发文档
├── cmake/                    # CMake 工具链
├── build.py                  # 构建脚本
└── CMakeLists.txt            # CMake 入口
```

## 快速开始

### 环境要求

| 工具 | 版本 | 用途 |
|------|------|------|
| Python | 3.8+ | 代码生成器 |
| CMake | 3.22+ | 构建系统 |
| Ninja | 1.10+ | 构建后端 |
| ARM GCC | 12.2+ | 交叉编译 |
| OpenOCD | 0.12+ | 固件烧录 |

### 安装依赖

```bash
# macOS
brew install --cask gcc-arm-embedded
brew install cmake ninja openocd

# Ubuntu
sudo apt-get install gcc-arm-none-eabi cmake ninja-build openocd

# Python 依赖
pip install pyyaml jinja2
```

### 编译与烧录

```bash
# 编译 A 板（英雄底盘）
python3 build.py --board A --build-type Debug

# 编译 C 板（英雄云台）
python3 build.py --board C --build-type Debug

# 指定配置编译
python3 build.py --board A --config user/infantry/chassis.yaml

# 仅生成代码（不编译）
python3 build.py --board A --generate-only

# 编译并烧录
python3 build.py --board A --flash

# 清理重新编译
python3 build.py --board A --clean
```

### 创建新机器人配置

1. 创建配置文件 `config/user/infantry/chassis.yaml`：

```yaml
extends:
  - "system/motors.yaml"
  - "system/sensors.yaml"
  - "system/defaults.yaml"
  - "system/hardware.yaml"

robot:
  name: "InfantryChassis"
  board: "A_BOARD"

hardware:
  can_buses:
    - { name: CAN_1, handle: hcan1 }

components:
  - name: motor_fl
    type: DJI_M3508
    bus: CAN_1
    id: 0x201
    topic_fb: "motor/fl/fb"
    topic_cmd: "motor/fl/cmd"
    frequency: 1000

algorithms:
  - name: chassis
    type: UniversalChassis
    frequency: 1000
    params:
      solver_type: "mecanum"
      # ...
```

2. 生成代码并编译：

```bash
python3 build.py --board A --config user/infantry/chassis.yaml
```

## 编写自定义模块

```cpp
// EasyRobot/Modules/MyModule.hpp
#pragma once

#undef LOG_TAG
#define LOG_TAG "MyMod"

#include "../Core/BaseModule.hpp"
#include "../Core/EasyLog.hpp"

namespace ER::Modules {

class MyModule : public BaseModule {
public:
    struct Config {
        float threshold = 1.0f;
    };

    MyModule(const char* name, Frequency freq, const Config& cfg)
        : BaseModule(name, freq), cfg_(cfg) {}

    bool on_init() override {
        LOG_I("threshold=%.2f", cfg_.threshold);
        return true;
    }

    void on_update() override {
        // 你的控制逻辑
    }

private:
    Config cfg_;
};

} // namespace ER::Modules
```

在 `tools/codegen.py` 中注册模块类型，然后在 YAML 中声明即可使用。

## 日志系统

框架使用 EasyLog 抽象层，业务模块**不应**直接依赖 SEGGER_RTT：

```cpp
#undef LOG_TAG
#define LOG_TAG "MyMod"
#include "EasyLog.hpp"

LOG_D("value=%d", val);    // DEBUG
LOG_I("initialized");      // INFO
LOG_W("timeout");           // WARN
LOG_E("code=0x%X", code);  // ERROR
```

## 架构概览

```
┌──────────────────────────────────────────────────────────────┐
│  config/          YAML 声明层（用户入口）                     │
│  ┌──────────────────────────────────────────────────────┐    │
│  │  robot.yaml / user/hero/chassis.yaml / ...           │    │
│  │  声明：硬件组件 → 算法模块 → Topic 绑定 → 桥接配置     │    │
│  └──────────────────────────────────────────────────────┘    │
├──────────────────────────────────────────────────────────────┤
│  tools/           代码生成层（YAML → C++）                    │
│  ┌──────────────────────────────────────────────────────┐    │
│  │  codegen.py + Jinja2 模板 → 6 个 C++ 文件            │    │
│  │  robot_factory.cpp/hpp, hardware_pool.hpp,            │    │
│  │  topics.hpp, robot_config.hpp, bridge.hpp             │    │
│  └──────────────────────────────────────────────────────┘    │
├──────────────────────────────────────────────────────────────┤
│  EasyRobot/       框架核心 + 业务模块                         │
│  ├── Modules/     业务模块层                                  │
│  ├── Algorithms/  算法层                                      │
│  ├── Core/        框架核心层                                  │
│  ├── Drivers/     硬件驱动层                                  │
│  └── Common/      公共工具                                    │
├──────────────────────────────────────────────────────────────┤
│  BSP/             板级支持包（STM32 HAL + FreeRTOS）           │
└──────────────────────────────────────────────────────────────┘
```

## 文档

- [开发指南](docs/development_guide.md) — 完整的架构说明、接口定义、配置参数、使用示例
- [配置说明](config/README.md) — YAML 配置系统详细文档

## License

MIT
