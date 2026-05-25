# EasyRobot_Framework 开发文档

> 版本：1.0.0 | 目标平台：STM32F427 / STM32F407 | 应用场景：RoboMaster 嵌入式机器人控制

---

## 目录

- [第一部分：开发文档](#第一部分开发文档)
  - [1. 项目架构](#1-项目架构)
  - [2. 核心模块功能](#2-核心模块功能)
  - [3. 接口定义](#3-接口定义)
  - [4. 配置参数体系](#4-配置参数体系)
- [第二部分：快速上手](#第二部分快速上手)
  - [5. 环境准备](#5-环境准备)
  - [6. 依赖安装](#6-依赖安装)
  - [7. 项目构建与运行](#7-项目构建与运行)
- [第三部分：使用示例](#第三部分使用示例)
  - [8. 创建新机器人配置](#8-创建新机器人配置)
  - [9. 编写自定义模块](#9-编写自定义模块)
  - [10. 使用 FastTopic 通信](#10-使用-fasttopic-通信)
  - [11. PID 调参与实时监控](#11-pid-调参与实时监控)
  - [12. 事件系统使用](#12-事件系统使用)

---

# 第一部分：开发文档

## 1. 项目架构

### 1.1 架构总览

EasyRobot_Framework 采用**配置驱动 + 代码生成 + 数据流解耦**的架构范式，分为以下层次：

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
│  ├── Common/      公共工具                                    │
│  └── Examples/    示例代码                                    │
├──────────────────────────────────────────────────────────────┤
│  BSP/             板级支持包（STM32 HAL + FreeRTOS）           │
└──────────────────────────────────────────────────────────────┘
```

### 1.2 设计动机

| 动机 | 痛点 | 框架方案 |
|------|------|---------|
| 嵌入式实时性 | 168MHz MCU, 192KB RAM | 无锁双缓冲 FastTopic, 编译期配置, 零动态分配 |
| 竞赛快速迭代 | 频繁更换机器人型号 | YAML 声明式配置 + 配置继承 + 编译期代码生成 |
| 多机器人复用 | 英雄/步兵/哨兵硬件各异 | 统一抽象层 + 配置差异化 + 双板支持 |
| 安全可靠 | 电机失控可损坏硬件 | 模块状态机 + 离线检测 + 事件系统 + 安全关停 |

### 1.3 目录结构说明

```
EasyRobot_Framework/
├── config/                   # 机器人配置文件
│   ├── robot.yaml            # 默认配置入口
│   ├── system/               # 系统级基础配置
│   │   ├── defaults.yaml     # 默认参数
│   │   ├── hardware.yaml     # 硬件定义
│   │   ├── motors.yaml       # 电机型号定义
│   │   └── sensors.yaml      # 传感器定义
│   └── user/                 # 用户级机器人配置
│       ├── hero/             # 英雄机器人
│       │   ├── chassis.yaml  # 底盘板配置
│       │   └── gimbal.yaml   # 云台板配置
│       ├── infantry/         # 步兵机器人
│       └── test/             # 测试配置
├── tools/                    # 代码生成工具
│   ├── codegen.py            # 代码生成器主脚本
│   └── templates/            # Jinja2 模板
│       ├── robot_factory.hpp.j2
│       ├── robot_factory.cpp.j2
│       ├── hardware_pool.hpp.j2
│       ├── topics.hpp.j2
│       ├── robot_config.hpp.j2
│       └── bridge.hpp.j2
├── EasyRobot/                # 框架源码
│   ├── Core/                 # 核心基础设施
│   ├── Modules/              # 业务模块
│   ├── Algorithms/           # 算法实现
│   ├── Drivers/              # 硬件驱动
│   ├── Common/               # 公共工具
│   ├── Examples/             # 示例代码
│   ├── Tests/                # 测试代码
│   └── EasyRobot.hpp         # 框架入口头文件
├── BSP/                      # 板级支持包
│   ├── Board_A_F427/         # A板 (STM32F427)
│   └── Board_C_F407/         # C板 (STM32F407)
├── cmake/                    # CMake 工具链
├── build.py                  # 构建脚本
└── CMakeLists.txt            # CMake 入口
```

---

## 2. 核心模块功能

### 2.1 Core — 框架基础设施

#### 2.1.1 FastTopic\<T\>（发布-订阅通信）

无锁双缓冲发布-订阅通信组件，是整个框架的数据流脊梁。

| 方法 | 说明 |
|------|------|
| `publish(const T& data)` | 发布数据（线程安全） |
| `publish_from_isr(const T& data)` | ISR 安全发布 |
| `subscribe()` → `const T*` | 获取最新数据指针（零拷贝） |
| `read()` → `T` | 拷贝读取最新数据 |

**设计约束**：
- `static_assert(std::is_trivially_copyable<T>)`：仅允许平凡可拷贝类型
- `static_assert(sizeof(T) <= ER_TOPIC_MAX_SIZE)`：限制类型大小（默认 128 字节）
- 双缓冲 + 原子写索引实现读写完全分离

**TopicRegistry\<T\>** 按 C++ 类型管理最多 `ER_TOPIC_MAX_TOPICS`（默认 32）个 Topic 实例。

#### 2.1.2 BaseModule（模块基类）

所有模块的基类，提供统一的生命周期管理。

```cpp
class BaseModule : public ER_Module {
    virtual bool on_init() = 0;     // 初始化，返回是否成功
    virtual void on_update() = 0;   // 周期执行（核心逻辑）
    virtual void on_error(uint32_t); // 错误处理
    virtual void on_stop();          // 停止
    virtual bool on_resume();        // 恢复
};
```

**模块状态机**：

```
UNINIT ──on_init()──→ RUNNING
   ↑                    │  ↓
   │              on_error()  on_stop()
   │                    │  ↓
   └── on_resume() ─ ERROR  STOPPED
```

#### 2.1.3 Scheduler（调度器）

单例模式，按频率分组调度模块执行。

| 频率组 | 驱动方式 | 典型用途 |
|--------|---------|---------|
| 1000Hz | 硬件定时器 ISR | 电机驱动、CAN 通信 |
| 500Hz | FreeRTOS Task | 指挥官 |
| 100Hz | FreeRTOS Task | IMU、遥控器处理 |
| 50Hz | FreeRTOS Task | 裁判系统 |
| 10Hz | FreeRTOS Task | 日志、遥测 |
| 1Hz | FreeRTOS Task | 心跳、状态监控 |

**关键 API**：

| 方法 | 说明 |
|------|------|
| `Scheduler::get_instance()` | 获取单例 |
| `init()` | 初始化所有已注册模块 |
| `start()` | 启动调度（1kHz ISR + FreeRTOS Tasks） |
| `register_module(BaseModule*)` | 注册模块到对应频率组 |
| `run_1khz_from_isr()` | 从硬件定时器 ISR 调用 |
| `enter_safe_mode()` / `exit_safe_mode()` | 安全模式控制 |

#### 2.1.4 EventDispatcher（事件分发器）

基于无锁队列的事件系统，支持编译期可选事件处理。

**支持的事件类型**：

| 事件 | 触发条件 | 便捷函数 |
|------|---------|---------|
| `MOTOR_OFFLINE` | 电机离线 | `emit_motor_offline(id, code)` |
| `UI_COMMAND` | UI 命令 | `emit_ui_command(cmd, val)` |
| `CHASSIS_IMPACT` | 底盘碰撞 | `emit_chassis_impact(force, angle)` |
| `SENSOR_FAULT` | 传感器故障 | `emit_sensor_fault(id, flags)` |
| `BATTERY_LOW` | 电量低 | `emit_battery_low(pct, voltage)` |
| `OVERLOAD` | 过载 | `emit_overload(id, current, limit)` |

**使用方式**：模块只需声明对应 `on_xxx()` 方法，`dispatch_event_to_module<T>()` 会通过 `if constexpr` 自动分派。

### 2.2 Algorithms — 算法层

#### 2.2.1 IController（控制器接口）

```cpp
class IController {
    virtual float update(float target, float feedback, float dt) = 0;
    virtual void reset() = 0;
};
```

**实现类**：
- `PIDController`：增量式 PID，支持抗积分饱和、调试日志
- `ADRC`：自抗扰控制器（开发中）

#### 2.2.2 IKinematicsSolver（运动学接口）

```cpp
class IKinematicsSolver {
    virtual uint8_t get_wheel_count() const = 0;
    virtual void inverse_kinematics(float vx, float vy, float vw, WheelOutput* out) = 0;
    virtual void forward_kinematics(const float* wheel_speeds, ChassisOdometry& odom) = 0;
    virtual const char* get_solver_name() const = 0;
};
```

**实现类**：

| 求解器 | 适用场景 | 配置关键字 |
|--------|---------|-----------|
| `OmniSolver` | 全向轮 | `"omni"` |
| `MecanumSolver` | 麦克纳姆轮 | `"mecanum"` |
| `DifferentialSolver` | 差速驱动 | `"differential"` |
| `StringWheelSolver` | 舵轮 | `"string_wheel"` |

#### 2.2.3 IChassisBehavior（底盘行为策略）

```cpp
class IChassisBehavior {
    virtual ChassisVelocityCmd compute(const BehaviorContext& ctx) = 0;
    virtual const char* name() const = 0;
};
```

**内置行为**：
- `FreeBehavior`：自由模式，遥控器直接控制
- `FollowBehavior`：跟随云台模式，底盘 PID 跟随云台偏航
- `SpinBehavior`：小陀螺模式，底盘持续旋转
- `StopBehavior`：停止模式

#### 2.2.4 IFeedforward（前馈接口）

```cpp
class IFeedforward {
    virtual float compute(float target) = 0;
    virtual float getFeedforward() const = 0;
};
```

**实现类**：`FrictionFeedforward`（摩擦力前馈）、`GravityFeedforward`（重力前馈）

### 2.3 Modules — 业务模块层

#### 2.3.1 GimbalModule（云台模块）

三轴云台控制，支持 Yaw / Pitch1 / Pitch2 独立 PID 控制。

**特性**：
- 遥控器速度控制模式
- 正弦波测试模式（自动扫频）
- 外部控制器/前馈可注入
- DJI 编码器误差归一化
- 超时检测与零电流安全输出

**Config 结构体**（`GimbalModule::Config`）：

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `yaw_pid_config` | `PIDController::Config` | — | Yaw 轴 PID 参数 |
| `pitch_pid_config` | `PIDController::Config` | — | Pitch 轴 PID 参数 |
| `pitch2_pid_config` | `PIDController::Config` | — | Pitch2 轴 PID 参数 |
| `friction_value` | `float` | 500.0 | 摩擦力前馈值 |
| `gravity_k` | `float` | 0.5 | 重力前馈系数 |
| `test_mode` | `bool` | false | 正弦波测试模式 |
| `sin_amplitude` | `float` | 4096.0 | 正弦波幅值 |
| `sin_period` | `float` | 2.0 | 正弦波周期(s) |
| `pitch1_fixed_angle` | `float` | 73.23 | Pitch1 固定角度(deg) |
| `max_yaw_speed` | `float` | 100.0 | Yaw 最大速度 |
| `max_pitch2_speed` | `float` | 50.0 | Pitch2 最大速度 |

#### 2.3.2 UniversalChassis（通用底盘模块）

多运动学求解器底盘，运行时根据配置选择求解器。

**Config 结构体**（`UniversalChassisConfig`）：

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `wheel_count` | `uint8_t` | 4 | 轮子数量 |
| `max_vx` | `float` | 6.0 | 最大前进速度(m/s) |
| `max_vy` | `float` | 6.0 | 最大横移速度(m/s) |
| `max_vw` | `float` | 10.0 | 最大旋转速度(rad/s) |
| `solver_type` | `char[16]` | "omni" | 运动学求解器类型 |
| `omni_config` | `OmniSolver::Config` | — | 全向轮配置 |
| `mecanum_config` | `MecanumSolver::Config` | — | 麦轮配置 |
| `pid_config[4]` | `PIDController::Config` | — | 四轮速度环 PID |
| `has_steer_motors` | `bool` | false | 是否有转向电机 |

#### 2.3.3 Commander（指挥官模块）

底盘行为管理中枢，解析遥控器输入并输出速度指令。

**特性**：
- 行为注册表（`behavior_registry_`），支持运行时模式切换
- 遥控器拨杆 → 模式映射（InputMapper）
- 速度倍率调整
- 紧急停止

**Config 结构体**（`CommanderConfig`）：

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `max_vx` | `float` | 6.0 | 最大前进速度 |
| `max_vy` | `float` | 6.0 | 最大横移速度 |
| `max_vw` | `float` | 10.0 | 最大旋转速度 |
| `remote_deadzone` | `float` | 0.05 | 遥控器死区 |
| `switch_debounce_ms` | `uint32_t` | 150 | 拨杆去抖(ms) |
| `default_mode` | `const char*` | "STOP" | 默认模式 |
| `follow_config` | `FollowBehavior::Config` | — | 跟随模式 PID |
| `spin_config` | `SpinBehavior::Config` | — | 小陀螺模式参数 |

#### 2.3.4 GimbalAxisContainer（通用云台轴容器）

可配置轴数的通用云台，支持位置/速度/级联控制模式。

#### 2.3.5 IMUModule（IMU 模块）

IMU 数据订阅与打印。

#### 2.3.6 MotorTest（电机测试模块）

单电机 PID 速度控制测试。

### 2.4 Drivers — 硬件驱动层

| 驱动类 | 硬件 | 命名空间 | 说明 |
|--------|------|---------|------|
| `DJI_M3508` | 大疆 M3508 电机 | `ER` | DJI CAN 电机 |
| `DJI_GM6020` | 大疆 GM6020 云台电机 | `ER` | DJI CAN 电机 |
| `DJI_M2006` | 大疆 M2006 电机 | `ER` | DJI CAN 电机 |
| `DM_Motor` | 达妙电机 | `Drivers` | DM 系列电机 |
| `DMJ4310` | 达妙 J4310 | `Drivers` | 达妙电机 |
| `DMJ4340` | 达妙 J4340 | `Drivers` | 达妙电机 |
| `DMS2325` | 达妙 S2325 | `Drivers` | 达妙电机 |
| `LK4010` | 龙科 4010 | `Drivers` | LK 系列电机 |
| `LK4005` | 龙科 4005 | `Drivers` | LK 系列电机 |
| `HI12_IMU` | 慧虹 12 轴 IMU | `Drivers` | CAN 接口 |
| `HI14_IMU` | 慧虹 14 轴 IMU | `Drivers` | UART 接口 |
| `DT7_Remote` | 大疆遥控器 | `Drivers` | UART 接收 |
| `RMRefereeSystem` | 裁判系统 | `Drivers` | UART 接收 |

---

## 3. 接口定义

### 3.1 核心数据类型

定义在 `EasyRobot/Core/Types.hpp`：

```cpp
namespace ER {

// Topic 标识符（由代码生成器生成枚举值）
enum class TopicId : uint32_t;

// 频率枚举
enum class Frequency : uint8_t {
    Freq_1000Hz, Freq_500Hz, Freq_100Hz, Freq_50Hz, Freq_10Hz, Freq_1Hz
};

// 电机反馈数据
struct MotorFeedback {
    int16_t angle;       // 编码器角度
    int16_t speed;       // 转速(RPM)
    int16_t torque;      // 转矩电流
    uint8_t temperature; // 温度
    uint8_t padding[3];
    uint32_t timestamp;  // 时间戳(ms)
};

// 电机控制指令
struct MotorCommand {
    int16_t current;     // 控制电流
};

// 遥控器数据
struct RemoteData {
    int16_t ch0, ch1, ch2, ch3;  // 摇杆通道
    int16_t scroll;               // 滚轮
    uint8_t s1, s2;              // 拨杆
    int16_t mouse_x, mouse_y, mouse_z; // 鼠标
    uint8_t mouse_left, mouse_right;   // 鼠标按键
    uint16_t keyboard;            // 键盘
    float left_x, left_y, right_x, right_y; // 虚拟通道
    uint32_t timestamp;
};

// IMU 数据
struct IMUData {
    float acc[3];        // 加速度
    float gyro[3];       // 角速度
    float angle[3];      // 欧拉角
    float quaternion[4]; // 四元数
    uint32_t timestamp;
};

// 云台偏航偏移量（双板通信）
struct GimbalYawOffset {
    float yaw_offset_rad;
    float yaw_offset_deg;
    uint32_t timestamp;
};

} // namespace ER
```

### 3.2 PIDController 接口

```cpp
class PIDController : public Algorithms::IController {
    struct Config {
        float kp;           // 比例系数
        float ki;           // 积分系数
        float kd;           // 微分系数
        float output_max;   // 输出上限
        float output_min;   // 输出下限
        float integral_max; // 积分限幅
    };

    void set_config(const Config& config);
    void set_target(float target);
    float update(float current_value, float dt);
    float update(float target, float feedback, float dt) override;
    void reset() override;
    void set_debug(bool enabled, uint32_t interval = 100, const char* name = "PID");
};
```

### 3.3 代码生成接口

代码生成器 (`tools/codegen.py`) 从 YAML 配置生成以下文件：

| 生成文件 | 功能 |
|---------|------|
| `robot_factory.hpp/cpp` | 模块工厂：创建所有组件和算法实例，注册到调度器 |
| `hardware_pool.hpp` | 硬件池：CAN/UART 句柄映射 |
| `topics.hpp` | TopicId 枚举定义 |
| `robot_config.hpp` | constexpr 配置结构体 |
| `bridge.hpp` | 双板通信桥接（CAN/UART 导入导出） |

---

## 4. 配置参数体系

### 4.1 配置继承

YAML 配置支持 `extends` 字段实现多级继承，通过 `ConfigMerger.deep_merge` 深度合并：

```
system/defaults.yaml     ← 系统默认参数
    ↑ extends
system/motors.yaml       ← 电机型号定义
system/sensors.yaml      ← 传感器定义
system/hardware.yaml     ← 硬件定义
    ↑ extends
user/hero/chassis.yaml   ← 用户具体配置（覆盖默认值）
```

合并规则：
- `dict`：递归深度合并
- `list`：直接覆盖
- `scalar`：直接覆盖

### 4.2 YAML 配置结构

#### 4.2.1 顶层结构

```yaml
extends:                    # 继承的父配置列表
  - "system/motors.yaml"
  - "system/defaults.yaml"

robot:                      # 机器人元信息
  name: "HeroChassis"       # 机器人名称
  version: "1.0.0"          # 版本号
  board: "A_BOARD"          # 目标板 (A_BOARD / C_BOARD)

hardware:                   # 硬件资源
  can_buses:                # CAN 总线
    - name: CAN_1
      handle: hcan1         # 对应 BSP 中的句柄名
  uarts:                    # UART 串口
    - name: UART_1
      handle: huart1

components:                 # 硬件组件声明
  - name: motor_fl
    type: DJI_M3508
    bus: CAN_1
    id: 0x203
    topic_fb: "motor/fl/fb"
    topic_cmd: "motor/fl/cmd"
    frequency: 1000

algorithms:                 # 算法模块声明
  - name: chassis
    type: UniversalChassis
    frequency: 1000
    params: { ... }
    subscriptions: [ ... ]
    publications: [ ... ]

bridges:                    # 双板通信桥接
  - type: CAN
    bus: CAN_2
    import: [ ... ]         # 从对板接收
    export: [ ... ]         # 发送到对板

telemetry:                  # 遥测配置
  bus: RTT                  # RTT 或 UART
  streams: [ ... ]
```

#### 4.2.2 组件类型与参数

| 组件 type | 必需参数 | 可选参数 |
|-----------|---------|---------|
| `DJI_M3508` | bus, id, topic_fb, topic_cmd, frequency | — |
| `DJI_GM6020` | bus, id, topic_fb, topic_cmd, frequency | — |
| `DJI_M2006` | bus, id, topic_fb, topic_cmd, frequency | — |
| `DM_Motor` | name, bus, feedback_id, send_id, topic_fb, topic_cmd, frequency | — |
| `DMJ4310` | name, bus, feedback_id, send_id, topic_fb, topic_cmd, frequency | — |
| `LK4010` | name, bus, motor_id, topic_fb, topic_cmd, frequency | — |
| `HI12_IMU` | name, frequency, topic_fb | — |
| `HI14_IMU` | name, frequency, topic_fb, uart_instance | — |
| `DT7_Remote` | name, frequency, topic_fb | — |

#### 4.2.3 算法模块类型与参数

**GimbalModule**：

```yaml
algorithms:
  - name: gimbal
    type: GimbalModule
    frequency: 1000
    params:
      yaw_pid: { kp: 5.0, ki: 0.5, kd: 0.0, output_max: 30000.0, output_min: -30000.0, integral_max: 5000.0 }
      pitch_pid: { kp: 5.0, ki: 0.5, kd: 0.0, output_max: 30000.0, output_min: -30000.0, integral_max: 5000.0 }
      pitch2_pid: { kp: 5.0, ki: 0.5, kd: 0.0, output_max: 30000.0, output_min: -30000.0, integral_max: 5000.0 }
      friction_value: 0.0
      gravity_k: 0.0
      gravity_phi: 0.0
      test_mode: true          # 正弦波测试
      sin_amplitude: 4096.0
      sin_period: 2.0
      pitch1_fixed_angle: 70.0 # Pitch1 固定角度(deg)
      max_yaw_speed: 100.0
      max_pitch2_speed: 50.0
    subscriptions:
      - { alias: YAW_FB, topic: "motor/yaw/fb" }
      - { alias: PITCH_FB, topic: "motor/pitch/fb" }
    publications:
      - { alias: YAW_CMD, topic: "motor/yaw/cmd" }
      - { alias: PITCH_CMD, topic: "motor/pitch/cmd" }
```

**UniversalChassis**：

```yaml
algorithms:
  - name: chassis
    type: UniversalChassis
    frequency: 1000
    params:
      wheel_count: 4
      max_vx: 1.0
      max_vy: 1.0
      max_vw: 10.0
      solver_type: "mecanum"         # omni / mecanum / differential / string_wheel
      solver_config:
        wheel_radius: 0.08           # 轮子半径(m)
        wheelbase_x: 0.20            # 轮距 X(m)
        wheelbase_y: 0.22            # 轮距 Y(m)
        gear_ratio: 1.0              # 减速比
      pid:
        kp: 1.0
        ki: 0.0
        kd: 0.0
        output_max: 30.0
        output_min: -30.0
        integral_max: 0.0
    subscriptions:
      - { alias: CHASSIS_CMD, topic: "commander/chassis_vel_cmd" }
      - { alias: MOTOR_FL_FB, topic: "motor/fl/fb" }
      - { alias: MOTOR_FR_FB, topic: "motor/fr/fb" }
      - { alias: MOTOR_BL_FB, topic: "motor/bl/fb" }
      - { alias: MOTOR_BR_FB, topic: "motor/br/fb" }
    publications:
      - { alias: MOTOR_FL_CMD, topic: "motor/fl/cmd" }
      - { alias: MOTOR_FR_CMD, topic: "motor/fr/cmd" }
      - { alias: MOTOR_BL_CMD, topic: "motor/bl/cmd" }
      - { alias: MOTOR_BR_CMD, topic: "motor/br/cmd" }
```

**Commander**：

```yaml
algorithms:
  - name: commander
    type: Commander
    frequency: 500
    params:
      max_vx: 1.0
      max_vy: 1.0
      max_vw: 10.0
      remote_deadzone: 0.05
      switch_debounce_ms: 150
      default_mode: "STOP"
      follow_config:
        kp: 1.5
        ki: 0.0
        kd: 0.0
        output_max: 10.0
        output_min: -10.0
        integral_max: 5.0
      spin_config:
        spin_speed: 1
        max_vx: 1.0
        max_vy: 1.0
    subscriptions:
      - { alias: REMOTE, topic: "remote/dt7/fb" }
      - { alias: IMU, topic: "imu/data" }
      - { alias: YAW_OFFSET, topic: "gimbal/yaw_offset" }
    publications:
      - { alias: CHASSIS_CMD, topic: "commander/chassis_vel_cmd" }
```

#### 4.2.4 双板桥接配置

用于主控板（底盘板）与云台板之间的 CAN/UART 通信：

```yaml
bridges:
  - type: CAN              # CAN 或 UART
    bus: CAN_2
    import:                 # 从对板接收数据
      - topic: "remote/dt7/fb"
        id: 0x010
        type: "RemoteData"
      - topic: "imu/data"
        id: 0x011
        type: "IMUData"
      - topic: "gimbal/yaw_offset"
        id: 0x014
        type: "GimbalYawOffset"
```

### 4.3 框架编译配置

定义在 `EasyRobot/Core/FrameworkConfig.hpp`，可在 CMakeLists.txt 中覆盖：

| 宏定义 | 默认值 | 说明 |
|--------|--------|------|
| `ER_TOPIC_MAX_SIZE` | 128 | 单个 Topic 数据最大字节数 |
| `ER_TOPIC_MAX_TOPICS` | 32 | 每种类型最大 Topic 数 |
| `ER_SCHEDULER_MAX_MODULES_PER_GROUP` | 8 | 每个频率组最大模块数 |
| `ER_SCHEDULER_NUM_FREQUENCY_GROUPS` | 6 | 频率组数量 |
| `ER_SCHEDULER_MAX_ERROR_HISTORY` | 16 | 错误历史记录数 |
| `ER_CHASSIS_MAX_WHEELS` | 4 | 底盘最大轮数 |
| `ER_EVENT_MAX_HANDLERS` | 8 | 事件处理器最大数 |
| `EASY_LOG_LEVEL` | 0 | 日志级别(0=DEBUG) |
| `EASY_LOG_OUTPUT` | 0 | 日志输出(0=RTT) |

---

# 第二部分：快速上手

## 5. 环境准备

### 5.1 系统要求

| 工具 | 最低版本 | 用途 |
|------|---------|------|
| Python | 3.8+ | 代码生成器 |
| CMake | 3.22+ | 构建系统 |
| Ninja | 1.10+ | 构建后端（推荐） |
| ARM GCC | 12.2+ | 交叉编译器 (`arm-none-eabi-gcc`) |
| OpenOCD | 0.12+ | 固件烧录 |
| SEGGER JLink/RTT | 7.0+ | 调试输出（推荐） |

### 5.2 安装交叉编译工具链

**macOS**：

```bash
# 安装 ARM GCC 交叉编译器
brew install --cask gcc-arm-embedded

# 安装 CMake 和 Ninja
brew install cmake ninja

# 安装 OpenOCD
brew install openocd

# 安装 SEGGER RTT（可选，用于调试输出）
# 从 https://www.segger.com/downloads/jlink/ 下载 JLink
```

**Ubuntu**：

```bash
# 安装 ARM GCC
sudo apt-get install gcc-arm-none-eabi

# 安装 CMake 和 Ninja
sudo apt-get install cmake ninja-build

# 安装 OpenOCD
sudo apt-get install openocd
```

### 5.3 IDE 推荐

- **CLion**：原生 CMake 支持，远程调试集成最佳
- **VS Code** + Cortex-Debug 插件：轻量级方案
- **STM32CubeIDE**：适合 BSP 层修改

---

## 6. 依赖安装

### 6.1 Python 依赖

```bash
pip install pyyaml jinja2
```

- `pyyaml`：YAML 配置解析
- `jinja2`：C++ 代码模板生成

### 6.2 验证安装

```bash
# 验证 ARM GCC
arm-none-eabi-gcc --version

# 验证 CMake
cmake --version

# 验证 Python 依赖
python3 -c "import yaml; import jinja2; print('OK')"
```

---

## 7. 项目构建与运行

### 7.1 使用构建脚本（推荐）

项目提供了 `build.py` 脚本，封装了 CMake 配置、代码生成和编译流程。

```bash
# 编译 A 板代码（英雄底盘，Debug 模式）
python3 build.py --board A --build-type Debug

# 编译 C 板代码（英雄云台，Release 模式）
python3 build.py --board C --build-type Release

# 指定配置文件编译
python3 build.py --board A --config user/hero/chassis.yaml

# 仅生成代码，不编译（用于调试代码生成）
python3 build.py --board A --generate-only

# 清理并重新编译
python3 build.py --board A --clean

# 编译并烧录
python3 build.py --board A --flash

# 查看帮助
python3 build.py --help
```

**板子选择**：
- `--board A`：STM32F427（A板），通常作为底盘板
- `--board C`：STM32F407（C板），通常作为云台板

**默认配置映射**：
- A 板默认配置：`user/hero/chassis.yaml`
- C 板默认配置：`user/hero/gimbal.yaml`

### 7.2 手动 CMake 构建

```bash
# 1. 配置 CMake（A 板示例）
cmake -B build/a_debug \
    -DTARGET_BOARD=A_BOARD \
    -DCMAKE_BUILD_TYPE=Debug \
    -DROBOT_CONFIG_FILE=user/hero/chassis.yaml \
    -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake \
    -G Ninja

# 2. 编译
cmake --build build/a_debug --parallel 8

# 3. 输出文件
# build/a_debug/EasyRobot_ABoard.elf
# build/a_debug/EasyRobot_ABoard.bin
# build/a_debug/EasyRobot_ABoard.hex
```

### 7.3 固件烧录

```bash
# 使用 OpenOCD 烧录（通过 STLink）
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg \
    -c "program build/a_debug/EasyRobot_ABoard.elf verify reset exit"

# 或使用构建脚本
python3 build.py --board A --flash
```

### 7.4 调试

```bash
# 使用 SEGGER RTT Viewer 查看日志输出
# 或在代码中使用 LOG_D / LOG_I / LOG_W / LOG_E 宏

# 使用 CLion 远程调试
# 配置 Embedded GDB Server，指向 OpenOCD
```

### 7.5 构建产物说明

| 文件 | 路径 | 说明 |
|------|------|------|
| ELF | `build/{board}_{type}/EasyRobot_{Board}Board.elf` | 含调试信息的可执行文件 |
| BIN | `build/{board}_{type}/EasyRobot_{Board}Board.bin` | 纯二进制固件 |
| HEX | `build/{board}_{type}/EasyRobot_{Board}Board.hex` | Intel HEX 格式 |
| 生成代码 | `build/{board}_{type}/Generated/` | 代码生成器输出 |

---

# 第三部分：使用示例

## 8. 创建新机器人配置

### 8.1 场景：为步兵机器人创建底盘配置

**步骤 1**：创建配置目录

```bash
mkdir -p config/user/infantry
```

**步骤 2**：编写配置文件 `config/user/infantry/chassis.yaml`

```yaml
extends:
  - "system/motors.yaml"
  - "system/sensors.yaml"
  - "system/defaults.yaml"
  - "system/hardware.yaml"

robot:
  name: "InfantryChassis"
  version: "1.0.0"
  board: "A_BOARD"

hardware:
  can_buses:
    - name: CAN_1
      handle: hcan1
    - name: CAN_2
      handle: hcan2

components:
  - name: motor_fl
    type: DJI_M3508
    bus: CAN_1
    id: 0x201
    topic_fb: "motor/fl/fb"
    topic_cmd: "motor/fl/cmd"
    frequency: 1000

  - name: motor_fr
    type: DJI_M3508
    bus: CAN_1
    id: 0x202
    topic_fb: "motor/fr/fb"
    topic_cmd: "motor/fr/cmd"
    frequency: 1000

  - name: motor_bl
    type: DJI_M3508
    bus: CAN_1
    id: 0x203
    topic_fb: "motor/bl/fb"
    topic_cmd: "motor/bl/cmd"
    frequency: 1000

  - name: motor_br
    type: DJI_M3508
    bus: CAN_1
    id: 0x204
    topic_fb: "motor/br/fb"
    topic_cmd: "motor/br/cmd"
    frequency: 1000

algorithms:
  - name: commander
    type: Commander
    frequency: 500
    params:
      max_vx: 3.0
      max_vy: 3.0
      max_vw: 8.0
      remote_deadzone: 0.05
      default_mode: "FOLLOW"
      follow_config:
        kp: 3.0
        ki: 0.0
        kd: 0.5
        output_max: 10.0
        output_min: -10.0
        integral_max: 5.0
      spin_config:
        spin_speed: 3.0
        max_vx: 2.0
        max_vy: 2.0
    subscriptions:
      - { alias: REMOTE, topic: "remote/dt7/fb" }
      - { alias: IMU, topic: "imu/data" }
      - { alias: YAW_OFFSET, topic: "gimbal/yaw_offset" }
    publications:
      - { alias: CHASSIS_CMD, topic: "commander/chassis_vel_cmd" }

  - name: chassis
    type: UniversalChassis
    frequency: 1000
    params:
      wheel_count: 4
      max_vx: 3.0
      max_vy: 3.0
      max_vw: 8.0
      solver_type: "mecanum"
      solver_config:
        wheel_radius: 0.05
        wheelbase_x: 0.40
        wheelbase_y: 0.30
        gear_ratio: 1.0
      pid:
        kp: 1.5
        ki: 0.01
        kd: 0.0
        output_max: 30.0
        output_min: -30.0
        integral_max: 100.0
    subscriptions:
      - { alias: CHASSIS_CMD, topic: "commander/chassis_vel_cmd" }
      - { alias: MOTOR_FL_FB, topic: "motor/fl/fb" }
      - { alias: MOTOR_FR_FB, topic: "motor/fr/fb" }
      - { alias: MOTOR_BL_FB, topic: "motor/bl/fb" }
      - { alias: MOTOR_BR_FB, topic: "motor/br/fb" }
    publications:
      - { alias: MOTOR_FL_CMD, topic: "motor/fl/cmd" }
      - { alias: MOTOR_FR_CMD, topic: "motor/fr/cmd" }
      - { alias: MOTOR_BL_CMD, topic: "motor/bl/cmd" }
      - { alias: MOTOR_BR_CMD, topic: "motor/br/cmd" }

bridges:
  - type: CAN
    bus: CAN_2
    import:
      - { topic: "remote/dt7/fb", id: 0x010, type: "RemoteData" }
      - { topic: "imu/data", id: 0x011, type: "IMUData" }
      - { topic: "gimbal/yaw_offset", id: 0x014, type: "GimbalYawOffset" }
```

**步骤 3**：编译验证

```bash
python3 build.py --board A --config user/infantry/chassis.yaml --generate-only
# 检查生成的代码
ls build/a_debug/Generated/
```

**预期结果**：

```
Generated files in build/a_debug/Generated
  Generated: robot_factory.hpp
  Generated: robot_factory.cpp
  Generated: hardware_pool.hpp
  Generated: topics.hpp
  Generated: robot_config.hpp
  Generated: bridge.hpp
```

---

## 9. 编写自定义模块

### 9.1 场景：编写一个 LED 闪烁模块

```cpp
// EasyRobot/Modules/LedBlinker.hpp
#pragma once

#undef LOG_TAG
#define LOG_TAG "LED"

#include "../Core/BaseModule.hpp"
#include "../Core/FastTopic.hpp"
#include "../Core/Types.hpp"
#include "../Core/EasyLog.hpp"

namespace ER {
namespace Modules {

class LedBlinker : public BaseModule {
public:
    struct Config {
        uint32_t on_duration_ms = 500;    // 亮灯时长
        uint32_t off_duration_ms = 500;   // 灭灯时长
        TopicId remote_topic = TopicId::INVALID;  // 可选：根据遥控器状态改变
    };

    LedBlinker(const char* name, Frequency freq, const Config& cfg)
        : BaseModule(name, freq)
        , cfg_(cfg)
        , last_toggle_time_(0)
        , led_on_(false)
        , remote_topic_(nullptr)
    {}

    bool on_init() override {
        if (cfg_.remote_topic != TopicId::INVALID) {
            remote_topic_ = &get_topic<RemoteData>(cfg_.remote_topic);
            LOG_I("Remote Topic bound");
        }
        LOG_I("LED blinker init: on=%ums, off=%ums",
              cfg_.on_duration_ms, cfg_.off_duration_ms);
        return true;
    }

    void on_update() override {
        uint32_t now = HAL_GetTick();
        uint32_t duration = led_on_ ? cfg_.on_duration_ms : cfg_.off_duration_ms;

        // 根据遥控器状态调整闪烁频率
        if (remote_topic_) {
            const RemoteData* remote = remote_topic_->subscribe();
            if (remote && (now - remote->timestamp < 200)) {
                // 遥控器在线：快速闪烁
                duration = led_on_ ? 100 : 100;
            }
        }

        if (now - last_toggle_time_ >= duration) {
            led_on_ = !led_on_;
            last_toggle_time_ = now;
            // HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
            LOG_D("LED %s", led_on_ ? "ON" : "OFF");
        }
    }

    void on_stop() override {
        led_on_ = false;
        // HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    }

private:
    Config cfg_;
    uint32_t last_toggle_time_;
    bool led_on_;
    FastTopic<RemoteData>* remote_topic_;
};

} // namespace Modules
} // namespace ER
```

### 9.2 注册自定义模块到代码生成器

在 `tools/codegen.py` 中的 `AlgoModuleConfigGenerator.MODULE_TYPES` 添加：

```python
MODULE_TYPES = {
    # ... 已有模块 ...
    'LedBlinker': {
        'namespace': 'Modules',
        'header': '../Modules/LedBlinker.hpp',
        'config_type': 'Modules::LedBlinker::Config',
    },
}
```

并添加配置生成方法：

```python
@classmethod
def _gen_led_blinker_config(cls, params: Dict, algo: Dict = None, topic_map: Dict[str, str] = None) -> str:
    on_ms = params.get('on_duration_ms', 500)
    off_ms = params.get('off_duration_ms', 500)
    remote_topic = 'TopicId::INVALID'
    if algo and topic_map:
        for sub in algo.get('subscriptions', []):
            if sub.get('alias') == 'REMOTE':
                topic_enum = topic_map.get(sub['topic'], '')
                remote_topic = f'TopicId::{topic_enum}'
    return f'{{{on_ms}, {off_ms}, {remote_topic}}}'
```

在 `generate_config_init` 方法中添加分支：

```python
elif algo_type == 'LedBlinker':
    return cls._gen_led_blinker_config(params, algo, topic_map)
```

### 9.3 在 YAML 中使用自定义模块

```yaml
algorithms:
  - name: led_blinker
    type: LedBlinker
    frequency: 10            # 10Hz 足够
    params:
      on_duration_ms: 200
      off_duration_ms: 800
    subscriptions:
      - { alias: REMOTE, topic: "remote/dt7/fb" }
```

---

## 10. 使用 FastTopic 通信

### 10.1 场景：模块间通过 Topic 传递数据

以下示例展示一个传感器数据转发模块——从 IMU Topic 读取数据，经过处理后发布到自定义 Topic。

```cpp
// 在 on_init() 中绑定 Topic
bool on_init() override {
    // 订阅 IMU 数据
    imu_topic_ = &get_topic<IMUData>(cfg_.imu_topic);
    
    // 获取发布用的 Topic
    processed_topic_ = &get_topic<IMUData>(cfg_.processed_topic);
    
    LOG_I("IMU forwarder initialized");
    return true;
}

// 在 on_update() 中读写 Topic
void on_update() override {
    // 零拷贝读取最新数据
    const IMUData* raw = imu_topic_->subscribe();
    if (!raw) return;
    
    // 超时检查
    uint32_t now = HAL_GetTick();
    if (now - raw->timestamp > 100) {
        LOG_W("IMU data stale");
        return;
    }
    
    // 简单低通滤波
    IMUData processed;
    processed.gyro[0] = raw->gyro[0] * 0.8f + prev_gyro_x_ * 0.2f;
    processed.gyro[1] = raw->gyro[1] * 0.8f + prev_gyro_y_ * 0.2f;
    processed.gyro[2] = raw->gyro[2] * 0.8f + prev_gyro_z_ * 0.2f;
    processed.timestamp = now;
    prev_gyro_x_ = raw->gyro[0];
    prev_gyro_y_ = raw->gyro[1];
    prev_gyro_z_ = raw->gyro[2];
    
    // 发布处理后的数据
    processed_topic_->publish(processed);
}
```

### 10.2 ISR 中发布 Topic

CAN 接收中断中发布电机反馈数据：

```cpp
// 在 CAN 接收回调中（ISR 上下文）
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan) {
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
    
    MotorFeedback fb;
    fb.angle = (rx_data[0] << 8) | rx_data[1];
    fb.speed = (rx_data[2] << 8) | rx_data[3];
    fb.torque = (rx_data[4] << 8) | rx_data[5];
    fb.temperature = rx_data[6];
    fb.timestamp = HAL_GetTick();
    
    // ISR 安全发布
    motor_fb_topic_->publish_from_isr(fb);
}
```

### 10.3 Topic 命名约定

Topic 名称采用分层路径格式，代码生成器自动将其转换为大写下划线枚举：

| YAML topic 名 | 生成的枚举 |
|---------------|-----------|
| `"motor/yaw/fb"` | `MOTOR_YAW_FB` |
| `"motor/fl/cmd"` | `MOTOR_FL_CMD` |
| `"imu/data"` | `IMU_DATA` |
| `"remote/dt7/fb"` | `REMOTE_DT7_FB` |
| `"gimbal/yaw_offset"` | `GIMBAL_YAW_OFFSET` |
| `"commander/chassis_vel_cmd"` | `COMMANDER_CHASSIS_VEL_CMD` |

---

## 11. PID 调参与实时监控

### 11.1 场景：运行时通过上位机调参

框架内置了通过 SEGGER RTT 接收 PID 参数的功能（`ER_PID_Receive`），可在不重新烧录固件的情况下调整 PID 参数。

```cpp
// GimbalModule::on_update() 中已有实现：
void on_update() override {
    ER_PIDParams_t pid_params;
    if (ER_PID_Receive(&pid_params)) {
        PIDController::Config config;
        config.kp = pid_params.kp;
        config.ki = pid_params.ki;
        config.kd = pid_params.kd;
        config.output_max = pid_params.output_max;
        config.output_min = -pid_params.output_max;
        config.integral_max = pid_params.integral_max;

        if (pid_params.motor_id == 0) {
            yaw_pid_.set_config(config);
            yaw_pid_.reset();
            LOG_D("[PID] Yaw params updated: Kp=%.2f", config.kp);
        }
        // ... pitch, pitch2 ...
    }
    // 正常控制逻辑 ...
}
```

### 11.2 启用 PID 调试日志

```cpp
// 在 on_init() 中启用调试
yaw_pid_.set_debug(true, 500, "PID_Yaw");   // 每 500 次打印一次
pitch_pid_.set_debug(true, 500, "PID_Pitch");
```

**RTT 输出示例**：

```
[DEBUG][PID_Yaw] T:2048.00 | C:2030.50 | E:17.50 | P:87 | I:5 | D:3 | Out:95
[DEBUG][PID_Yaw] T:2048.00 | C:2042.00 | E:6.00  | P:30 | I:6 | D:1 | Out:37
[DEBUG][PID_Yaw] T:2048.00 | C:2048.50 | E:-0.50 | P:-2 | I:6 | D:0 | Out:4
```

### 11.3 实时波形（EasyRobot_Plot）

GimbalModule 在测试模式下会通过 `ER_Plot_Send()` 输出实时波形数据：

```cpp
ER_Plot_Send(yaw_target, yaw_angle, pitch_target, pitch_angle, yaw_output, pitch_output);
```

配合 SEGGER RTT 或自定义上位机可实时观察 PID 响应曲线。

---

## 12. 事件系统使用

### 12.1 发送事件

在驱动层检测到异常时发送事件：

```cpp
// 电机驱动中检测离线
void MotorDriver::check_offline() {
    uint32_t now = HAL_GetTick();
    if (now - last_feedback_time_ > ER_OFFLINE_TIMEOUT_MS) {
        // 发送电机离线事件
        emit_motor_offline(motor_id_, 0x01);
        
        // 标记模块错误状态
        set_error(ER_ERROR_MOTOR_OFFLINE);
    }
}
```

### 12.2 处理事件

模块只需声明对应的 `on_xxx()` 方法即可自动接收事件（编译期 trait 检测）：

```cpp
class MyChassis : public BaseModule {
public:
    // 声明此方法后，EventDispatcher 会自动分派 MOTOR_OFFLINE 事件到此方法
    void on_motor_offline(const Evt_MotorOffline& evt) {
        LOG_E("Motor %u offline! error=0x%X", evt.motor_id, evt.error_code);
        
        // 安全策略：停止所有电机
        stop_all_motors();
        
        // 切换到安全模式
        Scheduler::get_instance().enter_safe_mode();
    }
    
    // 可选：处理碰撞事件
    void on_chassis_impact(const Evt_ChassisImpact& evt) {
        LOG_W("Impact! force=%.2f, angle=%.2f", evt.impact_force, evt.impact_angle);
        // 碰撞后后退
        reverse_direction(500);  // 后退 500ms
    }
    
private:
    // ...
};
```

### 12.3 自定义事件类型

在 `EasyRobot/Core/EventTypes.hpp` 中添加新事件：

```cpp
enum class EventType : uint8_t {
    MOTOR_OFFLINE = 0,
    UI_COMMAND,
    CHASSIS_IMPACT,
    SENSOR_FAULT,
    BATTERY_LOW,
    OVERLOAD,
    MY_CUSTOM_EVENT,    // 新增事件
};

struct Evt_MyCustom {
    uint8_t source_id;
    float value;
};

// 在 EventPacket 的 payload union 中添加
union EventPayload {
    Evt_MotorOffline motor_offline;
    Evt_UICommand ui_cmd;
    Evt_ChassisImpact chassis_impact;
    Evt_SensorFault sensor_fault;
    Evt_BatteryLow battery_low;
    Evt_Overload overload;
    Evt_MyCustom my_custom;     // 新增
};
```

在 `EventDispatcher.hpp` 中添加 trait 检测和分派：

```cpp
// 添加 trait
template<typename T, typename = void>
struct has_on_my_custom : std::false_type {};

template<typename T>
struct has_on_my_custom<T, std::void_t<decltype(std::declval<T>().on_my_custom(
    std::declval<const Evt_MyCustom&>()))>> 
    : std::is_same<decltype(std::declval<T>().on_my_custom(
        std::declval<const Evt_MyCustom&>())), void> {};

template<typename T>
constexpr bool has_on_my_custom_v = has_on_my_custom<T>::value;

// 在 dispatch_event_to_module 中添加分派
case EventType::MY_CUSTOM_EVENT:
    if constexpr (detail::has_on_my_custom_v<T>) {
        module.on_my_custom(pkt.payload.my_custom);
    }
    break;
```

添加便捷发射函数：

```cpp
inline void emit_my_custom(uint8_t source_id, float value) {
    EventPacket pkt;
    pkt.type = EventType::MY_CUSTOM_EVENT;
    pkt.payload.my_custom.source_id = source_id;
    pkt.payload.my_custom.value = value;
    emit_event(pkt);
}
```

---

## 附录 A：框架启动流程

```
main()
  ├── HAL_Init()
  ├── SystemClock_Config()
  ├── MX_GPIO_Init()
  ├── MX_CAN_Init()
  ├── MX_UART_Init()
  ├── ER::init_framework()          ← 初始化硬件池 + 调度器 + 日志
  │     ├── HardwarePool::init_all()
  │     ├── Scheduler::get_instance().init()
  │     └── init_log_task()
  ├── create_robot()                ← 代码生成器生成的工厂函数
  │     ├── 创建所有组件 (MotorDriver, IMU, Remote...)
  │     ├── 创建所有算法 (GimbalModule, Chassis, Commander...)
  │     ├── 绑定 Topic 订阅/发布
  │     └── 注册到 Scheduler
  ├── ER::start_framework()         ← 启动调度
  │     ├── start_log_task()
  │     └── Scheduler::start()
  │           ├── init_modules()    ← 调用所有模块 on_init()
  │           ├── 启动 1kHz 硬件定时器
  │           └── 创建 FreeRTOS Tasks (500Hz/100Hz/50Hz/10Hz/1Hz)
  └── vTaskStartScheduler()         ← FreeRTOS 调度接管
```

## 附录 B：常用速查

### B.1 Frequency 与 Hz 映射

| Frequency 枚举 | Hz 值 | 典型用途 |
|---------------|-------|---------|
| `Freq_1000Hz` | 1000 | 电机驱动、CAN 通信 |
| `Freq_500Hz` | 500 | 指挥官 |
| `Freq_100Hz` | 100 | IMU、遥控器 |
| `Freq_50Hz` | 50 | 裁判系统 |
| `Freq_10Hz` | 10 | 日志、遥测 |
| `Freq_1Hz` | 1 | 心跳 |

### B.2 日志宏

```cpp
LOG_D("Debug: value=%d", val);     // DEBUG 级别
LOG_I("Info: initialized");         // INFO 级别
LOG_W("Warning: timeout");          // WARN 级别
LOG_E("Error: code=0x%X", code);   // ERROR 级别
```

### B.3 关键全局函数

| 函数 | 头文件 | 说明 |
|------|--------|------|
| `ER::init_framework()` | `EasyRobot.hpp` | 初始化框架 |
| `ER::start_framework()` | `EasyRobot.hpp` | 启动调度 |
| `ER::register_module(BaseModule*)` | `EasyRobot.hpp` | 注册模块 |
| `ER::get_topic<T>(TopicId)` | `FastTopic.hpp` | 获取 Topic 实例 |
| `ER::allocate_topic<T>(name)` | `FastTopic.hpp` | 动态分配 Topic |
| `emit_xxx()` | `EventDispatcher.hpp` | 发送事件 |
