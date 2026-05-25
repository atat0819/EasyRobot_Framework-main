# EasyRobot MVP 核心内核

## 架构概览

EasyRobot MVP 版本实现了以下核心组件：

### 1. 核心类型定义 ([Types.hpp](EasyRobot/Core/Types.hpp))
- `ModuleId` - 模块唯一标识符
- `TopicId` - 消息主题标识符
- `ModuleState` - 模块状态枚举
- `Frequency` - 运行频率分组
- `ModuleInfo` / `ErrorInfo` - 元数据结构

### 2. 模块基类 ([BaseModule.hpp](EasyRobot/Core/BaseModule.hpp))
所有模块继承自 `BaseModule`，必须实现：
- `on_init()` - 初始化生命周期
- `on_update()` - 周期执行逻辑
- `on_error()` - 异常处理（可选）

### 3. 无锁数据总线 ([FastTopic.hpp](EasyRobot/Core/FastTopic.hpp))
- **双缓冲机制** - 读写分离，零拷贝
- **原子操作** - Acquire-Release 内存序
- **类型安全** - 编译期类型检查

### 4. 分组调度器 ([Scheduler.hpp](EasyRobot/Core/Scheduler.hpp))
- **按频率分组** - 1kHz / 100Hz / 10Hz
- **RTOS 任务管理** - FreeRTOS 集成
- **生命周期钩子** - pre_update / post_update
- **安全模式** - 异常自动降级

### 5. 性能监控 ([DWT.hpp](EasyRobot/Core/DWT.hpp))
- **周期计数** - 精确测量执行时间
- **微秒级延迟** - 硬件定时器支持

## 使用示例

```cpp
#include "EasyRobot/EasyRobot.hpp"
#include "EasyRobot/Modules/ExampleMotor.hpp"
#include "EasyRobot/Modules/ExampleChassis.hpp"

using namespace ER;
using namespace ER::Modules;

ExampleMotor motor_fl("Motor_FL", Frequency::Freq_1000Hz);
ExampleChassis chassis("Chassis", Frequency::Freq_100Hz);

int main() {
    init_framework();
    
    register_module(&motor_fl);
    register_module(&chassis);
    
    start_framework();
    
    while (1) {
        // 主循环
    }
}
```

## 设计亮点

### ✅ 零拷贝通信
```cpp
// 发布数据（无内存拷贝）
MotorData data = {...};
FastTopic<MotorData>::publish(data);

// 订阅数据（直接指针访问）
const MotorData* ptr = FastTopic<MotorData>::read_ptr();
```

### ✅ 编译期类型安全
```cpp
// 编译期检查类型是否可平凡复制
static_assert(std::is_trivially_copyable<T>::value, 
              "FastTopic requires trivially copyable types");
```

### ✅ 生命周期管理
```cpp
// 模块状态自动转换
Uninitialized → Ready → Running → Error/SafeMode
```

### ✅ 性能监控
```cpp
// 自动检测超时
if (cycles > 168000) {  // 1ms @ 168MHz
    report_error(0x01, "1kHz loop timeout");
}
```

## 下一步计划

- [ ] 实现硬件定时器中断驱动的 1kHz 环
- [ ] 添加 EasyLog 日志系统
- [ ] 实现 YAML 配置解析
- [ ] 创建更多组件（IMU、遥控器等）
- [ ] 添加单元测试框架

## 技术规格

- **平台**: STM32F407 (Cortex-M4F @ 168MHz)
- **RTOS**: FreeRTOS (静态内存分配)
- **语言**: C++17
- **特性**: 无锁、零拷贝、零延迟中断
