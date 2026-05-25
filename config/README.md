# 配置文件系统说明

## 目录结构

```
config/
├── system/              # 系统级配置（默认参数、硬件参数）
│   ├── motors.yaml      # 电机参数配置
│   ├── sensors.yaml     # 传感器参数配置
│   ├── defaults.yaml    # 默认参数配置
│   └── hardware.yaml    # 硬件抽象配置
└── user/                # 用户级配置（机器人配置）
    ├── hero/            # 英雄机器人配置
    │   ├── chassis.yaml # 底盘配置
    │   └── gimbal.yaml  # 云台配置
    └── infantry/        # 步兵机器人配置
        ├── chassis.yaml # 底盘配置
        └── gimbal.yaml  # 云台配置
```

## 配置继承机制

### 1. 继承语法

用户配置文件可以通过 `extends` 关键字继承系统级配置：

```yaml
extends:
  - "system/motors.yaml"
  - "system/sensors.yaml"
  - "system/defaults.yaml"
  - "system/hardware.yaml"

robot:
  name: "HeroChassis"
  version: "1.0.0"
  # ...
```

### 2. 配置合并规则

- **字典类型**：递归合并（深度合并）
- **数组类型**：覆盖（不合并）
- **基本类型**：覆盖

### 3. 继承顺序

配置按照 `extends` 列表中的顺序依次加载和合并，后加载的配置会覆盖先加载的配置。

## 使用示例

### 编译默认配置

```bash
# 编译英雄底盘（默认）
python build.py --board A

# 编译英雄云台（默认）
python build.py --board C
```

### 指定配置文件

```bash
# 编译步兵底盘
python build.py --board A --config user/infantry/chassis.yaml

# 编译步兵云台
python build.py --board C --config user/infantry/gimbal.yaml
```

### 仅生成代码

```bash
# 仅生成代码，不编译
python build.py --board A --generate-only
```

## 系统配置文件说明

### 1. motors.yaml

定义电机硬件参数：

```yaml
motors:
  DJI_M3508:
    type: "DJI_M3508"
    encoder_resolution: 8192
    reduction_ratio: 268.0
    max_current: 16384
    max_speed: 20
    offline_timeout_ms: 100
```

### 2. sensors.yaml

定义传感器硬件参数：

```yaml
sensors:
  HI14_IMU:
    type: "HI14_IMU"
    frame_size: 54
    frequency: 1000
    q31_angle_scale: 87.890625
```

### 3. defaults.yaml

定义默认参数：

```yaml
defaults:
  timeouts:
    remote_ms: 200
    yaw_offset_ms: 100
    command_ms: 100
  
  chassis:
    max_vx: 1.0
    max_vy: 1.0
    max_vw: 10.0
```

### 4. hardware.yaml

定义硬件抽象配置：

```yaml
hardware:
  can_buses:
    - name: CAN_1
      handle: hcan1
      max_devices: 16
```

## 用户配置文件说明

### 创建新的机器人配置

1. 在 `config/user/` 下创建机器人目录：

```bash
mkdir -p config/user/my_robot
```

2. 创建配置文件：

```yaml
# config/user/my_robot/chassis.yaml
extends:
  - "system/motors.yaml"
  - "system/sensors.yaml"
  - "system/defaults.yaml"
  - "system/hardware.yaml"

robot:
  name: "MyRobot"
  version: "1.0.0"
  board: "A_BOARD"

components:
  - name: motor_fl
    type: DJI_M3508
    bus: CAN_1
    id: 0x203
    # ...
```

3. 编译：

```bash
python build.py --board A --config user/my_robot/chassis.yaml
```

## 配置覆盖示例

### 覆盖默认参数

```yaml
# config/user/hero/chassis.yaml
extends:
  - "system/defaults.yaml"

algorithms:
  - name: commander
    type: Commander
    params:
      max_vx: 2.0  # 覆盖默认值 1.0
      max_vy: 2.0  # 覆盖默认值 1.0
```

### 扩展硬件配置

```yaml
# config/user/hero/gimbal.yaml
extends:
  - "system/hardware.yaml"

hardware:
  can_buses:
    - name: CAN_1
      handle: hcan1
    - name: CAN_2
      handle: hcan2
  uarts:  # 新增 UART 配置
    - name: UART_6
      handle: huart6
```

## 最佳实践

1. **不要修改系统配置文件**：系统配置文件应该保持稳定，只通过继承和覆盖来定制

2. **合理组织配置**：
   - 系统配置：硬件参数、默认值
   - 用户配置：机器人特定的配置

3. **使用有意义的名称**：
   - 机器人名称：`HeroChassis`, `InfantryGimbal`
   - 配置文件名：`chassis.yaml`, `gimbal.yaml`

4. **版本控制**：
   - 系统配置：框架版本控制
   - 用户配置：项目版本控制

## 测试配置

运行测试脚本验证配置：

```bash
python3 test_config_inheritance.py
```

## 常见问题

### 1. 配置文件找不到

确保配置文件路径正确：
- 系统配置：`system/motors.yaml`
- 用户配置：`user/hero/chassis.yaml`

### 2. 配置合并不符合预期

检查配置合并规则：
- 字典：递归合并
- 数组：覆盖
- 基本类型：覆盖

### 3. 参数未生效

确保：
1. 配置文件正确继承
2. 参数名称正确
3. 参数值格式正确

## 相关文件

- [codegen.py](../tools/codegen.py) - 代码生成器
- [build.py](../build.py) - 构建脚本
- [test_config_inheritance.py](../test_config_inheritance.py) - 配置测试脚本
