#!/usr/bin/env python3
"""
EasyRobot Code Generator
从 YAML 配置生成静态 C++ 代码
"""

import yaml
import os
import sys
import argparse
from pathlib import Path
from typing import Dict, List, Any, Tuple, Optional

try:
    from jinja2 import Environment, FileSystemLoader, Template
except ImportError:
    print("Error: Jinja2 not installed. Run: pip install jinja2")
    sys.exit(1)


class TypeInferrer:
    MAX_NESTING = 5

    @staticmethod
    def infer_scalar_type(value: Any) -> str:
        if isinstance(value, bool):
            return 'bool'
        if isinstance(value, int):
            if -128 <= value <= 127:
                return 'int8_t'
            elif -32768 <= value <= 32767:
                return 'int16_t'
            elif -2147483648 <= value <= 2147483647:
                return 'int32_t'
            else:
                return 'int64_t'
        if isinstance(value, float):
            return 'float'
        if isinstance(value, str):
            return f'char[{len(value) + 1}]'
        return 'int32_t'

    @staticmethod
    def format_scalar_value(value: Any, cpp_type: str) -> str:
        if isinstance(value, bool):
            return 'true' if value else 'false'
        if isinstance(value, int):
            return str(value)
        if isinstance(value, float):
            s = f"{value}f"
            return s
        if isinstance(value, str):
            escaped = value.replace('\\', '\\\\').replace('"', '\\"')
            return f'"{escaped}"'
        return str(value)

    @staticmethod
    def infer_array_type(arr: list) -> Tuple[str, int]:
        if not arr:
            return ('int32_t', 0)
        element_type = TypeInferrer.infer_scalar_type(arr[0])
        for item in arr:
            item_type = TypeInferrer.infer_scalar_type(item)
            if item_type == 'float':
                element_type = 'float'
            elif item_type == 'int32_t' and element_type not in ('float',):
                element_type = 'int32_t'
            elif item_type == 'int64_t':
                element_type = 'int64_t'
        return (element_type, len(arr))

    @staticmethod
    def format_array_values(arr: list, element_type: str) -> str:
        formatted = []
        for v in arr:
            formatted.append(TypeInferrer.format_scalar_value(v, element_type))
        return ', '.join(formatted)


class ConfigStructGenerator:
    def __init__(self):
        self._used_names: set = set()

    def _unique_struct_name(self, base_name: str) -> str:
        name = base_name
        counter = 1
        while name in self._used_names:
            name = f"{base_name}_{counter}"
            counter += 1
        self._used_names.add(name)
        return name

    def process_params(self, algo_name: str, params: Dict) -> Tuple[List[Dict], List[str]]:
        struct_defs = []
        config_lines = []

        fields = []
        init_values = []

        for key, value in params.items():
            if isinstance(value, dict):
                nesting_depth = self._measure_nesting(value)
                if nesting_depth > TypeInferrer.MAX_NESTING:
                    print(f"Warning: params.{key} exceeds max nesting depth {TypeInferrer.MAX_NESTING}, skipping")
                    continue

                sub_structs, sub_init, sub_struct_name = self._process_dict_value(
                    algo_name, key, value
                )
                struct_defs.extend(sub_structs)
                fields.append(f"{sub_struct_name} {key}")
                init_values.append(sub_init)
            elif isinstance(value, list):
                elem_type, arr_len = TypeInferrer.infer_array_type(value)
                fields.append(f"{elem_type} {key}[{arr_len}]")
                formatted = TypeInferrer.format_array_values(value, elem_type)
                init_values.append(f"{{{formatted}}}")
            else:
                cpp_type = TypeInferrer.infer_scalar_type(value)
                if isinstance(value, str):
                    fields.append(f"char {key}[{len(value) + 1}]")
                else:
                    fields.append(f"{cpp_type} {key}")
                init_values.append(TypeInferrer.format_scalar_value(value, cpp_type))

        if fields:
            struct_name = self._unique_struct_name(f"{algo_name}_Params")
            struct_defs.append({
                'name': struct_name,
                'fields': fields
            })

            values_str = ', '.join(init_values)
            config_lines.append(
                f"inline constexpr {struct_name} config = {{ {values_str} }};"
            )

        return struct_defs, config_lines

    def _process_dict_value(self, algo_name: str, key: str, value: Dict) -> Tuple[List[Dict], str, str]:
        fields = []
        init_values = []
        struct_defs = []

        for sub_key, sub_value in value.items():
            if isinstance(sub_value, dict):
                sub_structs, sub_init, sub_struct_name = self._process_dict_value(
                    algo_name, sub_key, sub_value
                )
                struct_defs.extend(sub_structs)
                fields.append(f"{sub_struct_name} {sub_key}")
                init_values.append(sub_init)
            elif isinstance(sub_value, list):
                elem_type, arr_len = TypeInferrer.infer_array_type(sub_value)
                fields.append(f"{elem_type} {sub_key}[{arr_len}]")
                formatted = TypeInferrer.format_array_values(sub_value, elem_type)
                init_values.append(f"{{{formatted}}}")
            else:
                cpp_type = TypeInferrer.infer_scalar_type(sub_value)
                if isinstance(sub_value, str):
                    fields.append(f"char {sub_key}[{len(sub_value) + 1}]")
                else:
                    fields.append(f"{cpp_type} {sub_key}")
                init_values.append(TypeInferrer.format_scalar_value(sub_value, cpp_type))

        struct_name = self._unique_struct_name(f"{algo_name}_{key}_Params")
        struct_defs.append({
            'name': struct_name,
            'fields': fields
        })

        values_str = ', '.join(init_values)
        init_str = f"{{ {values_str} }}"

        return struct_defs, init_str, struct_name

    def _measure_nesting(self, d: Dict, depth: int = 0) -> int:
        max_depth = depth
        for v in d.values():
            if isinstance(v, dict):
                child_depth = self._measure_nesting(v, depth + 1)
                max_depth = max(max_depth, child_depth)
        return max_depth


class AlgoModuleConfigGenerator:
    MODULE_TYPES = {
        'GimbalModule': {
            'namespace': 'Modules',
            'header': '../Modules/GimbalModule.hpp',
            'config_type': 'Modules::GimbalModule::Config',
        },
        'ChassisModule': {
            'namespace': 'Modules',
            'header': '../Modules/ChassisModule.hpp',
            'config_type': 'Modules::ChassisModule::Config',
        },
        'Commander': {
            'namespace': 'Modules',
            'header': '../Modules/Commander.hpp',
            'config_type': 'Modules::CommanderConfig',
        },
        'UniversalChassis': {
            'namespace': 'Modules',
            'header': '../Modules/UniversalChassis.hpp',
            'config_type': 'Modules::UniversalChassisConfig',
        },
        'GimbalAxisContainer': {
            'namespace': 'Modules',
            'header': '../Modules/GimbalAxisContainer.hpp',
            'config_type': 'Modules::GimbalAxisContainerConfig',
        },
        'IMUModule': {
            'namespace': 'Modules',
            'header': '../Modules/IMUModule.hpp',
            'config_type': 'Modules::IMUModule::Config',
        },
        'MotorTest': {
            'namespace': 'Modules',
            'header': '../Modules/MotorTest.hpp',
            'config_type': 'Modules::MotorTest::Config',
        },
    }

    @classmethod
    def is_module_type(cls, type_name: str) -> bool:
        return type_name in cls.MODULE_TYPES

    @classmethod
    def get_module_info(cls, type_name: str) -> Optional[Dict]:
        return cls.MODULE_TYPES.get(type_name)

    @classmethod
    def generate_config_init(cls, algo: Dict, topic_map: Dict[str, str] = None) -> str:
        algo_type = algo['type']
        params = algo.get('params', {})

        if algo_type == 'GimbalModule':
            return cls._gen_gimbal_config(params, algo, topic_map)
        elif algo_type == 'ChassisModule':
            return cls._gen_chassis_config(params, algo, topic_map)
        elif algo_type == 'Commander':
            return cls._gen_commander_config(params, algo, topic_map)
        elif algo_type == 'UniversalChassis':
            return cls._gen_universal_chassis_config(params, algo, topic_map)
        elif algo_type == 'GimbalAxisContainer':
            return cls._gen_gimbal_axis_container_config(params, algo, topic_map)
        elif algo_type == 'IMUModule':
            return cls._gen_imu_module_config(params, algo, topic_map)
        elif algo_type == 'MotorTest':
            return cls._gen_motor_test_config(params, algo, topic_map)
        return '{}'

    @classmethod
    def _gen_gimbal_config(cls, params: Dict, algo: Dict = None, topic_map: Dict[str, str] = None) -> str:
        yaw_pid = params.get('yaw_pid', {})
        pitch_pid = params.get('pitch_pid', {})
        pitch2_pid = params.get('pitch2_pid', {})

        yaw_init = cls._gen_pid_config_init(yaw_pid)
        pitch_init = cls._gen_pid_config_init(pitch_pid)
        pitch2_init = cls._gen_pid_config_init(pitch2_pid)

        friction = TypeInferrer.format_scalar_value(params.get('friction_value', 0.0), 'float')
        gravity_k = TypeInferrer.format_scalar_value(params.get('gravity_k', 0.0), 'float')
        gravity_phi = TypeInferrer.format_scalar_value(params.get('gravity_phi', 0.0), 'float')

        yaw_fb_topic = 'TopicId::INVALID'
        yaw_cmd_topic = 'TopicId::INVALID'
        pitch_fb_topic = 'TopicId::INVALID'
        pitch_cmd_topic = 'TopicId::INVALID'
        pitch2_fb_topic = 'TopicId::INVALID'
        pitch2_cmd_topic = 'TopicId::INVALID'
        remote_topic = 'TopicId::INVALID'

        if algo and topic_map:
            for sub in algo.get('subscriptions', []):
                alias = sub.get('alias', '')
                topic = sub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'YAW_FB':
                    yaw_fb_topic = f'TopicId::{topic_enum}'
                elif alias == 'PITCH_FB':
                    pitch_fb_topic = f'TopicId::{topic_enum}'
                elif alias == 'PITCH2_FB':
                    pitch2_fb_topic = f'TopicId::{topic_enum}'
                elif alias == 'REMOTE':
                    remote_topic = f'TopicId::{topic_enum}'
            for pub in algo.get('publications', []):
                alias = pub.get('alias', '')
                topic = pub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'YAW_CMD':
                    yaw_cmd_topic = f'TopicId::{topic_enum}'
                elif alias == 'PITCH_CMD':
                    pitch_cmd_topic = f'TopicId::{topic_enum}'
                elif alias == 'PITCH2_CMD':
                    pitch2_cmd_topic = f'TopicId::{topic_enum}'

        test_mode = 'true' if params.get('test_mode', False) else 'false'
        sin_amplitude = TypeInferrer.format_scalar_value(params.get('sin_amplitude', 4096.0), 'float')
        sin_period = TypeInferrer.format_scalar_value(params.get('sin_period', 2.0), 'float')
        pitch1_fixed_angle = TypeInferrer.format_scalar_value(params.get('pitch1_fixed_angle', 73.23), 'float')
        max_yaw_speed = TypeInferrer.format_scalar_value(params.get('max_yaw_speed', 100.0), 'float')
        max_pitch2_speed = TypeInferrer.format_scalar_value(params.get('max_pitch2_speed', 50.0), 'float')

        return f'{{ {yaw_init}, {pitch_init}, {pitch2_init}, {friction}, {gravity_k}, {gravity_phi}, {yaw_fb_topic}, {yaw_cmd_topic}, {pitch_fb_topic}, {pitch_cmd_topic}, {pitch2_fb_topic}, {pitch2_cmd_topic}, {remote_topic}, {test_mode}, {sin_amplitude}, {sin_period}, {pitch1_fixed_angle}, {max_yaw_speed}, {max_pitch2_speed} }}'

    @classmethod
    def _gen_chassis_config(cls, params: Dict, algo: Dict = None, topic_map: Dict[str, str] = None) -> str:
        wheel_count = params.get('wheel_count', 4)
        max_vx = TypeInferrer.format_scalar_value(params.get('max_vx', 6.0), 'float')
        max_vy = TypeInferrer.format_scalar_value(params.get('max_vy', 6.0), 'float')
        max_vw = TypeInferrer.format_scalar_value(params.get('max_vw', 10.0), 'float')
        solver_type = params.get('solver_type', 'omni')
        has_steer_motors = params.get('has_steer_motors', False)
        
        pid_list = params.get('pid', [])
        if isinstance(pid_list, list) and len(pid_list) > 0:
            pid_inits = [cls._gen_pid_config_init(pid) for pid in pid_list]
            while len(pid_inits) < 4:
                pid_inits.append(cls._gen_pid_config_init({}))
        else:
            pid_params = params.get('pid', {})
            pid_init = cls._gen_pid_config_init(pid_params)
            pid_inits = [pid_init] * 4
        
        steer_pid_list = params.get('steer_pid', [])
        if isinstance(steer_pid_list, list) and len(steer_pid_list) > 0:
            steer_pid_inits = [cls._gen_pid_config_init(pid) for pid in steer_pid_list]
            while len(steer_pid_inits) < 4:
                steer_pid_inits.append(cls._gen_pid_config_init({}))
        else:
            steer_pid_inits = [cls._gen_pid_config_init({})] * 4
        
        motor_fb_topics = ['TopicId::INVALID'] * 4
        motor_cmd_topics = ['TopicId::INVALID'] * 4
        steer_fb_topics = ['TopicId::INVALID'] * 4
        steer_cmd_topics = ['TopicId::INVALID'] * 4
        chassis_cmd_topic = 'TopicId::INVALID'
        
        if algo and topic_map:
            for sub in algo.get('subscriptions', []):
                alias = sub.get('alias', '')
                topic = sub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                
                if alias == 'CHASSIS_CMD':
                    chassis_cmd_topic = f'TopicId::{topic_enum}'
                elif alias.startswith('MOTOR_') and alias.endswith('_FB'):
                    try:
                        idx = ['MOTOR_FL_FB', 'MOTOR_FR_FB', 'MOTOR_BL_FB', 'MOTOR_BR_FB'].index(alias)
                        motor_fb_topics[idx] = f'TopicId::{topic_enum}'
                    except ValueError:
                        pass
                elif alias.startswith('STEER_') and alias.endswith('_FB'):
                    try:
                        idx = ['STEER_FL_FB', 'STEER_FR_FB', 'STEER_BL_FB', 'STEER_BR_FB'].index(alias)
                        steer_fb_topics[idx] = f'TopicId::{topic_enum}'
                    except ValueError:
                        pass
            
            for pub in algo.get('publications', []):
                alias = pub.get('alias', '')
                topic = pub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                
                if alias.startswith('MOTOR_') and alias.endswith('_CMD'):
                    try:
                        idx = ['MOTOR_FL_CMD', 'MOTOR_FR_CMD', 'MOTOR_BL_CMD', 'MOTOR_BR_CMD'].index(alias)
                        motor_cmd_topics[idx] = f'TopicId::{topic_enum}'
                    except ValueError:
                        pass
                elif alias.startswith('STEER_') and alias.endswith('_CMD'):
                    try:
                        idx = ['STEER_FL_CMD', 'STEER_FR_CMD', 'STEER_BL_CMD', 'STEER_BR_CMD'].index(alias)
                        steer_cmd_topics[idx] = f'TopicId::{topic_enum}'
                    except ValueError:
                        pass
        
        solver_config = params.get('solver_config', {})
        
        omni_config = '{0.2f, 0.04f, {0.785f, 2.356f, 3.927f, 5.498f}, {0.785f, 2.356f, 3.927f, 5.498f}}'
        mecanum_config = '{0.05f, 0.4f, 0.3f, 1.0f, {1.0f, 1.0f, 1.0f, 1.0f}}'
        differential_config = '{0.05f, 0.4f, 1.0f}'
        string_wheel_config = '{0.05f, 0.2f, 0.04f, {0.785f, 2.356f, 3.927f, 5.498f}, {0.0f, 0.0f, 0.0f, 0.0f}, 1.0f}'
        
        if solver_type == 'omni' or solver_type == 'OmniSolver':
            radius = TypeInferrer.format_scalar_value(solver_config.get('radius', 0.2), 'float')
            scaling = TypeInferrer.format_scalar_value(solver_config.get('scaling', 0.04), 'float')
            azimuth = solver_config.get('wheel_azimuth', [0.785, 2.356, 3.927, 5.498])
            direction = solver_config.get('wheel_direction', [0.785, 2.356, 3.927, 5.498])
            azimuth_str = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in azimuth)
            direction_str = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in direction)
            omni_config = f'{{{radius}, {scaling}, {{{azimuth_str}}}, {{{direction_str}}}}}'
        elif solver_type == 'mecanum' or solver_type == 'MecanumSolver':
            wheel_radius = TypeInferrer.format_scalar_value(solver_config.get('wheel_radius', 0.05), 'float')
            wheelbase_x = TypeInferrer.format_scalar_value(solver_config.get('wheelbase_x', 0.4), 'float')
            wheelbase_y = TypeInferrer.format_scalar_value(solver_config.get('wheelbase_y', 0.3), 'float')
            gear_ratio = TypeInferrer.format_scalar_value(solver_config.get('gear_ratio', 1.0), 'float')
            wheel_dir = solver_config.get('wheel_direction', [1.0, 1.0, 1.0, 1.0])
            wheel_dir_str = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in wheel_dir)
            mecanum_config = f'{{{wheel_radius}, {wheelbase_x}, {wheelbase_y}, {gear_ratio}, {{{wheel_dir_str}}}}}'
        elif solver_type == 'differential' or solver_type == 'DifferentialSolver':
            wheel_radius = TypeInferrer.format_scalar_value(solver_config.get('wheel_radius', 0.05), 'float')
            wheelbase = TypeInferrer.format_scalar_value(solver_config.get('wheelbase', 0.4), 'float')
            gear_ratio = TypeInferrer.format_scalar_value(solver_config.get('gear_ratio', 1.0), 'float')
            differential_config = f'{{{wheel_radius}, {wheelbase}, {gear_ratio}}}'
        elif solver_type == 'string_wheel' or solver_type == 'StringWheelSolver':
            wheel_radius = TypeInferrer.format_scalar_value(solver_config.get('wheel_radius', 0.05), 'float')
            wheelbase_radius = TypeInferrer.format_scalar_value(solver_config.get('wheelbase_radius', 0.2), 'float')
            wheel_scaling = TypeInferrer.format_scalar_value(solver_config.get('wheel_scaling', 0.04), 'float')
            wheel_azimuth = solver_config.get('wheel_azimuth', [0.785, 2.356, 3.927, 5.498])
            phase = solver_config.get('phase', [0.0, 0.0, 0.0, 0.0])
            gear_ratio = TypeInferrer.format_scalar_value(solver_config.get('gear_ratio', 1.0), 'float')
            azimuth_str = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in wheel_azimuth)
            phase_str = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in phase)
            string_wheel_config = f'{{{wheel_radius}, {wheelbase_radius}, {wheel_scaling}, {{{azimuth_str}}}, {{{phase_str}}}, {gear_ratio}}}'
        
        pid_array = ', '.join(pid_inits)
        steer_pid_array = ', '.join(steer_pid_inits)
        motor_fb_str = ', '.join(motor_fb_topics)
        motor_cmd_str = ', '.join(motor_cmd_topics)
        steer_fb_str = ', '.join(steer_fb_topics)
        steer_cmd_str = ', '.join(steer_cmd_topics)
        
        return f'{{{wheel_count}, {max_vx}, {max_vy}, {max_vw}, "{solver_type}", {omni_config}, {mecanum_config}, {differential_config}, {string_wheel_config}, {{{pid_array}}}, {{{steer_pid_array}}}, {{{motor_fb_str}}}, {{{motor_cmd_str}}}, {{{steer_fb_str}}}, {{{steer_cmd_str}}}, {chassis_cmd_topic}, {"true" if has_steer_motors else "false"}}}'

    @classmethod
    def _gen_pid_config_init(cls, pid: Dict) -> str:
        kp = TypeInferrer.format_scalar_value(pid.get('kp', 0.0), 'float')
        ki = TypeInferrer.format_scalar_value(pid.get('ki', 0.0), 'float')
        kd = TypeInferrer.format_scalar_value(pid.get('kd', 0.0), 'float')
        out_max = TypeInferrer.format_scalar_value(pid.get('output_max', 0.0), 'float')
        out_min = TypeInferrer.format_scalar_value(pid.get('output_min', 0.0), 'float')
        int_max = TypeInferrer.format_scalar_value(pid.get('integral_max', 0.0), 'float')
        return f'{{{kp}, {ki}, {kd}, {out_max}, {out_min}, {int_max}}}'

    @classmethod
    def _gen_commander_config(cls, params: Dict, algo: Dict = None, topic_map: Dict[str, str] = None) -> str:
        max_vx = TypeInferrer.format_scalar_value(params.get('max_vx', 6.0), 'float')
        max_vy = TypeInferrer.format_scalar_value(params.get('max_vy', 6.0), 'float')
        max_vw = TypeInferrer.format_scalar_value(params.get('max_vw', 10.0), 'float')
        remote_deadzone = TypeInferrer.format_scalar_value(params.get('remote_deadzone', 0.05), 'float')
        switch_debounce_ms = params.get('switch_debounce_ms', 150)
        default_mode = f'"{params.get("default_mode", "STOP")}"'
        
        follow_cfg = params.get('follow_config', {})
        follow_kp = TypeInferrer.format_scalar_value(follow_cfg.get('kp', 3.0), 'float')
        follow_ki = TypeInferrer.format_scalar_value(follow_cfg.get('ki', 0.0), 'float')
        follow_kd = TypeInferrer.format_scalar_value(follow_cfg.get('kd', 0.5), 'float')
        follow_out_max = TypeInferrer.format_scalar_value(follow_cfg.get('output_max', 10.0), 'float')
        follow_out_min = TypeInferrer.format_scalar_value(follow_cfg.get('output_min', -10.0), 'float')
        follow_int_max = TypeInferrer.format_scalar_value(follow_cfg.get('integral_max', 5.0), 'float')
        follow_max_vx = TypeInferrer.format_scalar_value(follow_cfg.get('max_vx', 6.0), 'float')
        follow_max_vy = TypeInferrer.format_scalar_value(follow_cfg.get('max_vy', 6.0), 'float')
        follow_max_vw = TypeInferrer.format_scalar_value(follow_cfg.get('max_vw', 10.0), 'float')
        
        spin_cfg = params.get('spin_config', {})
        spin_speed = TypeInferrer.format_scalar_value(spin_cfg.get('spin_speed', 6.0), 'float')
        spin_max_vx = TypeInferrer.format_scalar_value(spin_cfg.get('max_vx', 6.0), 'float')
        spin_max_vy = TypeInferrer.format_scalar_value(spin_cfg.get('max_vy', 6.0), 'float')
        
        remote_topic = 'TopicId::INVALID'
        imu_topic = 'TopicId::INVALID'
        yaw_offset_topic = 'TopicId::INVALID'
        chassis_cmd_topic = 'TopicId::INVALID'
        gimbal_cmd_topic = 'TopicId::INVALID'
        
        if algo and topic_map:
            for sub in algo.get('subscriptions', []):
                alias = sub.get('alias', '')
                topic = sub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'REMOTE':
                    remote_topic = f'TopicId::{topic_enum}'
                elif alias == 'IMU':
                    imu_topic = f'TopicId::{topic_enum}'
                elif alias == 'YAW_OFFSET':
                    yaw_offset_topic = f'TopicId::{topic_enum}'
            for pub in algo.get('publications', []):
                alias = pub.get('alias', '')
                topic = pub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'CHASSIS_CMD':
                    chassis_cmd_topic = f'TopicId::{topic_enum}'
                elif alias == 'GIMBAL_CMD':
                    gimbal_cmd_topic = f'TopicId::{topic_enum}'
        
        follow_init = f'{{{follow_kp}, {follow_ki}, {follow_kd}, {follow_out_max}, {follow_out_min}, {follow_int_max}, {follow_max_vx}, {follow_max_vy}, {follow_max_vw}}}'
        spin_init = f'{{{spin_speed}, {spin_max_vx}, {spin_max_vy}}}'
        
        return f'{{{max_vx}, {max_vy}, {max_vw}, {remote_deadzone}, {switch_debounce_ms}, {default_mode}, {follow_init}, {spin_init}, {remote_topic}, {imu_topic}, {yaw_offset_topic}, {chassis_cmd_topic}, {gimbal_cmd_topic}}}'

    @classmethod
    def _gen_universal_chassis_config(cls, params: Dict, algo: Dict = None, topic_map: Dict[str, str] = None) -> str:
        wheel_count = params.get('wheel_count', 4)
        max_vx = TypeInferrer.format_scalar_value(params.get('max_vx', 6.0), 'float')
        max_vy = TypeInferrer.format_scalar_value(params.get('max_vy', 6.0), 'float')
        max_vw = TypeInferrer.format_scalar_value(params.get('max_vw', 10.0), 'float')
        
        solver_type = params.get('solver_type', 'omni')
        solver_type_str = f'"{solver_type}"'
        
        solver_config = params.get('solver_config', {})
        
        omni_radius = TypeInferrer.format_scalar_value(solver_config.get('radius', 0.076), 'float')
        omni_scaling = TypeInferrer.format_scalar_value(solver_config.get('scaling', 0.04), 'float')
        azimuth = solver_config.get('wheel_azimuth', [0.785, 2.356, 3.927, 5.498])
        direction = solver_config.get('wheel_direction', [0.785, 2.356, 3.927, 5.498])
        azimuth_strs = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in azimuth)
        direction_strs = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in direction)
        omni_config_init = f'{{{omni_radius}, {omni_scaling}, {{{azimuth_strs}}}, {{{direction_strs}}}}}'
        
        mecanum_wheel_radius = TypeInferrer.format_scalar_value(solver_config.get('wheel_radius', 0.05), 'float')
        mecanum_wheelbase_x = TypeInferrer.format_scalar_value(solver_config.get('wheelbase_x', 0.4), 'float')
        mecanum_wheelbase_y = TypeInferrer.format_scalar_value(solver_config.get('wheelbase_y', 0.3), 'float')
        mecanum_gear_ratio = TypeInferrer.format_scalar_value(solver_config.get('gear_ratio', 1.0), 'float')
        wheel_dir = solver_config.get('wheel_direction', [1.0, 1.0, 1.0, 1.0])
        wheel_dir_str = ', '.join([TypeInferrer.format_scalar_value(v, 'float') for v in wheel_dir])
        mecanum_config_init = f'{{{mecanum_wheel_radius}, {mecanum_wheelbase_x}, {mecanum_wheelbase_y}, {mecanum_gear_ratio}, {{{wheel_dir_str}}}}}'
        
        diff_wheel_radius = TypeInferrer.format_scalar_value(solver_config.get('wheel_radius', 0.05), 'float')
        diff_wheelbase = TypeInferrer.format_scalar_value(solver_config.get('wheelbase', 0.4), 'float')
        diff_gear_ratio = TypeInferrer.format_scalar_value(solver_config.get('gear_ratio', 1.0), 'float')
        differential_config_init = f'{{{diff_wheel_radius}, {diff_wheelbase}, {diff_gear_ratio}}}'
        
        string_wheel_radius = TypeInferrer.format_scalar_value(solver_config.get('wheel_radius', 0.05), 'float')
        string_wheelbase_radius = TypeInferrer.format_scalar_value(solver_config.get('wheelbase_radius', 0.2), 'float')
        string_wheel_scaling = TypeInferrer.format_scalar_value(solver_config.get('wheel_scaling', 0.04), 'float')
        string_wheel_azimuth = solver_config.get('wheel_azimuth', [0.785, 2.356, 3.927, 5.498])
        string_phase = solver_config.get('phase', [0.0, 0.0, 0.0, 0.0])
        string_gear_ratio = TypeInferrer.format_scalar_value(solver_config.get('gear_ratio', 1.0), 'float')
        string_azimuth_strs = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in string_wheel_azimuth)
        string_phase_strs = ', '.join(TypeInferrer.format_scalar_value(v, 'float') for v in string_phase)
        string_wheel_config_init = f'{{{string_wheel_radius}, {string_wheelbase_radius}, {string_wheel_scaling}, {{{string_azimuth_strs}}}, {{{string_phase_strs}}}, {string_gear_ratio}}}'
        
        pid_params = params.get('pid', {})
        pid_init = cls._gen_pid_config_init(pid_params)
        
        steer_pid_params = params.get('steer_pid', {})
        steer_pid_init = cls._gen_pid_config_init(steer_pid_params)
        
        motor_fb_topics = [f'TopicId::INVALID'] * 4
        motor_cmd_topics = [f'TopicId::INVALID'] * 4
        steer_fb_topics = [f'TopicId::INVALID'] * 4
        steer_cmd_topics = [f'TopicId::INVALID'] * 4
        chassis_cmd_topic = 'TopicId::INVALID'
        has_steer_motors = False
        
        if algo and topic_map:
            for sub in algo.get('subscriptions', []):
                alias = sub.get('alias', '')
                topic = sub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias.startswith('MOTOR_') and alias.endswith('_FB'):
                    try:
                        idx = ['MOTOR_FL_FB', 'MOTOR_FR_FB', 'MOTOR_BL_FB', 'MOTOR_BR_FB'].index(alias)
                        motor_fb_topics[idx] = f'TopicId::{topic_enum}'
                    except ValueError:
                        pass
                elif alias.startswith('STEER_') and alias.endswith('_FB'):
                    try:
                        idx = ['STEER_FL_FB', 'STEER_FR_FB', 'STEER_BL_FB', 'STEER_BR_FB'].index(alias)
                        steer_fb_topics[idx] = f'TopicId::{topic_enum}'
                        has_steer_motors = True
                    except ValueError:
                        pass
                elif alias == 'CHASSIS_CMD':
                    chassis_cmd_topic = f'TopicId::{topic_enum}'
            for pub in algo.get('publications', []):
                alias = pub.get('alias', '')
                topic = pub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias.startswith('MOTOR_') and alias.endswith('_CMD'):
                    try:
                        idx = ['MOTOR_FL_CMD', 'MOTOR_FR_CMD', 'MOTOR_BL_CMD', 'MOTOR_BR_CMD'].index(alias)
                        motor_cmd_topics[idx] = f'TopicId::{topic_enum}'
                    except ValueError:
                        pass
                elif alias.startswith('STEER_') and alias.endswith('_CMD'):
                    try:
                        idx = ['STEER_FL_CMD', 'STEER_FR_CMD', 'STEER_BL_CMD', 'STEER_BR_CMD'].index(alias)
                        steer_cmd_topics[idx] = f'TopicId::{topic_enum}'
                        has_steer_motors = True
                    except ValueError:
                        pass
        
        fb_topics_str = ', '.join(motor_fb_topics)
        cmd_topics_str = ', '.join(motor_cmd_topics)
        steer_fb_str = ', '.join(steer_fb_topics)
        steer_cmd_str = ', '.join(steer_cmd_topics)
        pid_array = f'{{{pid_init}, {pid_init}, {pid_init}, {pid_init}}}'
        steer_pid_array = f'{{{steer_pid_init}, {steer_pid_init}, {steer_pid_init}, {steer_pid_init}}}'
        
        return f'{{{wheel_count}, {max_vx}, {max_vy}, {max_vw}, {solver_type_str}, {omni_config_init}, {mecanum_config_init}, {differential_config_init}, {string_wheel_config_init}, {pid_array}, {steer_pid_array}, {{{fb_topics_str}}}, {{{cmd_topics_str}}}, {{{steer_fb_str}}}, {{{steer_cmd_str}}}, {chassis_cmd_topic}, {"true" if has_steer_motors else "false"}}}'

    @classmethod
    def _gen_gimbal_axis_container_config(cls, params: Dict, algo: Dict = None, topic_map: Dict[str, str] = None) -> str:
        axis_count = params.get('axis_count', 0)
        axes = params.get('axes', [])
        
        axis_configs = []
        axis_bindings = []
        axis_names = []
        pid_configs = []
        
        yaw_fb_topic = 'TopicId::INVALID'
        yaw_cmd_topic = 'TopicId::INVALID'
        pitch1_fb_topic = 'TopicId::INVALID'
        pitch1_cmd_topic = 'TopicId::INVALID'
        pitch2_fb_topic = 'TopicId::INVALID'
        pitch2_cmd_topic = 'TopicId::INVALID'
        
        if algo and topic_map:
            for sub in algo.get('subscriptions', []):
                alias = sub.get('alias', '')
                topic = sub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'YAW_FB':
                    yaw_fb_topic = f'TopicId::{topic_enum}'
                elif alias == 'PITCH1_FB' or alias == 'PITCH_FB':
                    pitch1_fb_topic = f'TopicId::{topic_enum}'
                elif alias == 'PITCH2_FB':
                    pitch2_fb_topic = f'TopicId::{topic_enum}'
            for pub in algo.get('publications', []):
                alias = pub.get('alias', '')
                topic = pub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'YAW_CMD':
                    yaw_cmd_topic = f'TopicId::{topic_enum}'
                elif alias == 'PITCH1_CMD' or alias == 'PITCH_CMD':
                    pitch1_cmd_topic = f'TopicId::{topic_enum}'
                elif alias == 'PITCH2_CMD':
                    pitch2_cmd_topic = f'TopicId::{topic_enum}'
        
        for i, axis in enumerate(axes[:4]):
            name = axis.get('name', f'axis_{i}')
            axis_names.append(f'"{name}"')
            
            mode = axis.get('mode', 'POSITION')
            mode_val = 'Algorithms::AxisControlMode::POSITION'
            if mode == 'VELOCITY':
                mode_val = 'Algorithms::AxisControlMode::VELOCITY'
            elif mode == 'CASCADE':
                mode_val = 'Algorithms::AxisControlMode::CASCADE'
            elif mode == 'POSITION_SHORTEST':
                mode_val = 'Algorithms::AxisControlMode::POSITION_SHORTEST'
            
            pid = axis.get('pid', {})
            pid_init = cls._gen_pid_config_init(pid)
            pid_configs.append(f'PIDController::Config{pid_init}')
            
            out_max = TypeInferrer.format_scalar_value(pid.get('output_max', 30000.0), 'float')
            out_min = TypeInferrer.format_scalar_value(pid.get('output_min', -30000.0), 'float')
            
            axis_configs.append(f'{{nullptr, nullptr, nullptr, {mode_val}, {out_max}, {out_min}, 0.0f, true}}')
            
            if name == 'yaw':
                axis_bindings.append(f'{{{yaw_fb_topic}, {yaw_cmd_topic}}}')
            elif name == 'pitch1' or name == 'pitch':
                axis_bindings.append(f'{{{pitch1_fb_topic}, {pitch1_cmd_topic}}}')
            elif name == 'pitch2':
                axis_bindings.append(f'{{{pitch2_fb_topic}, {pitch2_cmd_topic}}}')
            else:
                axis_bindings.append(f'{{TopicId::INVALID, TopicId::INVALID}}')
        
        while len(axis_configs) < 4:
            axis_configs.append('{}')
            axis_bindings.append('{}')
            axis_names.append('nullptr')
            pid_configs.append('{}')
        
        while len(axis_names) < 4:
            axis_names.append('nullptr')
        
        remote_topic = 'TopicId::INVALID'
        imu_topic = 'TopicId::INVALID'
        yaw_offset_topic = 'TopicId::INVALID'
        yaw_sensitivity = TypeInferrer.format_scalar_value(params.get('yaw_sensitivity', 2.0), 'float')
        pitch_sensitivity = TypeInferrer.format_scalar_value(params.get('pitch_sensitivity', 2.0), 'float')
        
        if algo and topic_map:
            for sub in algo.get('subscriptions', []):
                alias = sub.get('alias', '')
                topic = sub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'REMOTE':
                    remote_topic = f'TopicId::{topic_enum}'
                elif alias == 'IMU':
                    imu_topic = f'TopicId::{topic_enum}'
            for pub in algo.get('publications', []):
                alias = pub.get('alias', '')
                topic = pub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'YAW_OFFSET':
                    yaw_offset_topic = f'TopicId::{topic_enum}'
        
        pitch1_fixed_angle = TypeInferrer.format_scalar_value(params.get('pitch1_fixed_angle', 0.0), 'float')
        pitch_min_angle = TypeInferrer.format_scalar_value(params.get('pitch_min_angle', 290.0), 'float')
        pitch_max_angle = TypeInferrer.format_scalar_value(params.get('pitch_max_angle', 345.0), 'float')
        pitch_default_angle = TypeInferrer.format_scalar_value(params.get('pitch_default_angle', 309.0), 'float')
        pitch_limit_enabled = 'true' if params.get('pitch_limit_enabled', True) else 'false'
        max_yaw_speed = TypeInferrer.format_scalar_value(params.get('max_yaw_speed', 10.0), 'float')
        max_pitch_speed = TypeInferrer.format_scalar_value(params.get('max_pitch_speed', 10.0), 'float')
        remote_deadzone = TypeInferrer.format_scalar_value(params.get('remote_deadzone', 0.05), 'float')
        
        use_imu_yaw = 'true' if params.get('use_imu_yaw', False) else 'false'
        yaw_base_angle = TypeInferrer.format_scalar_value(params.get('yaw_base_angle', 0.0), 'float')
        imu_yaw_angle_pid = params.get('imu_yaw_angle_pid', {})
        imu_yaw_angle_pid_init = cls._gen_pid_config_init(imu_yaw_angle_pid)
        imu_yaw_speed_pid = params.get('imu_yaw_speed_pid', {})
        imu_yaw_speed_pid_init = cls._gen_pid_config_init(imu_yaw_speed_pid)
        
        axis_configs_str = ', '.join(axis_configs)
        axis_bindings_str = ', '.join(axis_bindings)
        axis_names_str = ', '.join(axis_names)
        pid_configs_str = ', '.join(pid_configs)
        
        return f'{{{axis_count}, {{{axis_configs_str}}}, {{{axis_bindings_str}}}, {{{axis_names_str}}}, {{{pid_configs_str}}}, {remote_topic}, {imu_topic}, {yaw_offset_topic}, {yaw_sensitivity}, {pitch_sensitivity}, {max_yaw_speed}, {max_pitch_speed}, {remote_deadzone}, {pitch1_fixed_angle}, {pitch_min_angle}, {pitch_max_angle}, {pitch_default_angle}, {pitch_limit_enabled}, {use_imu_yaw}, {yaw_base_angle}, PIDController::Config{imu_yaw_angle_pid_init}, PIDController::Config{imu_yaw_speed_pid_init}}}'

    @classmethod
    def _gen_imu_module_config(cls, params: Dict, algo: Dict = None, topic_map: Dict[str, str] = None) -> str:
        imu_topic = 'TopicId::INVALID'
        print_interval_ms = params.get('print_interval_ms', 100)
        
        if algo and topic_map:
            for sub in algo.get('subscriptions', []):
                alias = sub.get('alias', '')
                topic = sub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'IMU':
                    imu_topic = f'TopicId::{topic_enum}'
        
        return f'{{{imu_topic}, {print_interval_ms}}}'

    @classmethod
    def _gen_motor_test_config(cls, params: Dict, algo: Dict = None, topic_map: Dict[str, str] = None) -> str:
        max_speed_rpm = params.get('max_speed_rpm', 300.0)
        deadzone = params.get('deadzone', 0.05)
        speed_scale = params.get('speed_scale', 17.0 / 268.0)

        pid = params.get('pid', {})
        kp = pid.get('kp', 1.0)
        ki = pid.get('ki', 0.01)
        kd = pid.get('kd', 0.0)
        output_max = pid.get('output_max', 10000.0)
        output_min = pid.get('output_min', -10000.0)
        integral_max = pid.get('integral_max', 500.0)
        zero_threshold_rpm = params.get('zero_threshold_rpm', 5.0)

        remote_topic = 'TopicId::INVALID'
        motor_fb_topic = 'TopicId::INVALID'
        motor_cmd_topic = 'TopicId::INVALID'

        if algo and topic_map:
            for sub in algo.get('subscriptions', []):
                alias = sub.get('alias', '')
                topic = sub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'REMOTE':
                    remote_topic = f'TopicId::{topic_enum}'
                elif alias == 'MOTOR_FB':
                    motor_fb_topic = f'TopicId::{topic_enum}'
            for pub in algo.get('publications', []):
                alias = pub.get('alias', '')
                topic = pub.get('topic', '')
                topic_enum = topic_map.get(topic, '')
                if alias == 'MOTOR_CMD':
                    motor_cmd_topic = f'TopicId::{topic_enum}'

        return f'{{{max_speed_rpm}f, {deadzone}f, {speed_scale}f, {kp}f, {ki}f, {kd}f, {output_max}f, {output_min}f, {integral_max}f, {zero_threshold_rpm}f, {remote_topic}, {motor_fb_topic}, {motor_cmd_topic}}}'


class ComponentConfigGenerator:
    COMPONENT_TYPES = {
        'DJI_M3508': {
            'namespace': 'ER',
            'constructor_params': ['bus', 'id', 'topic_fb', 'topic_cmd'],
            'param_types': {
                'bus': 'const char*',
                'id': 'uint16_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
            }
        },
        'DJI_GM6020': {
            'namespace': 'ER',
            'constructor_params': ['bus', 'id', 'topic_fb', 'topic_cmd'],
            'param_types': {
                'bus': 'const char*',
                'id': 'uint16_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
            }
        },
        'DJI_M2006': {
            'namespace': 'ER',
            'constructor_params': ['bus', 'id', 'topic_fb', 'topic_cmd'],
            'param_types': {
                'bus': 'const char*',
                'id': 'uint16_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
            }
        },
        'DM_Motor': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'bus', 'feedback_id', 'send_id', 'topic_fb', 'topic_cmd', 'frequency'],
            'param_types': {
                'name': 'const char*',
                'bus': 'const char*',
                'feedback_id': 'uint16_t',
                'send_id': 'uint16_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
                'frequency': 'uint32_t',
            }
        },
        'DMJ4310': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'bus', 'feedback_id', 'send_id', 'topic_fb', 'topic_cmd', 'frequency'],
            'param_types': {
                'name': 'const char*',
                'bus': 'const char*',
                'feedback_id': 'uint16_t',
                'send_id': 'uint16_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
                'frequency': 'uint32_t',
            }
        },
        'DMS2325': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'bus', 'feedback_id', 'send_id', 'topic_fb', 'topic_cmd', 'frequency'],
            'param_types': {
                'name': 'const char*',
                'bus': 'const char*',
                'feedback_id': 'uint16_t',
                'send_id': 'uint16_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
                'frequency': 'uint32_t',
            }
        },
        'DMJ4340': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'bus', 'feedback_id', 'send_id', 'topic_fb', 'topic_cmd', 'frequency'],
            'param_types': {
                'name': 'const char*',
                'bus': 'const char*',
                'feedback_id': 'uint16_t',
                'send_id': 'uint16_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
                'frequency': 'uint32_t',
            }
        },
        'HI12_IMU': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'frequency', 'topic_fb'],
            'param_types': {
                'name': 'const char*',
                'frequency': 'Frequency',
                'topic_fb': 'TopicId',
            }
        },
        'HI14_IMU': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'frequency', 'topic_fb', 'uart_instance'],
            'param_types': {
                'name': 'const char*',
                'frequency': 'Frequency',
                'topic_fb': 'TopicId',
                'uart_instance': 'USART_TypeDef*',
            }
        },
        'DT7_Remote': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'frequency', 'topic_fb'],
            'param_types': {
                'name': 'const char*',
                'frequency': 'Frequency',
                'topic_fb': 'TopicId',
            }
        },
        'LK4010': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'bus', 'motor_id', 'topic_fb', 'topic_cmd', 'frequency'],
            'param_types': {
                'name': 'const char*',
                'bus': 'const char*',
                'motor_id': 'uint8_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
                'frequency': 'uint32_t',
            }
        },
        'LK4005': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'bus', 'motor_id', 'topic_fb', 'topic_cmd', 'frequency'],
            'param_types': {
                'name': 'const char*',
                'bus': 'const char*',
                'motor_id': 'uint8_t',
                'topic_fb': 'TopicId',
                'topic_cmd': 'TopicId',
                'frequency': 'uint32_t',
            }
        },
        'RMRefereeSystem': {
            'namespace': 'Drivers',
            'constructor_params': ['name', 'frequency', 'topic_fb'],
            'param_types': {
                'name': 'const char*',
                'frequency': 'Frequency',
                'topic_fb': 'TopicId',
            }
        },
    }

    @classmethod
    def is_component_type(cls, type_name: str) -> bool:
        return type_name in cls.COMPONENT_TYPES

    @classmethod
    def get_component_info(cls, type_name: str) -> Optional[Dict]:
        return cls.COMPONENT_TYPES.get(type_name)

    @classmethod
    def generate_constructor_call(cls, comp: Dict, topic_map: Dict[str, str] = None) -> str:
        comp_type = comp['type']
        comp_info = cls.COMPONENT_TYPES.get(comp_type)
        
        if not comp_info:
            return None
        
        params = comp_info['constructor_params']
        param_types = comp_info.get('param_types', {})
        args = []
        
        for param in params:
            value = comp.get(param)
            param_type = param_types.get(param, 'auto')
            
            if param_type == 'TopicId':
                if param in ['topic_fb', 'topic_cmd']:
                    topic = comp.get(param, '')
                    topic_enum = topic_map.get(topic, '') if topic_map else ''
                    args.append(f'TopicId::{topic_enum}' if topic_enum else 'TopicId::INVALID')
                else:
                    args.append(cls._format_value_by_type(value, param_type))
            elif param_type != 'auto':
                args.append(cls._format_value_by_type(value, param_type))
            elif param == 'name':
                args.append(f'"{comp.get("name", "unknown")}"')
            elif param == 'bus':
                args.append(f'"{comp.get("bus", "CAN_1")}"')
            elif param == 'id':
                id_val = comp.get('id', 0x200)
                args.append(f'0x{id_val:03X}' if isinstance(id_val, int) else str(id_val))
            elif param == 'feedback_id':
                id_val = comp.get('feedback_id', 0x200)
                args.append(f'0x{id_val:03X}' if isinstance(id_val, int) else str(id_val))
            elif param == 'send_id':
                id_val = comp.get('send_id', 0x200)
                args.append(f'0x{id_val:03X}' if isinstance(id_val, int) else str(id_val))
            elif param == 'motor_id':
                args.append(str(comp.get('motor_id', 1)))
            elif param == 'topic_fb':
                topic = comp.get('topic_fb', '')
                topic_enum = topic_map.get(topic, '') if topic_map else ''
                args.append(f'TopicId::{topic_enum}' if topic_enum else 'TopicId::INVALID')
            elif param == 'topic_cmd':
                topic = comp.get('topic_cmd', '')
                topic_enum = topic_map.get(topic, '') if topic_map else ''
                args.append(f'TopicId::{topic_enum}' if topic_enum else 'TopicId::INVALID')
            elif param == 'frequency':
                freq = comp.get('frequency', 1000)
                args.append(f'Frequency::Freq_{freq}Hz')
            else:
                args.append(cls._auto_format_value(value))
        
        return ', '.join(args)
    
    @classmethod
    def _format_value_by_type(cls, value: Any, param_type: str) -> str:
        if value is None:
            return cls._get_default_value(param_type)
        
        if param_type == 'const char*':
            return f'"{value}"'
        elif param_type == 'uint16_t':
            return f'0x{value:03X}' if isinstance(value, int) else str(value)
        elif param_type == 'uint8_t' or param_type == 'uint32_t':
            return str(value)
        elif param_type == 'float' or param_type == 'double':
            return f'{value}f' if isinstance(value, (int, float)) else str(value)
        elif param_type == 'bool':
            return 'true' if value else 'false'
        elif param_type == 'TopicId':
            return f'TopicId::{value}' if isinstance(value, str) else str(value)
        elif param_type == 'Frequency':
            return f'Frequency::Freq_{value}Hz' if isinstance(value, int) else str(value)
        elif param_type == 'USART_TypeDef*':
            return str(value)
        else:
            return str(value)
    
    @classmethod
    def _auto_format_value(cls, value: Any) -> str:
        if value is None:
            return ''
        
        if isinstance(value, bool):
            return 'true' if value else 'false'
        elif isinstance(value, int):
            return str(value)
        elif isinstance(value, float):
            return f'{value}f'
        elif isinstance(value, str):
            if value.startswith('TopicId::') or value.startswith('Frequency::'):
                return value
            return f'"{value}"'
        else:
            return str(value)
    
    @classmethod
    def _get_default_value(cls, param_type: str) -> str:
        defaults = {
            'const char*': '""',
            'uint16_t': '0',
            'uint8_t': '0',
            'uint32_t': '0',
            'float': '0.0f',
            'double': '0.0',
            'bool': 'false',
            'TopicId': 'TopicId::INVALID',
            'Frequency': 'Frequency::Freq_1000Hz',
        }
        return defaults.get(param_type, '')


class ConfigMerger:
    @staticmethod
    def deep_merge(base: Dict, override: Dict) -> Dict:
        result = base.copy()
        
        for key, value in override.items():
            if key in result:
                if isinstance(result[key], dict) and isinstance(value, dict):
                    result[key] = ConfigMerger.deep_merge(result[key], value)
                elif isinstance(result[key], list) and isinstance(value, list):
                    result[key] = value
                else:
                    result[key] = value
            else:
                result[key] = value
        
        return result


class RobotConfig:
    def __init__(self, config_path: str, project_root: Optional[Path] = None):
        self.config_path = Path(config_path)
        self.project_root = project_root or self.config_path.parent.parent
        
        self.config = self._load_config_with_inheritance(self.config_path)
        
        self.robot_name = self.config.get('robot', {}).get('name', 'Robot')
        self.version = self.config.get('robot', {}).get('version', '1.0.0')
        self.hardware = self.config.get('hardware', {})
        self.components = self.config.get('components', [])
        self.algorithms = self.config.get('algorithms', [])
        self.bridges = self.config.get('bridges', [])
        self.telemetry = self.config.get('telemetry', None)
        
        self._validate_config()
    
    def _load_config_with_inheritance(self, config_path: Path) -> Dict:
        with open(config_path, 'r', encoding='utf-8') as f:
            config = yaml.safe_load(f) or {}
        
        extends = config.pop('extends', [])
        
        if isinstance(extends, str):
            extends = [extends]
        
        if not extends:
            return config
        
        merged_config = {}
        
        for parent_path in extends:
            parent_config_path = self._resolve_config_path(parent_path, config_path)
            
            if not parent_config_path.exists():
                print(f"Warning: Parent config not found: {parent_config_path}")
                continue
            
            parent_config = self._load_config_with_inheritance(parent_config_path)
            merged_config = ConfigMerger.deep_merge(merged_config, parent_config)
        
        merged_config = ConfigMerger.deep_merge(merged_config, config)
        
        return merged_config
    
    def _resolve_config_path(self, relative_path: str, current_config_path: Path) -> Path:
        if relative_path.startswith('system/') or relative_path.startswith('user/'):
            return self.project_root / 'config' / relative_path
        
        if relative_path.startswith('/'):
            return Path(relative_path)
        
        return current_config_path.parent / relative_path
    
    def _validate_config(self):
        errors = []
        
        if not self.config:
            errors.append("Configuration file is empty or invalid YAML")
        
        if not self.components and not self.algorithms:
            errors.append("No components or algorithms defined in configuration")
        
        for i, comp in enumerate(self.components):
            if not isinstance(comp, dict):
                errors.append(f"Component [{i}] is not a valid dictionary")
                continue
            name = comp.get('name', f'component_{i}')
            if 'type' not in comp:
                errors.append(f"Component '{name}' missing required field 'type'")
            if 'bus' in comp and comp['bus'] is None:
                errors.append(f"Component '{name}' has null 'bus' field")
            if 'id' in comp and comp['id'] is None:
                errors.append(f"Component '{name}' has null 'id' field")
            freq = comp.get('frequency', 1000)
            if not isinstance(freq, int) or freq <= 0:
                errors.append(f"Component '{name}' has invalid frequency: {freq}")
        
        for i, algo in enumerate(self.algorithms):
            if not isinstance(algo, dict):
                errors.append(f"Algorithm [{i}] is not a valid dictionary")
                continue
            name = algo.get('name', f'algorithm_{i}')
            if 'type' not in algo:
                errors.append(f"Algorithm '{name}' missing required field 'type'")
            freq = algo.get('frequency', 1000)
            if not isinstance(freq, int) or freq <= 0:
                errors.append(f"Algorithm '{name}' has invalid frequency: {freq}")
            params = algo.get('params', {})
            if params is not None and not isinstance(params, dict):
                errors.append(f"Algorithm '{name}' params must be a dictionary")
        
        bus_ids = {}
        for comp in self.components:
            if not isinstance(comp, dict):
                continue
            bus = comp.get('bus')
            comp_id = comp.get('id')
            if bus is None or comp_id is None:
                continue
            key = f"{bus}_{comp_id}"
            
            if key in bus_ids:
                errors.append(f"Duplicate CAN ID: {comp['name']} and {bus_ids[key]} both use {bus} ID 0x{comp_id:03X}")
            bus_ids[key] = comp['name']
        
        if errors:
            print("Configuration Errors:")
            for err in errors:
                print(f"  - {err}")
            sys.exit(1)
    
    def get_can_handles(self) -> Dict[str, str]:
        handles = {}
        for bus in self.hardware.get('can_buses', []):
            handles[bus['name']] = bus['handle']
        return handles
    
    def get_uart_handles(self) -> Dict[str, str]:
        handles = {}
        for uart in self.hardware.get('uarts', []):
            handles[uart['name']] = uart['handle']
        return handles
    
    def get_components_by_frequency(self) -> Dict[int, List[Dict]]:
        freq_map = {}
        for comp in self.components:
            freq = comp.get('frequency', 1000)
            if freq not in freq_map:
                freq_map[freq] = []
            freq_map[freq].append(comp)
        return freq_map
    
    def get_algorithms_by_frequency(self) -> Dict[int, List[Dict]]:
        freq_map = {}
        for algo in self.algorithms:
            freq = algo.get('frequency', 1000)
            if freq not in freq_map:
                freq_map[freq] = []
            freq_map[freq].append(algo)
        return freq_map

    def get_all_topics(self) -> set:
        topics = set()
        for comp in self.components:
            if 'topic_fb' in comp:
                topics.add(comp['topic_fb'])
            if 'topic_cmd' in comp:
                topics.add(comp['topic_cmd'])
        for algo in self.algorithms:
            for sub in algo.get('subscriptions', []):
                topics.add(sub['topic'])
            for pub in algo.get('publications', []):
                topics.add(pub['topic'])
        for bridge in self.bridges:
            for imp in bridge.get('import', []):
                topics.add(imp['topic'])
            for exp in bridge.get('export', []):
                topics.add(exp['topic'])
        if self.telemetry:
            for stream in self.telemetry.get('streams', []):
                for topic in stream.get('topics', []):
                    topics.add(topic)
        return topics
    
    def get_topic_type_map(self) -> Dict[str, str]:
        type_map = {}
        
        COMP_FB_TYPES = {
            'DJI_M3508': 'MotorFeedback',
            'DJI_GM6020': 'MotorFeedback',
            'DJI_M2006': 'MotorFeedback',
            'DM_Motor': 'MotorFeedback',
            'DMJ4310': 'MotorFeedback',
            'DMS2325': 'MotorFeedback',
            'DMJ4340': 'MotorFeedback',
            'LK_Motor': 'MotorFeedback',
            'LK4005': 'MotorFeedback',
            'LK4010': 'MotorFeedback',
            'LKMotorDriver': 'MotorFeedback',
            'HI12_IMU': 'IMUData',
            'DT7_Remote': 'RemoteData',
        }
        
        CMD_TYPES = {
            'DJI_M3508': 'MotorCommand',
            'DJI_GM6020': 'MotorCommand',
            'DJI_M2006': 'MotorCommand',
            'DM_Motor': 'MotorCommand',
            'DMJ4310': 'MotorCommand',
            'DMS2325': 'MotorCommand',
            'DMJ4340': 'MotorCommand',
            'LK4010': 'MotorCommand',
        }
        
        for comp in self.components:
            if 'topic_fb' in comp:
                type_map[comp['topic_fb']] = COMP_FB_TYPES.get(comp['type'], 'MotorFeedback')
            if 'topic_cmd' in comp:
                type_map[comp['topic_cmd']] = CMD_TYPES.get(comp['type'], 'MotorCommand')
        
        for algo in self.algorithms:
            for sub in algo.get('subscriptions', []):
                if 'data_type' in sub:
                    type_map[sub['topic']] = sub['data_type']
            for pub in algo.get('publications', []):
                if 'data_type' in pub:
                    type_map[pub['topic']] = pub['data_type']
        
        ALGO_PUB_TYPES = {
            'Commander': {'CHASSIS_CMD': 'ChassisVelocityCmd'},
            'UniversalChassis': {
                'MOTOR_FL_CMD': 'MotorCommand',
                'MOTOR_FR_CMD': 'MotorCommand',
                'MOTOR_BL_CMD': 'MotorCommand',
                'MOTOR_BR_CMD': 'MotorCommand',
            },
        }
        
        for algo in self.algorithms:
            pub_types = ALGO_PUB_TYPES.get(algo['type'], {})
            for pub in algo.get('publications', []):
                alias = pub.get('alias', '')
                if alias in pub_types and pub['topic'] not in type_map:
                    type_map[pub['topic']] = pub_types[alias]
        
        for bridge in self.bridges:
            for exp in bridge.get('export', []):
                if 'type' in exp:
                    type_map[exp['topic']] = exp['type']
            for imp in bridge.get('import', []):
                if 'type' in imp:
                    type_map[imp['topic']] = imp['type']
        
        return type_map
    
    def get_bridges(self) -> List[Dict]:
        return self.bridges
    
    def get_telemetry_streams(self) -> List[Dict]:
        if not self.telemetry:
            return []
        
        bus = self.telemetry.get('bus', 'RTT').upper()
        fmt = self.telemetry.get('format', 'binary')
        mode = 'TelemetryMode::RTT' if bus == 'RTT' else 'TelemetryMode::UART'
        
        streams = []
        for i, stream in enumerate(self.telemetry.get('streams', [])):
            streams.append({
                'name': stream.get('name', f'stream_{i}'),
                'stream_id': i,
                'frequency': stream.get('frequency', 100),
                'topics': stream.get('topics', []),
                'mode': mode,
                'format': fmt,
            })
        return streams
    
    def get_bridge_topics(self) -> Dict:
        bridge_info = {
            'can_exporters': [],
            'can_importers': [],
            'uart_exporters': [],
            'uart_importers': [],
        }
        
        for bridge in self.bridges:
            bridge_type = bridge.get('type', 'CAN').upper()
            bus_name = bridge.get('bus', 'CAN_2')
            
            for exp in bridge.get('export', []):
                entry = {
                    'topic': exp['topic'],
                    'id': exp['id'],
                    'bus': bus_name,
                    'data_type': exp.get('type', 'RemoteData'),
                    'type': bridge_type,
                }
                if bridge_type == 'CAN':
                    bridge_info['can_exporters'].append(entry)
                else:
                    bridge_info['uart_exporters'].append(entry)
            
            for imp in bridge.get('import', []):
                entry = {
                    'topic': imp['topic'],
                    'id': imp['id'],
                    'bus': bus_name,
                    'data_type': imp.get('type', 'RemoteData'),
                    'type': bridge_type,
                }
                if bridge_type == 'CAN':
                    bridge_info['can_importers'].append(entry)
                else:
                    bridge_info['uart_importers'].append(entry)
        
        return bridge_info


class CodeGenerator:
    DRIVERS_NAMESPACE_TYPES = {
        'HI12_IMU', 'HI14_IMU', 'DT7_Remote', 'RMRefereeSystem',
        'DM_Motor', 'DMJ4310', 'DMS2325', 'DMJ4340',
        'LK_Motor', 'LK4005', 'LK4010', 'LKMotorDriver',
    }

    # Components that self-manage their UART DMA (have their own on_idle_isr)
    # Maps component type -> UART handle it uses
    SELF_MANAGING_UART_TYPES = {
        'DT7_Remote': 'huart1',
        'HI12_IMU': 'huart1',
        'RMRefereeSystem': 'huart1',
    }

    ER_NAMESPACE_TYPES = {
        'DJI_M3508', 'DJI_GM6020', 'DJI_M2006',
        'TestMotor_Stop', 'TestMotor_Error',
    }

    TYPE_HEADER_MAP = {
        'DJI_M3508': '../Drivers/DJI_Motor.hpp',
        'DJI_GM6020': '../Drivers/DJI_Motor.hpp',
        'DJI_M2006': '../Drivers/DJI_Motor.hpp',
        'DM_Motor': '../Drivers/DM_Motor.hpp',
        'DMJ4310': '../Drivers/DM_Motor.hpp',
        'DMS2325': '../Drivers/DM_Motor.hpp',
        'DMJ4340': '../Drivers/DM_Motor.hpp',
        'LK_Motor': '../Drivers/LK_Motor.hpp',
        'LK4005': '../Drivers/LK_Motor.hpp',
        'LK4010': '../Drivers/LK_Motor.hpp',
        'LKMotorDriver': '../Drivers/LK_Motor.hpp',
        'HI12_IMU': '../Drivers/HI12_IMU.hpp',
        'HI14_IMU': '../Drivers/HI14_IMU.hpp',
        'DT7_Remote': '../Drivers/DT7_Remote.hpp',
        'RMRefereeSystem': '../Drivers/RMRefereeSystem.hpp',
        'TestMotor_Stop': '../Drivers/TestMotors.hpp',
        'TestMotor_Error': '../Drivers/TestMotors.hpp',
    }

    def __init__(self, config: RobotConfig, template_dir: str, output_dir: str):
        self.config = config
        self.output_dir = Path(output_dir)
        self.template_dir = Path(template_dir)
        
        self.env = Environment(
            loader=FileSystemLoader(str(self.template_dir)),
            trim_blocks=True,
            lstrip_blocks=True,
            keep_trailing_newline=True
        )
        
        self.env.filters['hex'] = lambda x: f"0x{x:03X}" if isinstance(x, int) else x
        self.env.filters['upper'] = lambda x: str(x).upper()
        self.env.filters['lower'] = lambda x: str(x).lower()
    
    TYPE_ALIAS_MAP = {
        'LK4010': 'LK4010_Motor',
        'LK4005': 'LK4005_Motor',
        'LK_Motor': 'LK4010_Motor',
        'LKMotorDriver': 'LK4010_Motor',
        'DMJ4310': 'DM_Motor',
        'DMS2325': 'DM_Motor',
        'DMJ4340': 'DM_Motor',
    }

    @staticmethod
    def _qualify_type(type_name: str) -> str:
        resolved = CodeGenerator.TYPE_ALIAS_MAP.get(type_name, type_name)
        if resolved in CodeGenerator.DRIVERS_NAMESPACE_TYPES or type_name in CodeGenerator.DRIVERS_NAMESPACE_TYPES:
            return f"Drivers::{resolved}"
        if type_name in CodeGenerator.ER_NAMESPACE_TYPES:
            return type_name
        module_info = AlgoModuleConfigGenerator.get_module_info(type_name)
        if module_info:
            ns = module_info['namespace']
            return f"{ns}::{type_name}"
        return type_name
    
    def generate_all(self):
        self.output_dir.mkdir(parents=True, exist_ok=True)
        
        self._generate_robot_factory_hpp()
        self._generate_robot_factory_cpp()
        self._generate_hardware_pool()
        self._generate_topics()
        self._generate_robot_config()
        self._generate_bridge()
        
        print(f"Generated files in {self.output_dir}")
    
    def _generate_robot_factory_hpp(self):
        template = self.env.get_template('robot_factory.hpp.j2')
        
        all_modules = []
        for comp in self.config.components:
            qualified_type = self._qualify_type(comp['type'])
            all_modules.append({
                'name': comp['name'],
                'type': qualified_type,
                'is_component': True
            })
        for algo in self.config.algorithms:
            qualified_type = self._qualify_type(algo['type'])
            all_modules.append({
                'name': algo['name'],
                'type': qualified_type,
                'is_component': False
            })
        
        comp_headers = []
        for comp in self.config.components:
            header = self.TYPE_HEADER_MAP.get(comp['type'],
                       f"../Drivers/{comp['type']}.hpp")
            if header not in comp_headers:
                comp_headers.append(header)
        
        algo_headers = []
        for algo in self.config.algorithms:
            module_info = AlgoModuleConfigGenerator.get_module_info(algo['type'])
            if module_info:
                header = module_info['header']
            else:
                header = f"../Algorithms/{algo['type']}.hpp"
            if header not in algo_headers:
                algo_headers.append(header)
        
        content = template.render(
            robot_name=self.config.robot_name,
            version=self.config.version,
            components=self.config.components,
            algorithms=self.config.algorithms,
            all_modules=all_modules,
            can_handles=self.config.get_can_handles(),
            comp_headers=comp_headers,
            algo_headers=algo_headers
        )
        
        output_path = self.output_dir / 'robot_factory.hpp'
        output_path.write_text(content, encoding='utf-8')
        print(f"  Generated: {output_path}")
    
    def _generate_robot_factory_cpp(self):
        template = self.env.get_template('robot_factory.cpp.j2')
        
        topics = self.config.get_all_topics()
        topic_map = {}
        for topic in sorted(topics):
            enum_name = topic.replace('/', '_').upper()
            topic_map[topic] = enum_name
        
        algo_config_inits = {}
        for algo in self.config.algorithms:
            if AlgoModuleConfigGenerator.is_module_type(algo['type']):
                algo_config_inits[algo['name']] = AlgoModuleConfigGenerator.generate_config_init(algo, topic_map)
            else:
                algo_config_inits[algo['name']] = None
        
        comp_config_inits = {}
        for comp in self.config.components:
            if ComponentConfigGenerator.is_component_type(comp['type']):
                comp_config_inits[comp['name']] = ComponentConfigGenerator.generate_constructor_call(comp, topic_map)
            else:
                comp_config_inits[comp['name']] = None
        
        qualified_components = []
        for comp in self.config.components:
            qualified_comp = comp.copy()
            qualified_comp['qualified_type'] = self._qualify_type(comp['type'])
            qualified_components.append(qualified_comp)
        
        bridge_topics = self.config.get_bridge_topics()
        
        uart_exporters = []
        for exp in bridge_topics['uart_exporters']:
            topic_enum = topic_map.get(exp['topic'], '')
            uart_exporters.append({
                'topic': exp['topic'],
                'topic_enum': topic_enum,
                'topic_id': exp['id'],
                'bus': exp['bus'],
                'data_type': exp.get('data_type', 'RemoteData'),
            })
        
        uart_importers = []
        for imp in bridge_topics['uart_importers']:
            topic_enum = topic_map.get(imp['topic'], '')
            uart_importers.append({
                'topic': imp['topic'],
                'topic_enum': topic_enum,
                'topic_id': imp['id'],
                'bus': imp['bus'],
                'data_type': imp.get('data_type', 'RemoteData'),
            })
        
        can_exporters = []
        cumulative_delay = 0
        for idx, exp in enumerate(bridge_topics['can_exporters']):
            topic_enum = topic_map.get(exp['topic'], '')
            data_type = exp.get('data_type', 'RemoteData')
            
            data_size_map = {
                'RemoteData': 42,
                'IMUData': 56,
                'MotorFeedback': 14,
                'GimbalYawOffset': 12,
            }
            data_size = data_size_map.get(data_type, 8)
            if data_size > 8:
                header_payload = 5
                frame_payload = 7
                frame_count = 1 + (data_size - header_payload + frame_payload - 1) // frame_payload
            else:
                frame_count = 1
            
            interval_ms = 50
            if data_type == 'MotorFeedback':
                interval_ms = 100
            elif data_type == 'GimbalYawOffset':
                interval_ms = 50
            
            initial_delay_ms = cumulative_delay
            cumulative_delay += frame_count * 2
            
            can_exporters.append({
                'topic': exp['topic'],
                'topic_enum': topic_enum,
                'can_id': exp['id'],
                'bus': exp['bus'],
                'data_type': data_type,
                'interval_ms': interval_ms,
                'initial_delay_ms': initial_delay_ms,
            })
        
        can_importers = []
        for imp in bridge_topics['can_importers']:
            topic_enum = topic_map.get(imp['topic'], '')
            can_importers.append({
                'topic': imp['topic'],
                'topic_enum': topic_enum,
                'can_id': imp['id'],
                'bus': imp['bus'],
                'data_type': imp.get('data_type', 'RemoteData'),
            })
        
        telemetry_streams = self.config.get_telemetry_streams()
        topic_type_map = self.config.get_topic_type_map()
        for stream in telemetry_streams:
            stream['topic_enums'] = []
            for topic in stream['topics']:
                enum_name = topic_map.get(topic, '')
                data_type = topic_type_map.get(topic, 'MotorFeedback')
                stream['topic_enums'].append({
                    'topic': topic,
                    'topic_enum': enum_name,
                    'data_type': data_type,
                })
        
        content = template.render(
            robot_name=self.config.robot_name,
            components=qualified_components,
            algorithms=self.config.algorithms,
            can_handles=self.config.get_can_handles(),
            freq_components=self.config.get_components_by_frequency(),
            freq_algorithms=self.config.get_algorithms_by_frequency(),
            algo_config_inits=algo_config_inits,
            comp_config_inits=comp_config_inits,
            uart_exporters=uart_exporters,
            uart_importers=uart_importers,
            can_exporters=can_exporters,
            can_importers=can_importers,
            telemetry_streams=telemetry_streams,
            module_types=AlgoModuleConfigGenerator.MODULE_TYPES,
            component_types=ComponentConfigGenerator.COMPONENT_TYPES,
        )
        
        output_path = self.output_dir / 'robot_factory.cpp'
        output_path.write_text(content, encoding='utf-8')
        print(f"  Generated: {output_path}")
    
    def _generate_hardware_pool(self):
        template = self.env.get_template('hardware_pool.hpp.j2')
        
        # Collect UART handles used by self-managing drivers
        reserved_uart_handles = set()
        for comp in self.config.components:
            handle = self.SELF_MANAGING_UART_TYPES.get(comp['type'])
            if handle:
                reserved_uart_handles.add(handle)
        
        # Filter out UARTs used by self-managing drivers
        all_uart_handles = self.config.get_uart_handles()
        uart_handles = {
            name: handle for name, handle in all_uart_handles.items()
            if handle not in reserved_uart_handles
        }
        
        content = template.render(
            can_handles=self.config.get_can_handles(),
            uart_handles=uart_handles
        )
        
        output_path = self.output_dir / 'hardware_pool.hpp'
        output_path.write_text(content, encoding='utf-8')
        print(f"  Generated: {output_path}")
    
    def _generate_topics(self):
        template = self.env.get_template('topics.hpp.j2')
        
        topics = self.config.get_all_topics()
        
        content = template.render(
            topics=sorted(topics)
        )
        
        output_path = self.output_dir / 'topics.hpp'
        output_path.write_text(content, encoding='utf-8')
        print(f"  Generated: {output_path}")

    def _generate_robot_config(self):
        template = self.env.get_template('robot_config.hpp.j2')

        all_struct_defs = []
        algo_configs = []

        for algo in self.config.algorithms:
            if AlgoModuleConfigGenerator.is_module_type(algo['type']):
                algo_configs.append({
                    'name': algo['name'],
                    'config_lines': []
                })
                continue

            params = algo.get('params', {})
            if not params:
                algo_configs.append({
                    'name': algo['name'],
                    'config_lines': []
                })
                continue

            generator = ConfigStructGenerator()
            struct_defs, config_lines = generator.process_params(
                algo['name'], params
            )

            all_struct_defs.extend(struct_defs)
            algo_configs.append({
                'name': algo['name'],
                'config_lines': config_lines
            })

        content = template.render(
            struct_definitions=all_struct_defs,
            algorithms=algo_configs
        )

        output_path = self.output_dir / 'robot_config.hpp'
        output_path.write_text(content, encoding='utf-8')
        print(f"  Generated: {output_path}")

    def _generate_bridge(self):
        template = self.env.get_template('bridge.hpp.j2')
        
        bridge_topics = self.config.get_bridge_topics()
        
        topics = self.config.get_all_topics()
        topic_map = {}
        for topic in sorted(topics):
            enum_name = topic.replace('/', '_').upper()
            topic_map[topic] = enum_name
        
        can_exporters = []
        for exp in bridge_topics['can_exporters']:
            topic_enum = topic_map.get(exp['topic'], '')
            can_exporters.append({
                'topic': exp['topic'],
                'topic_enum': topic_enum,
                'can_id': exp['id'],
                'bus': exp['bus'],
                'data_type': exp.get('data_type', 'RemoteData'),
            })
        
        can_importers = []
        for imp in bridge_topics['can_importers']:
            topic_enum = topic_map.get(imp['topic'], '')
            can_importers.append({
                'topic': imp['topic'],
                'topic_enum': topic_enum,
                'can_id': imp['id'],
                'bus': imp['bus'],
                'data_type': imp.get('data_type', 'RemoteData'),
            })
        
        uart_exporters = []
        for exp in bridge_topics['uart_exporters']:
            topic_enum = topic_map.get(exp['topic'], '')
            uart_exporters.append({
                'topic': exp['topic'],
                'topic_enum': topic_enum,
                'topic_id': exp['id'],
                'bus': exp['bus'],
                'data_type': exp.get('data_type', 'RemoteData'),
            })
        
        uart_importers = []
        for imp in bridge_topics['uart_importers']:
            topic_enum = topic_map.get(imp['topic'], '')
            uart_importers.append({
                'topic': imp['topic'],
                'topic_enum': topic_enum,
                'topic_id': imp['id'],
                'bus': imp['bus'],
                'data_type': imp.get('data_type', 'RemoteData'),
            })
        
        has_can_bridge = len(can_exporters) > 0 or len(can_importers) > 0
        has_uart_bridge = len(uart_exporters) > 0 or len(uart_importers) > 0
        
        content = template.render(
            robot_name=self.config.robot_name,
            can_exporters=can_exporters,
            can_importers=can_importers,
            uart_exporters=uart_exporters,
            uart_importers=uart_importers,
            has_can_bridge=has_can_bridge,
            has_uart_bridge=has_uart_bridge,
        )
        
        output_path = self.output_dir / 'bridge.hpp'
        output_path.write_text(content, encoding='utf-8')
        print(f"  Generated: {output_path}")


def main():
    parser = argparse.ArgumentParser(description='EasyRobot Code Generator')
    parser.add_argument('--config', '-c', default='config/robot.yaml',
                        help='Path to robot configuration YAML')
    parser.add_argument('--template-dir', '-t', default='tools/templates',
                        help='Path to Jinja2 templates directory')
    parser.add_argument('--output-dir', '-o', default='EasyRobot/Generated',
                        help='Output directory for generated files')
    
    args = parser.parse_args()
    
    script_dir = Path(__file__).parent
    project_root = script_dir.parent
    
    config_path = project_root / args.config
    template_dir = project_root / args.template_dir
    output_dir = project_root / args.output_dir
    
    if not config_path.exists():
        print(f"Error: Config file not found: {config_path}")
        sys.exit(1)
    
    if not template_dir.exists():
        print(f"Error: Template directory not found: {template_dir}")
        sys.exit(1)
    
    print(f"Loading config: {config_path}")
    config = RobotConfig(str(config_path), project_root)
    
    print(f"Generating code...")
    generator = CodeGenerator(config, str(template_dir), str(output_dir))
    generator.generate_all()
    
    print("Done!")


if __name__ == '__main__':
    main()
