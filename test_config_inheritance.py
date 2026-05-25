#!/usr/bin/env python3
"""
Test Configuration Inheritance
测试配置继承功能
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent / "tools"))

from codegen import RobotConfig

def test_config_inheritance():
    print("=" * 60)
    print("Testing Configuration Inheritance")
    print("=" * 60)
    
    project_root = Path(__file__).parent
    
    test_configs = [
        "config/user/hero/chassis.yaml",
        "config/user/hero/gimbal.yaml",
        "config/user/infantry/chassis.yaml",
    ]
    
    for config_path in test_configs:
        print(f"\n{'='*60}")
        print(f"Testing: {config_path}")
        print(f"{'='*60}")
        
        full_path = project_root / config_path
        
        if not full_path.exists():
            print(f"❌ Config file not found: {full_path}")
            continue
        
        try:
            config = RobotConfig(str(full_path), project_root)
            
            print(f"✅ Configuration loaded successfully!")
            print(f"  Robot Name: {config.robot_name}")
            print(f"  Version: {config.version}")
            print(f"  Components: {len(config.components)}")
            print(f"  Algorithms: {len(config.algorithms)}")
            
            if config.components:
                print(f"\n  Components:")
                for comp in config.components[:3]:
                    print(f"    - {comp.get('name')}: {comp.get('type')}")
            
            if config.algorithms:
                print(f"\n  Algorithms:")
                for algo in config.algorithms[:3]:
                    print(f"    - {algo.get('name')}: {algo.get('type')}")
            
            if config.hardware:
                print(f"\n  Hardware:")
                can_buses = config.hardware.get('can_buses', [])
                if can_buses:
                    print(f"    CAN Buses: {[bus['name'] for bus in can_buses]}")
            
            print(f"\n✅ Test passed: {config_path}")
            
        except Exception as e:
            print(f"❌ Test failed: {config_path}")
            print(f"   Error: {e}")
            import traceback
            traceback.print_exc()
    
    print(f"\n{'='*60}")
    print("All tests completed!")
    print(f"{'='*60}")

if __name__ == "__main__":
    test_config_inheritance()
