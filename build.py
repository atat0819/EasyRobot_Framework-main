#!/usr/bin/env python3
"""
EasyRobot Build Script
支持选择编译A板或C板的代码
"""

import argparse
import subprocess
import sys
import os
from pathlib import Path
import shutil


class Colors:
    HEADER = '\033[95m'
    OKBLUE = '\033[94m'
    OKCYAN = '\033[96m'
    OKGREEN = '\033[92m'
    WARNING = '\033[93m'
    FAIL = '\033[91m'
    ENDC = '\033[0m'
    BOLD = '\033[1m'
    UNDERLINE = '\033[4m'


def print_info(message):
    print(f"{Colors.OKCYAN}[INFO]{Colors.ENDC} {message}")


def print_success(message):
    print(f"{Colors.OKGREEN}[SUCCESS]{Colors.ENDC} {message}")


def print_error(message):
    print(f"{Colors.FAIL}[ERROR]{Colors.ENDC} {message}")


def print_warning(message):
    print(f"{Colors.WARNING}[WARNING]{Colors.ENDC} {message}")


def run_command(cmd, cwd=None):
    """运行命令并实时输出"""
    print_info(f"Running: {' '.join(cmd)}")
    process = subprocess.Popen(
        cmd,
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        universal_newlines=True,
        encoding='utf-8',
        errors='replace'
    )
    
    for line in process.stdout:
        print(line, end='')
    
    process.wait()
    return process.returncode


def build(board, build_type, clean=False, generate_only=False, config=None):
    """构建项目"""
    project_root = Path(__file__).parent
    build_dir = project_root / "build" / f"{board.lower()}_{build_type.lower()}"
    
    if clean and build_dir.exists():
        print_info(f"Cleaning build directory: {build_dir}")
        shutil.rmtree(build_dir)
    
    build_dir.mkdir(parents=True, exist_ok=True)
    
    board_name = "A_BOARD" if board.upper() == "A" else "C_BOARD"
    
    if config is None:
        config = f"user/hero/chassis.yaml" if board.upper() == "A" else f"user/hero/gimbal.yaml"
    
    if config.startswith("user/") or config.startswith("system/"):
        config_path = project_root / "config" / config
    else:
        config_path = project_root / "config" / config
    
    if not config_path.exists():
        print_error(f"Configuration file not found: {config_path}")
        print_info(f"Available configurations:")
        user_dir = project_root / "config" / "user"
        if user_dir.exists():
            for robot_dir in user_dir.iterdir():
                if robot_dir.is_dir():
                    for cfg_file in robot_dir.glob("*.yaml"):
                        print_info(f"  - user/{robot_dir.name}/{cfg_file.name}")
        return 1
    
    print_info(f"Building for {board_name} ({build_type})")
    print_info(f"Configuration: {config}")
    print_info(f"Build directory: {build_dir}")

    if board.upper() == "A":
        toolchain_path = project_root / "BSP" / "Board_A_F427" / "cmake" / "gcc-arm-none-eabi.cmake"
        ld_file = project_root / "BSP" / "Board_A_F427" / "STM32F427XX_FLASH.ld"
    else:
        toolchain_path = project_root / "BSP" / "Board_C_F407" / "cmake" / "gcc-arm-none-eabi.cmake"
        ld_file = project_root / "BSP" / "Board_C_F407" / "STM32F407XX_FLASH.ld"

    cmake_cmd = [
        "cmake",
        "-B", str(build_dir),
        "-S", str(project_root),
        f"-DTARGET_BOARD={board_name}",
        f"-DCMAKE_BUILD_TYPE={build_type}",
        f"-DROBOT_CONFIG_FILE={config}",
        f"-DCMAKE_TOOLCHAIN_FILE={toolchain_path}",
        # f"-DCMAKE_EXE_LINKER_FLAGS=-T{str(ld_file)}",
        "-DCMAKE_EXE_LINKER_FLAGS=--specs=nosys.specs",
        "-G", "Ninja"
    ]
    
    return_code = run_command(cmake_cmd)
    if return_code != 0:
        print_error("CMake configuration failed!")
        return return_code
    
    if generate_only:
        print_success("Code generation completed!")
        return 0
    
    build_cmd = [
        "cmake",
        "--build", str(build_dir),
        "--config", build_type,
        "--parallel", "8"
    ]
    
    return_code = run_command(build_cmd)
    if return_code != 0:
        print_error("Build failed!")
        return return_code
    
    print_success(f"Build completed successfully!")
    print_info(f"Output: {build_dir / f'EasyRobot_{board.upper()}Board.elf'}")
    
    return 0


def flash(board, build_type):
    """烧录固件"""
    project_root = Path(__file__).parent
    build_dir = project_root / "build" / f"{board.lower()}_{build_type.lower()}"
    elf_file = build_dir / f"EasyRobot_{board.upper()}Board.elf"
    
    if not elf_file.exists():
        print_error(f"ELF file not found: {elf_file}")
        print_info("Please build the project first.")
        return 1
    
    print_info(f"Flashing {elf_file}...")
    
    flash_cmd = [
        "openocd",
        "-f", "interface/stlink.cfg",
        "-f", "target/stm32f4x.cfg",
        "-c", f"program {elf_file} verify reset exit"
    ]
    
    return_code = run_command(flash_cmd)
    if return_code != 0:
        print_error("Flashing failed!")
        return return_code
    
    print_success("Flashing completed successfully!")
    return 0


def main():
    parser = argparse.ArgumentParser(
        description="EasyRobot Build Script - 支持选择编译A板或C板",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  # 编译A板代码 (Debug模式)
  python build.py --board A --build-type Debug
  
  # 编译C板代码 (Release模式)
  python build.py --board C --build-type Release
  
  # 清理并重新编译A板
  python build.py --board A --clean
  
  # 仅生成代码，不编译
  python build.py --board C --generate-only
  
  # 编译并烧录C板
  python build.py --board C --flash
  
  # 使用指定配置文件编译
  python build.py --board A --config user/infantry/chassis.yaml
        """
    )
    
    parser.add_argument(
        "--board", "-b",
        type=str,
        required=True,
        choices=["A", "C", "a", "c"],
        help="选择目标板子: A (STM32F427) 或 C (STM32F407)"
    )
    
    parser.add_argument(
        "--build-type", "-t",
        type=str,
        default="Debug",
        choices=["Debug", "Release", "MinSizeRel", "RelWithDebInfo"],
        help="编译类型 (默认: Debug)"
    )
    
    parser.add_argument(
        "--clean", "-c",
        action="store_true",
        help="清理构建目录后重新编译"
    )
    
    parser.add_argument(
        "--generate-only", "-g",
        action="store_true",
        help="仅生成代码，不进行编译"
    )
    
    parser.add_argument(
        "--flash", "-f",
        action="store_true",
        help="编译后烧录到板子 (需要安装OpenOCD)"
    )
    
    parser.add_argument(
        "--config",
        type=str,
        default=None,
        help="指定配置文件路径 (例如: user/hero/chassis.yaml, user/infantry/gimbal.yaml)"
    )
    
    args = parser.parse_args()
    
    print(f"\n{Colors.HEADER}{'='*60}{Colors.ENDC}")
    print(f"{Colors.HEADER}EasyRobot Build System{Colors.ENDC}")
    print(f"{Colors.HEADER}{'='*60}{Colors.ENDC}\n")
    
    return_code = build(
        board=args.board,
        build_type=args.build_type,
        clean=args.clean,
        generate_only=args.generate_only,
        config=args.config
    )
    
    if return_code != 0:
        sys.exit(return_code)
    
    if args.flash and not args.generate_only:
        return_code = flash(args.board, args.build_type)
        sys.exit(return_code)
    
    sys.exit(0)


if __name__ == "__main__":
    main()
