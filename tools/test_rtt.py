import socket
import time

# Cortex-Debug 映射的 TCP 端口
HOST = '127.0.0.1'
PORT = 60002

def test_rtt_stream():
    print(f"[*] 准备连接到 RTT 数据流端口 {HOST}:{PORT}...")
    
    while True:
        try:
            # 创建 TCP Socket
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(3.0)  # 设置超时，防止死等
                s.connect((HOST, PORT))
                print("[+] 连接成功！正在监听数据...\n")
                
                # 消除超时限制，开始持续接收
                s.settimeout(None) 
                
                while True:
                    data = s.recv(1024)
                    if not data:
                        print("[-] 连接已断开 (调试可能已停止)。")
                        break
                    
                    # 将收到的字节流转为大写的十六进制字符串，方便肉眼寻找 A5 5A
                    hex_data = " ".join([f"{b:02X}" for b in data])
                    print(f"收到 {len(data):03d} 字节: {hex_data}")
                    
        except ConnectionRefusedError:
            print("[-] 连接被拒绝。请确认：")
            print("    1. VS Code 已经按下 F5 启动调试")
            print("    2. 单片机程序正在全速运行 (没有卡在断点处)")
            print("[*] 3秒后自动重试...\n")
            time.sleep(3)
        except KeyboardInterrupt:
            print("\n[*] 用户手动停止测试，退出程序。")
            break
        except Exception as e:
            print(f"[-] 发生意外错误: {e}")
            time.sleep(2)

if __name__ == "__main__":
    test_rtt_stream()