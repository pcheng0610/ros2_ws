import serial
import time

PORT = "/dev/ttyUSB0"

def send_cmd(ser, cmd, delay=0.2):
    ser.write(bytearray(cmd))
    time.sleep(delay)

def main():
    print("--- 开始配置 IMU ---")
    
    # -----------------------------------------------------
    # 第一阶段：用 9600 连接，设置回传速率并保存
    # -----------------------------------------------------
    try:
        print("1. 尝试 9600 连接...")
        ser = serial.Serial(PORT, 9600, timeout=1)
        
        # 解锁
        send_cmd(ser, [0xFF, 0xAA, 0x69, 0x88, 0xB5])
        print("-> 已发送解锁")
        
        # 设置回传速率 200Hz
        send_cmd(ser, [0xFF, 0xAA, 0x03, 0x0B, 0x00])
        print("-> 已发送速率 200Hz")
        
        # 【关键】先保存一次！确保回传速率被记住
        send_cmd(ser, [0xFF, 0xAA, 0x00, 0x00, 0x00], delay=1.0)
        print("-> 已在 9600 下保存配置")
        
        # 修改波特率为 115200
        send_cmd(ser, [0xFF, 0xAA, 0x04, 0x06, 0x00])
        print("-> 已发送波特率修改指令 (115200)")
        
        ser.close()
        print("-> 断开 9600 连接")
        
    except Exception as e:
        print(f"9600 阶段出错: {e}")

    time.sleep(1) # 等待设备切换

    # -----------------------------------------------------
    # 第二阶段：用 115200 连接，再次保存
    # -----------------------------------------------------
    try:
        print("2. 尝试 115200 连接...")
        ser = serial.Serial(PORT, 115200, timeout=1)
        
        # 再次解锁 (防止重启后锁定)
        send_cmd(ser, [0xFF, 0xAA, 0x69, 0x88, 0xB5])
        
        # 【关键】在新波特率下发送保存指令！
        send_cmd(ser, [0xFF, 0xAA, 0x00, 0x00, 0x00], delay=1.0)
        print("-> 已在 115200 下保存配置 (成功!)")
        
        # 简单验证
        print("-> 正在监听数据验证...")
        data = ser.read(100)
        if len(data) > 0:
            print(f"-> 读到了 {len(data)} 字节，配置成功！")
        else:
            print("-> 警告：连接上了但没读到数据，请手动复位。")
            
        ser.close()
        
    except Exception as e:
        print(f"115200 阶段出错 (如果这里报错，说明波特率修改失败，设备可能还在 9600): {e}")

if __name__ == "__main__":
    main()
