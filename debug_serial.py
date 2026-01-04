import serial
import time

# 尝试用 115200 读取
PORT = '/dev/ttyUSB0'
BAUD = 115200

try:
    print(f"正在尝试以 {BAUD} 波特率连接 {PORT}...")
    ser = serial.Serial(PORT, BAUD, timeout=1)
    
    print("连接成功，开始读取 200 个字节的数据...")
    print("-" * 30)
    
    # 读取一批数据
    data = ser.read(200)
    
    if len(data) == 0:
        print("\n【结果】：没有读到任何数据！")
        print("可能原因：")
        print("1. 端口号错了（是不是在 /dev/ttyUSB1？）")
        print("2. IMU 处于睡眠模式（由于之前的配置脚本）")
    else:
        print(f"\n【结果】：读到了 {len(data)} 个字节")
        print("原始十六进制数据如下：")
        # 打印十六进制
        print(' '.join([f'{b:02X}' for b in data]))
        
        print("\n" + "-" * 30)
        # 简单分析
        if b'\x55\x51' in data or b'\x55\x52' in data or b'\x55\x53' in data:
            print("【结论】：数据正常！可以看到 55 51/52/53 包头。")
            print("问题出在 ROS 2 驱动代码的解析逻辑上。")
        else:
            print("【结论】：数据是乱码！没有看到 55 开头的包。")
            print("原因：波特率不对。IMU 可能还在 9600，或者配置成了错误的波特率。")

    ser.close()

except Exception as e:
    print(f"发生错误: {e}")
