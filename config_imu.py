import serial
import time
import struct

# 配置目标端口
PORT = "/dev/ttyUSB0"  # 请确保这里是你的设备实际端口
OLD_BAUD = 9600        # 当前连接的波特率（默认是9600）

# 幻尔/维特智能 标准协议指令
# 协议格式：0xFF 0xAA [寄存器] [值L] [值H]
# 必须先解锁，再写入，再保存

def send_cmd(ser, cmd, description):
    print(f"正在发送: {description} ...")
    ser.write(bytearray(cmd))
    time.sleep(0.2) # 给一点反应时间

def main():
    try:
        # 1. 以当前的低波特率连接
        print(f"正在尝试以 {OLD_BAUD} 连接串口 {PORT}...")
        ser = serial.Serial(PORT, OLD_BAUD, timeout=1)
        if not ser.is_open:
            ser.open()
        print("串口已打开。")

        # 2. 发送指令修改配置
        # 解锁配置
        send_cmd(ser, [0xFF, 0xAA, 0x69, 0x88, 0xB5], "解锁寄存器")
        
        # 修改回传速率为 200Hz (0x0B = 200Hz, 0x06 = 10Hz)
        # 注意：如果不需200Hz，改成 0x07(20Hz), 0x08(50Hz), 0x09(100Hz)
        send_cmd(ser, [0xFF, 0xAA, 0x03, 0x0B, 0x00], "设置回传速率为 200Hz")
        
        # 修改波特率为 115200 (0x06 = 115200)
        # 这一步执行后，串口通讯会立刻中断，因为两边速率不匹配了
        send_cmd(ser, [0xFF, 0xAA, 0x04, 0x06, 0x00], "设置波特率为 115200")

        # 保存配置 (这一步可能因为波特率已经变了而无法确认，但必须发)
        send_cmd(ser, [0xFF, 0xAA, 0x00, 0x00, 0x00], "保存配置")

        print("指令发送完毕。")
        print("如果设置成功，IMU 现在应该已经在 115200 波特率下工作了。")
        print("请修改你的驱动代码为 115200 并重新运行。")
        
        ser.close()

    except Exception as e:
        print(f"发生错误: {e}")
        print("提示：如果报错 Permission denied，请运行 sudo chmod 777 /dev/ttyUSB0")

if __name__ == "__main__":
    main()
