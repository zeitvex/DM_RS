import time
import sys
import math
import argparse
from robstride_driver import RobStrideDriver

def main():
    # 创建参数解析器
    parser = argparse.ArgumentParser(description='RobStride 电机交互测试工具')
    parser.add_argument('port', help='串口号 (例如 COM3)')
    parser.add_argument('--id', type=int, default=127, help='电机 ID (默认 127)')
    parser.add_argument('--model', type=str, default='rs-06', help='电机型号 (默认 rs-06)')
    parser.add_argument('--mode', type=str, choices=['sine', 'step', 'damp'], default='sine', 
                        help='测试模式: sine (正弦波), step (阶跃), damp (阻尼)')
    parser.add_argument('--amp', type=float, default=1.0, help='正弦波幅度 (rad) 或 阶跃幅度')
    parser.add_argument('--freq', type=float, default=0.5, help='正弦波频率 (Hz)')
    parser.add_argument('--kp', type=float, default=20.0, help='位置增益 Kp')
    parser.add_argument('--kd', type=float, default=1.0, help='速度增益 Kd')
    parser.add_argument('--debug', action='store_true', help='开启调试输出')

    args = parser.parse_args()

    print(f"========================================")
    print(f" RobStride 电机测试工具")
    print(f"========================================")
    print(f" 端口: {args.port}")
    print(f" 电机 ID: {args.id}")
    print(f" 型号: {args.model}")
    print(f" 模式: {args.mode}")
    print(f" 参数: Amp={args.amp}, Freq={args.freq}, Kp={args.kp}, Kd={args.kd}")
    print(f"========================================")

    driver = RobStrideDriver(args.port, debug=args.debug)
    
    try:
        driver.connect()
        
        # 添加电机
        motor_name = "test_motor"
        driver.add_motor(motor_name, args.id, args.model)
        
        # 设置零点? (可选，视情况而定，这里暂时不设，防止突然跳变)
        # driver.set_zero_position(motor_name)
        
        print(f"正在使能电机 ID {args.id}...")
        driver.enable(motor_name)
        time.sleep(1)
        
        print("开始运动控制 (按 Ctrl+C 停止)...")
        start_time = time.time()
        
        while True:
            t = time.time() - start_time
            
            target_pos = 0.0
            target_vel = 0.0
            kp = args.kp
            kd = args.kd
            torque_ff = 0.0
            
            if args.mode == 'sine':
                # 正弦波位置控制
                target_pos = args.amp * math.sin(2 * math.pi * args.freq * t)
                target_vel = args.amp * 2 * math.pi * args.freq * math.cos(2 * math.pi * args.freq * t)
                
            elif args.mode == 'step':
                # 阶跃信号 (每 2 秒切换一次方向)
                if (int(t / 2.0) % 2) == 0:
                    target_pos = args.amp
                else:
                    target_pos = -args.amp
                target_vel = 0.0
                
            elif args.mode == 'damp':
                # 纯阻尼模式 (零力矩，只有 Kd 生效，手掰电机有阻力)
                target_pos = 0.0
                target_vel = 0.0
                kp = 0.0
                kd = args.kd # 使用设定的 Kd 作为阻尼
                
            # 发送控制指令
            driver.control_mit(motor_name, target_pos, target_vel, kp, kd, torque_ff)
            
            # 处理反馈
            driver.process_messages()
            motor = driver.motors[motor_name]
            
            # 打印状态 (覆盖同一行)
            print(f"\r[{t:6.2f}s] Ref: {target_pos:6.3f} | Pos: {motor.state.position:6.3f} | Vel: {motor.state.velocity:6.3f} | Trq: {motor.state.torque:6.3f} | Temp: {motor.state.temperature:4.1f}C", end="")
            
            time.sleep(0.01)
            
    except KeyboardInterrupt:
        print("\n\n正在停止...")
        # 安全退出序列
        driver.control_mit(motor_name, 0, 0, 0, 0, 0) # 零力矩
        time.sleep(0.1)
        driver.disable(motor_name)
        print("电机已失能")
        
    except Exception as e:
        print(f"\n发生错误: {e}")
        import traceback
        traceback.print_exc()
        
    finally:
        driver.disconnect()

if __name__ == "__main__":
    main()
