import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial
import threading
import time
import math
import sys

class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')

        # =========================
        # 1. Cấu hình cơ bản
        # =========================
        self.port = '/dev/ttyUSB0'      # Đổi thành /dev/ttyACM0 nếu cần
        self.baudrate = 115200
        self.state_topic = '/joint_states'

        self.joint_names = [
            'joint_link1', 'joint_link2', 'joint_link3',
            'joint_link4', 'joint_link5', 'joint_link6'
        ]

        # =========================
        # CẤU HÌNH ĐẢO CHIỀU KHỚP TỰ ĐỘNG
        # =========================
        # Đã sửa tận gốc trong URDF nên để trống mảng này.
        self.invert_indices = []

        # Chống tràn queue STM32
        self.send_interval = 0.1
        self.last_send_time = 0.0

        # Chống spam
        self.min_delta_deg = 0.5
        self.last_sent_deg = None

        self.running = True
        self.mode = None
        self.mode_lock = threading.Lock()   # Đồng bộ truy cập mode

        # =========================
        # 2. Mở cổng serial
        # =========================
        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=0.05)
            self.ser.reset_input_buffer()
            self.ser.reset_output_buffer()
            time.sleep(0.1)
            self.get_logger().info(f"Đã kết nối STM32 qua {self.port}")
        except Exception as e:
            self.get_logger().error(f"Không mở được cổng serial: {e}")
            raise SystemExit(1)

        # =========================
        # 3. Tạo subscriber + publisher
        # =========================
        self.subscription = self.create_subscription(
            JointState,
            self.state_topic,
            self.command_callback,
            10
        )

        self.publisher_ = self.create_publisher(JointState, self.state_topic, 10)

        # =========================
        # 4. Thread đọc serial (Mode 2)
        # =========================
        self.read_thread = threading.Thread(target=self.read_serial_loop, daemon=True)
        self.read_thread.start()

        # =========================
        # 5. Thread điều khiển mode bằng bàn phím
        # =========================
        self.control_thread = threading.Thread(target=self.control_loop, daemon=True)
        self.control_thread.start()

    def print_menu(self):
        print("\n" + "=" * 55)
        print(" GIAO TIẾP ROS 2 <---> STM32 (6 BẬC TỰ DO)")
        print("=" * 55)
        print("1  : Mode 1  | Kéo RViz -> Động cơ thật quay")
        print("2  : Mode 2  | Động cơ thật quay -> RViz múa theo")
        print("m  : Hiện menu chọn lại mode")
        print("q  : Thoát chương trình")
        print("Lưu ý: Ở Mode 2 có thể gõ trực tiếp lệnh (Vd: H, F 0 0...)")
        print("Có thể ghép nhiều lệnh bằng dấu +, ví dụ: F 20 20 + F -20 -20")
        print("=" * 55)

    def control_loop(self):
        """Thread riêng chuyên xử lý nhập phím"""
        self.print_menu()
        while self.running:
            try:
                cmd = input("\n[1/2/m/q hoặc gõ lệnh F/I/T/H/M/L...] > ").strip()
                if not cmd:
                    continue

                if cmd == '1':
                    with self.mode_lock:
                        self.mode = 1
                    self.last_sent_deg = None
                    self.get_logger().info("Đã chuyển sang MODE 1: RViz -> STM32")

                elif cmd == '2':
                    with self.mode_lock:
                        self.mode = 2
                    self.get_logger().info("Đã chuyển sang MODE 2: STM32 -> RViz")

                elif cmd == 'm':
                    self.print_menu()

                elif cmd == 'q':
                    self.get_logger().info("Đang thoát chương trình...")
                    self.running = False
                    break

                else:
                    self.send_multiple_commands(cmd)

            except Exception as e:
                self.get_logger().warn(f"Lỗi trong control_loop: {e}")
                time.sleep(0.1)

    def send_multiple_commands(self, raw_cmd):
        """Tách chuỗi lệnh theo dấu '+', gửi từng lệnh xuống STM32"""
        parts = [part.strip() for part in raw_cmd.split('+')]
        if len(parts) == 1:
            self.send_one_command(parts[0])
            return

        for part in parts:
            if part:
                self.send_one_command(part)
                time.sleep(0.05)

    def send_one_command(self, cmd):
        """Gửi một lệnh đơn xuống STM32"""
        if not self.ser or not self.ser.is_open:
            self.get_logger().error("Serial chưa sẵn sàng, không thể gửi lệnh")
            return

        if not cmd.endswith('\n'):
            cmd += '\n'

        try:
            self.ser.write(cmd.encode('utf-8'))
            self.get_logger().info(f"Đã bắn lệnh xuống mạch: {cmd.strip()}")
        except Exception as e:
            self.get_logger().error(f"Lỗi khi gửi lệnh '{cmd.strip()}': {e}")

    def command_callback(self, msg):
        """Mode 1: Lấy góc từ GUI, đẩy xuống STM32"""
        with self.mode_lock:
            if self.mode != 1:
                return

        now = time.time()
        if now - self.last_send_time < self.send_interval:
            return

        try:
            positions_rad = []
            for name in self.joint_names:
                index = msg.name.index(name)
                positions_rad.append(msg.position[index])

            positions_deg = [math.degrees(rad) for rad in positions_rad]

            for idx in self.invert_indices:
                positions_deg[idx] = -positions_deg[idx]

            if self.last_sent_deg is not None:
                max_diff = max(abs(a - b) for a, b in zip(positions_deg, self.last_sent_deg))
                if max_diff < self.min_delta_deg:
                    return

            cmd = (
                f"F {positions_deg[0]:.2f} {positions_deg[1]:.2f} {positions_deg[2]:.2f} "
                f"{positions_deg[3]:.2f} {positions_deg[4]:.2f} {positions_deg[5]:.2f}\n"
            )

            if self.ser and self.ser.is_open:
                self.ser.write(cmd.encode('utf-8'))
                self.last_send_time = now
                self.last_sent_deg = positions_deg
            else:
                self.get_logger().error("Serial không sẵn sàng")

        except ValueError:
            return
        except Exception as e:
            self.get_logger().warn(f"Lỗi gửi serial: {e}")

    def read_serial_loop(self):
        """Mode 2: Đọc 'S,...' từ STM32 và đẩy lên RViz"""
        joint_state = JointState()
        joint_state.name = self.joint_names

        while rclpy.ok() and self.running:
            try:
                with self.mode_lock:
                    mode = self.mode
                if mode != 2:
                    time.sleep(0.05)
                    continue

                if self.ser.in_waiting > 0:
                    line = self.ser.readline().decode('utf-8', errors='ignore').strip()

                    if line.startswith('S,'):
                        parts = line.split(',')
                        if len(parts) == 7:
                            angles_deg = [float(x) for x in parts[1:7]]

                            for idx in self.invert_indices:
                                angles_deg[idx] = -angles_deg[idx]

                            angles_rad = [math.radians(x) for x in angles_deg]

                            joint_state.header.stamp = self.get_clock().now().to_msg()
                            joint_state.position = angles_rad
                            self.publisher_.publish(joint_state)
                        else:
                            # TÍNH NĂNG MỚI: Báo lỗi nếu mạch gửi thiếu/thừa góc
                            self.get_logger().warn(f"!!! CẢNH BÁO FORMAT: Chuỗi S có {len(parts)} phần (yêu cầu 7). Nội dung: {line}")

                    elif line:
                        sys.stdout.write(f"\n[STM32 TRẢ VỀ] {line}\n")
                        sys.stdout.write("[1/2/m/q hoặc gõ lệnh F/I/T/H/M/L...] > ")
                        sys.stdout.flush()

                time.sleep(0.01)

            except Exception as e:
                self.get_logger().warn(f"Lỗi trong read_serial_loop: {e}")
                time.sleep(0.01)

    def destroy_node(self):
        self.running = False
        try:
            if hasattr(self, 'control_thread') and self.control_thread.is_alive():
                pass
        except Exception:
            pass

        try:
            if self.ser.is_open:
                self.ser.close()
        except Exception:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()

    try:
        while rclpy.ok() and node.running:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().info("Đang tắt serial bridge...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()