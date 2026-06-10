#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class PenTracker(Node):
    def __init__(self):
        super().__init__('pen_tracker')
        
        # 1. Tạo Topic để phát dữ liệu nét vẽ lên RViz
        self.publisher_ = self.create_publisher(Marker, 'pen_trail', 10)
        
        # 2. Khởi tạo bộ lắng nghe TF (để theo dõi tọa độ pen_tip)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 3. Cấu hình nét bút (Marker)
        self.marker = Marker()
        self.marker.header.frame_id = "base_link" # Chuẩn tham chiếu
        self.marker.type = Marker.LINE_STRIP      # Loại hình: Kẻ đường nối tiếp
        self.marker.action = Marker.ADD
        
        # Độ dày của nét bút (mét)
        self.marker.scale.x = 0.005 
        
        # Màu sắc (R, G, B, Alpha). Ở đây tôi để màu Đỏ
        self.marker.color.r = 1.0
        self.marker.color.g = 0.0
        self.marker.color.b = 0.0
        self.marker.color.a = 1.0 # 1.0 là nét vẽ đặc, không trong suốt
        
        # 4. Tạo bộ định thời, cứ 0.1s (10Hz) cập nhật điểm mới 1 lần
        self.timer = self.create_timer(0.1, self.on_timer)

    def on_timer(self):
        try:
            # Dò tìm vị trí hiện tại của pen_tip so với base_link
            t = self.tf_buffer.lookup_transform('base_link', 'pen_tip', rclpy.time.Time())
            
            # Trích xuất X, Y, Z
            p = Point()
            p.x = t.transform.translation.x
            p.y = t.transform.translation.y
            p.z = t.transform.translation.z
            
            # Thêm điểm vừa tìm được vào danh sách nét vẽ
            self.marker.points.append(p)
            
            # Gắn timestamp và Publish lên RViz
            self.marker.header.stamp = self.get_clock().now().to_msg()
            self.publisher_.publish(self.marker)
            
        except TransformException as ex:
            # Bỏ qua lỗi nếu hệ thống chưa kịp load TF
            pass

def main(args=None):
    rclpy.init(args=args)
    node = PenTracker()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()