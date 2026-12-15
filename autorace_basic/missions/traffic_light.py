import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.lifecycle import LifecycleNode
from rclpy.lifecycle import State, TransitionCallbackReturn
from std_msgs.msg import String, Float32
from sensor_msgs.msg import CompressedImage
from cv_bridge import CvBridge

import numpy as np
import cv2

class TrafficLight(LifecycleNode):
    def __init__(self):
        super().__init__('traffic_light')
        self.get_logger().info('Lifecycle node created.')
        self.activate = False

    def on_configure(self, state: State):
        self.get_logger().info('Configuring...')
        self.sensor_qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, 
            history=HistoryPolicy.KEEP_LAST, 
            depth=10, 
            durability=DurabilityPolicy.VOLATILE
        )

        self.topic_qos_profile = QoSProfile(depth=10)

        # 필요한 토픽을 골라서 활성화
        # self.mission_state_publisher = self.create_lifecycle_publisher(String, '/mission_state', self.topic_qos_profile)
        # self.line_motor_publisher = self.create_lifecycle_publisher(String, '/line_motor_state', self.topic_qos_profile)
        # self.direction_publisher = self.create_lifecycle_publisher(String, '/direction', self.topic_qos_profile)
        self.wing_publisher = self.create_lifecycle_publisher(Float32, '/xl330/command', self.topic_qos_profile)

        self.CompressedImage = self.create_subscription(CompressedImage, '/csi_camera1/compressed', self.greenlight_ready, self.sensor_qos_profile)
        self.get_logger().info("real node mode")
        
        # 초록불 hsv 범위
        self.green_lower = np.array([0, 0, 0])
        self.green_upper = np.array([180, 255, 255])
        
        self.cv_bridge = CvBridge()
        
        self.get_logger().info('Configuring Complete')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State):
        self.get_logger().info('Activating...')
        self.activate = True
        self.mission_state_publisher.on_activate(state)
        self.line_motor_publisher.on_activate(state)
        self.wing_publisher.on_activate(state)

        msg = Float32()
        msg.data = np.pi / 2
        self.wing_publisher.publish(msg)
        
        self.get_logger().info('Activating Complete')
        return super().on_activate(state)

    def on_deactivate(self, state: State):
        self.get_logger().info('Deactivating...')
        self.activate = False
        self.mission_state_publisher.on_deactivate(state)
        self.line_motor_publisher.on_deactivate(state)
        cv2.destroyAllWindows()
        
        self.get_logger().info('Deactivating Complete')
        return super().on_deactivate(state)
        
    def on_cleanup(self, state: State):
        self.get_logger().info('CleanUp...')
        
        self.destroy_publisher(self.mission_state_publisher)
        self.destroy_publisher(self.line_motor_publisher)
        
        self.get_logger().info('CleanUp Complete')
        return super().on_cleanup(state)
    
    def on_shutdown(self, state: State):
        self.get_logger().info('Shutdowning...')
        self.activate = False
        
        self.destroy_publisher(self.mission_state_publisher)
        self.destroy_publisher(self.line_motor_publisher)
        
        cv2.destroyAllWindows()
        self.get_logger().info('Shutdowning Complete')
        return super().on_shutdown(state)
    
    def greenlight_ready(self, img):
        if self.activate == True:
            src = self.cv_bridge.compressed_imgmsg_to_cv2(img, "bgr8")
            ###################################################
            # 신호등을 감지 할 수 있는 코드 만들기                 # 
            # tip : 실제 대회장에서 초록색 영역은 매우 작게 잡히고   #
            # 노이즈가 많으므로 대처할 수 있는 방법 생각해보기       #
            ###################################################
            
            if "미션 완료 조건 충속 시":
                # 코드 반복 종료
                self.activate = False
                self.get_logger().info("green light detect!")
                cv2.destroyAllWindows()

            cv2.imshow('src', src)

            # q누르면 노드 종료
            if cv2.waitKey(1) & 0xFF == ord('q'):
                cv2.destroyAllWindows()
                self.activate = False
                self.destroy_node()
                rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = TrafficLight()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Keyboard Interrupt (SIGINT)')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
