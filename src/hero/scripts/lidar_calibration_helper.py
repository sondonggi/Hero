#!/usr/bin/env python3
"""
라이더 위치 캘리브레이션 도우미 스크립트

이 스크립트는 TF 트리와 라이더 스캔 데이터를 분석하여
base_link 기준 라이더의 위치를 추정하는 데 도움을 줍니다.

사용 방법:
1. 로봇을 실행하고 라이더가 정상 작동하는지 확인
2. 이 스크립트를 실행하여 현재 TF 변환값 확인
3. 수동 측정값과 비교하여 URDF 값 조정
"""

import rclpy
from rclpy.node import Node
from tf2_ros import TransformListener, Buffer
import tf2_ros
from geometry_msgs.msg import TransformStamped
import numpy as np
from sensor_msgs.msg import LaserScan
import math


class LidarCalibrationHelper(Node):
    def __init__(self):
        super().__init__('lidar_calibration_helper')
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 라이더 프레임 이름 (URDF에 맞게 수정)
        self.lidar_frame = 'front_lidar_link'  # 또는 'rear_lidar_link'
        self.base_frame = 'base_link'
        
        # TF 변환 확인
        self.timer = self.create_timer(1.0, self.check_tf)
        
        # 라이더 스캔 구독 (선택적)
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        self.scan_received = False
        
        self.get_logger().info('라이더 캘리브레이션 도우미 시작')
        self.get_logger().info(f'확인할 프레임: {self.base_frame} -> {self.lidar_frame}')
        
    def check_tf(self):
        """TF 트리에서 base_link -> lidar_link 변환 확인"""
        try:
            transform: TransformStamped = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.lidar_frame,
                rclpy.time.Time()
            )
            
            t = transform.transform.translation
            r = transform.transform.rotation
            
            # 쿼터니언을 오일러 각으로 변환
            roll, pitch, yaw = self.quaternion_to_euler(r.x, r.y, r.z, r.w)
            
            self.get_logger().info('=' * 60)
            self.get_logger().info(f'TF 변환: {self.base_frame} -> {self.lidar_frame}')
            self.get_logger().info(f'  위치 (xyz): [{t.x:.4f}, {t.y:.4f}, {t.z:.4f}]')
            self.get_logger().info(f'  회전 (rpy): [{roll:.4f}, {pitch:.4f}, {yaw:.4f}] rad')
            self.get_logger().info(f'  회전 (rpy): [{math.degrees(roll):.2f}, {math.degrees(pitch):.2f}, {math.degrees(yaw):.2f}] deg')
            self.get_logger().info('=' * 60)
            self.get_logger().info('URDF에 적용할 값:')
            self.get_logger().info(f'  <origin rpy="{roll:.6f} {pitch:.6f} {yaw:.6f}" xyz="{t.x:.6f} {t.y:.6f} {t.z:.6f}"/>')
            self.get_logger().info('=' * 60)
            
        except Exception as e:
            self.get_logger().warn(f'TF 변환을 찾을 수 없습니다: {e}')
            self.get_logger().warn('robot_state_publisher가 실행 중인지 확인하세요.')
    
    def scan_callback(self, msg):
        """라이더 스캔 데이터 분석 (선택적)"""
        if not self.scan_received:
            self.get_logger().info('라이더 스캔 데이터 수신 확인됨')
            self.scan_received = True
            
            # 스캔 범위 확인
            valid_ranges = [r for r in msg.ranges if not (math.isnan(r) or math.isinf(r))]
            if valid_ranges:
                min_range = min(valid_ranges)
                max_range = max(valid_ranges)
                self.get_logger().info(f'스캔 범위: {min_range:.2f}m ~ {max_range:.2f}m')
    
    @staticmethod
    def quaternion_to_euler(x, y, z, w):
        """쿼터니언을 오일러 각(roll, pitch, yaw)으로 변환"""
        # Roll (x축 회전)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        
        # Pitch (y축 회전)
        sinp = 2 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)
        
        # Yaw (z축 회전)
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw


def main(args=None):
    rclpy.init(args=args)
    node = LidarCalibrationHelper()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

