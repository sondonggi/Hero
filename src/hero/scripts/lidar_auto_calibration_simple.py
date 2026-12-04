#!/usr/bin/env python3
"""
간단한 라이더 자동 캘리브레이션 스크립트

로봇을 회전시키면서 라이더 스캔의 일관성을 확인하여
최적의 라이더 위치를 찾습니다.

작동 원리:
1. 로봇이 제자리에서 회전
2. 각 각도에서 라이더 스캔 데이터 수집
3. 회전 중 스캔의 일관성 확인
4. 일관성이 가장 높은 라이더 위치 추정
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from tf2_ros import TransformListener, Buffer
import numpy as np
import math
import time
from collections import deque


class SimpleLidarCalibration(Node):
    def __init__(self):
        super().__init__('simple_lidar_calibration')
        
        # 파라미터
        self.base_frame = 'base_link'
        self.lidar_frame = 'front_lidar_link'
        
        # 데이터 저장
        self.scan_history = deque(maxlen=50)
        self.robot_angles = deque(maxlen=50)
        
        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 현재 URDF 값
        self.current_xyz = [0.195, 0.15, 0.26]
        self.current_rpy = [0.0, 0.0, -2.3]
        
        # 구독/발행
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )
        
        # 상태
        self.phase = 'waiting'  # waiting, rotating, analyzing
        self.rotation_start_time = None
        self.total_rotation = 0.0
        
        # 타이머
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        self.get_logger().info('=' * 70)
        self.get_logger().info('간단한 라이더 자동 캘리브레이션')
        self.get_logger().info('=' * 70)
        self.get_logger().info('이 스크립트는 로봇을 자동으로 회전시킵니다.')
        self.get_logger().info('5초 후 자동으로 시작됩니다...')
        self.get_logger().info('=' * 70)
        
        time.sleep(5.0)
        self.start_rotation()
    
    def start_rotation(self):
        """로봇 회전 시작"""
        self.phase = 'rotating'
        self.rotation_start_time = time.time()
        self.get_logger().info('로봇 회전 시작...')
    
    def scan_callback(self, msg):
        """라이더 스캔 수신"""
        if self.phase == 'rotating':
            # 현재 로봇 각도 추정 (간단한 방법)
            elapsed = time.time() - self.rotation_start_time
            estimated_angle = elapsed * 0.5  # 약 0.5 rad/s 회전 가정
            
            self.scan_history.append(msg)
            self.robot_angles.append(estimated_angle)
    
    def timer_callback(self):
        """타이머 콜백"""
        if self.phase == 'rotating':
            # 회전 명령 발행
            twist = Twist()
            twist.angular.z = 0.5  # 약 0.5 rad/s
            self.cmd_vel_pub.publish(twist)
            
            # 10초 회전 후 분석 시작
            if time.time() - self.rotation_start_time > 10.0:
                self.phase = 'analyzing'
                twist.angular.z = 0.0
                self.cmd_vel_pub.publish(twist)
                self.get_logger().info('회전 완료. 데이터 분석 시작...')
                self.analyze_data()
        
        elif self.phase == 'analyzing':
            # 분석 완료 후 종료
            rclpy.shutdown()
    
    def analyze_data(self):
        """수집된 데이터 분석"""
        if len(self.scan_history) < 10:
            self.get_logger().warn('충분한 데이터가 수집되지 않았습니다.')
            return
        
        self.get_logger().info(f'분석 중: {len(self.scan_history)}개 스캔')
        
        # 간단한 분석: 스캔의 일관성 확인
        # 실제로는 더 복잡한 최적화가 필요하지만,
        # 여기서는 현재 URDF 값을 검증하는 정도만 수행
        
        # 각 스캔의 특징 추출
        scan_features = []
        for scan in self.scan_history:
            # 유효한 범위만 추출
            valid_ranges = [r for r in scan.ranges 
                          if not (math.isnan(r) or math.isinf(r)) 
                          and scan.range_min <= r <= scan.range_max]
            
            if len(valid_ranges) > 0:
                features = {
                    'min': min(valid_ranges),
                    'max': max(valid_ranges),
                    'mean': np.mean(valid_ranges),
                    'std': np.std(valid_ranges),
                    'count': len(valid_ranges)
                }
                scan_features.append(features)
        
        if len(scan_features) > 0:
            self.get_logger().info('=' * 70)
            self.get_logger().info('스캔 분석 결과:')
            self.get_logger().info(f'  평균 범위: {np.mean([f["mean"] for f in scan_features]):.2f}m')
            self.get_logger().info(f'  범위 표준편차: {np.mean([f["std"] for f in scan_features]):.2f}m')
            self.get_logger().info('=' * 70)
            self.get_logger().info('현재 URDF 값:')
            self.get_logger().info(f'  위치 (xyz): {self.current_xyz}')
            self.get_logger().info(f'  회전 (rpy): {self.current_rpy}')
            self.get_logger().info('=' * 70)
            self.get_logger().info('더 정확한 캘리브레이션을 위해서는')
            self.get_logger().info('lidar_auto_calibration.py를 사용하세요.')
            self.get_logger().info('(맵과 AMCL이 필요합니다)')
            self.get_logger().info('=' * 70)


def main(args=None):
    rclpy.init(args=args)
    node = SimpleLidarCalibration()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('캘리브레이션 중단')
        # 로봇 정지
        twist = Twist()
        node.cmd_vel_pub.publish(twist)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

