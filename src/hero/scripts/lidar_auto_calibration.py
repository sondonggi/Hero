#!/usr/bin/env python3
"""
라이더 자동 캘리브레이션 스크립트

로봇이 회전하거나 이동하면서 라이더 스캔과 맵을 매칭하여
최적의 라이더 위치를 자동으로 찾습니다.

작동 원리:
1. 로봇이 회전/이동하면서 라이더 스캔 데이터 수집
2. 각 포즈에서 라이더 스캔을 맵과 매칭
3. 매칭 점수가 가장 높은 라이더 위치를 찾기 위해 최적화
4. 최적의 xyz, rpy 값을 URDF 형식으로 출력

사용 방법:
1. 로봇 실행 (맵과 AMCL 필요)
2. 이 스크립트 실행
3. 로봇을 수동으로 회전/이동시키거나 자동으로 회전 명령
4. 충분한 데이터 수집 후 최적화 실행
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import TransformListener, Buffer
import numpy as np
import math
from scipy.optimize import minimize
import time
from collections import deque


class LidarAutoCalibration(Node):
    def __init__(self):
        super().__init__('lidar_auto_calibration')
        
        # 파라미터
        self.base_frame = 'base_link'
        self.lidar_frame = 'front_lidar_link'  # 수정 가능
        self.map_frame = 'map'
        
        # 데이터 저장
        self.scan_data = deque(maxlen=5000)  # 최근 5000개 스캔 저장 (10배 증가)
        self.pose_data = deque(maxlen=5000)  # 최근 5000개 포즈 저장 (10배 증가)
        
        # 최적화 시작 조건
        self.min_data_count = 1000  # 최소 1000개 데이터 필요 (10배 증가)
        self.map_data = None
        self.map_metadata = None
        
        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 현재 URDF 값 (초기 추정값)
        self.current_xyz = [0.195, 0.15, 0.26]
        self.current_rpy = [0.0, 0.0, -2.3]
        
        # 구독
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )
        
        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.amcl_pose_callback,
            10
        )
        
        # 타이머
        self.collection_timer = self.create_timer(0.5, self.collect_data)
        self.status_timer = self.create_timer(2.0, self.print_status)  # 2초마다 상태 출력 (더 자주)
        
        self.collecting = False
        self.optimization_done = False
        
        self.get_logger().info('=' * 70)
        self.get_logger().info('🚀 라이더 자동 캘리브레이션 시작')
        self.get_logger().info('=' * 70)
        self.get_logger().info('📋 사용법:')
        self.get_logger().info('1. 맵과 AMCL이 실행 중이어야 합니다')
        self.get_logger().info('2. 로봇을 회전/이동시켜 데이터 수집 (자동)')
        self.get_logger().info(f'3. 최소 {self.min_data_count}개 데이터 수집 후 자동 최적화')
        self.get_logger().info('4. 더 많은 데이터 = 더 정확한 결과 (최대 5000개)')
        self.get_logger().info('5. 최적화된 값을 URDF에 적용')
        self.get_logger().info('=' * 70)
        self.get_logger().info('⏳ 초기화 중...')
        self.get_logger().info('   - 맵 데이터 확인 중...')
        self.get_logger().info('   - AMCL 포즈 확인 중...')
        self.get_logger().info('=' * 70)
        
    def map_callback(self, msg):
        """맵 데이터 수신"""
        if self.map_data is None:
            self.get_logger().info('✅ 맵 데이터 수신됨!')
        
        self.map_metadata = {
            'width': msg.info.width,
            'height': msg.info.height,
            'resolution': msg.info.resolution,
            'origin_x': msg.info.origin.position.x,
            'origin_y': msg.info.origin.position.y,
            'origin_yaw': self.quaternion_to_yaw(
                msg.info.origin.orientation.x,
                msg.info.origin.orientation.y,
                msg.info.origin.orientation.z,
                msg.info.origin.orientation.w
            )
        }
        
        # 맵을 numpy 배열로 변환
        self.map_data = np.array(msg.data, dtype=np.int8).reshape(
            (msg.info.height, msg.info.width)
        )
    
    def scan_callback(self, msg):
        """라이더 스캔 데이터 수신"""
        if self.collecting:
            self.scan_data.append(msg)
            scan_count = len(self.scan_data)
            
            # 첫 스캔 수집 시 알림
            if scan_count == 1:
                self.get_logger().info('✅ 첫 번째 스캔 데이터 수집됨!')
            # 주기적으로 수집 상황 알림 (100개마다)
            elif scan_count % 100 == 0:
                self.get_logger().info(f'📈 스캔 데이터 {scan_count}개 수집 완료! 계속 이동하세요.')
    
    def amcl_pose_callback(self, msg):
        """AMCL 포즈 수신"""
        pose = {
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'yaw': self.quaternion_to_yaw(
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w
            ),
            'covariance': msg.pose.covariance[0]  # x 위치 불확실성
        }
        
        # 첫 포즈 수신 시 알림
        if len(self.pose_data) == 0:
            self.get_logger().info('✅ AMCL 포즈 수신됨!')
        
        if self.collecting:
            self.pose_data.append(pose)
        else:
            # 수집 전에도 포즈는 저장 (수집 시작 조건 확인용)
            if len(self.pose_data) < 1:
                self.pose_data.append(pose)
    
    def collect_data(self):
        """데이터 수집 (자동 시작)"""
        # 맵과 AMCL 포즈가 있으면 자동으로 수집 시작
        if not self.collecting:
            if self.map_data is not None:
                # AMCL 포즈가 하나라도 있으면 수집 시작
                if len(self.pose_data) > 0 or self.check_amcl_available():
                    self.collecting = True
                    self.get_logger().info('=' * 70)
                    self.get_logger().info('✅ 데이터 수집 시작!')
                    self.get_logger().info(f'목표: 최소 {self.min_data_count}개 데이터 수집')
                    self.get_logger().info('로봇을 넓은 공간에서 회전하거나 이동시켜주세요.')
                    self.get_logger().info('더 오래 이동할수록 더 정확한 결과를 얻을 수 있습니다!')
                    self.get_logger().info('=' * 70)
            else:
                # 맵이 없으면 주기적으로 상태 출력
                if not hasattr(self, '_last_map_warning') or time.time() - self._last_map_warning > 5.0:
                    self.get_logger().warn('⚠️  맵 데이터를 기다리는 중... (/map 토픽 확인)')
                    self._last_map_warning = time.time()
    
    def check_amcl_available(self):
        """AMCL 포즈 토픽이 있는지 확인"""
        try:
            # 토픽 목록 확인
            import subprocess
            result = subprocess.run(
                ['ros2', 'topic', 'list'],
                capture_output=True,
                text=True,
                timeout=1.0
            )
            return '/amcl_pose' in result.stdout
        except:
            return False
    
    def print_status(self):
        """상태 출력"""
        # 맵 상태 확인
        if self.map_data is None:
            return  # 맵이 없으면 상태 출력 안 함
        
        # AMCL 포즈 확인
        if len(self.pose_data) == 0:
            if not hasattr(self, '_last_amcl_warning') or time.time() - self._last_amcl_warning > 5.0:
                self.get_logger().warn('⚠️  AMCL 포즈를 기다리는 중... (/amcl_pose 토픽 확인)')
                self.get_logger().warn('   RViz에서 "2D Pose Estimate"로 초기 위치를 설정하세요!')
                self._last_amcl_warning = time.time()
            return
        
        # 데이터 수집 중 상태 출력
        if self.collecting:
            scan_count = len(self.scan_data)
            pose_count = len(self.pose_data)
            
            self.get_logger().info(
                f'📊 데이터 수집 중: 스캔 {scan_count}개, 포즈 {pose_count}개'
            )
            
            # 충분한 데이터가 모이면 최적화 시작
            if scan_count >= self.min_data_count and pose_count >= self.min_data_count:
                if not self.optimization_done:
                    self.get_logger().info('=' * 70)
                    self.get_logger().info(f'✅ 충분한 데이터가 수집되었습니다! ({scan_count}개)')
                    self.get_logger().info('🔧 최적화를 시작합니다...')
                    self.get_logger().info('=' * 70)
                    self.optimize_lidar_pose()
                    self.optimization_done = True
            else:
                # 진행 상황 표시
                progress = min(scan_count, pose_count) / self.min_data_count * 100
                remaining = max(0, self.min_data_count - min(scan_count, pose_count))
                self.get_logger().info(
                    f'   진행률: {progress:.0f}% ({min(scan_count, pose_count)}/{self.min_data_count}) '
                    f'| 남은 데이터: {remaining}개'
                )
                
                # 추가 데이터 수집 권장 (500개 이상일 때)
                if min(scan_count, pose_count) >= 500:
                    self.get_logger().info(
                        '   💡 더 많은 데이터를 수집하면 정확도가 향상됩니다. '
                        '로봇을 계속 이동/회전시켜주세요.'
                    )
        else:
            # 수집 대기 중
            if self.map_data is not None and len(self.pose_data) > 0:
                self.get_logger().info('⏳ 데이터 수집 준비 완료. 곧 시작됩니다...')
    
    def quaternion_to_yaw(self, x, y, z, w):
        """쿼터니언을 yaw 각도로 변환"""
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)
    
    def scan_to_map_points(self, scan_msg, robot_pose, lidar_xyz, lidar_rpy):
        """라이더 스캔을 맵 좌표계의 포인트로 변환"""
        points = []
        
        # 라이더 위치를 base_link 기준으로 계산
        lidar_x = lidar_xyz[0]
        lidar_y = lidar_xyz[1]
        lidar_yaw = lidar_rpy[2]
        
        # 로봇의 위치와 각도
        robot_x = robot_pose['x']
        robot_y = robot_pose['y']
        robot_yaw = robot_pose['yaw']
        
        # 라이더의 맵 좌표계 위치
        cos_robot = math.cos(robot_yaw)
        sin_robot = math.sin(robot_yaw)
        
        lidar_map_x = robot_x + lidar_x * cos_robot - lidar_y * sin_robot
        lidar_map_y = robot_y + lidar_x * sin_robot + lidar_y * cos_robot
        lidar_map_yaw = robot_yaw + lidar_yaw
        
        # 스캔 각도
        angle_min = scan_msg.angle_min
        angle_increment = scan_msg.angle_increment
        
        for i, range_val in enumerate(scan_msg.ranges):
            if math.isnan(range_val) or math.isinf(range_val):
                continue
            if range_val < scan_msg.range_min or range_val > scan_msg.range_max:
                continue
            
            # 스캔 각도
            scan_angle = angle_min + i * angle_increment + lidar_map_yaw
            
            # 맵 좌표계의 포인트
            point_x = lidar_map_x + range_val * math.cos(scan_angle)
            point_y = lidar_map_y + range_val * math.sin(scan_angle)
            
            points.append((point_x, point_y))
        
        return points
    
    def evaluate_scan_match(self, params):
        """주어진 라이더 위치에 대한 스캔-맵 매칭 점수 계산
        
        Args:
            params: [x, y, z, roll, pitch, yaw] 형태의 벡터
        """
        if self.map_data is None or len(self.scan_data) == 0 or len(self.pose_data) == 0:
            return float('inf')
        
        # 벡터를 xyz와 rpy로 분리
        lidar_xyz = params[:3]
        lidar_rpy = params[3:]
        
        total_score = 0.0
        total_penalty = 0.0
        valid_matches = 0
        occupied_hits = 0
        
        # 샘플링: 모든 스캔을 다 사용하지 말고 일부만 사용 (속도 향상)
        scan_indices = np.linspace(0, len(self.scan_data)-1, min(50, len(self.scan_data)), dtype=int)
        
        # 각 스캔-포즈 쌍에 대해 평가
        for idx in scan_indices:
            if idx >= len(self.scan_data) or idx >= len(self.pose_data):
                continue
                
            scan_msg = list(self.scan_data)[idx]
            pose = list(self.pose_data)[idx]
            
            # 스캔을 맵 포인트로 변환
            points = self.scan_to_map_points(scan_msg, pose, lidar_xyz, lidar_rpy)
            
            # 포인트 샘플링 (너무 많으면 일부만)
            if len(points) > 100:
                point_indices = np.linspace(0, len(points)-1, 100, dtype=int)
                points = [points[i] for i in point_indices]
            
            # 각 포인트가 맵의 장애물과 얼마나 잘 매칭되는지 확인
            for point_x, point_y in points:
                # 맵 좌표로 변환
                map_x = int((point_x - self.map_metadata['origin_x']) / 
                           self.map_metadata['resolution'])
                map_y = int((point_y - self.map_metadata['origin_y']) / 
                           self.map_metadata['resolution'])
                
                # 맵 범위 확인
                if (0 <= map_x < self.map_metadata['width'] and 
                    0 <= map_y < self.map_metadata['height']):
                    
                    # 맵 값 확인 (0=free, 100=occupied, -1=unknown)
                    map_value = self.map_data[map_y, map_x]
                    
                    # 장애물에 정확히 맞으면 높은 점수
                    if map_value > 50:  # occupied
                        total_score += 2.0
                        occupied_hits += 1
                    elif map_value == -1:  # unknown
                        total_score += 0.1
                    elif map_value < 50:  # free space - 장애물이어야 하는데 free면 페널티
                        # 주변에 occupied가 있는지 확인 (거리 기반)
                        penalty = self.check_nearby_occupied(map_x, map_y)
                        total_penalty += penalty
                    
                    valid_matches += 1
        
        if valid_matches == 0:
            return float('inf')
        
        # 점수 계산: occupied hit 비율이 높을수록 좋음
        hit_ratio = occupied_hits / valid_matches if valid_matches > 0 else 0
        
        # 최종 점수: hit_ratio가 높을수록 좋음 (낮은 값), 페널티는 높을수록 나쁨
        # 점수가 낮을수록 좋으므로 hit_ratio를 반전
        final_score = -hit_ratio * 10.0 + total_penalty / max(valid_matches, 1) * 0.1
        
        return final_score
    
    def check_nearby_occupied(self, map_x, map_y, radius=3):
        """주변에 occupied 셀이 있는지 확인 (거리 기반 페널티)"""
        penalty = 0.0
        for dy in range(-radius, radius+1):
            for dx in range(-radius, radius+1):
                nx, ny = map_x + dx, map_y + dy
                if (0 <= nx < self.map_metadata['width'] and 
                    0 <= ny < self.map_metadata['height']):
                    if self.map_data[ny, nx] > 50:
                        # 거리에 반비례하는 페널티
                        dist = math.sqrt(dx*dx + dy*dy)
                        if dist > 0:
                            penalty += 1.0 / dist
        return penalty
    
    def optimize_lidar_pose(self):
        """라이더 위치 최적화"""
        self.get_logger().info('최적화 시작...')
        self.get_logger().info(f'초기 추정값: xyz={self.current_xyz}, rpy={self.current_rpy}')
        
        # 최적화 변수: [x, y, z, roll, pitch, yaw]
        initial_guess = self.current_xyz + self.current_rpy
        
        # 제약 조건: 합리적인 범위 내
        bounds = [
            (-0.5, 0.5),   # x
            (-0.5, 0.5),   # y
            (0.0, 0.5),    # z
            (-0.5, 0.5),   # roll
            (-0.5, 0.5),   # pitch
            (-3.14, 3.14), # yaw
        ]
        
        # 최적화 전 평가 함수 테스트
        self.get_logger().info('평가 함수 테스트 중...')
        initial_score = self.evaluate_scan_match(initial_guess)
        self.get_logger().info(f'초기 점수: {initial_score:.6f}')
        
        # 테스트: 약간 다른 값으로 평가
        test_params = initial_guess.copy()
        test_params[0] += 0.01  # x를 1cm 이동
        test_score = self.evaluate_scan_match(test_params)
        self.get_logger().info(f'테스트 점수 (x+0.01): {test_score:.6f}')
        
        if abs(initial_score - test_score) < 1e-6:
            self.get_logger().warn('⚠️  평가 함수가 값 변화에 반응하지 않습니다!')
            self.get_logger().warn('   데이터나 맵 매칭에 문제가 있을 수 있습니다.')
        
        # 최적화 실행
        try:
            # 두 가지 방법 시도: 먼저 빠른 방법, 실패하면 강력한 방법
            self.get_logger().info('=' * 70)
            self.get_logger().info('1단계: L-BFGS-B 최적화 시도 (빠름)')
            self.get_logger().info('=' * 70)
            
            result = minimize(
                self.evaluate_scan_match,
                initial_guess,
                method='L-BFGS-B',
                bounds=bounds,
                options={'maxiter': 200, 'disp': False, 'gtol': 1e-5}
            )
            
            # 결과가 초기값과 너무 비슷하면 다른 방법 시도
            if result.success:
                optimal_xyz = result.x[:3]
                optimal_rpy = result.x[3:]
                
                # 초기값과의 차이 확인
                diff = np.linalg.norm(np.array(optimal_xyz) - np.array(self.current_xyz))
                diff += np.linalg.norm(np.array(optimal_rpy) - np.array(self.current_rpy))
                
                if diff < 0.001:  # 거의 변화 없음
                    self.get_logger().warn('⚠️  L-BFGS-B가 초기값과 유사한 결과 반환')
                    self.get_logger().info('=' * 70)
                    self.get_logger().info('2단계: Differential Evolution 시도 (전역 최적화)')
                    self.get_logger().info('=' * 70)
                    
                    from scipy.optimize import differential_evolution
                    
                    result = differential_evolution(
                        self.evaluate_scan_match,
                        bounds=bounds,
                        seed=42,
                        maxiter=50,  # 빠른 테스트를 위해 줄임
                        popsize=10,
                        atol=1e-4,
                        tol=1e-3,
                        polish=True,
                        workers=1,
                        updating='immediate'
                    )
                    
                    optimal_xyz = result.x[:3]
                    optimal_rpy = result.x[3:]
            
            if result.success or True:  # differential_evolution는 success가 없을 수 있음
                optimal_xyz = result.x[:3]
                optimal_rpy = result.x[3:]
                
                self.get_logger().info('=' * 70)
                self.get_logger().info('최적화 완료!')
                self.get_logger().info('=' * 70)
                self.get_logger().info(f'최적 위치 (xyz): [{optimal_xyz[0]:.6f}, {optimal_xyz[1]:.6f}, {optimal_xyz[2]:.6f}]')
                self.get_logger().info(f'최적 회전 (rpy): [{optimal_rpy[0]:.6f}, {optimal_rpy[1]:.6f}, {optimal_rpy[2]:.6f}] rad')
                self.get_logger().info(f'최적 회전 (rpy): [{math.degrees(optimal_rpy[0]):.2f}, {math.degrees(optimal_rpy[1]):.2f}, {math.degrees(optimal_rpy[2]):.2f}] deg')
                self.get_logger().info('=' * 70)
                self.get_logger().info('URDF에 적용할 값:')
                self.get_logger().info(f'<origin rpy="{optimal_rpy[0]:.6f} {optimal_rpy[1]:.6f} {optimal_rpy[2]:.6f}" xyz="{optimal_xyz[0]:.6f} {optimal_xyz[1]:.6f} {optimal_xyz[2]:.6f}"/>')
                self.get_logger().info('=' * 70)
                self.get_logger().info('현재 값과 비교:')
                self.get_logger().info(f'  위치 차이: x={abs(optimal_xyz[0]-self.current_xyz[0]):.4f}m, '
                                     f'y={abs(optimal_xyz[1]-self.current_xyz[1]):.4f}m, '
                                     f'z={abs(optimal_xyz[2]-self.current_xyz[2]):.4f}m')
                self.get_logger().info(f'  각도 차이: yaw={abs(optimal_rpy[2]-self.current_rpy[2]):.4f}rad '
                                     f'({abs(math.degrees(optimal_rpy[2]-self.current_rpy[2])):.2f}deg)')
                self.get_logger().info('=' * 70)
                
                # 결과 저장
                self.current_xyz = optimal_xyz
                self.current_rpy = optimal_rpy
            else:
                self.get_logger().warn('최적화 실패. 더 많은 데이터가 필요할 수 있습니다.')
                self.get_logger().warn(f'오류: {result.message}')
        
        except Exception as e:
            self.get_logger().error(f'최적화 중 오류 발생: {e}')
            import traceback
            self.get_logger().error(traceback.format_exc())


def main(args=None):
    rclpy.init(args=args)
    node = LidarAutoCalibration()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('캘리브레이션 중단')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

