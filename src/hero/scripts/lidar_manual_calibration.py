#!/usr/bin/env python3
"""
라이더 수동 캘리브레이션 가이드 스크립트

이 스크립트는 수동 측정을 통해 라이더 위치를 캘리브레이션하는 과정을 안내합니다.

필요한 도구:
- 줄자 또는 레이저 거리 측정기
- 각도기 또는 수준기
- 또는 CAD 도면
"""

import math


def print_calibration_guide():
    """캘리브레이션 가이드 출력"""
    print("=" * 70)
    print("라이더 위치 캘리브레이션 가이드")
    print("=" * 70)
    print()
    print("1. 좌표계 정의:")
    print("   - base_link 원점: 로봇의 중심 (보통 바퀴 중심)")
    print("   - X축: 로봇 전진 방향 (앞)")
    print("   - Y축: 로봇 좌측 방향")
    print("   - Z축: 위쪽 방향")
    print()
    print("2. 측정 항목:")
    print("   a) 라이더가 base_link 원점에서 얼마나 앞/뒤에 있는가? (X)")
    print("   b) 라이더가 base_link 원점에서 얼마나 좌/우에 있는가? (Y)")
    print("   c) 라이더가 base_link 원점에서 얼마나 위/아래에 있는가? (Z)")
    print("   d) 라이더가 회전되어 있는가? (roll, pitch, yaw)")
    print()
    print("3. 측정 방법:")
    print("   - 줄자로 base_link 원점에서 라이더 중심까지 거리 측정")
    print("   - 각도기로 라이더의 회전 각도 측정")
    print("   - 또는 CAD 도면에서 직접 좌표 확인")
    print()
    print("4. URDF 적용:")
    print("   측정한 값을 다음 형식으로 URDF에 입력:")
    print("   <origin rpy=\"roll pitch yaw\" xyz=\"x y z\"/>")
    print()
    print("=" * 70)


def calculate_from_measurements():
    """측정값을 입력받아 URDF 형식으로 변환"""
    print("\n측정값 입력 (미터 단위, 각도는 라디안)")
    print("값을 모르면 Enter를 눌러 건너뛰세요\n")
    
    try:
        x = input("X 위치 (base_link 앞/뒤, 앞이 +): ").strip()
        y = input("Y 위치 (base_link 좌/우, 좌가 +): ").strip()
        z = input("Z 위치 (base_link 위/아래, 위가 +): ").strip()
        
        roll = input("Roll (X축 회전, 라디안): ").strip()
        pitch = input("Pitch (Y축 회전, 라디안): ").strip()
        yaw = input("Yaw (Z축 회전, 라디안): ").strip()
        
        # 기본값 처리
        x = float(x) if x else 0.0
        y = float(y) if y else 0.0
        z = float(z) if z else 0.0
        roll = float(roll) if roll else 0.0
        pitch = float(pitch) if pitch else 0.0
        yaw = float(yaw) if yaw else 0.0
        
        print("\n" + "=" * 70)
        print("URDF에 적용할 코드:")
        print("=" * 70)
        print(f'<origin rpy="{roll:.6f} {pitch:.6f} {yaw:.6f}" xyz="{x:.6f} {y:.6f} {z:.6f}"/>')
        print("=" * 70)
        
        # 각도 변환 옵션
        print("\n각도를 도(degree)로 변환:")
        print(f"Roll: {math.degrees(roll):.2f}°")
        print(f"Pitch: {math.degrees(pitch):.2f}°")
        print(f"Yaw: {math.degrees(yaw):.2f}°")
        
    except ValueError:
        print("잘못된 입력입니다. 숫자만 입력하세요.")


def degree_to_radian():
    """도(degree)를 라디안으로 변환"""
    print("\n각도 변환기 (도 -> 라디안)")
    print("=" * 70)
    
    try:
        deg = float(input("각도 (도): "))
        rad = math.radians(deg)
        print(f"\n{deg}° = {rad:.6f} rad")
        print(f"URDF에서 사용: {rad:.6f}")
    except ValueError:
        print("잘못된 입력입니다.")


def main():
    """메인 메뉴"""
    while True:
        print("\n" + "=" * 70)
        print("라이더 캘리브레이션 도우미")
        print("=" * 70)
        print("1. 캘리브레이션 가이드 보기")
        print("2. 측정값을 URDF 형식으로 변환")
        print("3. 각도 변환 (도 -> 라디안)")
        print("4. 종료")
        print("=" * 70)
        
        choice = input("\n선택 (1-4): ").strip()
        
        if choice == '1':
            print_calibration_guide()
        elif choice == '2':
            calculate_from_measurements()
        elif choice == '3':
            degree_to_radian()
        elif choice == '4':
            print("종료합니다.")
            break
        else:
            print("잘못된 선택입니다.")


if __name__ == '__main__':
    main()

