#!/usr/bin/env python3
"""키보드 수동 조종. turtlebot3 teleop의 burger 선속도 상한 0.22 m/s를 1.0 m/s로 올린다.

  python3 src/hero/scripts/teleop_keyboard.py
  w/x : 선속도 ±0.05 m/s (최대 1.0)
  a/d : 각속도
  space, s : 정지

같은 DISPLAY 의 HMI/Onboard 가상 자판이 뜨지 않도록 IM/Onboard 를 끈다.
"""
import os
import subprocess


def _suppress_virtual_keyboard() -> None:
    os.environ['QT_IM_MODULE'] = 'none'
    os.environ['GTK_IM_MODULE'] = 'none'
    os.environ['XMODIFIERS'] = '@im=none'
    os.environ['IBUS_USE_PORTAL'] = '0'
    # tele 는 터미널 stdin 만 쓴다. GUI 입력기/가상자판 프로세스를 끈다.
    for name in ('onboard', 'florence', 'maliit-keyboard', 'qtvirtualkeyboard'):
        subprocess.run(['pkill', '-x', name], check=False,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


os.environ.setdefault('TURTLEBOT3_MODEL', 'burger')
_suppress_virtual_keyboard()

import turtlebot3_teleop.script.teleop_keyboard as tele

tele.BURGER_MAX_LIN_VEL = 1.0
tele.WAFFLE_MAX_LIN_VEL = 1.0
tele.LIN_VEL_STEP_SIZE = 0.05
tele.msg = tele.msg.replace(
    'w/x : increase/decrease linear velocity (Burger : ~ 0.22, Waffle and Waffle Pi : ~ 0.26)',
    'w/x : increase/decrease linear velocity (~ 1.00 m/s, step 0.05)',
)

if __name__ == '__main__':
    tele.main()
