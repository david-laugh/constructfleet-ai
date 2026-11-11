# stand.py — 로봇을 기본 서기 자세로 세운다 (규격 측정, 측정 전 준비용)
#
# main_dev.py 는 부팅 시 아무 동작도 하지 않으므로 전원만 켜면 로봇이 서지 않는다.
# 실행: python -m mpremote connect COM5 resume run stand.py
# 눈 LED: 초록 = 서기 완료

import time
import Hiwonder
import Hiwonder_IIC
from HW_MechDog import MechDog

sonar = Hiwonder_IIC.I2CSonar(Hiwonder_IIC.IIC(1))


def led(r, g, b):
    try:
        sonar.setRGB(0, r, g, b)
    except Exception:
        pass


led(255, 120, 0)                 # 주황 = 일어나는 중
dog = MechDog()
time.sleep(1)
dog.set_default_pose()
time.sleep(1.5)
led(0, 255, 0)                   # 초록 = 서기 완료

try:
    v = Hiwonder.Battery_power()
    print("battery:", v)
except Exception as e:
    print("battery ERR", e)
print("STAND OK")
