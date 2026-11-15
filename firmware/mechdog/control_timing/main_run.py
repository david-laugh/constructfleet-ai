# main_run.py — 케이블 없이(배터리·와이파이만) 쓰는 main.py: 켜지면 mqtt_robot 을 실행하고, 오류가 나도 계속 다시 시도한다.
#
# 로봇은 켜 두기만 하면 된다. 카메라 와이파이나 PC(브로커)가 아직 없으면 선 채로 기다리며 다시 시도한다
# (재부팅하지 않음: 재부팅마다 일어섰다 주저앉아 시끄러웠다, 11-15). 마지막 오류는 :ct_log.txt 에 남는다.
# 올리기:   python -m mpremote connect COM5 resume cp mqtt_robot.py :mqtt_robot.py + cp main_run.py :main.py
# 되돌리기: python -m mpremote connect COM5 resume cp main_idle.py :main.py
print("MechDog main_run.py: mqtt_robot.run_forever() (no USB mode)")
import mqtt_robot  # noqa: E402

mqtt_robot.run_forever()
