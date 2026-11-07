# t02_logger_check.py — 로거 동작 확인 (P0-2 Step 6)
#
# 1) 먼저 logger.py 를 로봇에 올린다:
#      python -m mpremote connect COM5 resume cp logger.py :logger.py
# 2) 케이블 연결 상태에서 확인 (동작 없음, 약 10초):
#      python -m mpremote connect COM5 resume run t02_logger_check.py
# 3) 결과 확인:
#      python -m mpremote connect COM5 resume ls :logs
#      python -m mpremote connect COM5 resume cp :logs/logger-check.csv .
#
# RUN_MOTION = True 이면 정지 기록 후 move(50,0) 3초 → 정지 (넓은 바닥에서).

import time

import sys
sys.modules.pop("logger", None)   # resume 실행 시 예전 logger 가 메모리에 남아 있으므로 새로 불러온다
from logger import Logger, run_move

RUN_MOTION = False
START_DELAY_S = 0   # 케이블 없이 main.py 로 돌릴 때: 전원 켠 뒤 로봇을 내려놓을 시간

time.sleep(START_DELAY_S)

log = Logger("logger-check")      # 이 2초 동안 로봇을 가만히 둔다 (gyro bias 측정)
log.set_command("still", 0, 0)
log.wait(5000)                    # 정지 상태 5초 기록 → yaw 드리프트 확인

if RUN_MOTION:
    from HW_MechDog import MechDog
    dog = MechDog()
    dog.set_default_pose()
    log.wait(1500)
    run_move(dog, log, 50, 0, 3000, label="fwd50")

path = log.close()
print("yaw_int at end: %.3f" % log.yaw)
