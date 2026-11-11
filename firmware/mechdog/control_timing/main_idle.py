# main_idle.py — 실험용 main.py: 부팅 시 아무것도 실행하지 않는다 (로봇에 :main.py 로 올린다)
#
# 출고 main.py(스마트폰 앱 BLE 제어)가 돌고 있으면 메모리가 약 39 KB 뿐이고 BLE 작업이 계속 돌아,
# 와이파이 접속 시 'Wifi Unknown Error 0x0101' 또는 보드 크래시(Guru Meditation)가 났다 (2026-11-10).
# 이 파일을 main.py 로 두면 부팅 후 바로 REPL 로 넘어가므로 mqtt_robot.py 를 깨끗한 상태에서 실행할 수 있다.
# (Member 01 의 firmware/mechdog/src/main_dev.py 와 같은 목적. 다른 팀원 파일을 건드리지 않으려고 따로 둔다)
#
# 올리기:   python -m mpremote connect COM4 resume cp main_idle.py :main.py   (원본 백업 후에만)
# 원본 복원: python -m mpremote connect COM4 resume cp <백업 폴더>\main.py :main.py
# 이 파일이 main.py 인 동안 스마트폰 앱 조종은 동작하지 않는다.

print("MechDog idle main.py (P0-3 control_timing). REPL ready.")
