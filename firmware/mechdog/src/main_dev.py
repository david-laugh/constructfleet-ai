# main_dev.py — 개발·측정용 main.py (로봇에 :main.py 로 올린다)
#
# 원래 main.py(스마트폰 앱 BLE 제어)는 부팅 시 백그라운드 스레드를 여러 개 띄워서,
# mpremote 로 테스트를 반복 실행하면 스레드·메모리가 쌓여 보드가 멈춘다 (2026-11-07 확인).
# 이 파일은 아무것도 실행하지 않고 REPL 로 넘어가, 매 부팅을 깨끗한 상태로 만든다.
#
# 올리기:   python -m mpremote connect COM5 resume cp main_dev.py :main.py
# 재부팅:   python -m mpremote connect COM5 reset
# 원본 복원: python -m mpremote connect COM5 resume cp <백업 폴더>/main.py :main.py

try:
    import Hiwonder
    Hiwonder.Buzzer().setVolume(250)   # 기본 500 → 50% (배터리 경고음이 너무 커서)
except Exception as e:
    print("buzzer volume ERR", e)

print("MechDog dev mode: main.py idle (P0-2). REPL ready.")
