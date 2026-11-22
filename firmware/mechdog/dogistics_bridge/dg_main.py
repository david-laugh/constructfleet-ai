# Dogistics boot program for Hiwonder MechDog (installed as /main.py; the factory main.py is kept as
# /factory_main.py and as a hash-verified PC backup in services/localization/data/robot_backup/).
#
# Why: the factory main.py starts BLE + 3 background threads, which leaves ~4 KB of ESP-IDF heap. Wi-Fi and the
# bridge control thread cannot start then. This program starts NO radio and NO walking: it creates the
# MechDog / ultrasonic / IMU objects and returns, so the USB REPL stays available.
# NOTE: MechDog() itself drives all servos to the default pose (the official guide says to power on in the prone
# position because of this sudden servo motion).
#
# 0.2.0 USB-only guard (2026-11-11): with the battery switch OFF and only USB connected the legs twitched
# repeatedly and Windows re-enumerated the USB device - consistent with the servo inrush pulling the USB 5 V down
# and resetting the board in a loop (reset reason not captured yet). The battery is now read BEFORE MechDog();
# below MIN_SERVO_MV the servos are not initialised (mechdog = None) and the boot is logged to /dglog.txt.
# The PC then runs `python -m localization.robot wifi-setup` (bridge thread + Wi-Fi, credentials not stored).
#
# 0.3.0 Wi-Fi fault isolation (2026-11-12): if the flag file /dg_noservo exists the servos are NOT initialised
# (mechdog = None) even on battery power - experiment A "Wi-Fi only" vs B "+ servo init" (firmware/mechdog/diag).
# Sonar and IMU are created in both cases, so the servo init is the only difference. Remove the flag (REPL:
# import os; os.remove('dg_noservo')) for normal operation; `python -m localization.robot.wifi_diag flag` does both.
#
# Escape / restore:
#   * create /dg_disable (REPL: open('dg_disable','w').close()) -> next boot runs factory_main.py
#   * `python -m localization.robot restore-factory` writes the PC backup back to /main.py (hash-checked)

import os

DG_BOOT_VERSION = "0.3.0"
MIN_SERVO_MV = 6000  # 2S Li-ion pack: 7.4 V nominal, 8.4 V full; USB-only readings are expected far below

if "dg_disable" in os.listdir("/") and "factory_main.py" in os.listdir("/"):
    exec(open("factory_main.py").read())
else:
    import Hiwonder
    import Hiwonder_IIC
    from HW_MechDog import MechDog

    try:
        _dg_bat = int(Hiwonder.Battery_power())
    except Exception:
        _dg_bat = -1
    _dg_noservo = "dg_noservo" in os.listdir("/")
    _dg_noimu = "dg_noimu" in os.listdir("/")  # experiment (Member 03, 2026-11-22): no QMI8658 reader thread
    try:
        import machine as _m
        with open("dglog.txt", "a") as _f:
            _f.write("0 boot dg_main %s bat=%d reset_cause=%s servo=%s\n" % (
                DG_BOOT_VERSION, _dg_bat, _m.reset_cause(), "OFF(flag)" if _dg_noservo else "on" if _dg_bat >= MIN_SERVO_MV else "OFF(usb-only?)")
                     + (" imu=OFF(flag)" if _dg_noimu else ""))
    except Exception:
        pass
    if _dg_noservo:
        mechdog = None  # Wi-Fi isolation test: servos deliberately not initialised (flag file /dg_noservo)
        print("dg_main: /dg_noservo present -> servos NOT initialised (diagnostic boot)")
    elif _dg_bat >= MIN_SERVO_MV:
        mechdog = MechDog()
    else:
        mechdog = None  # USB-only power: no servo init (avoids the inrush / reset loop)
        print("dg_main: battery %d mV < %d -> servos NOT initialised (USB-only power?)" % (_dg_bat, MIN_SERVO_MV))
    i2c1 = Hiwonder_IIC.IIC(1)
    i2csonar = Hiwonder_IIC.I2CSonar(i2c1)
    if _dg_noimu:
        _dg_imu = None  # Wi-Fi isolation test: IMU reader thread deliberately not started (flag file /dg_noimu)
        print("dg_main: /dg_noimu present -> IMU NOT initialised (diagnostic boot)")
    else:
        try:
            _dg_imu = Hiwonder_IIC.QMI8658(i2c1)  # starts its own reader thread
        except Exception as _e:  # noqa
            _dg_imu = None
            print("dg_main: IMU init failed:", _e)
    try:
        i2csonar.setRGB(0, 0x00, 0x00, 0x40)  # dim blue = Dogistics boot, idle
    except Exception:
        pass
    print("dg_main", DG_BOOT_VERSION, "ready (no BLE, no walking)", "servo" if mechdog else "NO SERVO")
