"""Site simulation (12-02): virtual MechDogs that replace ONLY the physical layer of the distributed release.

Everything above the robot MQTT topics runs unchanged (Bridge broker, Bridge uplink + ActionGate, AI gateway,
ai-fleet MAPPO+A* hybrid navigation, coordinator FSM, dashboard). What is simulated:
    robots.py   body motion (Arduino firmware command contract), front sonar, heartbeat watchdog, E-STOP,
                and a localisation stand-in (telemetry `sim_est` = true pose + measurement noise).
Nothing here can command a real robot: it only answers on dogistics/robots/<id>/command of the broker it is given.
"""
