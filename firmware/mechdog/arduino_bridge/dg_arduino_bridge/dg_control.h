// Virtual 20 ms control tick (Phase A1). No servo, no sensor, no MechDog library: it only proves that the
// periodic task keeps its schedule while Wi-Fi / MQTT stall. A4 replaces the body with the dgbridge state machine.
#pragma once

void control_start();
