// On-board self test (serial command "selftest"). Runs scripted scenarios against a SEPARATE RobotCore instance
// with simulated time, simulated sensor values and a recording gait (it never touches the real controller, the
// gait task or the servos), plus the dgmqtt command rules (CmdCheck) and the JSON builders.
// Output: one "DGA ST <case> PASS|FAIL <detail>" line per case, then "DGA ST done pass=<n> fail=<m>".
// These are LOGIC tests on the real compiler / CPU. They are NOT a walking test and NOT a safety proof.
#pragma once

int selftest_run();  // returns the number of failed cases
