#pragma once
bool look_for_goal_tag(double& degrees, int wait_ms);
bool grab_pin(int timeout_ms = 4000);
void grab_pin_test();
void print_ports();
bool updateGrab(int forward, int turn);
void cancelGrab();
