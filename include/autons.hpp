#pragma once

void driverwall_auton();
void classic_wall();
void skills_auton();
void only_toggle_auton();
void pid_lateral_auton();
void pid_angular_auton();
void sidewall();
void move_lift(double target, int timeout_ms = 1500);
void lift_up(int timeout_ms = 1500);
void lift_up_for(int time_ms);
void lift_down(int timeout_ms = 1500);
