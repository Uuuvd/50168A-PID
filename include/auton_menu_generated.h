// Generated from src/autons.cpp by make.
#pragma once
void override_R_auton();
void override_L_auton();
void override_R_RED_auton();
void override_L_RED_auton();
void blue_toggle_pin_auton();
void red_toggle_pin_auton();
namespace auton_menu {
constexpr const char* names[] = {
    "Override R",
    "Override L",
    "Override R RED",
    "Override L RED",
    "Blue Toggle+Pin",
    "Red Toggle+Pin",
};
constexpr int count = sizeof(names) / sizeof(names[0]);
inline void run(int index) {
  static void (*const routes[])() = {
      override_R_auton,
      override_L_auton,
      override_R_RED_auton,
      override_L_RED_auton,
      blue_toggle_pin_auton,
      red_toggle_pin_auton,
  };
  if (index >= 0 && index < count) routes[index]();
}
}
