#pragma once

// [Reaper] Controller screen: live X/Y, heading, lift position and VMP warnings.
namespace controller_ui {
// Call once after initialization. Displays pose (inches/degrees) and the
// measured lift PID position (motor degrees) in every competition mode.
bool start();

// Replaces the three lines with other text (the auto-tuner uses this). Lines longer than 15 characters are
// cut off. hold_ms = 0 keeps the text until override_clear(); otherwise the normal lines come back after hold_ms.
// Safe to call from any task.
void override_set(const char* line0, const char* line1, const char* line2, unsigned hold_ms = 0);
void override_clear();

// [Reaper] Rumbles the controller from the controller task, so it can't collide with a text write.
// pattern: "." short, "-" long, " " pause (the controller's own rumble format). Safe to call from any task.
void rumble(const char* pattern);
}
