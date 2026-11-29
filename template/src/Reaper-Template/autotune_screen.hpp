#pragma once

// [Reaper, idea from RW-Template] Brain screen for the auto-tuner: the current run drawn as a graph against
// its target, plus three lines of text. It sits on LVGL's top layer over the dashboard; a tap hides it until
// the next run starts. All functions are safe to call from any task: they only store values, and an LVGL
// timer (on the display task) draws them.
namespace autotune::screen {

// Builds the overlay the first time, then shows it.
void show();

// Top line, status line and bottom line. nullptr leaves a line as it is.
void text(const char* title, const char* status, const char* bottom);

// Starts a new graph. The yellow line sits at `target` and the y axis runs from 0 to `full_scale`.
void run_begin(double target, double full_scale);

// Adds the next point to the current graph (the tuner adds one every 20 ms; extra points are dropped).
void sample(double value);

}  // namespace autotune::screen
