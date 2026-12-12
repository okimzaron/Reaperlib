#include "main.h"

reaper::Route match_01() {
  return {"Match 01", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_02() {
  return {"Match 02", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_03() {
  return {"Match 03", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_04() {
  return {"Match 04", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_05() {
  return {"Match 05", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_06() {
  return {"Match 06", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_07() {
  return {"Match 07", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_08() {
  return {"Match 08", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_09() {
  return {"Match 09", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_10() {
  return {"Match 10", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_11() {
  return {"Match 11", "Empty route - add your movements here.", [] {
  }};
}

reaper::Route match_12() {  // tuner: replace with your own route whenever you like
  return {"Tune drive", "Auto-tune drive PID. Run first. Needs 2 ft clear ahead and behind.", [] { autotune::drive(); }};
}

reaper::Route match_13() {  // tuner: replace with your own route whenever you like
  return {"Tune heading", "Auto-tune heading PID. Run after drive. Needs 4 ft clear.", [] { autotune::heading(); }};
}

reaper::Route match_14() {  // tuner: replace with your own route whenever you like
  return {"Tune turn", "Auto-tune turn PID. Turns in place.", [] { autotune::turn(); }};
}

reaper::Route match_15() {  // tuner: replace with your own route whenever you like
  return {"Tune swing", "Auto-tune swing PID. Swings on the left side.", [] { autotune::swing(reaper::Swing::Left); }};
}

void register_routes() {
  reaper::routes::set({
    match_01(), match_02(), match_03(), match_04(), match_05(), match_06(), match_07(), match_08(), match_09(), match_10(), match_11(), match_12(), match_13(), match_14(), match_15()
  }, {skills_01(), skills_02(), skills_03()});
}
