#pragma once
// Safety state machine: Init -> Homing -> Stand -> Policy, any -> Damp / Fault.
// No timing or I/O: the controller feeds it events and reads mode().

#include <string_view>

namespace forrest_controllers {

enum class Mode { Init, Homing, Stand, Policy, Damp, Fault };

enum class Event {
  Start,
  HomingDone,
  StandReached,
  EnablePolicy,
  DisablePolicy,
  WatchdogTimeout,
  LimitViolation,
  EStop,
  DriveFault,
  Reset,  // leave Fault / Damp
};

class StateMachine {
 public:
  Mode mode() const { return mode_; }

  // Returns true if the event caused a transition.
  bool handle(Event e);

  static std::string_view to_string(Mode m);
  static std::string_view to_string(Event e);

 private:
  Mode mode_ = Mode::Init;
};

}  // namespace forrest_controllers
