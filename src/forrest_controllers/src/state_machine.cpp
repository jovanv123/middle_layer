// Transition table:
//   EStop, DriveFault                any (except Damp)        -> Damp
//   LimitViolation, WatchdogTimeout  any (except Fault, Damp) -> Fault
//   Reset                            Fault, Damp              -> Init
//   Start                            Init                     -> Policy (TEMP: later Homing)
//   HomingDone                       Homing                   -> Stand
//   EnablePolicy                     Stand                    -> Policy
//   DisablePolicy                    Policy                   -> Init
//   StandReached                     no transition yet
// Anything else is ignored (returns false, mode unchanged).

#include "forrest_controllers/state_machine.hpp"

namespace forrest_controllers {

bool StateMachine::handle(Event e) {
  switch (e) {

    // Safety events
    case Event::EStop:
    case Event::DriveFault:
      if (mode_ != Mode::Damp) {
        mode_ = Mode::Damp;
        return true;
      }
      break;

    case Event::LimitViolation:
    case Event::WatchdogTimeout:
      if (mode_ != Mode::Fault && mode_ != Mode::Damp) {
        mode_ = Mode::Fault;
        return true;
      }
      break;

    case Event::Reset:
      if (mode_ == Mode::Fault || mode_ == Mode::Damp) {
        mode_ = Mode::Init;
        return true;
      }
      break;

    // Normal path
    case Event::Start:
      if (mode_ == Mode::Init) {
        mode_ = Mode::Policy;  // TEMP: skip Homing/Stand until their ramps exist
        return true;
      }
      break;

    case Event::HomingDone:
      if (mode_ == Mode::Homing) {
        mode_ = Mode::Stand;
        return true;
      }
      break;

    case Event::EnablePolicy:
      if (mode_ == Mode::Stand) {
        mode_ = Mode::Policy;
        return true;
      }
      break;

    case Event::DisablePolicy:
      if (mode_ == Mode::Policy) {
        mode_ = Mode::Init;
        return true;
      }
      break;

    case Event::StandReached:
      break;  
  }
  return false;
}

std::string_view StateMachine::to_string(Mode m) {
  switch (m) {
    case Mode::Init:
      return "Init";
    case Mode::Homing:
      return "Homing";
    case Mode::Stand:
      return "Stand";
    case Mode::Policy:
      return "Policy";
    case Mode::Damp:
      return "Damp";
    case Mode::Fault:
      return "Fault";
  }
  return "?";
}

std::string_view StateMachine::to_string(Event e) {
  switch (e) {
    case Event::Start:
      return "Start";
    case Event::HomingDone:
      return "HomingDone";
    case Event::StandReached:
      return "StandReached";
    case Event::EnablePolicy:
      return "EnablePolicy";
    case Event::DisablePolicy:
      return "DisablePolicy";
    case Event::WatchdogTimeout:
      return "WatchdogTimeout";
    case Event::LimitViolation:
      return "LimitViolation";
    case Event::EStop:
      return "EStop";
    case Event::DriveFault:
      return "DriveFault";
    case Event::Reset:
      return "Reset";
  }
  return "?";
}

}  // namespace forrest_controllers
