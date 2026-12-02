#include "forrest_controllers/state_machine.hpp"

namespace forrest_controllers {

bool StateMachine::handle(Event e) {
  // TODO: transition table
  (void)e;
  return false;
}

std::string_view StateMachine::to_string(Mode m) {
  switch (m) {
    case Mode::Init:
      return "Init";
    default:
      return "?";
  }
}

std::string_view StateMachine::to_string(Event e) {
  (void)e;  // TODO
  return "?";
}

}  // namespace forrest_controllers
