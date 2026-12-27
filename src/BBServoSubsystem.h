#if !defined(BBSERVOSUBSYSTEM_H)
#define BBSERVOSUBSYSTEM_H

// Runloop subsystem for one or more ServoFactory objects: steps them every cycle and offers console
// commands. Servos are numbered across all factories in the order they were created.
//
//   servo list                       all servos with position, goal and health
//   servo info <n>                   everything servo n reports
//   servo goal <n> <deg> [<vel> <acc>]
//   servo torque <n> on|off
//   servo limit <n> <share>          torque limit 0..1 (servos with SERVO_CAP_TORQUE_LIMIT)
//
// Setup commands, for factories with setup functions (BBServoBusSetup.h). <f> is the factory's number
// in "servo buses". "servo setup <f> on" pauses that factory and is refused unless the droid's
// callback (setSetupAllowedCallback()) agrees, e.g. only with the drive off.
//   servo buses                      factories, their bus baud rate, whether in setup
//   servo setup <f> on|off
//   servo scan <f> [<baud>...]       all supported baud rates if none given
//   servo setid <f> <old> <new>
//   servo setbaud <f> <id> <baud>    the servo's baud rate
//   servo busbaud <f> <baud>         the bus's baud rate until "setup off"
//   servo centre <f> <id>            store the present position as the servo's centre
//   servo limits <f> <id> <min> <max>   angle limits, servo degrees from the centre
//   servo reg <f> <id> <addr> <len>  read registers
//   servo regw <f> <id> <addr> <byte>...  write registers

#include "BBSubsystem.h"
#include "BBServoAxis.h"
#include "BBServoBusSetup.h"
#include <functional>

namespace bb {

class ServoSubsystem: public Subsystem {
public:
  ServoSubsystem() {}
  using Subsystem::initialize;
  Result initialize() override { return initialize("servo"); }
  Result initialize(const char* name);
  Result addFactory(ServoFactory* f);
  Result start(ConsoleStream* stream = NULL) override;
  Result stop(ConsoleStream* stream = NULL) override;
  Result step() override;
  void printExtendedStatus(ConsoleStream* stream = NULL) override;

  // Asked before "servo setup <f> on"; without a callback, setup is refused.
  void setSetupAllowedCallback(std::function<bool()> cb) { setupAllowed_ = cb; }

  size_t numServos() const;
  ServoAxis* servo(size_t n);

protected:
  void printServo(ConsoleStream* stream, size_t n, bool full);
  bool parseServo(const String& s, ServoAxis*& servo, size_t& n);
  // Factory number -> its setup interface, which must be in setup mode unless anyMode.
  Result setupFor(const String& s, ServoBusSetup*& setup, bool anyMode = false);
  void addSetupCommands();
  std::function<bool()> setupAllowed_;
  std::vector<ServoFactory*> factories_;
};

}

#endif // BBSERVOSUBSYSTEM_H
