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

#include "BBSubsystem.h"
#include "BBServoAxis.h"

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

  size_t numServos() const;
  ServoAxis* servo(size_t n);

protected:
  void printServo(ConsoleStream* stream, size_t n, bool full);
  bool parseServo(const String& s, ServoAxis*& servo, size_t& n);
  std::vector<ServoFactory*> factories_;
};

}

#endif // BBSERVOSUBSYSTEM_H
