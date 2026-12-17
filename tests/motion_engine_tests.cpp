#include <math.h>
#include <stdint.h>
#include <iostream>
#include <limits>
#include "motion/motion_engine.h"
using namespace KB::Motion;
namespace
{
int passed = 0;
int failed = 0;
void check(bool condition, const char* name)
{
if (condition)
{
++passed;
std::cout << "[PASS] " << name << '\n';
}
else
{
++failed;
std::cout << "[FAIL] " << name << '\n';
}
}
bool near(double a, double b, double tolerance = 0.001)
{
return std::abs(a - b) <= tolerance;
}
MotionCommand makeCommand(
float x,
float y,
float z,
float feed = 100.0f
)
{
MotionCommand command;
command.target = {x, y, z};
command.feedRate = feed;
command.rapid = false;
return command;
}
void testPreparation()
{
MotionEngine engine;
check(
engine.prepare({}, makeCommand(10, 0, 0)),
"Prepare single-axis movement"
);
check(
engine.state() == MotionEngineState::Ready,
"State becomes Ready"
);
check(
engine.totalSteps() == 36571,
"Correct total step count"
);
check(
near(engine.totalDistanceMm(), 10.0),
"Correct movement distance"
);
}
void testSingleAxisEvents()
{
MotionEngine engine;
engine.prepare({}, makeCommand(10, 0, 0));
MotionEvent event;
bool allX = true;
uint32_t count = 0;
while (engine.nextEvent(event))
{
if (event.axisMask != 0x01)
allX = false;
++count;
}
check(allX, "Single-axis movement uses X only");
check(
count == 36571,
"Single-axis event count is exact"
);
check(
engine.state() == MotionEngineState::Completed,
"Single-axis movement completes"
);
}
void testThreeAxisSynchronization()
{
MotionEngine engine;
engine.prepare(
{},
makeCommand(10, 5, 2)
);
MotionEvent event;
uint32_t x = 0;
uint32_t y = 0;
uint32_t z = 0;
uint32_t count = 0;
while (engine.nextEvent(event))
{
if (event.axisMask & 0x01) ++x;
if (event.axisMask & 0x02) ++y;
if (event.axisMask & 0x04) ++z;
++count;
}
check(x == 36571, "XYZ synchronization: exact X steps");
check(y == 18286, "XYZ synchronization: exact Y steps");
check(z == 7314, "XYZ synchronization: exact Z steps");
check(
count == 36571,
"XYZ synchronization: correct event count"
);
}
void testEventValidity()
{
MotionEngine engine;
engine.prepare({}, makeCommand(5, 2, 1));
MotionEvent event;
bool valid = true;
while (engine.nextEvent(event))
{
if (!event.valid ||
event.axisMask == 0 ||
event.intervalUs == 0)
{
valid = false;
break;
}
}
check(valid, "All generated events are valid");
}
void testTimestamps()
{
MotionEngine engine;
engine.prepare({}, makeCommand(10, 0, 0));
MotionEvent event;
uint64_t previous = 0;
bool monotonic = true;
while (engine.nextEvent(event))
{
if (event.timestampUs <= previous)
{
monotonic = false;
break;
}
if (event.timestampUs - previous != event.intervalUs)
{
monotonic = false;
break;
}
previous = event.timestampUs;
}
check(
monotonic,
"Event timestamps are strictly increasing"
);
}
void testMotionProfileIntegration()
{
MotionEngine engine;
engine.prepare({}, makeCommand(10, 0, 0));
MotionEvent first;
MotionEvent event;
check(
engine.nextEvent(first),
"First motion event exists"
);
check(
first.velocityMmPerSecond > 0.0,
"First event has positive velocity"
);
double previousVelocity = first.velocityMmPerSecond;
bool accelerationObserved = false;
bool decelerationObserved = false;
while (engine.nextEvent(event))
{
if (event.velocityMmPerSecond > previousVelocity)
accelerationObserved = true;
if (event.velocityMmPerSecond < previousVelocity)
decelerationObserved = true;
previousVelocity = event.velocityMmPerSecond;
}
check(
accelerationObserved,
"MotionEngine generates acceleration"
);
check(
decelerationObserved,
"MotionEngine generates deceleration"
);
check(
previousVelocity < 0.001,
"Final event reaches zero velocity"
);
}
void testVelocityLimit()
{
MotionEngine engine;
engine.prepare({}, makeCommand(20, 0, 0, 600));
MotionEvent event;
bool withinLimit = true;
while (engine.nextEvent(event))
{
if (event.velocityMmPerSecond > 10.0001)
{
withinLimit = false;
break;
}
}
check(
withinLimit,
"Velocity never exceeds configured feed"
);
}
void testTotalTime()
{
MotionEngine engine;
engine.prepare({}, makeCommand(10, 0, 0));
const double expectedTime = engine.totalTimeSeconds();
MotionEvent event;
uint64_t lastTimestamp = 0;
while (engine.nextEvent(event))
lastTimestamp = event.timestampUs;
const double actualTime =
static_cast<double>(lastTimestamp) / 1000000.0;
check(
near(actualTime, expectedTime, 0.000002),
"Final event timestamp matches profile duration"
);
}
void testCompletion()
{
MotionEngine engine;
engine.prepare({}, makeCommand(1, 0, 0));
MotionEvent event;
uint32_t count = 0;
bool finalEventWasValid = false;
while (engine.nextEvent(event))
{
++count;
finalEventWasValid = event.valid;
if (engine.completedSteps() == engine.totalSteps())
{
check(
engine.state() == MotionEngineState::Completed,
"Engine enters Completed immediately after generating final event"
);
}
}
check(count == engine.totalSteps(), "All planned events are generated");
check(finalEventWasValid, "Final event remains valid for executor");
check(
engine.state() == MotionEngineState::Completed,
"Engine remains in Completed state"
);
check(
!engine.nextEvent(event),
"No events after completion"
);
}
void testAbort()
{
MotionEngine engine;
engine.prepare({}, makeCommand(10, 0, 0));
MotionEvent event;
engine.nextEvent(event);
engine.abort();
check(
engine.state() == MotionEngineState::Aborted,
"Abort changes engine state"
);
check(
!engine.nextEvent(event),
"Aborted engine produces no more events"
);
}
void testInvalidCommand()
{
MotionEngine engine;
check(
!engine.prepare({}, makeCommand(0, 0, 0)),
"Reject zero-distance movement"
);
check(
engine.state() == MotionEngineState::Fault,
"Invalid command sets Fault state"
);
check(
engine.lastError() != MotionEngineError::None,
"Invalid command records error"
);
}
void testNaNCommand()
{
MotionEngine engine;
MotionCommand command = makeCommand(10, 0, 0);
command.target.x =
std::numeric_limits<float>::quiet_NaN();
check(
!engine.prepare({}, command),
"Reject NaN target coordinate"
);
}
void testReprepare()
{
MotionEngine engine;
engine.prepare({}, makeCommand(10, 0, 0));
MotionEvent event;
engine.nextEvent(event);
check(
engine.prepare({}, makeCommand(5, 0, 0)),
"Prepare new movement after previous movement"
);
check(
engine.completedSteps() == 0,
"Reprepare resets step counter"
);
check(
engine.state() == MotionEngineState::Ready,
"Reprepare resets engine state"
);
}
}
int main()
{
std::cout << "\n";
std::cout << "========================================\n";
std::cout << " KB CNC v2.4 - MotionEngine Tests\n";
std::cout << "========================================\n\n";
testPreparation();
testSingleAxisEvents();
testThreeAxisSynchronization();
testEventValidity();
testTimestamps();
testMotionProfileIntegration();
testVelocityLimit();
testTotalTime();
testCompletion();
testAbort();
testInvalidCommand();
testNaNCommand();
testReprepare();
std::cout << "\n========================================\n";
std::cout << " Tests passed: " << passed << "\n";
std::cout << " Tests failed: " << failed << "\n";
std::cout << "========================================\n";
return failed == 0 ? 0 : 1;
}
