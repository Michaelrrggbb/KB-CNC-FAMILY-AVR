#include <math.h>
#include <iostream>
#include <limits>
#include <string>
#include "motion/motion_profile.h"
namespace
{
int passed = 0;
int failed = 0;
constexpr double EPSILON = 1e-7;
void check(bool condition, const std::string& name)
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
bool near(double a, double b, double epsilon = EPSILON)
{
return std::isfinite(a) &&
std::isfinite(b) &&
std::abs(a - b) <= epsilon;
}
void testTrapezoidalProfile()
{
KB::Motion::MotionProfile profile;
const bool prepared = profile.prepare(
100.0,
20.0,
30.0
);
check(prepared, "Trapezoid: profile preparation");
if (!prepared)
return;
check(
near(profile.peakVelocity(), 20.0),
"Trapezoid: reaches maximum velocity");
check(
near(profile.accelerationDistance(), 20.0 * 20.0 / 60.0),
"Trapezoid: acceleration distance");
check(
near(profile.decelerationDistance(), 20.0 * 20.0 / 60.0),
"Trapezoid: deceleration distance");
check(
near(
profile.accelerationDistance() +
profile.cruiseDistance() +
profile.decelerationDistance(),
100.0
),
"Trapezoid: distances sum to total distance");
check(
near(profile.velocityAtDistance(0.0), 0.0) &&
near(profile.velocityAtDistance(100.0), 0.0),
"Trapezoid: zero velocity at both endpoints");
check(
near(profile.velocityAtDistance(50.0), 20.0),
"Trapezoid: constant velocity section");
check(
near(profile.totalTime(), 100.0 / 20.0 +
20.0 / 30.0),
"Trapezoid: total time");
}
void testTriangularProfile()
{
KB::Motion::MotionProfile profile;
const bool prepared = profile.prepare(
10.0,
20.0,
30.0
);
check(prepared, "Triangle: profile preparation");
if (!prepared)
return;
const double expectedPeak = std::sqrt(300.0);
check(
near(profile.peakVelocity(), expectedPeak),
"Triangle: calculated peak velocity");
check(
profile.peakVelocity() < 20.0,
"Triangle: does not reach maximum velocity");
check(
near(profile.accelerationDistance(), 5.0) &&
near(profile.decelerationDistance(), 5.0),
"Triangle: equal acceleration and deceleration distances");
check(
near(profile.cruiseDistance(), 0.0),
"Triangle: no constant velocity section");
check(
near(profile.velocityAtDistance(5.0), expectedPeak),
"Triangle: peak velocity at midpoint");
check(
near(profile.velocityAtDistance(0.0), 0.0) &&
near(profile.velocityAtDistance(10.0), 0.0),
"Triangle: zero endpoint velocities");
}
void testVelocityContinuity()
{
KB::Motion::MotionProfile profile;
if (!profile.prepare(100.0, 20.0, 30.0))
{
check(false, "Continuity: profile preparation");
return;
}
const double accelEnd =
profile.accelerationDistance();
const double cruiseEnd =
accelEnd + profile.cruiseDistance();
const double peak = profile.peakVelocity();
check(
near(profile.velocityAtDistance(accelEnd), peak),
"Continuity: acceleration to cruise");
check(
near(profile.velocityAtDistance(cruiseEnd), peak),
"Continuity: cruise to deceleration");
}
void testTimeMonotonicity()
{
KB::Motion::MotionProfile profile;
if (!profile.prepare(100.0, 20.0, 30.0))
{
check(false, "Time: profile preparation");
return;
}
bool monotonic = true;
double previousTime = -1.0;
for (int i = 0; i <= 100; ++i)
{
const double position = i;
const double time =
profile.timeAtDistance(position);
if (!std::isfinite(time) ||
time < previousTime)
{
monotonic = false;
break;
}
previousTime = time;
}
check(monotonic, "Time: monotonically increases");
check(
near(profile.timeAtDistance(0.0), 0.0) &&
near(profile.timeAtDistance(100.0), profile.totalTime()),
"Time: correct start and finish");
}
void testVelocityLimits()
{
KB::Motion::MotionProfile profile;
if (!profile.prepare(100.0, 20.0, 30.0))
{
check(false, "Limits: profile preparation");
return;
}
bool withinLimits = true;
for (int i = 0; i <= 100; ++i)
{
const double velocity =
profile.velocityAtDistance(i);
if (!std::isfinite(velocity) ||
velocity < 0.0 ||
velocity > 20.0 + EPSILON)
{
withinLimits = false;
break;
}
}
check(withinLimits, "Limits: velocity never exceeds maximum");
}
void testNonZeroEndpointVelocities()
{
KB::Motion::MotionProfile profile;
const bool prepared = profile.prepare(
100.0,
20.0,
30.0,
5.0,
3.0
);
check(prepared, "Endpoint velocities: profile preparation");
if (!prepared)
return;
check(
near(profile.velocityAtDistance(0.0), 5.0),
"Endpoint velocities: correct start velocity");
check(
near(profile.velocityAtDistance(100.0), 3.0),
"Endpoint velocities: correct end velocity");
}
void testInvalidParameters()
{
KB::Motion::MotionProfile profile;
check(
!profile.prepare(0.0, 20.0, 30.0),
"Reject zero distance");
check(
!profile.prepare(10.0, 0.0, 30.0),
"Reject zero maximum velocity");
check(
!profile.prepare(10.0, 20.0, 0.0),
"Reject zero acceleration");
check(
!profile.prepare(-10.0, 20.0, 30.0),
"Reject negative distance");
check(
!profile.prepare(10.0, 20.0, 30.0, 25.0, 0.0),
"Reject start velocity above maximum");
check(
!profile.prepare(10.0, 20.0, 30.0, 0.0, 25.0),
"Reject end velocity above maximum");
const double nan =
std::numeric_limits<double>::quiet_NaN();
check(
!profile.prepare(nan, 20.0, 30.0),
"Reject NaN distance");
check(
!profile.prepare(1.0, 20.0, 30.0, 10.0, 0.0),
"Reject physically impossible short transition");
check(
!profile.isValid(),
"Invalid preparation leaves profile invalid");
}
void testPositionClamping()
{
KB::Motion::MotionProfile profile;
if (!profile.prepare(10.0, 20.0, 30.0))
{
check(false, "Clamping: profile preparation");
return;
}
check(
near(profile.velocityAtDistance(-100.0), 0.0),
"Clamping: negative position");
check(
near(profile.velocityAtDistance(1000.0), 0.0),
"Clamping: position beyond endpoint");
check(
near(profile.timeAtDistance(-100.0), 0.0),
"Clamping: negative position time");
check(
near(profile.timeAtDistance(1000.0), profile.totalTime()),
"Clamping: time beyond endpoint");
}
void testInvalidQueries()
{
KB::Motion::MotionProfile profile;
const double nan =
std::numeric_limits<double>::quiet_NaN();
check(
std::isnan(profile.velocityAtDistance(1.0)),
"Invalid profile: velocity query");
check(
std::isnan(profile.timeAtDistance(1.0)),
"Invalid profile: time query");
check(
profile.prepare(10.0, 20.0, 30.0),
"Invalid queries: profile preparation");
check(
std::isnan(profile.velocityAtDistance(nan)),
"Reject NaN position in velocity query");
check(
std::isnan(profile.timeAtDistance(nan)),
"Reject NaN position in time query");
}
}
int main()
{
std::cout << "\n";
std::cout << "========================================\n";
std::cout << " KB CNC v2.4 - MotionProfile Tests\n";
std::cout << "========================================\n\n";
testTrapezoidalProfile();
testTriangularProfile();
testVelocityContinuity();
testTimeMonotonicity();
testVelocityLimits();
testNonZeroEndpointVelocities();
testInvalidParameters();
testPositionClamping();
testInvalidQueries();
std::cout << "\n========================================\n";
std::cout << " Tests passed: " << passed << '\n';
std::cout << " Tests failed: " << failed << '\n';
std::cout << "========================================\n";
return failed == 0 ? 0 : 1;
}