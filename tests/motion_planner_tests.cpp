#include <math.h>
#include <stdint.h>
#include <iostream>
#include <limits>
#include <string>
#include "motion/motion_planner.h"
#include "config/machine_config.h"
namespace
{
int testsPassed = 0;
int testsFailed = 0;
// РћР±С‰Р°СЏ С„СѓРЅРєС†РёСЏ СЂРµРіРёСЃС‚СЂР°С†РёРё СЂРµР·СѓР»СЊС‚Р°С‚Р° С‚РµСЃС‚Р°.
void check(bool condition, const std::string& testName)
{
if (condition)
{
++testsPassed;
std::cout << "[PASS] " << testName << '\n';
}
else
{
++testsFailed;
std::cout << "[FAIL] " << testName << '\n';
}
}
// РЎРѕР·РґР°С‘Рј РєРѕРјР°РЅРґСѓ Р»РёРЅРµР№РЅРѕРіРѕ РїРµСЂРµРјРµС‰РµРЅРёСЏ.
KB::Motion::MotionCommand makeCommand(
float x,
float y,
float z,
float feed = 100.0f,
bool rapid = false)
{
KB::Motion::MotionCommand command;
command.target = {x, y, z};
command.feedRate = feed;
command.rapid = rapid;
return command;
}
// РџСЂРѕРІРµСЂСЏРµРј, СЃРєРѕР»СЊРєРѕ С€Р°РіРѕРІ РєР°Р¶РґРѕР№ РѕСЃРё РІС‹РґР°С‘С‚ DDA.
bool verifyDda(
KB::Motion::MotionPlanner& planner,
KB::Motion::MotionPlan plan)
{
uint32_t axisCounts[3] = {0, 0, 0};
uint32_t events = 0;
uint8_t mask = 0;
while (planner.nextStepMask(plan, mask))
{
// РџСѓСЃС‚Р°СЏ РєРѕРјР±РёРЅР°С†РёСЏ РёРјРїСѓР»СЊСЃРѕРІ РЅРµРґРѕРїСѓСЃС‚РёРјР°.
if (mask == 0)
return false;
if (mask & 0x01) ++axisCounts[0];
if (mask & 0x02) ++axisCounts[1];
if (mask & 0x04) ++axisCounts[2];
// РќРµ РґРѕР»Р¶РЅРѕ РїРѕСЏРІР»СЏС‚СЊСЃСЏ Р±РёС‚РѕРІ РЅРµСЃСѓС‰РµСЃС‚РІСѓСЋС‰РёС… РѕСЃРµР№.
if (mask & 0xF8)
return false;
++events;
}
return events == plan.totalSteps &&
axisCounts[0] == plan.axisSteps[0] &&
axisCounts[1] == plan.axisSteps[1] &&
axisCounts[2] == plan.axisSteps[2] &&
plan.completedSteps == plan.totalSteps;
}
void testSingleAxisX()
{
KB::Motion::MotionPlanner planner;
KB::Motion::MotionPlan plan;
const KB::Motion::Position current{0, 0, 0};
const auto command = makeCommand(10, 0, 0);
const bool prepared = planner.prepare(current, command, plan);
check(
prepared &&
plan.axisSteps[0] == 36571 &&
plan.axisSteps[1] == 0 &&
plan.axisSteps[2] == 0 &&
plan.totalSteps == 36571,
"X axis: 10 mm = 36571 steps");
check(
prepared && verifyDda(planner, plan),
"X axis: DDA produces exact step count");
}
void testSingleAxisY()
{
KB::Motion::MotionPlanner planner;
KB::Motion::MotionPlan plan;
const KB::Motion::Position current{0, 0, 0};
const auto command = makeCommand(0, 10, 0);
const bool prepared = planner.prepare(current, command, plan);
check(
prepared &&
plan.axisSteps[0] == 0 &&
plan.axisSteps[1] == 36571 &&
plan.axisSteps[2] == 0 &&
plan.totalSteps == 36571,
"Y axis: 10 mm = 36571 steps");
check(
prepared && verifyDda(planner, plan),
"Y axis: DDA produces exact step count");
}
void testSingleAxisZ()
{
KB::Motion::MotionPlanner planner;
KB::Motion::MotionPlan plan;
const KB::Motion::Position current{0, 0, 0};
const auto command = makeCommand(0, 0, 10);
const bool prepared = planner.prepare(current, command, plan);
check(
prepared &&
plan.axisSteps[0] == 0 &&
plan.axisSteps[1] == 0 &&
plan.axisSteps[2] == 36571 &&
plan.totalSteps == 36571,
"Z axis: 10 mm = 36571 steps");
check(
prepared && verifyDda(planner, plan),
"Z axis: DDA produces exact step count");
}
void testDiagonalXY()
{
KB::Motion::MotionPlanner planner;
KB::Motion::MotionPlan plan;
const KB::Motion::Position current{0, 0, 0};
const auto command = makeCommand(10, 10, 0);
const bool prepared = planner.prepare(current, command, plan);
check(
prepared &&
plan.axisSteps[0] == 36571 &&
plan.axisSteps[1] == 36571 &&
plan.axisSteps[2] == 0 &&
plan.totalSteps == 36571,
"XY diagonal: correct step counts");
check(
prepared && verifyDda(planner, plan),
"XY diagonal: exact simultaneous interpolation");
}
void testSpatialXYZ()
{
KB::Motion::MotionPlanner planner;
KB::Motion::MotionPlan plan;
const KB::Motion::Position current{0, 0, 0};
const auto command = makeCommand(10, 5, 2);
const bool prepared = planner.prepare(current, command, plan);
check(
prepared &&
plan.axisSteps[0] == 36571 &&
plan.axisSteps[1] == 18286 &&
plan.axisSteps[2] == 7314 &&
plan.totalSteps == 36571,
"XYZ spatial move: correct step counts");
check(
prepared && verifyDda(planner, plan),
"XYZ spatial move: exact DDA interpolation");
}
void testNegativeDirection()
{
KB::Motion::MotionPlanner planner;
KB::Motion::MotionPlan plan;
const KB::Motion::Position current{0, 0, 0};
const auto command = makeCommand(-10, -5, 2);
const bool prepared = planner.prepare(current, command, plan);
check(
prepared &&
!plan.directionPositive[0] &&
!plan.directionPositive[1] &&
plan.directionPositive[2],
"Negative coordinates: correct axis directions");
check(
prepared && verifyDda(planner, plan),
"Negative coordinates: correct DDA step counts");
}
void testInvalidCommands()
{
KB::Motion::MotionPlanner planner;
KB::Motion::MotionPlan plan;
const KB::Motion::Position current{0, 0, 0};
// РќСѓР»РµРІРѕРµ РїРµСЂРµРјРµС‰РµРЅРёРµ.
auto zeroMove = makeCommand(0, 0, 0);
check(
!planner.prepare(current, zeroMove, plan),
"Reject zero-distance move");
// РќСѓР»РµРІР°СЏ РїРѕРґР°С‡Р° РґР»СЏ РѕР±С‹С‡РЅРѕРіРѕ РїРµСЂРµРјРµС‰РµРЅРёСЏ.
auto zeroFeed = makeCommand(10, 0, 0, 0);
check(
!planner.prepare(current, zeroFeed, plan),
"Reject zero feed rate");
// РџРѕРґР°С‡Р° РІС‹С€Рµ СЂР°Р·СЂРµС€С‘РЅРЅРѕРіРѕ РјР°РєСЃРёРјСѓРјР°.
auto excessiveFeed = makeCommand(
10,
0,
0,
KB::Config::Machine::MAX_FEED + 1.0f);
check(
!planner.prepare(current, excessiveFeed, plan),
"Reject excessive feed rate");
// РќРµРєРѕСЂСЂРµРєС‚РЅР°СЏ РєРѕРѕСЂРґРёРЅР°С‚Р°.
const float nan = std::numeric_limits<float>::quiet_NaN();
auto nanMove = makeCommand(nan, 0, 0);
check(
!planner.prepare(current, nanMove, plan),
"Reject NaN coordinate");
// Р‘С‹СЃС‚СЂРѕРµ РїРµСЂРµРјРµС‰РµРЅРёРµ РЅРµ РґРѕР»Р¶РЅРѕ Р·Р°РІРёСЃРµС‚СЊ РѕС‚ F.
auto rapidMove = makeCommand(10, 0, 0, 0, true);
check(
planner.prepare(current, rapidMove, plan),
"Rapid move uses configured maximum feed");
}
void testDdaCompletion()
{
    KB::Motion::MotionPlanner planner;
    KB::Motion::MotionPlan plan;

    const KB::Motion::Position current{0, 0, 0};
    const auto command = makeCommand(1, 0.5f, 0.2f);

    const bool prepared = planner.prepare(current, command, plan);

    if (!prepared)
    {
        check(false, "DDA completion: plan preparation");
        return;
    }

    // РЎРѕС…СЂР°РЅСЏРµРј РёСЃС…РѕРґРЅРѕРµ РєРѕР»РёС‡РµСЃС‚РІРѕ СЃРѕР±С‹С‚РёР№.
    const uint32_t expectedEvents = plan.totalSteps;

    // РџСЂРѕРІРµСЂСЏРµРј С‚РѕС‡РЅРѕСЃС‚СЊ DDA РЅР° РѕС‚РґРµР»СЊРЅРѕР№ РєРѕРїРёРё.
    const bool correctDda = verifyDda(planner, plan);

    // РўРµРїРµСЂСЊ РѕС‚РґРµР»СЊРЅРѕ РїСЂРѕРІРµСЂСЏРµРј Р·Р°РІРµСЂС€РµРЅРёРµ РёСЃС…РѕРґРЅРѕРіРѕ РїР»Р°РЅР°.
    uint8_t mask = 0;
    bool allEventsGenerated = true;

    for (uint32_t i = 0; i < expectedEvents; ++i)
    {
        if (!planner.nextStepMask(plan, mask))
        {
            allEventsGenerated = false;
            break;
        }
    }

    // РџРѕСЃР»Рµ РїРѕСЃР»РµРґРЅРµРіРѕ СЃРѕР±С‹С‚РёСЏ РЅРѕРІС‹С… С€Р°РіРѕРІ Р±С‹С‚СЊ РЅРµ РґРѕР»Р¶РЅРѕ.
    const bool stopped =
        !planner.nextStepMask(plan, mask);

    check(
        correctDda &&
        allEventsGenerated &&
        stopped &&
        plan.completedSteps == expectedEvents,
        "DDA completes exactly once and stops");
}
}
int main()
{
std::cout << "\n";
std::cout << "====================================\n";
std::cout << " KB CNC v2.4 - MotionPlanner Tests\n";
std::cout << "====================================\n\n";
testSingleAxisX();
testSingleAxisY();
testSingleAxisZ();
testDiagonalXY();
testSpatialXYZ();
testNegativeDirection();
testInvalidCommands();
testDdaCompletion();
std::cout << "\n====================================\n";
std::cout << " Tests passed: " << testsPassed << '\n';
std::cout << " Tests failed: " << testsFailed << '\n';
std::cout << "====================================\n";
return testsFailed == 0 ? 0 : 1;
}
