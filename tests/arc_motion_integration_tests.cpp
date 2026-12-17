#include "motion/arc_interpolator.h"
#include "motion/motion_engine.h"
#include "config/machine_config.h"

#include <math.h>
#include <cstdio>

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
            std::printf("[PASS] %s\n", name);
        }
        else
        {
            ++failed;
            std::printf("[FAIL] %s\n", name);
        }
    }
}

int main()
{
    ArcInterpolator arc;
    ArcDefinition definition{};
    definition.start = {10.0f, 0.0f, 0.0f};
    definition.target = {0.0f, 10.0f, 2.0f};
    definition.offsetI = -10.0f;
    definition.offsetJ = 0.0f;
    definition.direction = ArcDirection::CounterClockwise;
    definition.chordToleranceMm = 0.5f;
    definition.maxSegments = 128;

    check(arc.prepare(definition), "prepare 3D helical arc");

    Position current = definition.start;
    uint32_t generated = 0;
    bool allSegmentsPrepared = true;
    bool allSegmentsCompleted = true;

    for (uint16_t i = 1; i <= arc.segmentCount(); ++i)
    {
        Position target{};
        if (!arc.point(i, target))
        {
            allSegmentsPrepared = false;
            break;
        }

        MotionCommand command{};
        command.target = target;
        command.feedRate = 30.0f;
        command.rapid = false;

        MotionEngine engine;
        if (!engine.prepare(current, command))
        {
            allSegmentsPrepared = false;
            break;
        }

        MotionEvent event{};
        uint32_t segmentEvents = 0;
        while (engine.nextEvent(event))
        {
            if (!event.valid)
                allSegmentsCompleted = false;
            ++segmentEvents;
        }

        if (engine.state() != MotionEngineState::Completed || segmentEvents == 0)
            allSegmentsCompleted = false;

        generated += segmentEvents;
        current = target;
    }

    check(allSegmentsPrepared, "every arc chord accepted by MotionEngine");
    check(allSegmentsCompleted, "every arc chord generates a complete event stream");
    check(generated > 0, "arc produces STEP events across all segments");
    check(std::fabs(current.x - definition.target.x) < 1e-6f &&
          std::fabs(current.y - definition.target.y) < 1e-6f &&
          std::fabs(current.z - definition.target.z) < 1e-6f,
          "final helical arc endpoint is exact");

    std::printf("----------------------------------------\n");
    std::printf("Tests passed: %d\n", passed);
    std::printf("Tests failed: %d\n", failed);
    return failed == 0 ? 0 : 1;
}
