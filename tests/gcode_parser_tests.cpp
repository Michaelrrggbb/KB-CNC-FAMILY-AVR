#include "gcode/gcode_parser.h"

#include <stdint.h>
#include <cstdio>
#include <string.h>
#include <string>

using namespace KB::GCode;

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

    bool parseAs(GCodeParser& parser, const char* line, GCodeType type)
    {
        GCodeCommand command{};
        return parser.parse(line, command) && command.type == type;
    }

    std::string withChecksum(const char* body)
    {
        uint8_t checksum = 0;
        for (const char* p = body; *p; ++p)
            checksum ^= static_cast<uint8_t>(*p);

        char suffix[16]{};
        std::snprintf(suffix, sizeof(suffix), "*%u", checksum);
        return std::string(body) + suffix;
    }
}

int main()
{
    GCodeParser parser;
    GCodeCommand command{};

    std::printf("========================================\n");
    std::printf(" KB CNC v2.5 - GCodeParser Tests\n");
    std::printf("========================================\n");

    check(parser.parse("G1 X10 Y-2.5 Z0.25 F120", command) &&
          command.type == GCodeType::LinearMove &&
          command.hasX && command.hasY && command.hasZ && command.hasF &&
          command.x == 10.0f && command.y == -2.5f &&
          command.z == 0.25f && command.feedRate == 120.0f,
          "Parse complete linear move");

    check(parser.parse("G0X10Y20Z-1", command) &&
          command.type == GCodeType::RapidMove &&
          command.x == 10.0f && command.y == 20.0f && command.z == -1.0f,
          "Parse compact words without spaces");

    check(parseAs(parser, "G20", GCodeType::SetInches),
          "Recognize G20 inch mode");
    check(parseAs(parser, "G21", GCodeType::SetMillimeters),
          "Recognize G21 millimeter mode");
    check(parseAs(parser, "G90", GCodeType::SetAbsolutePositioning),
          "Recognize G90 absolute mode");
    check(parseAs(parser, "G91", GCodeType::SetRelativePositioning),
          "Recognize G91 relative mode");
    check(parseAs(parser, "G92 X0 Y0 Z0", GCodeType::SetPosition),
          "Parse G92 coordinate assignment");

    check(parser.parse("N12 G1 X1.5 F30 (rough pass)", command) &&
          command.type == GCodeType::LinearMove &&
          command.hasX && command.hasF,
          "Parse numbered line and parenthesis comment");

    check(parser.parse("G1 X1 Y2 ; end-of-line comment", command) &&
          command.hasX && command.hasY,
          "Parse semicolon comment");

    const std::string checked = withChecksum("N1 G1 X1");
    check(parser.parse(checked.c_str(), command) &&
          command.type == GCodeType::LinearMove && command.x == 1.0f,
          "Accept valid XOR checksum");

    check(!parser.parse("G1 X1 X2", command) &&
          parser.lastError() == GCodeError::InvalidCommand,
          "Reject duplicate axis word");

    check(!parser.parse("G1 Xnan", command),
          "Reject NaN coordinate");

    check(!parser.parse("G1 Xinf", command),
          "Reject infinite coordinate");

    check(!parser.parse("G1 X1e999", command),
          "Reject numeric overflow");

    check(!parser.parse("G1 F100", command),
          "Reject motion without coordinates");

    check(!parser.parse("G1 X1 A2", command) &&
          parser.lastError() == GCodeError::UnsupportedCommand,
          "Reject unsupported parameter");

    check(parser.parse("G2 X10 Y0 I5 J0 F60", command) &&
          command.type == GCodeType::ArcClockwise &&
          command.hasX && command.hasY && command.hasI && command.hasJ &&
          command.i == 5.0f && command.j == 0.0f,
          "Parse clockwise arc with I/J offsets");

    check(parser.parse("G3 I-5 J0", command) &&
          command.type == GCodeType::ArcCounterClockwise &&
          !command.hasX && !command.hasY && command.hasI && command.hasJ,
          "Parse full-circle counter-clockwise arc");

    check(!parser.parse("G2 X10 Y0", command) &&
          parser.lastError() == GCodeError::InvalidCommand,
          "Reject arc without center offset");

    check(!parser.parse("G1 X1 I2", command) &&
          parser.lastError() == GCodeError::InvalidCommand,
          "Reject I/J on linear move");

    check(parseAs(parser, "M115", GCodeType::ReportController),
          "Recognize controller information request");

    check(!parser.parse("G1 X1*0", command),
          "Reject invalid checksum");

    check(!parser.parse("G1 X", command) &&
          parser.lastError() == GCodeError::InvalidNumber,
          "Reject missing numeric value");

    check(!parser.parse("   ", command) &&
          parser.lastError() == GCodeError::EmptyLine,
          "Classify empty line");

    std::printf("----------------------------------------\n");
    std::printf("Tests passed: %d\n", passed);
    std::printf("Tests failed: %d\n", failed);
    return failed == 0 ? 0 : 1;
}
