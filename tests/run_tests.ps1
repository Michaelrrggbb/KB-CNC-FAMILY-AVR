$ErrorActionPreference = "Stop"
$compiler = "g++"
$commonFlags = @(
"-std=c++17",
"-Wall",
"-Wextra",
"-Wpedantic",
"-Iinclude"
)
$buildDir = ".\tests\build"
New-Item -ItemType Directory -Force -Path $buildDir |
Out-Null
$suites = @(
@{
Name = "MOTION PLANNER"
Output = "$buildDir\planner_tests.exe"
Sources = @(
"src/motion/motion_planner.cpp",
"tests/motion_planner_tests.cpp"
)
},
@{
Name = "MOTION PROFILE"
Output = "$buildDir\profile_tests.exe"
Sources = @(
"src/motion/motion_profile.cpp",
"tests/motion_profile_tests.cpp"
)
},
@{
Name = "GCODE PARSER"
Output = "$buildDir\gcode_parser_tests.exe"
Sources = @(
"src/gcode/gcode_parser.cpp",
"tests/gcode_parser_tests.cpp"
)
},
@{
Name = "ARC INTERPOLATOR"
Output = "$buildDir\arc_interpolator_tests.exe"
Sources = @(
"src/motion/arc_interpolator.cpp",
"tests/arc_interpolator_tests.cpp"
)
},
@{
Name = "MOTION ENGINE"
Output = "$buildDir\engine_tests.exe"
Sources = @(
"src/motion/motion_planner.cpp",
"src/motion/motion_profile.cpp",
"src/motion/motion_engine.cpp",
"tests/motion_engine_tests.cpp"
)
},
@{
Name = "ARC MOTION INTEGRATION"
Output = "$buildDir\arc_motion_integration_tests.exe"
Sources = @(
"src/motion/arc_interpolator.cpp",
"src/motion/motion_planner.cpp",
"src/motion/motion_profile.cpp",
"src/motion/motion_engine.cpp",
"tests/arc_motion_integration_tests.cpp"
)
}
)
$totalFailed = 0
foreach ($suite in $suites)
{
Write-Host ""
Write-Host "=========================================="
Write-Host " $($suite.Name) TESTS"
Write-Host "=========================================="
$arguments = @()
$arguments += $commonFlags
$arguments += $suite.Sources
$arguments += @("-o", $suite.Output)
& $compiler @arguments
if ($LASTEXITCODE -ne 0)
{
Write-Host "[ERROR] Compilation failed: $($suite.Name)" -ForegroundColor Red
exit 1
}
& $suite.Output
if ($LASTEXITCODE -ne 0)
{
Write-Host "[ERROR] Tests failed: $($suite.Name)" -ForegroundColor Red
$totalFailed++
}
else
{
Write-Host "[OK] $($suite.Name) passed" -ForegroundColor Green
}
}
Write-Host ""
Write-Host "=========================================="
if ($totalFailed -eq 0)
{
Write-Host " ALL TEST SUITES PASSED " -ForegroundColor Green
}
else
{
Write-Host " FAILED SUITES: $totalFailed " -ForegroundColor Red
}
Write-Host "=========================================="
if ($totalFailed -ne 0)
{
exit 1
}
exit 0