# Windows build with g++. From the repository root:
#   .\build.ps1         builds everything and runs the tests
#   .\build.ps1 study   also runs every experiment (writes out/*.csv)

$ErrorActionPreference = "Stop"
New-Item -ItemType Directory -Force build, out | Out-Null

$core = @(
    "src/truth/contact.cpp",
    "src/math/vec3.cpp", "src/truth/descent.cpp", "src/truth/terrain.cpp", "src/truth/vehicle.cpp",
    "src/sensors/noise.cpp", "src/sensors/imu.cpp", "src/sensors/imu3.cpp", "src/sensors/range.cpp",
    "src/sensors/slantrange.cpp", "src/sensors/terrainmap.cpp",
    "src/experiments/sim.cpp", "src/experiments/scenarios.cpp"
)
$onboard = $core + @(
    "src/estimator/kalman.cpp", "src/diagnosis/discriminator.cpp", "src/decision/decision.cpp",
    "src/experiments/onboard.cpp", "src/experiments/scorer.cpp", "src/experiments/runner.cpp"
)
$closed = $onboard + @(
    "src/control/descent_control.cpp", "src/control/attitude_control.cpp", "src/control/guidance.cpp",
    "src/experiments/landing.cpp", "src/experiments/flight.cpp"
)

function Build($out, $files) {
    g++ -std=c++17 -Wall -O2 @files -o "build/$out.exe"
    if ($LASTEXITCODE -ne 0) { throw "build of $out failed" }
}

Build "lander" ($core + "src/experiments/main.cpp")
Build "study" ($closed + "src/experiments/study.cpp")
Build "test_identical" ($core + "tests/test_identical.cpp")
Build "test_filter" ($core + "src/estimator/kalman.cpp", "tests/test_filter.cpp")
Build "test_decision" @("src/decision/decision.cpp", "tests/test_decision.cpp")
Build "test_discriminator" ($onboard + "tests/test_discriminator.cpp")
Build "test_onboard" ($onboard + "tests/test_onboard.cpp")
Build "test_control" ($closed + "tests/test_control.cpp")
Build "test_6dof" ($closed + "tests/test_6dof.cpp")
Build "test_atlas" ($closed + "tests/test_atlas.cpp")
Build "test_contact" ($core + "tests/test_contact.cpp")

foreach ($t in "test_identical", "test_filter", "test_decision", "test_discriminator", "test_onboard", "test_control", "test_6dof", "test_atlas", "test_contact") {
    & "./build/$t.exe"
    if ($LASTEXITCODE -ne 0) { throw "$t failed" }
}

if ($args -contains "study") {
    ./build/study.exe
}
