$ErrorActionPreference = "Stop"

$repoRoot = Split-Path -Parent $PSScriptRoot
$buildRoot = Join-Path ([System.IO.Path]::GetTempPath()) "26EDC_C_car-host-tests"
$testExecutable = Join-Path $buildRoot "digital_line_tracker_test.exe"
$encoderTestExecutable = Join-Path $buildRoot "quadrature_encoder_test.exe"
$lineFollowTestExecutable = Join-Path $buildRoot "line_follow_controller_test.exe"
$lineFollowCourseTestExecutable = Join-Path $buildRoot "line_follow_course_test.exe"
$programSelectorTestExecutable = Join-Path $buildRoot "program_selector_test.exe"
$motorCalibrationTestExecutable = Join-Path $buildRoot "motor_calibration_test.exe"
$emmStepperTestExecutable = Join-Path $buildRoot "emm_stepper_protocol_test.exe"
$waterPipeAxisTestExecutable = Join-Path $buildRoot "water_pipe_axis_test.exe"
$k230VisionTestExecutable = Join-Path $buildRoot "k230_vision_protocol_test.exe"
$ballBalanceTestExecutable = Join-Path $buildRoot "ball_balance_controller_test.exe"
$gcc = (Get-Command gcc -ErrorAction Stop).Source

New-Item -ItemType Directory -Force -Path $buildRoot | Out-Null

& $gcc `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -I (Join-Path $repoRoot "module\line_tracker") `
    (Join-Path $repoRoot "tests\digital_line_tracker_test.c") `
    (Join-Path $repoRoot "module\line_tracker\digital_line_tracker.c") `
    -o $testExecutable

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $testExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $gcc `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -I (Join-Path $repoRoot "module\encoder") `
    (Join-Path $repoRoot "tests\quadrature_encoder_test.c") `
    (Join-Path $repoRoot "module\encoder\quadrature_encoder.c") `
    -o $encoderTestExecutable

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $encoderTestExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $gcc `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -I (Join-Path $repoRoot "module\control\line_follow_controller") `
    -I (Join-Path $repoRoot "application\line_follow") `
    (Join-Path $repoRoot "tests\line_follow_controller_test.c") `
    (Join-Path $repoRoot "module\control\line_follow_controller\line_follow_controller.c") `
    (Join-Path $repoRoot "application\line_follow\line_follow_profiles.c") `
    -o $lineFollowTestExecutable

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $lineFollowTestExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $gcc `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -I (Join-Path $repoRoot "module\line_follow_course") `
    (Join-Path $repoRoot "tests\line_follow_course_test.c") `
    (Join-Path $repoRoot "module\line_follow_course\line_follow_course.c") `
    -o $lineFollowCourseTestExecutable

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $lineFollowCourseTestExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $gcc `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -I (Join-Path $repoRoot "module\program_selector") `
    (Join-Path $repoRoot "tests\program_selector_test.c") `
    (Join-Path $repoRoot "module\program_selector\program_selector.c") `
    -o $programSelectorTestExecutable

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $programSelectorTestExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $gcc `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -I (Join-Path $repoRoot "module\motor_calibration") `
    (Join-Path $repoRoot "tests\motor_calibration_test.c") `
    (Join-Path $repoRoot "module\motor_calibration\motor_calibration.c") `
    -o $motorCalibrationTestExecutable

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $motorCalibrationTestExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

# Emm协议层不依赖MCU寄存器，可在宿主机上直接验证命令字节和大端解析。
$gcc = (Get-Command gcc -ErrorAction Stop).Source
& $gcc `
    -std=c11 `
    -Wall `
    -Wextra `
    -Werror `
    -I (Join-Path $repoRoot "module\emm_stepper") `
    (Join-Path $repoRoot "tests\emm_stepper_protocol_test.c") `
    (Join-Path $repoRoot "module\emm_stepper\emm_stepper_protocol.c") `
    -o $emmStepperTestExecutable

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $emmStepperTestExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$waterPipeArguments = @("-std=c11", "-Wall", "-Wextra", "-Werror", "-I", (Join-Path $repoRoot "module\water_pipe_axis"), (Join-Path $repoRoot "tests\water_pipe_axis_test.c"), (Join-Path $repoRoot "module\water_pipe_axis\water_pipe_axis.c"), "-o", $waterPipeAxisTestExecutable)
& $gcc @waterPipeArguments

if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $waterPipeAxisTestExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$k230VisionArguments = @("-std=c11", "-Wall", "-Wextra", "-Werror", "-I", (Join-Path $repoRoot "module\k230_vision"), (Join-Path $repoRoot "tests\k230_vision_protocol_test.c"), (Join-Path $repoRoot "module\k230_vision\k230_vision_protocol.c"), "-o", $k230VisionTestExecutable)
& $gcc @k230VisionArguments
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $k230VisionTestExecutable
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

$ballBalanceArguments = @("-std=c11", "-Wall", "-Wextra", "-Werror", "-I", (Join-Path $repoRoot "module\control\ball_balance_controller"), "-I", (Join-Path $repoRoot "module\water_pipe_axis"), (Join-Path $repoRoot "tests\ball_balance_controller_test.c"), (Join-Path $repoRoot "module\control\ball_balance_controller\ball_balance_controller.c"), (Join-Path $repoRoot "module\water_pipe_axis\water_pipe_axis.c"), "-o", $ballBalanceTestExecutable)
& $gcc @ballBalanceArguments
if ($LASTEXITCODE -ne 0) {
    exit $LASTEXITCODE
}

& $ballBalanceTestExecutable
exit $LASTEXITCODE
