State Tests
===========

These host tests compile the actual state functions, main sketch, and motor
implementation with stand-ins for Arduino hardware and sensor reads. They check
manual requests, motor limits, the command timeout, stamina, state dispatch,
and stopping on either beacon frequency without changing the web input.

From the repository root, with a C++17-capable `g++` on PATH, run in PowerShell:

```powershell
$stateSources = (Get-ChildItem code/src/robot/src/states -Filter '*.cpp').FullName
$testExe = Join-Path $env:TEMP 'meam5100-state-tests.exe'
g++ -std=c++17 -Icode/test/states/support code/test/states/states.test.cpp code/src/robot/robot.cpp code/src/robot/src/sensors/motor/motor.cpp @stateSources -o $testExe
if ($LASTEXITCODE -eq 0) { & $testExe }
```

These tests do not replace an ESP32 build or a test on the robot.
