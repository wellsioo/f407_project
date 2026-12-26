param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'

function Invoke-GongxunTest {
    param([string]$Name, [string[]]$Sources)
    $binary = ".\Build\tests\$Name.exe"
    & $Compiler -std=c99 -Wall -Wextra -Werror -pedantic @includes @Sources -o $binary
    if ($LASTEXITCODE -ne 0) { throw "Compile failed: $Name" }
    & $binary
    if ($LASTEXITCODE -ne 0) { throw "Test failed: $Name ($LASTEXITCODE)" }
}

Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    New-Item -ItemType Directory -Force -Path 'Build\tests' | Out-Null
    # The offline manual embeds the same field definitions as the host and F407.
    $catalog = [IO.File]::ReadAllText((Resolve-Path 'Config/race_fields.def').Path).Replace([string][char]13,'').Trim()
    $matchesFound = 0
    foreach ($file in Get-ChildItem -LiteralPath 'Docs' -Filter '*.html' -File) {
        $html = [IO.File]::ReadAllText($file.FullName).Replace([string][char]13,'')
        if ($html -match '(?s)<script type="text/plain" id="catalog">(.*?)</script>') {
            if ($Matches[1].Trim() -cne $catalog) { throw "Refresh #catalog in $($file.Name) from Config/race_fields.def" }
            ++$matchesFound
        }
    }
    if ($matchesFound -ne 1) { throw 'Expected one offline calibration catalog' }
    Write-Output 'PASS offline manual and firmware parameter catalog match'
    $includes = @('-ITests/bench','-IApp','-IBoard','-IControl','-IService','-IConfig','-IMission')
    $modules = [ordered]@{
        'imu' = 'Devices/Imu/jy901s'
        'stepper' = 'Devices/Stepper/zdt_xs'
        'task_code' = 'Mission/task_code'
    }
    $sources = @()
    foreach ($test in $modules.Keys) {
        $module = $modules[$test]
        $name = Split-Path -Leaf $module
        $includes += "-I$(Split-Path -Parent $module)"
        $sources += "$module.c"
        $suite = @("Tests/$test/test_$name.c", "$module.c")
        if ($test -eq 'task_code') { $suite += 'Mission/match.c' }
        Invoke-GongxunTest $test $suite
    }
    Invoke-GongxunTest 'profile' @('Tests/bench/mock_flash.c','Tests/bench/test_store.c','Config/race_config.c','Service/profile_store.c')
    $race = @('Config/race_config.c','Mission/match.c','Mission/recipe.c','Mission/race.c',
              'Mission/route.c','Mission/vision_gate.c','Mission/rehearsal.c','Service/race_status.c','Service/fault_log.c')
    Invoke-GongxunTest 'race' ($race + @('Mission/task_code.c','Tests/race/test_race.c'))
    $sources += @('App/fixed_start.c','App/arm_fold.c','App/process_test.c','Service/profile_store.c','Tests/bench/mock_flash.c')
    $sources += $race + @('App/debug_race.c','App/pi_diag.c','App/race_app.c','Service/race_io.c','Service/pi_link.c','Service/scoreboard.c')
    Invoke-GongxunTest 'chassis' @('Tests/chassis/test_chassis.c','Control/chassis.c','Control/heading.c')
    Invoke-GongxunTest 'pose_filter' @('Tests/chassis/test_pose_filter.c','Control/chassis.c',
        'Control/heading.c','Control/drive.c','Control/pose_filter.c')
    $sources += 'Control/pose_filter.c'
    Invoke-GongxunTest 'imu_xy'  @('Tests/imu/test_imu_xy.c','Control/imu_xy.c')
    $sources += @('Control/chassis.c','Control/heading.c','Control/imu_xy.c','Tests/bench/test_bench.c','App/bench.c','App/console.c',
                  'App/debug_arm.c','Service/arm_link.c','Control/arm.c',
                  'App/debug_devices.c','App/debug_motion.c','Control/drive.c','Service/axis_pack.c',
                  'Service/attitude.c','Service/motor_bus.c','Mission/mission.c','Board/serial.c','Board/servo_pwm.c')
    Invoke-GongxunTest 'fp_arm' @('Tests/fp/test_arm.c','Service/fp_arm.c','Mission/recipe.c','Config/race_config.c','Control/arm.c')
    $sources += @('App/fp_app.c','Service/fp_session.c','Service/fp_wire.c','Service/fp_arm.c','Service/fp_drive.c')
    Invoke-GongxunTest 'bench' $sources
    Write-Output "PASS: $($modules.Count) protocol suites, race, chassis and bench integration"
} finally {
    Pop-Location
}
