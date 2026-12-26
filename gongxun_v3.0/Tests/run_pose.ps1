param([string]$Gcc = 'gcc')
$ErrorActionPreference = 'Stop'
Push-Location (Split-Path $PSScriptRoot -Parent)
try {
    New-Item -ItemType Directory -Force Build | Out-Null
    $flags = @('-std=c99','-O2','-Wall','-Wextra','-Werror','-ITests/bench','-IApp',
        '-IService','-IBoard','-IControl','-IMission','-IConfig','-IDevices/Imu','-IDevices/Stepper')
    function Invoke-PoseTest([string]$Name, [string[]]$Sources) {
        $binary = Join-Path $PWD "Build/$Name.exe"
        & $Gcc @flags @Sources -lm -o $binary
        if ($LASTEXITCODE) { throw "Compilation failed for $Name" }
        & $binary
        if ($LASTEXITCODE) { throw "Test failed for $Name" }
    }
    Invoke-PoseTest 'test_chassis' @('Tests/chassis/test_chassis.c','Control/chassis.c','Control/heading.c')
    Invoke-PoseTest 'test_imu_xy' @('Tests/imu/test_imu_xy.c','Control/imu_xy.c','Devices/Imu/jy901s.c')
    Invoke-PoseTest 'test_jy901s' @('Tests/imu/test_jy901s.c','Devices/Imu/jy901s.c')
    Invoke-PoseTest 'test_pose_filter' @('Tests/chassis/test_pose_filter.c','Control/chassis.c',
        'Control/heading.c','Control/drive.c','Control/pose_filter.c')
    $src = Get-ChildItem App,Service,Control,Mission,Config,Devices/Imu,Devices/Stepper -Filter *.c -File |
        Where-Object { $_.Name -notin 'main.c','runtime.c' } | Select-Object -ExpandProperty FullName
    Invoke-PoseTest 'test_bench' (@('Tests/bench/test_bench.c','Tests/bench/mock_flash.c',
        'Board/serial.c','Board/servo_pwm.c') + $src)
} finally {
    Pop-Location
}
