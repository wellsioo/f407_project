param([string]$GccPath='C:\mingw64\bin\gcc.exe')
$ErrorActionPreference='Stop'
$lapTestRoot=Split-Path $PSScriptRoot -Parent
Push-Location $lapTestRoot
try {
    foreach($lapMode in @('default','1','2')) {
        $lapTestExe=Join-Path $env:TEMP ('v44_laps_'+$lapMode+'_'+[guid]::NewGuid().ToString('N')+'.exe')
        $lapDefines=@()
        if($lapMode -ne 'default'){$lapDefines=@("-DPP_TASK_LAPS=$lapMode")}
        & $GccPath -std=c99 -Wall -Wextra -Werror @lapDefines -Ibsp/inc tests/lap_route_test.c bsp/scr/path_follower.c bsp/scr/path_plan.c -lm -o $lapTestExe
        if($LASTEXITCODE -ne 0){throw "Compilation failed for laps=$lapMode"}
        & $lapTestExe
        if($LASTEXITCODE -ne 0){throw "Route test failed for laps=$lapMode"}
    }
} finally {Pop-Location}
