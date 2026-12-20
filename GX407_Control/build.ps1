$ErrorActionPreference="Stop"
Set-Location $PSScriptRoot
$make=(Get-Command make.exe -ErrorAction SilentlyContinue | Select-Object -First 1).Source
if(!$make){$make=(Get-ChildItem D:\ST -Filter make.exe -Recurse | Select-Object -First 1).FullName}
if(!$make){throw 'GNU Make missing'}
$f=Get-Content Makefile -Raw
# CubeMX may append main.c twice. Deduplicate only the C source list.
$block=[regex]::Match($f,'(?ms)^C_SOURCES\s*=.*?(?=\r?\n\r?\n)')
if(!$block.Success){throw 'C_SOURCES section missing'}
$items=@(($block.Value.Split('=')[1] -split '\s+') | Where-Object {$_ -and $_ -ne '\'})
if($items -notcontains 'Core/Src/main.c'){throw 'main.c missing'}
$items=@(($items + @('Core/Src/field_hal.c','Core/Src/chassis_hal.c','Core/Src/chassis.c','Core/Src/gx_robot.c','Core/Src/gx_measured.c','Core/Src/gx_task.c','Core/Src/gx_control.c','Core/Src/gx_motor.c','Core/Src/gx_arm.c','Core/Src/gx_arm_port.c')) | Select-Object -Unique)
$replacement="C_SOURCES =  \`r`n"+($items -join " \`r`n")
$f=$f.Remove($block.Index,$block.Length).Insert($block.Index,$replacement)
if($f -ne (Get-Content Makefile -Raw)){[IO.File]::WriteAllText("$PSScriptRoot\Makefile",$f,[Text.UTF8Encoding]::new($false))}
New-Item -Type Directory -Force build | Out-Null
& $make -j4 all
if($LASTEXITCODE){throw 'Build failed'}
arm-none-eabi-size build/GX407.elf
