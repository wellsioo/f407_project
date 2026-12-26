param(
    [string]$Reference = (Join-Path $PSScriptRoot '..\..\GX407_Control'),
    [string]$Compiler = 'gcc'
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path -LiteralPath $Reference).Path
$header = Join-Path $root 'Core\Inc\gx_task.h'
$source = Join-Path $root 'Core\Src\gx_task.c'
if (!(Test-Path -LiteralPath $header -PathType Leaf) -or !(Test-Path -LiteralPath $source -PathType Leaf)) {
    throw "Expected Core/Inc/gx_task.h and Core/Src/gx_task.c in $root"
}
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    New-Item -ItemType Directory -Force -Path 'Build\tests' | Out-Null
    $binary = '.\Build\tests\compare_gx.exe'
    $sources = @('Tests/task_code/compare_gx.c','Config/race_config.c','Mission/task_code.c',
        'Mission/match.c','Mission/recipe.c','Mission/route.c','Mission/race.c',
        'Mission/vision_gate.c','Mission/rehearsal.c',$source)
    Write-Output "Reference: $source"
    & $Compiler -std=c99 -O2 -Wall -Wextra -Werror -pedantic -IMission -IConfig "-I$root\Core\Inc" @sources -o $binary
    if ($LASTEXITCODE -ne 0) { throw "Comparison build failed" }
    & $binary
    if ($LASTEXITCODE -ne 0) { throw "Comparison failed ($LASTEXITCODE)" }
} finally {
    Pop-Location
}
