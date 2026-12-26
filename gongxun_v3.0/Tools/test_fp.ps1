param([string]$Reference = (Join-Path $PSScriptRoot '..\..\rpi_backup\gx_ws\src\gx_control\src'))
$ErrorActionPreference = 'Stop'
$peer = (Resolve-Path -LiteralPath $Reference).Path
foreach ($file in 'core.hpp','executor.hpp','mission.hpp') {
    if (!(Test-Path -LiteralPath (Join-Path $peer $file) -PathType Leaf)) {
        throw "Missing Pi backup header: $peer\$file"
    }
}

# Use the installed VS compiler for C++17. Keep its environment local to this test.
function Import-FpToolchain {
    if (Get-Command cl.exe -CommandType Application -ErrorAction SilentlyContinue) { return }
    $where = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
    if (!(Test-Path -LiteralPath $where)) { throw 'Visual Studio 2022 C++ tools required' }
    $vs = & $where -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
    if (!$vs) { throw 'Install the x64 C++ toolset in Visual Studio' }
    $vcvars = Join-Path $vs 'VC\Auxiliary\Build\vcvars64.bat'
    $vars = & $env:ComSpec /d /c "call ""$vcvars"" >nul && set"
    if ($LASTEXITCODE) { throw 'Failed to initialize MSVC' }
    foreach ($line in $vars) {
        if ($line -match '^(Path|INCLUDE|LIB|LIBPATH)=(.*)$') {
            [Environment]::SetEnvironmentVariable($Matches[1], $Matches[2], 'Process')
        }
    }
}

$previous = @{}
foreach ($name in 'Path','INCLUDE','LIB','LIBPATH') {
    $previous[$name] = [Environment]::GetEnvironmentVariable($name, 'Process')
}
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    Import-FpToolchain
    $out = 'Build\tests\fp'
    New-Item -ItemType Directory -Force -Path $out | Out-Null
    $options = @('/nologo','/utf-8','/W4','/WX','/IService','/IConfig','/IMission')
    Write-Output "Pi peer: $peer\executor.hpp"
    foreach ($module in 'fp_wire','fp_session') {
        & cl.exe @options /std:c11 /c "Service\$module.c" "/Fo$out\$module.obj"
        if ($LASTEXITCODE) { throw "C build failed: $module" }
    }
    & cl.exe @options /std:c++17 /EHsc "/external:I$peer" /external:W0 'Tests\fp\test_peer.cpp' "/Fo$out\test_peer.obj" "/Fe$out\test_peer.exe" "$out\fp_wire.obj" "$out\fp_session.obj"
    if ($LASTEXITCODE) { throw 'FP peer build failed' }
    & ".\$out\test_peer.exe"
    if ($LASTEXITCODE) { throw "FP test failed ($LASTEXITCODE)" }
} finally {
    Pop-Location
    foreach ($name in $previous.Keys) {
        [Environment]::SetEnvironmentVariable($name, $previous[$name], 'Process')
    }
}
