param([switch]$Test,[switch]$Snapshots,[switch]$HardwareOnly)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$fx = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319'
if (-not (Test-Path "$fx\csc.exe")) { $fx = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319' }
$compiler = Join-Path $fx 'csc.exe'
if (-not (Test-Path -LiteralPath $compiler)) { throw 'Missing .NET Framework compiler' }
$outDir = Join-Path $root 'Build\Host'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$files = @(Get-ChildItem "$PSScriptRoot\Core","$PSScriptRoot\Demo","$PSScriptRoot\Modules","$PSScriptRoot\UI" -Filter '*.cs' -File | Select-Object -ExpandProperty FullName)
$options = @('/nologo','/codepage:65001','/optimize+','/warnaserror+','/langversion:5',
    '/r:System.dll','/r:System.Core.dll',"/r:$fx\System.Xaml.dll","/r:$fx\WPF\WindowsBase.dll",
    "/r:$fx\WPF\PresentationFramework.dll","/r:$fx\WPF\PresentationCore.dll",
    "/resource:$PSScriptRoot\Shell.xaml,Shell.xaml",
    "/resource:$root\Config\race_fields.def,race_fields.def")
if ($HardwareOnly) {
    if ($Snapshots) { throw 'Replay tests require the complete Tools sources' }
    Write-Warning 'Hardware UI only. Offline race replay will not be built.'
} else {
    # The Windows replay links the exact portable C mission. No peripheral drivers.
    $replay = Join-Path $outDir 'Gongxun.Replay.exe'
    $raceSources = @(Get-ChildItem "$root\Mission" -Filter '*.c' -File | Select-Object -ExpandProperty FullName)
    & gcc -std=c99 -O2 -Wall -Wextra -Werror -pedantic "-I$root\Mission" "-I$root\Config" "-I$root\Service" "-I$root\Board" @raceSources "$root\Config\race_config.c" "$root\Service\race_status.c" "$root\Service\fault_log.c" "$root\Tools\race_replay.c" "$root\Tools\race_time.c" -o $replay
    if ($LASTEXITCODE -ne 0) { throw 'Failed to build race replay' }
    $bin = Join-Path $PSScriptRoot 'bin'
    New-Item -ItemType Directory -Force -Path $bin | Out-Null
    Copy-Item -LiteralPath $replay -Destination $bin -Force
}
if ($Test -or $Snapshots) {
    $tests = @(Get-ChildItem "$PSScriptRoot\Tests" -Filter '*.cs' -File | Select-Object -ExpandProperty FullName)
    & $compiler @options /target:exe "/out:$outDir\HostTests.exe" @files @tests
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed to compile' }
    $mode = if ($HardwareOnly) { 'chassis' } elseif ($Snapshots) { 'snapshots' } else { 'tests' }
    & "$outDir\HostTests.exe" $mode
    if ($LASTEXITCODE -ne 0) { throw 'Host test failure' }
}
& $compiler @options /target:winexe "/out:$outDir\Gongxun.exe" @files "$PSScriptRoot\Program.cs"
if ($LASTEXITCODE -ne 0) { throw 'Host failed to compile' }
$dest = Join-Path $root 'Gongxun.exe'
$image = Join-Path $outDir 'Gongxun.exe'
if (Test-Path -LiteralPath $dest) {
    # Preserve a running instance's mapped image without stopping the user's session.
    $stage = Join-Path $outDir 'next.exe'
    $previous = Join-Path $outDir ('previous-' + [guid]::NewGuid().ToString('N') + '.exe')
    Copy-Item -LiteralPath $image -Destination $stage -Force
    [System.IO.File]::Replace($stage, $dest, $previous)
} else {
    Copy-Item -LiteralPath $image -Destination $dest
}
Write-Output "Host ready: $dest"
