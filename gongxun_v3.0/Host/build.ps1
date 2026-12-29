param([switch]$Test,[switch]$Snapshots,[switch]$IfNeeded)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$fx = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319'
if (-not (Test-Path "$fx\csc.exe")) { $fx = Join-Path $env:WINDIR 'Microsoft.NET\Framework\v4.0.30319' }
$compiler = Join-Path $fx 'csc.exe'
if (-not (Test-Path -LiteralPath $compiler)) { throw 'Missing .NET Framework compiler' }
$outDir = Join-Path $root 'Build\Host'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$files = @(Get-ChildItem "$PSScriptRoot\Core","$PSScriptRoot\Demo","$PSScriptRoot\Modules","$PSScriptRoot\UI" -Filter '*.cs' -File | Select-Object -ExpandProperty FullName)
$bin = Join-Path $PSScriptRoot 'bin'
$dest = Join-Path $root 'Gongxun.exe'
$installedReplay = Join-Path $bin 'Gongxun.Replay.exe'
$raceSources = @(Get-ChildItem "$root\Mission" -Filter '*.c' -File | Select-Object -ExpandProperty FullName)
# A pull can replace, add or remove sources while leaving both ignored EXEs in place.
$inputs = $files + $raceSources + @($PSCommandPath,"$PSScriptRoot\Program.cs","$PSScriptRoot\Shell.xaml",
    "$root\Config\race_fields.def","$root\Config\race_config.c","$root\Service\race_status.c",
    "$root\Service\fault_log.c","$root\Tools\race_replay.c","$root\Tools\race_time.c","$root\Tools\race_time.h")
$inputs += @(Get-ChildItem "$root\Mission","$root\Config","$root\Service","$root\Board" -Filter '*.h' -File | Select-Object -ExpandProperty FullName)
$manifest = Join-Path $outDir 'installed.sha256'
function Get-HostBuildHashes([string[]]$Paths) {
    Get-FileHash -LiteralPath $Paths -Algorithm SHA256 | ForEach-Object {
        $_.Hash + ' ' + $_.Path.Substring($root.Length)
    }
}
$sourceHashes = @(Get-HostBuildHashes ($inputs | Sort-Object -Unique))
if ($IfNeeded -and !$Test -and !$Snapshots -and (Test-Path -LiteralPath $manifest) -and
    (Test-Path -LiteralPath $dest) -and (Test-Path -LiteralPath $installedReplay)) {
    $current = $sourceHashes + @(Get-HostBuildHashes @($dest,$installedReplay))
    if (($current -join "`n") -ceq ((Get-Content -LiteralPath $manifest -Encoding UTF8) -join "`n")) {
        Write-Output "Host up to date: $dest"
        return
    }
}
$options = @('/nologo','/codepage:65001','/optimize+','/warnaserror+','/langversion:5',
    '/r:System.dll','/r:System.Core.dll','/r:System.IO.Compression.dll',"/r:$fx\System.Xaml.dll","/r:$fx\WPF\WindowsBase.dll",
    "/r:$fx\WPF\PresentationFramework.dll","/r:$fx\WPF\PresentationCore.dll",
    "/resource:$PSScriptRoot\Shell.xaml,Shell.xaml",
    "/resource:$root\Config\race_fields.def,race_fields.def")
# The Windows replay links the exact portable C mission. No peripheral drivers.
$replay = Join-Path $outDir 'Gongxun.Replay.exe'
& gcc -std=c99 -O2 -Wall -Wextra -Werror -pedantic "-I$root\Mission" "-I$root\Config" "-I$root\Service" "-I$root\Board" @raceSources "$root\Config\race_config.c" "$root\Service\race_status.c" "$root\Service\fault_log.c" "$root\Tools\race_replay.c" "$root\Tools\race_time.c" -o $replay
if ($LASTEXITCODE -ne 0) { throw 'Failed to build race replay' }
New-Item -ItemType Directory -Force -Path $bin | Out-Null
Copy-Item -LiteralPath $replay -Destination $bin -Force
if ($Test -or $Snapshots) {
    $tests = @(Get-ChildItem "$PSScriptRoot\Tests" -Filter '*.cs' -File | Select-Object -ExpandProperty FullName)
    & $compiler @options /target:exe "/out:$outDir\HostTests.exe" @files @tests
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed to compile' }
    $mode = if ($Snapshots) { 'snapshots' } else { 'tests' }
    & "$outDir\HostTests.exe" $mode
    if ($LASTEXITCODE -ne 0) { throw 'Host test failure' }
}
& $compiler @options /target:winexe "/out:$outDir\Gongxun.exe" @files "$PSScriptRoot\Program.cs"
if ($LASTEXITCODE -ne 0) { throw 'Host failed to compile' }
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
($sourceHashes + @(Get-HostBuildHashes @($dest,$installedReplay))) | Set-Content -LiteralPath $manifest -Encoding UTF8
Write-Output "Host ready: $dest"
