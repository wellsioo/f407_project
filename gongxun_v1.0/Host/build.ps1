param([switch]$Test,[switch]$Snapshots)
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
    "/resource:$PSScriptRoot\Shell.xaml,Shell.xaml")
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
