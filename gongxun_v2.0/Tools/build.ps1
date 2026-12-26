param([string]$UV4 = '')
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
if (-not $UV4) {
    $mdk = Get-ItemProperty 'HKLM:\SOFTWARE\WOW6432Node\Keil\Products\MDK' -ErrorAction SilentlyContinue
    if ($mdk) { $UV4 = Join-Path (Split-Path -Parent $mdk.Path.TrimEnd('\')) 'UV4\UV4.exe' }
}
if (-not $UV4 -or -not (Test-Path -LiteralPath $UV4)) {
    foreach ($candidate in @('D:\Program Files (x86)\MDK\UV4\UV4.exe', 'C:\Keil_v5\UV4\UV4.exe', 'D:\Keil_v5\UV4\UV4.exe')) {
        if (Test-Path -LiteralPath $candidate) { $UV4 = $candidate; break }
    }
}
if (-not $UV4 -or -not (Test-Path -LiteralPath $UV4)) { throw 'Pass -UV4 <path to UV4.exe>' }
$buildDir = Join-Path $projectRoot 'Build'
New-Item -ItemType Directory -Force -Path $buildDir | Out-Null
$log = Join-Path $buildDir 'rebuild.log'
$hex = Join-Path $buildDir 'gongxun_v2.hex'
if (Test-Path -LiteralPath $log) { Remove-Item -LiteralPath $log }
if (Test-Path -LiteralPath $hex) { Remove-Item -LiteralPath $hex }
$proc = Start-Process -FilePath $UV4 -WorkingDirectory $projectRoot -ArgumentList '-r gongxun_v2.uvprojx -t gongxun_v2 -o .\Build\rebuild.log -j0' -WindowStyle Hidden -Wait -PassThru
$report = Get-Content -LiteralPath $log -Raw
Write-Output $report
if ($proc.ExitCode -gt 1 -or $report -notmatch '\b0 Error\(s\)' -or -not (Test-Path -LiteralPath $hex)) {
    throw "Keil rebuild failed: $($proc.ExitCode)"
}
# Verify the actual image, even if a later GUI edit widens IROM1.
$base = 0
foreach ($line in [IO.File]::ReadLines($hex)) {
    $kind = $line.Substring(7, 2)
    if ($kind -eq '04') { $base = [Convert]::ToInt32($line.Substring(9, 4), 16) * 65536 }
    if ($kind -eq '02') { $base = [Convert]::ToInt32($line.Substring(9, 4), 16) * 16 }
    if ($kind -eq '00') {
        $start = $base + [Convert]::ToInt32($line.Substring(3, 4), 16)
        $end = $start + [Convert]::ToInt32($line.Substring(1, 2), 16)
        if ($start -lt 0x08000000 -or $end -gt 0x08020000) {
            throw 'Flash image overlaps reserved configuration or fault log sectors.'
        }
    }
}
Write-Output "HEX: $hex"
