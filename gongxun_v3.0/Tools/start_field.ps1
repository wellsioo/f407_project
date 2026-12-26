param(
    [Parameter(Mandatory)][ValidatePattern('^[A-Za-z0-9_][A-Za-z0-9_.-]{0,31}@[A-Za-z0-9][A-Za-z0-9.-]{0,126}$')][string]$Target,
    [ValidateSet('full','radar','tunnel','check')][string]$Mode='check',
    [ValidatePattern('^/dev/[A-Za-z0-9_./:-]+$')][string]$Uart='/dev/ttyAMA0',
    [ValidatePattern('^/dev/[A-Za-z0-9_./:-]+$')][string]$Radar='/dev/ttyUSB0',
    [switch]$DryRun
)
$ErrorActionPreference='Stop'
$root=Split-Path -Parent $PSScriptRoot
$forward=@('-o','ExitOnForwardFailure=yes','-o','ServerAliveInterval=8','-o','ServerAliveCountMax=2','-L','127.0.0.1:8765:127.0.0.1:8765')
$folder='gx-field-'+[Guid]::NewGuid().ToString('N')
$files=Get-ChildItem -LiteralPath (Join-Path $root Pi) -File | Where-Object { $_.Extension -eq '.py' -or $_.Name -in 'settings.ini','requirements.txt' }
if ('field.py' -notin $files.Name -or 'settings.ini' -notin $files.Name) { throw 'Missing Pi directory.' }
if ($DryRun) { Write-Output "Offline check $Mode ($($files.Count) service files)"; return }
if ($Mode -eq 'tunnel') {
    & ssh.exe -N @forward $Target
} elseif ($Mode -eq 'check') {
    & ssh.exe $Target "hostname -I; ls -l /dev/ttyAMA* /dev/ttyUSB* /dev/video*; python3 -c 'import cv2,numpy,serial' && echo ready"
} else {
    $bundle=Join-Path (Join-Path $root Build) $folder
    New-Item -Path $bundle -ItemType Directory | Out-Null
    foreach ($file in $files) { Copy-Item -LiteralPath $file.FullName -Destination $bundle }
    Write-Host "Copying service to a new directory ~/$folder. No autostart."
    & scp.exe -r $bundle ($Target+':./')
    if ($LASTEXITCODE -ne 0) { throw 'Upload failed.' }
    $options="--uart $Uart --radar $Radar"
    if ($Mode -eq 'radar') { $options+=' --radar-only' }
    Write-Host 'Keep this window open. Ctrl+C stops this instance.'
    & ssh.exe -tt @forward $Target "cd $folder && python3 -u field.py $options"
}
if ($LASTEXITCODE -ne 0) { throw "SSH exited $LASTEXITCODE" }
