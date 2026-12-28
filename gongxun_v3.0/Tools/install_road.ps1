param([string]$Target = 'luffy@luffy.local')
# Explicit one-time installation. No credentials in the project or process arguments.
$ErrorActionPreference = 'Stop'
if ($Target -notmatch '^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$') { throw 'Use user@host' }
$root = Split-Path -Parent $PSScriptRoot
& ssh $Target 'mkdir -p ~/gongxun-road/Calibration/process2-20261227 ~/.config/systemd/user && python3 -c "import cv2,numpy"'
if ($LASTEXITCODE) { throw 'SSH or Python dependency check failed' }
& scp -r "$root/Pi" "${Target}:gongxun-road/"
if ($LASTEXITCODE) { throw 'Pi code transfer failed' }
& scp "$root/Calibration/process2-20261227/process-rings.npz" "${Target}:gongxun-road/Calibration/process2-20261227/"
if ($LASTEXITCODE) { throw 'Template transfer failed' }
& scp "$PSScriptRoot/gongxun-road.service" "${Target}:.config/systemd/user/"
if ($LASTEXITCODE) { throw 'Service transfer failed' }
& ssh -t $Target 'systemctl --user daemon-reload && systemctl --user enable gongxun-road && systemctl --user restart gongxun-road && loginctl enable-linger "$(whoami)" && sleep 2 && python3 -c "import urllib.request as u; print(u.urlopen(''http://127.0.0.1:8766/status'',timeout=3).read())"'
if ($LASTEXITCODE) { throw 'Check systemd user session, linger permission and journalctl --user -u gongxun-road' }
