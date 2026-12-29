param([string]$Target = 'luffy@luffy.local')
# Existing installation only. Keep the camera settings, templates and tray state.
$ErrorActionPreference = 'Stop'
if ($Target -notmatch '^[a-zA-Z0-9_.-]+@[a-zA-Z0-9_.-]+$') { throw 'Use user@host' }
$root = Split-Path -Parent $PSScriptRoot
$files = @("$root/Pi/road_service.py","$root/Pi/road_tray.py")
$stage = 'gongxun-road/tray-update-' + [guid]::NewGuid().ToString('N')
foreach ($file in $files) {
    if (!(Test-Path -LiteralPath $file -PathType Leaf)) { throw "Missing $file" }
}
& ssh $Target "test -f gongxun-road/Pi/road_service.py && mkdir $stage"
if ($LASTEXITCODE) { throw 'Check SSH and existing gongxun-road installation' }
& scp @files "${Target}:${stage}/"
if ($LASTEXITCODE) { throw 'Transfer failed, live files unchanged' }
$install = @'
set -eu
cd "$HOME/gongxun-road"
stage=STAGE_DIR
mkdir "$stage/backup"
cp -p Pi/road_service.py "$stage/backup/"
if test -f Pi/road_tray.py; then cp -p Pi/road_tray.py "$stage/backup/"; fi
echo "Backup: $HOME/gongxun-road/$stage/backup"
PYTHONPATH="$stage:Pi" python3 -B -c 'import road_service,road_tray; assert road_service.Tray is road_tray.Tray'
rollback() {
    cp -p "$stage/backup/road_service.py" Pi/
    if test -f "$stage/backup/road_tray.py"; then
        cp -p "$stage/backup/road_tray.py" Pi/
    else
        rm -f Pi/road_tray.py
    fi
    systemctl --user restart gongxun-road
}
trap rollback EXIT
mv "$stage/road_tray.py" Pi/
mv "$stage/road_service.py" Pi/
systemctl --user restart gongxun-road
python3 - <<'PY'
import re, time, urllib.request
def read(path):
    with urllib.request.urlopen("http://127.0.0.1:8766/"+path, timeout=2) as response:
        return response.read().decode().strip()
for _ in range(20):
    try:
        status, tray = read("status"), read("tray")
        if status == "ROAD 1 cameras=1" and re.fullmatch(r"TRAY [0-6]{3}", tray):
            print(status, tray)
            break
    except OSError:
        pass
    time.sleep(.5)
else:
    raise SystemExit("Camera or tray check failed, rolling back")
PY
trap - EXIT
'@
$install = $install.Replace('STAGE_DIR',($stage.Split('/')[-1])).Replace("`r","")
$data = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($install))
& ssh $Target "echo $data | base64 -d | sh"
if ($LASTEXITCODE) { throw 'Pi update failed. Check backup and service status.' }
