$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$oldPath = $env:PYTHONPATH
$oldEncoding = $env:PYTHONUTF8
try {
    $env:PYTHONUTF8 = '1'
    $env:PYTHONPATH = "$root\Pi;$root\Build\pydeps;$oldPath"
    & python -B "$root\Pi\main.py" --check
    if ($LASTEXITCODE -ne 0) { throw 'Pi settings check failed' }
    & python -B -m unittest discover -s "$root\Tests\pi" -v
    if ($LASTEXITCODE -ne 0) { throw 'Pi tests failed' }
} finally {
    $env:PYTHONPATH = $oldPath
    $env:PYTHONUTF8 = $oldEncoding
}
