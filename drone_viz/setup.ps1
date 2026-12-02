$ErrorActionPreference = "Stop"
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Venv = Join-Path $Here ".venv"
Write-Host "Crazyflie visualization toolkit setup"
$py = Get-Command py -ErrorAction SilentlyContinue
if (-not $py) { throw "Python launcher 'py' was not found. Install 64-bit Python 3.12 and tick Add python.exe to PATH." }
$version = & py -3.12 -c "import sys; print(f'{sys.version_info.major}.{sys.version_info.minor}')" 2>$null
if ($LASTEXITCODE -ne 0 -or $version -ne "3.12") { throw "Python 3.12 is required. Install it from python.org, then rerun this script." }
if (-not (Test-Path -LiteralPath $Venv)) { Write-Host "Creating isolated environment at $Venv"; & py -3.12 -m venv $Venv }
$python = Join-Path $Venv "Scripts\python.exe"
Write-Host "Updating pip and installing pinned dependencies"
& $python -m pip install --upgrade pip
& $python -m pip install -r (Join-Path $Here "requirements.txt")
Write-Host "Running environment doctor"
Push-Location (Split-Path -Parent $Here)
try { & $python -m drone_viz.doctor } finally { Pop-Location }
Write-Host "Done. Activate with: .\drone_viz\.venv\Scripts\Activate.ps1"
