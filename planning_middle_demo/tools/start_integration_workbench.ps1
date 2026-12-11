$ErrorActionPreference = 'Stop'
$repoPath = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
$env:MARL_WORKBENCH_OUTPUTS = Join-Path $repoPath '.work/integration_20261211/runs'
$env:MARL_NAV_NATIVE = 'off'
$env:PYTHONIOENCODING = 'utf-8'
New-Item -ItemType Directory -Force $env:MARL_WORKBENCH_OUTPUTS | Out-Null
Set-Location -LiteralPath $repoPath
python planning_middle_demo/workbench_server.py --port 8877 @args
