$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
& (Join-Path $Root "scripts\auto_detect_and_run.ps1") @args
exit $LASTEXITCODE
