$ErrorActionPreference = "Stop"
Set-Location -LiteralPath (Split-Path -Parent $PSScriptRoot)

py -3.13 scripts\detect_runtime_devices.py @args
