$ErrorActionPreference = "Stop"
Set-Location -LiteralPath (Split-Path -Parent $PSScriptRoot)

py -3.13 -m pip install --upgrade pip
py -3.13 -m pip install torch torchvision torchaudio --index-url https://download.pytorch.org/whl/cu124
py -3.13 -m pip install -r requirements.txt
py -3.13 scripts\check_yolo_model.py
