param(
    [switch]$DryRun,
    [switch]$DetectOnly,
    [switch]$SkipDetect,
    [switch]$ProbeSerialOpen,
    [int]$MaxCameraIndex = 6,
    [int]$PreferredCameraIndex = 0,
    [ValidateSet("auto", "dshow", "msmf", "default")]
    [string]$CameraBackend = "auto",
    [string]$ExpectedLidarPort = "COM8",
    [string]$ExpectedMotorPort = "COM3",
    [ValidateSet("auto", "cpu", "0")]
    [string]$Device = "auto",
    [ValidateSet("menu", "any", "red_box", "blue_cylinder", "black_sphere", "green_star")]
    [string]$YoloClass = "any",
    [int]$CameraIndex = -1,
    [string]$LidarPort = "",
    [string]$MotorPort = ""
)

$ErrorActionPreference = "Stop"
$Root = Resolve-Path -LiteralPath (Join-Path $PSScriptRoot "..")
Set-Location -LiteralPath $Root

$DetectJson = Join-Path $Root "detected_runtime_devices.json"

function Format-CommandLine {
    param([string[]]$Parts)
    $quoted = foreach ($part in $Parts) {
        if ($part -match '[\s`"]') {
            '"' + ($part -replace '"', '\"') + '"'
        } else {
            $part
        }
    }
    return ($quoted -join " ")
}

function Select-YoloClass {
    $items = @(
        [pscustomobject]@{ No = "1"; Value = "any"; Label = "any - highest confidence target" },
        [pscustomobject]@{ No = "2"; Value = "red_box"; Label = "red_box" },
        [pscustomobject]@{ No = "3"; Value = "blue_cylinder"; Label = "blue_cylinder" },
        [pscustomobject]@{ No = "4"; Value = "black_sphere"; Label = "black_sphere" },
        [pscustomobject]@{ No = "5"; Value = "green_star"; Label = "green_star" }
    )

    while ($true) {
        Write-Host ""
        Write-Host "Select YOLO target class:"
        foreach ($item in $items) {
            Write-Host ("  {0}. {1}" -f $item.No, $item.Label)
        }
        $choice = (Read-Host "Enter 1-5").Trim()
        $picked = $items | Where-Object { $_.No -eq $choice } | Select-Object -First 1
        if ($null -ne $picked) {
            return $picked.Value
        }
        Write-Host "Invalid selection. Please enter 1, 2, 3, 4, or 5."
    }
}

if (-not $SkipDetect) {
    $detectArgs = @(
        "scripts\detect_runtime_devices.py",
        "--max-camera-index", [string]$MaxCameraIndex,
        "--preferred-camera-index", [string]$PreferredCameraIndex,
        "--camera-backend", $CameraBackend,
        "--expected-lidar-port", $ExpectedLidarPort,
        "--expected-motor-port", $ExpectedMotorPort,
        "--output", $DetectJson,
        "--write-env",
        "--write-run-script"
    )

    if ($ProbeSerialOpen) {
        $detectArgs += "--probe-serial-open"
    }

    Write-Host "[1/2] Detecting camera and serial ports..."
    & py -3.13 @detectArgs
    if ($LASTEXITCODE -ne 0) {
        Write-Error "Device detection failed with exit code $LASTEXITCODE."
        exit $LASTEXITCODE
    }
}

$selectedCamera = if ($CameraIndex -ge 0) { $CameraIndex } else { $null }
$selectedLidar = if ([string]::IsNullOrWhiteSpace($LidarPort)) { $null } else { $LidarPort }
$selectedMotor = if ([string]::IsNullOrWhiteSpace($MotorPort)) { $null } else { $MotorPort }

if (-not $SkipDetect) {
    if (-not (Test-Path -LiteralPath $DetectJson)) {
        Write-Error "Detection result not found: $DetectJson"
        exit 2
    }

    $result = Get-Content -LiteralPath $DetectJson -Raw -Encoding UTF8 | ConvertFrom-Json
    if ($null -eq $selectedCamera) {
        $selectedCamera = $result.recommended.camera_index
    }
    if ([string]::IsNullOrWhiteSpace($selectedLidar)) {
        $selectedLidar = $result.recommended.lidar_port
    }
    if ([string]::IsNullOrWhiteSpace($selectedMotor)) {
        $selectedMotor = $result.recommended.motor_port
    }
}

$selectedYoloClass = $YoloClass
if (-not $DetectOnly -and $selectedYoloClass -eq "menu") {
    $selectedYoloClass = Select-YoloClass
}

Write-Host ""
Write-Host "Selected devices:"
Write-Host "  camera_index = $selectedCamera"
Write-Host "  lidar_port   = $selectedLidar"
Write-Host "  motor_port   = $selectedMotor"
Write-Host "  yolo_device  = $Device"
if (-not $DetectOnly) {
    Write-Host "  yolo_class   = $selectedYoloClass"
}

if ($DetectOnly) {
    Write-Host "DetectOnly mode: runtime was not started."
    exit 0
}

if ($null -eq $selectedCamera -or [string]::IsNullOrWhiteSpace([string]$selectedLidar) -or [string]::IsNullOrWhiteSpace([string]$selectedMotor)) {
    Write-Error "Camera/LiDAR/motor selection is incomplete. Check detected_runtime_devices.json or pass -CameraIndex/-LidarPort/-MotorPort manually."
    exit 2
}

if (([string]$selectedLidar).Trim().ToUpperInvariant() -eq ([string]$selectedMotor).Trim().ToUpperInvariant()) {
    Write-Error "LiDAR and motor selected the same port ($selectedLidar). A serial port cannot be opened by both devices. Pass ports manually, for example: -CameraIndex 0 -LidarPort COM8 -MotorPort COM3"
    exit 3
}

$runArgs = @(
    "visualization\track_and_approach_single.py",
    "--detect", "yolo",
    "--device", $Device,
    "--yolo-class", $selectedYoloClass,
    "--cam-index", [string]$selectedCamera,
    "--port", [string]$selectedLidar,
    "--motor-port", [string]$selectedMotor
)

$commandLine = "py -3.13 " + (Format-CommandLine $runArgs)
Write-Host ""
Write-Host "[2/2] Starting runtime:"
Write-Host "  $commandLine"
Write-Host ""
Write-Host "Controls: g=ARM, space=STOP, e=ESTOP, ESC=exit"
Write-Host ""

if ($DryRun) {
    Write-Host "DryRun mode: runtime was not started."
    exit 0
}

& py -3.13 @runArgs
exit $LASTEXITCODE



