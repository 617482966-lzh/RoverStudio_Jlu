param(
    [ValidateSet('debug', 'release')]
    [string]$Preset = 'debug',
    [string]$Firmware = '',
    [string]$ProgrammerPath = '',
    [string]$ProbeSerial = '',
    [ValidateSet('NORMAL', 'UR', 'HOTPLUG')]
    [string]$ConnectMode = 'NORMAL',
    [ValidateRange(100, 24000)]
    [int]$FrequencyKHz = 1000,
    [switch]$SkipBuild,
    [switch]$CheckOnly,
    [switch]$DryRun,
    [switch]$NoRun
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot

function Find-Programmer {
    if ($ProgrammerPath) {
        if (-not (Test-Path -LiteralPath $ProgrammerPath -PathType Leaf)) {
            throw "STM32CubeProgrammer not found: $ProgrammerPath"
        }
        return (Resolve-Path -LiteralPath $ProgrammerPath).Path
    }
    $bundleRoot = Join-Path $env:LOCALAPPDATA 'STM32Cube/bundles/programmer'
    if (Test-Path -LiteralPath $bundleRoot) {
        $versions = Get-ChildItem -LiteralPath $bundleRoot -Directory |
            Sort-Object { [version]($_.Name.Split('+')[0]) } -Descending
        foreach ($version in $versions) {
            $candidate = Join-Path $version.FullName 'bin/STM32_Programmer_CLI.exe'
            if (Test-Path -LiteralPath $candidate) { return $candidate }
        }
    }
    $onPath = Get-Command STM32_Programmer_CLI.exe -ErrorAction SilentlyContinue
    if ($onPath) { return $onPath.Source }
    $candidate = Join-Path $env:ProgramFiles 'STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe'
    if (Test-Path -LiteralPath $candidate) { return $candidate }
    throw 'STM32CubeProgrammer is missing. Set -ProgrammerPath to STM32_Programmer_CLI.exe.'
}

$programmer = Find-Programmer
if ($CheckOnly) {
    # Hot Plug reads device identity without resetting, erasing or programming.
    $connectArguments = @('-c', 'port=SWD', 'mode=HOTPLUG', "freq=$FrequencyKHz")
    if ($ProbeSerial) { $connectArguments += "sn=$ProbeSerial" }
    & $programmer @connectArguments
    if ($LASTEXITCODE -ne 0) { throw "SWD connection failed ($LASTEXITCODE). Check target power and SWD wiring." }
    exit 0
}

if (-not $SkipBuild) {
    & (Join-Path $PSScriptRoot 'build.ps1') -Preset $Preset
}
if (-not $Firmware) { $Firmware = Join-Path $projectRoot "build/$Preset/firmware.hex" }
if (-not (Test-Path -LiteralPath $Firmware -PathType Leaf)) { throw "Firmware is missing: $Firmware" }
$firmwarePath = (Resolve-Path -LiteralPath $Firmware).Path
$extension = [IO.Path]::GetExtension($firmwarePath).ToLowerInvariant()
if ($extension -notin @('.hex', '.elf', '.bin')) { throw 'Firmware must be a HEX, ELF or BIN file.' }

$programArguments = @('-c', 'port=SWD', "mode=$ConnectMode", "freq=$FrequencyKHz")
if ($ConnectMode -ne 'UR') { $programArguments += 'reset=SWrst' }
if ($ProbeSerial) { $programArguments += "sn=$ProbeSerial" }
$programArguments += @('-w', $firmwarePath)
if ($extension -eq '.bin') { $programArguments += '0x08000000' }
$programArguments += '-v'
if (-not $NoRun) { $programArguments += '-rst' }

if ($DryRun) {
    Write-Output "Programmer: $programmer"
    Write-Output ('Arguments: ' + ($programArguments -join ' '))
    Write-Output 'Dry run only: no connection, erase, write or reset was performed.'
    exit 0
}

& $programmer @programArguments
if ($LASTEXITCODE -ne 0) { throw "Firmware download/verify failed ($LASTEXITCODE)." }
Write-Output "Downloaded and verified: $firmwarePath"
