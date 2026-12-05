param(
    [ValidateSet('debug', 'release')]
    [string]$Preset = 'debug',
    [string]$ArmGccPath = '',
    [switch]$Clean
)

$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot

function Find-BuildProgram([string]$Name, [string[]]$Candidates) {
    foreach ($candidate in $Candidates) {
        if (Test-Path -LiteralPath $candidate) { return $candidate }
    }
    $found = Get-Command $Name -ErrorAction SilentlyContinue
    if ($found) { return $found.Source }
    throw "Cannot find $Name. Install CMake and Ninja, or add them to PATH."
}

$cmakeCandidates = @("$projectRoot/.tools/cmake/bin/cmake.exe", "$env:ProgramFiles/CMake/bin/cmake.exe")
$ninjaCandidates = @("$projectRoot/.tools/bin/ninja.exe", "$env:ProgramFiles/CMake/bin/ninja.exe")
$matlabRoot = Join-Path $env:ProgramFiles 'MATLAB'
if (Test-Path -LiteralPath $matlabRoot) {
    foreach ($release in (Get-ChildItem -LiteralPath $matlabRoot -Directory | Sort-Object Name -Descending)) {
        $cmakeCandidates += Join-Path $release.FullName 'bin/win64/cmake/bin/cmake.exe'
        $ninjaCandidates += Join-Path $release.FullName 'toolbox/shared/coder/ninja/win64/ninja.exe'
    }
}
$cmakeProgram = Find-BuildProgram 'cmake.exe' $cmakeCandidates
$ninjaProgram = Find-BuildProgram 'ninja.exe' $ninjaCandidates

Push-Location $projectRoot
try {
    $configureArguments = @('--preset', $Preset, "-DCMAKE_MAKE_PROGRAM=$ninjaProgram")
    if ($ArmGccPath) { $configureArguments += "-DARM_GCC_PATH=$ArmGccPath" }
    & $cmakeProgram @configureArguments
    if ($LASTEXITCODE -ne 0) { throw "CMake configure failed ($LASTEXITCODE)." }
    $buildArguments = @('--build', '--preset', $Preset, '--parallel')
    if ($Clean) { $buildArguments += '--clean-first' }
    & $cmakeProgram @buildArguments
    if ($LASTEXITCODE -ne 0) { throw "Firmware build failed ($LASTEXITCODE)." }
}
finally {
    Pop-Location
}
