#Builds the STM32 firmware and flashes it to the Nucleo over ST-LINK.
#Usage: .\build_and_flash.ps1 [-Config Debug|Release] [-NoFlash]
param(
    [ValidateSet('Debug', 'Release')]
    [string]$Config = 'Debug',
    [switch]$NoFlash
)

$ErrorActionPreference = 'Stop'
$stm32Dir = Join-Path $PSScriptRoot 'control_system\stm32'
$elf = Join-Path $stm32Dir "build\$Config\spi.elf"

function Find-Programmer {
    $cmd = Get-Command STM32_Programmer_CLI -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }

    #Bundled with the STM32Cube VS Code extension; take the newest version
    $bundles = Join-Path $env:LOCALAPPDATA 'stm32cube\bundles\programmer'
    $exe = Get-ChildItem $bundles -Directory -ErrorAction SilentlyContinue |
        Sort-Object { [version]($_.Name -replace '[^0-9.].*$', '') } -Descending |
        ForEach-Object { Join-Path $_.FullName 'bin\STM32_Programmer_CLI.exe' } |
        Where-Object { Test-Path $_ } |
        Select-Object -First 1
    if ($exe) { return $exe }

    throw 'STM32_Programmer_CLI.exe not found. Install STM32CubeProgrammer or the STM32Cube VS Code extension.'
}

Write-Host "== Building ($Config) ==" -ForegroundColor Cyan
Push-Location $stm32Dir
try {
    cmake --workflow --preset $Config
    if ($LASTEXITCODE -ne 0) { throw "Build failed (exit code $LASTEXITCODE)" }
}
finally {
    Pop-Location
}

if ($NoFlash) { return }

$programmer = Find-Programmer
Write-Host "== Flashing $elf ==" -ForegroundColor Cyan
& $programmer -c port=SWD -w $elf -v -rst
if ($LASTEXITCODE -ne 0) { throw "Flashing failed (exit code $LASTEXITCODE)" }

Write-Host '== Done ==' -ForegroundColor Green
