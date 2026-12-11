# Builds sim_interface.dll, runs the C unit tests, then runs the closed-loop simulation.
# Extra arguments are passed to simulator.simulate, e.g.:
#   .\run_simulation.ps1 --duration 10 --no-noise

$ErrorActionPreference = "Stop"
$root = $PSScriptRoot
$src = Join-Path $root "control_system/sim_interface"

function Invoke-Step {
    param([string]$Exe, [string[]]$Arguments)
    & $Exe @Arguments
    if ($LASTEXITCODE -ne 0) {
        Write-Error "$Exe failed with exit code $LASTEXITCODE"
        exit $LASTEXITCODE
    }
}

try {
    # Workflow = configure + build + unit tests; it reads CMakePresets.json from the cwd
    Push-Location $src
    Invoke-Step cmake @("--workflow", "--preset", "host")
    Pop-Location

    Push-Location $root
    Invoke-Step uv (@("run", "python", "-m", "simulator.simulate") + $args)
}
finally {
    Pop-Location
}
