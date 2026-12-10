param([string]$QuartusRoot = $env:QUARTUS_ROOTDIR)
$ErrorActionPreference = 'Stop'
if (-not $QuartusRoot) { $QuartusRoot = 'C:\intelFPGA_lite\18.1\quartus' }
$compiler = Join-Path $QuartusRoot 'bin64\quartus_sh.exe'
if (-not (Test-Path -LiteralPath $compiler)) { throw "Quartus not found: $compiler. Set -QuartusRoot." }
$project = Join-Path $PSScriptRoot 'board\quartus'
$validation = Join-Path $PSScriptRoot 'validation_final'
New-Item -ItemType Directory -Force -Path $validation | Out-Null
Push-Location $project
try {
    & $compiler --flow compile robot_board 2>&1 | Tee-Object -FilePath (Join-Path $validation 'quartus_compile.log')
    if ($LASTEXITCODE -ne 0) { throw "Quartus failed with exit code $LASTEXITCODE" }
    $summary = Join-Path $project 'output_files\robot_board.sta.summary'
    $slacks = @(Select-String -LiteralPath $summary -Pattern '^Slack\s*:\s*(-?\d+(?:\.\d+)?)' | ForEach-Object {
        [double]::Parse($_.Matches[0].Groups[1].Value, [Globalization.CultureInfo]::InvariantCulture)
    })
    if ($slacks.Count -eq 0) { throw 'No numeric timing slack found in STA summary' }
    $minimum = ($slacks | Measure-Object -Minimum).Minimum
    if ($minimum -lt 0) { throw "Timing failed: minimum slack $minimum ns. Do not treat the SOF as timing-clean." }
    Write-Host "PASS compile and $($slacks.Count) timing checks; minimum slack $minimum ns"
    Get-FileHash -LiteralPath (Join-Path $project 'output_files\robot_board.sof') -Algorithm SHA256
} finally {
    Pop-Location
}


