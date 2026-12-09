param([string]$Compiler = "gcc")
$ErrorActionPreference = "Stop"

$compilerPath = (Get-Command $Compiler -ErrorAction Stop).Source
$repoRoot = (Resolve-Path "$PSScriptRoot\..\..").Path
$outDir = Join-Path $PSScriptRoot "build"
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

$exe = Join-Path $outDir "test_robot_cmd_hole_pass.exe"
& $compilerPath -std=c11 -Wall -Wextra -Werror `
    -I"$repoRoot\modules\message_center" `
    -I"$repoRoot\modules\algorithm" `
    -I"$repoRoot\modules\remote" `
    -I"$repoRoot\modules\can_comm" `
    -I"$repoRoot\modules\master_machine" `
    -I"$repoRoot\application\robot_cmd" `
    -I"$repoRoot\application" `
    "$PSScriptRoot\test_robot_cmd_hole_pass.c" `
    "$repoRoot\modules\message_center\message_center.c" `
    "$repoRoot\modules\algorithm\motor_controller.c" `
    "$repoRoot\modules\remote\control_input.c" `
    "$repoRoot\application\robot_cmd\robot_cmd.c" `
    -o $exe -lm
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
& $exe
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
