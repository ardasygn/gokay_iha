param(
    [switch]$Headless,
    [ValidateSet("mode1", "mode2", "mode3")]
    [string]$Mode = "mode1",
    [double]$Alt = 10.0,
    [int]$Timeout = 180,
    [switch]$Rebuild
)

$ErrorActionPreference = "Stop"
$RepoWin = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$RepoWsl = "/mnt/" + ($RepoWin.Substring(0, 1).ToLower()) + ($RepoWin.Substring(2) -replace "\\", "/")

$HeadlessFlag = if ($Headless) { "--headless" } else { "" }
$BuildLine = if ($Rebuild) {
    "bash `"$RepoWsl/scripts/build_native_wsl.sh`" --no-tests"
} else {
    ""
}

$Script = @"
set -euo pipefail
sed -i 's/\r$//' "$RepoWsl/scripts/"*.sh
$BuildLine
bash "$RepoWsl/scripts/run_gazebo_native.sh" $HeadlessFlag --mode "$Mode" --alt "$Alt" --timeout "$Timeout"
"@

$B64 = [Convert]::ToBase64String([System.Text.UTF8Encoding]::new($false).GetBytes(($Script -replace "`r`n", "`n")))
wsl -d Ubuntu-22.04 -- bash -c "echo $B64 | base64 -d | bash"
