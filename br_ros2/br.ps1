# BR ROS 2 helper (run from this folder in PowerShell). Everything runs in WSL2 Ubuntu-24.04 / ROS 2 Jazzy.
#   .\br.ps1 build            sync + colcon build
#   .\br.ps1 sim [args]       build, then run simulation + dashboard (http://localhost:8080)
#   .\br.ps1 test             run unit tests (physics, kinematics, planner)
#   .\br.ps1 plan [scenario]  regenerate a climb plan with the planner (default step_300)
param([Parameter(Position=0)][string]$Cmd = "sim", [Parameter(ValueFromRemainingArguments)][string[]]$Rest)
# Windows path -> WSL path, done here (passing backslashes through wsl.exe/bash loses them): C:\a\b -> /mnt/c/a/b
$win = $PSScriptRoot
$wsl = "/mnt/" + $win.Substring(0, 1).ToLower() + $win.Substring(2).Replace("\", "/")
switch ($Cmd) {
  "build" { wsl.exe -d Ubuntu-24.04 -- bash -lc "bash $wsl/tools/wsl_build.sh" }
  "sim"   { wsl.exe -d Ubuntu-24.04 -- bash -lc "bash $wsl/tools/wsl_run.sh $($Rest -join ' ')" }
  "gz"    { wsl.exe -d Ubuntu-24.04 -- bash -lc "bash $wsl/tools/wsl_run.sh gz $($Rest -join ' ')" }
  "nav"   { wsl.exe -d Ubuntu-24.04 -- bash -lc "bash $wsl/tools/wsl_run.sh nav $($Rest -join ' ')" }
  "test"  { wsl.exe -d Ubuntu-24.04 -- bash -lc "bash $wsl/tools/wsl_sync.sh >/dev/null && cd ~/br_ws && source /opt/ros/jazzy/setup.bash && PYTHONPATH=src/br_common:src/br_climb:src/br_gz:src/br_nav:src/br_description python3 -m pytest -q src/br_common/test src/br_climb/test src/br_gz/test src/br_nav/test -p no:cacheprovider" }
  "plan"  { $sc = if ($Rest) { $Rest[0] } else { "step_300" }
            wsl.exe -d Ubuntu-24.04 -- bash -lc "bash $wsl/tools/wsl_sync.sh >/dev/null && cd ~/br_ws && source /opt/ros/jazzy/setup.bash && PYTHONPATH=src/br_common:src/br_climb python3 -m br_climb.planner --scenario $sc --out $wsl/src/br_climb/plans/$sc.yaml" }
  default { Write-Host "usage: .\br.ps1 build | sim [launch args] | test | plan [scenario]" }
}
