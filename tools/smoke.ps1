<#
.SYNOPSIS
    warehouse_robot 运行期连通性验收：在 WSL 内真的拉起 bringup，逐项探测后收尸。

.DESCRIPTION
    与 sync.ps1 build 的分工必须说清楚，否则容易自欺：
        build -> 证明"能编译、静态检查通过"
        smoke -> 证明"进程跑起来之后，节点 / 话题 / TF 真的连上了"

    探测项（每一项失败都会计入失败数，最终决定退出码）：
        robot_state_publisher 在线、/robot_description 与 /tf_static 存在、
        /robot_description 参数有真实内容、base_link→camera_link 与 base_link→imu_link 可解析、
        launch 日志无 Traceback/ERROR、退出后无残留进程。

.PARAMETER WaitSeconds
    等待 bringup 就绪的最长秒数（默认 15）。

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File tools\smoke.ps1
    powershell -ExecutionPolicy Bypass -File tools\smoke.ps1 -WaitSeconds 30

.NOTES
    证据写在 WSL 的 ~/ros2_ws/evidence/smoke-*.log，随后可运行 sync.ps1 down 回传到镜像。
#>
[CmdletBinding()]
param(
    [int]$WaitSeconds = 15
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$Distro = 'Ubuntu-22.04'
$Ws = '/home/lenovo/ros2_ws'

function Invoke-WslScript {
    param([Parameter(Mandatory)][string]$Script)
    # 统一 LF：脚本来自 CRLF 文件时，\r 会混进路径/变量（已踩坑）
    $Script = $Script.Replace("`r`n", "`n")
    $b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($Script))
    $out = wsl.exe -d $Distro -- bash -lc "echo $b64 | base64 -d > /tmp/_dsh_smoke.sh; bash /tmp/_dsh_smoke.sh"
    foreach ($line in @($out)) { Write-Host $line }
    return $LASTEXITCODE
}

$script = @'
WS='__WS__'
export SMOKE_WAIT=__WAIT__
source /opt/ros/humble/setup.bash
bash "$WS/tools/wsl_smoke_test.sh"
'@

$script = $script.Replace('__WS__', $Ws).Replace('__WAIT__', "$WaitSeconds")

Write-Host '==> 运行期连通性验收 (smoke)' -ForegroundColor Cyan
$exit = Invoke-WslScript -Script $script

if ($exit -ne 0) {
    Write-Host "smoke 未通过 (exit $exit)。证据在 WSL ~/ros2_ws/evidence/，运行 sync.ps1 down 可回传查看。" -ForegroundColor Yellow
    exit $exit
}
Write-Host '==> 运行期连通性验收通过' -ForegroundColor Green
