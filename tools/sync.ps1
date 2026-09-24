<#
.SYNOPSIS
    warehouse_robot 双区同步与构建入口（Windows 镜像 <-> WSL 构建区）。

.DESCRIPTION
    镜像 : E:\Deepseek Harness\workplace\warehouse_robot   （手工编写面 = DSH 工具编辑面）
    WSL  : ~/ros2_ws                                        （构建面 + git 仓库真身）

    布局约定：镜像的 src/<8 个包> 与 WSL 的 ~/ros2_ws/src/<包> 一一对应；
    README.md / .gitignore 复制到工作区根，tools/ 与 docs/ 同样镜像过去。

    删除策略：--delete 只作用在我们自己的 8 个包目录上，所以以后往 ~/ros2_ws/src/
    放第三方源码（例如从源码编译的依赖）不会被同步流程误删。

    实现细节：bash 脚本经 base64 送入 WSL 执行。直接拼多层引号会被 wsl.exe
    重新拼接参数时破坏（已实测踩过），base64 是这里最稳的通道。

.PARAMETER Action
    up     镜像 -> WSL
    build  up 之后在 WSL 内全量重建 + 测试 + 采集证据
    git    在 WSL 内提交（第二个参数是提交信息）
    down   WSL -> 镜像（源码 + evidence/ + GIT_LOG.txt）

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File tools\sync.ps1 up
    powershell -ExecutionPolicy Bypass -File tools\sync.ps1 build
    powershell -ExecutionPolicy Bypass -File tools\sync.ps1 git "M0 基建: 8 包骨架与接口契约"
    powershell -ExecutionPolicy Bypass -File tools\sync.ps1 down

.NOTES
    本机 PowerShell 是 5.1（没有 pwsh 7）：脚本保持 5.1 兼容，并以 UTF-8 BOM 保存，
    否则 5.1 会把中文按 ANSI 解析成乱码。
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true, Position = 0)]
    [ValidateSet('up', 'down', 'build', 'git')]
    [string]$Action,

    [Parameter(Position = 1)]
    [string]$Message = 'chore: sync'
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$Distro = 'Ubuntu-22.04'
$Ws     = '/home/lenovo/ros2_ws'
$Mirror = Split-Path -Parent $PSScriptRoot

if (-not (Test-Path (Join-Path $Mirror 'src'))) {
    throw "未找到镜像源码目录：$Mirror\src"
}

function ConvertTo-WslPath {
    param([Parameter(Mandatory)][string]$Path)
    if ($Path -match '^([A-Za-z]):\\(.*)$') {
        return "/mnt/$($Matches[1].ToLower())/$($Matches[2] -replace '\\', '/')"
    }
    throw "无法将路径转换为 WSL 形式：$Path"
}

function Invoke-WslScript {
    param([Parameter(Mandatory)][string]$Script)
        # 统一行尾为 LF：本文件是 CRLF，直接送进 bash 时 \r 会变成路径/变量的一部分（已实测踩坑）
    $Script = $Script.Replace("
", "
")
$b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes($Script))
    # 注意：必须把原生命令的 stdout 消费掉，否则它会混进函数返回值，
    # 让调用方的 $exit 变成数组（这个坑已踩过一次）。
    $out = wsl.exe -d $Distro -- bash -lc "echo $b64 | base64 -d > /tmp/_dsh_sync.sh; bash /tmp/_dsh_sync.sh"
    foreach ($line in @($out)) { Write-Host $line }
    return $LASTEXITCODE
}

$MirrorWsl = ConvertTo-WslPath $Mirror

$UpTemplate = @'
set -u
M='__MIRROR__'
WS='__WS__'
PKGS='warehouse_msgs warehouse_description warehouse_gazebo warehouse_bringup warehouse_imu warehouse_perception warehouse_manipulation warehouse_task_manager'

mkdir -p "$WS/src" "$WS/tools" "$WS/docs" "$WS/evidence"

# 自有包：带 --delete，确保 WSL 侧不残留已删除的旧文件
for p in $PKGS; do
  if [ -d "$M/src/$p" ]; then
    rsync -a --delete "$M/src/$p" "$WS/src/"
  else
    echo "警告: 镜像缺少包 $p"
  fi
done

# 顶层再同步一次，将来新增的包/文件也能过去（不带 --delete，保护第三方源码）
rsync -a "$M/src/" "$WS/src/"
rsync -a --delete "$M/tools/" "$WS/tools/"
rsync -a --delete "$M/docs/" "$WS/docs/"
rsync -a "$M/README.md" "$M/.gitignore" "$WS/"

echo SYNC_UP_OK
echo "WSL src 文件数: $(find "$WS/src" -type f | wc -l)"
echo "WSL 包目录:"
ls -1 "$WS/src"
'@

$DownTemplate = @'
set -u
M='__MIRROR__'
WS='__WS__'
mkdir -p "$M/src" "$M/evidence"

# 回传不带 --delete：万一有尚未 up 的镜像改动，不会被 WSL 侧覆盖掉
rsync -a "$WS/src/" "$M/src/"
if [ -d "$WS/evidence" ]; then rsync -a "$WS/evidence/" "$M/evidence/"; fi

if [ -d "$WS/.git" ]; then
  git -C "$WS" --no-pager log --oneline --decorate -n 50 > "$M/evidence/GIT_LOG.txt" 2>&1
  echo "" >> "$M/evidence/GIT_LOG.txt"
  echo "--- git status --short ---" >> "$M/evidence/GIT_LOG.txt"
  git -C "$WS" status --short >> "$M/evidence/GIT_LOG.txt" 2>&1
else
  echo "(git 尚未初始化)" > "$M/evidence/GIT_LOG.txt"
fi
echo SYNC_DOWN_OK
echo "镜像 src 文件数: $(find "$M/src" -type f | wc -l)"
echo "evidence 文件:"
ls -1 "$M/evidence" 2>/dev/null || true
'@

$BuildTemplate = @'
set +u
WS='__WS__'
source /opt/ros/humble/setup.bash
bash "$WS/tools/wsl_build.sh"
RC=$?
echo "WSL_BUILD_SCRIPT_RC=$RC"
exit $RC
'@

$GitTemplate = @'
set +u
WS='__WS__'
source /opt/ros/humble/setup.bash 2>/dev/null || true
bash "$WS/tools/wsl_git_sync.sh" '__MSG__'
'@

$script = switch ($Action) {
    'up'    { $UpTemplate.Replace('__MIRROR__', $MirrorWsl).Replace('__WS__', $Ws) }
    'down'  { $DownTemplate.Replace('__MIRROR__', $MirrorWsl).Replace('__WS__', $Ws) }
    'build' {
        # 先做镜像侧风格预检：本地秒级能抓到的问题，不值得花一次全量构建去发现
        & (Join-Path $PSScriptRoot 'style_check.ps1')
        if ($LASTEXITCODE -ne 0) { throw '风格预检未通过，构建已中止' }
        $UpTemplate.Replace('__MIRROR__', $MirrorWsl).Replace('__WS__', $Ws) + [Environment]::NewLine + $BuildTemplate.Replace('__WS__', $Ws)
    }
    'git'   { $GitTemplate.Replace('__WS__', $Ws).Replace('__MSG__', $Message.Replace("'", "'\''")) }
}

Write-Host "==> sync.ps1 $Action" -ForegroundColor Cyan
$exit = Invoke-WslScript -Script $script

if ($exit -ne 0) {
    Write-Host "步骤 '$Action' 以 exit $exit 结束。构建类失败可先运行 down 回传证据。" -ForegroundColor Yellow
    exit $exit
}
