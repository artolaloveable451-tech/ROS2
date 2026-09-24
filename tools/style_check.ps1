<#
.SYNOPSIS
    镜像侧代码风格预检：在昂贵的 colcon 全量构建之前，把能本地抓到的问题先抓掉。

.DESCRIPTION
    为什么需要它：这些规则每一条都对应一次真实的"构建 -> 等一分钟 -> 失败 -> 改一行"循环。
    本地秒级检查可以把这类往返省掉。

    检查项（全部对应实际踩过的坑）：
      1. 单行 docstring 的摘要必须以 . ! ? 结尾   -> ament_pep257 D400/D415（中文「。」不被接受）
      2. 多行 docstring 的摘要不能写在第一行      -> ament_pep257 D213
      3. 行长 <= 99 字符                          -> ament_flake8 E501
      4. 文件结尾必须有一个换行                   -> ament_flake8 W292
      5. 缩进不允许用 Tab                         -> ament_flake8 W191
      6. 函数 docstring 之后不允许紧跟空行        -> ament_pep257 D202

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File tools\style_check.ps1

.NOTES
    退出码：0 = 通过；1 = 存在问题（并逐条列出 文件:行号 与原因）。
#>
[CmdletBinding()]
param(
    [string]$SrcRoot
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

if (-not $SrcRoot) {
    $SrcRoot = Join-Path (Split-Path -Parent $PSScriptRoot) 'src'
}
if (-not (Test-Path $SrcRoot)) { throw "找不到源码目录: $SrcRoot" }

$maxLineLength = 99
$problems = New-Object System.Collections.ArrayList

function Add-Problem([string]$File, [int]$Line, [string]$Rule, [string]$Detail) {
    [void]$problems.Add([pscustomobject]@{
            Display = "$($File):$Line"
            Rule    = $Rule
            Detail  = $Detail
        })
}

$pyFiles = Get-ChildItem $SrcRoot -Recurse -File -Filter *.py
foreach ($file in $pyFiles) {
    $text = Get-Content -Raw -Encoding UTF8 $file.FullName
    if ($null -eq $text) { throw "读取失败: $($file.FullName)" }

    if (-not $text.EndsWith("`n")) {
        Add-Problem $file.FullName $text.Split("`n").Count 'W292' '文件结尾缺少换行'
    }

    $lines = $text -split "`n"
    for ($i = 0; $i -lt $lines.Count; $i++) {
        $line = $lines[$i]
        $lineNo = $i + 1

        if ($line.Length -gt $maxLineLength) {
            Add-Problem $file.FullName $lineNo 'E501' "行长 $($line.Length) > $maxLineLength"
        }
        if ($line -match '^[ ]*\t') {
            Add-Problem $file.FullName $lineNo 'W191' '缩进含 Tab'
        }

        $m = [regex]::Match($line, '^\s*"""(.*)$')
        if (-not $m.Success) { continue }
        $rest = $m.Groups[1].Value
        if ($rest -eq '') { continue }                     # 裸 """ 行：多行 docstring 的开或闭
        if ($rest -match '"""\s*$') {
            $body = $rest -replace '"""\s*$', ''
            if ($body -notmatch '[.!?]$') {
                Add-Problem $file.FullName $lineNo 'D400/D415' "单行 docstring 摘要未以 . ! ? 结尾: $body"
            }
            # D202：函数/方法级 docstring（有缩进）之后不允许紧跟空行
            $indent = $line -replace '\S.*$', ''
            if ($indent.Length -gt 0 -and ($i + 1) -lt $lines.Count -and $lines[$i + 1].Trim() -eq '') {
                Add-Problem $file.FullName $lineNo 'D202' '函数 docstring 之后不允许空行'
            }
        }
        else {
            Add-Problem $file.FullName $lineNo 'D213' "多行 docstring 的摘要必须落到第二行: $rest"
        }
    }
}

Write-Host "风格预检：扫描 $($pyFiles.Count) 个 Python 文件，阈值行长 $maxLineLength" -ForegroundColor Cyan

if ($problems.Count -eq 0) {
    Write-Host '预检通过：docstring / 行长 / 结尾换行 / Tab 缩进 均无问题' -ForegroundColor Green
    exit 0
}

Write-Host "发现 $($problems.Count) 处问题：" -ForegroundColor Red
$problems | ForEach-Object {
    Write-Host ("  [{0,-11}] {1}  {2}" -f $_.Rule, $_.Display, $_.Detail)
}
exit 1
