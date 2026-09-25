<#
.SYNOPSIS
    镜像侧代码风格预检：在昂贵的 colcon 全量构建之前，把能本地抓到的问题先抓掉。

.DESCRIPTION
    检查项（每一条都对应一次真实的"构建 -> 等一分钟 -> 失败 -> 改一行"循环）：
      1. 单行 docstring 的摘要必须以 . ! ? 结尾   -> ament_pep257 D400/D415（中文「。」不被接受）
      2. 多行 docstring 的摘要不能写在第一行      -> ament_pep257 D213
      3. 函数/方法 docstring 之后不允许空行        -> ament_pep257 D202
      4. 类 docstring 之后必须有且仅有一个空行     -> ament_pep257 D204
      5. 行长 <= 99 字符                          -> ament_flake8 E501
      6. 文件结尾必须有一个换行                   -> ament_flake8 W292
      7. 缩进不允许用 Tab                         -> ament_flake8 W191
      8. 源码里出现 "[ok] / [skip] / [!]" 开头的行 -> CONTAM：日志文本污染

    第 3、4 条方向相反：函数 docstring 后禁止空行，类 docstring 后必须有空行。
    把两者混为一谈会写出"修了 D202 却撞上 D204"的假修复 —— 这个坑踩过一次。

    第 8 条来自一次真实事故：PowerShell 辅助函数里用 Write-Output 报进度，
    进度文本会混进函数返回值，最终被当成文件内容写进源码（文件仍"看似正常"，
    只是首行多了日志）。这类损坏极隐蔽，所以专门加规则盯着。

.EXAMPLE
    powershell -ExecutionPolicy Bypass -File tools\style_check.ps1

.NOTES
    退出码：0 = 通过；1 = 存在问题（逐条列出 文件:行号 与原因）。
#>
[CmdletBinding()]
param(
    [string]$SrcRoot
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$repoRoot = Split-Path -Parent $PSScriptRoot
if (-not $SrcRoot) {
    $SrcRoot = Join-Path $repoRoot 'src'
}
if (-not (Test-Path $SrcRoot)) { throw "找不到源码目录: $SrcRoot" }

$maxLineLength = 99
$problems = New-Object System.Collections.ArrayList

function Add-Problem([string]$File, [int]$Line, [string]$Rule, [string]$Detail) {
    [void]$problems.Add([pscustomobject]@{
            Display = "$File`:$Line"
            Rule    = $Rule
            Detail  = $Detail
        })
}

function Get-OwnerKind([string[]]$Lines, [int]$Index) {
    # 向上找最近的非空行，判断这段 docstring 属于 class 还是 def
    for ($j = $Index - 1; $j -ge 0; $j--) {
        $text = $Lines[$j].Trim()
        if ($text -eq '') { continue }
        if ($text -match '^(async\s+)?def\s') { return 'def' }
        if ($text -match '^class\s') { return 'class' }
        if ($text -match '^@') { continue }
        return 'other'
    }
    return 'other'
}

function Test-DocstringSpacing([string]$Path, [string[]]$Lines, [int]$Index, [string]$Indent) {
    if ($Indent.Length -eq 0) { return }   # 模块级 docstring 之后的空行是允许的
    $nextBlank = (($Index + 1) -lt $Lines.Count) -and ($Lines[$Index + 1].Trim() -eq '')
    switch (Get-OwnerKind $Lines $Index) {
        'def' {
            if ($nextBlank) {
                Add-Problem $Path ($Index + 1) 'D202' '函数 docstring 之后不允许空行'
            }
        }
        'class' {
            if (-not $nextBlank) {
                Add-Problem $Path ($Index + 1) 'D204' '类 docstring 之后必须有一个空行'
            }
        }
    }
}

# 扫描范围：src/（ROS 包）+ tools/（验收脚本也是项目代码，门槛一致）
$pyFiles = @()
$pyFiles += Get-ChildItem $SrcRoot -Recurse -File -Filter *.py
$toolsRoot = Join-Path $repoRoot 'tools'
if (Test-Path $toolsRoot) { $pyFiles += Get-ChildItem $toolsRoot -Recurse -File -Filter *.py }

foreach ($file in $pyFiles) {
    $text = Get-Content -Raw -Encoding UTF8 $file.FullName
    if ($null -eq $text) { throw "读取失败: $($file.FullName)" }

    $lines = $text -split "`n"
    if (-not $text.EndsWith("`n")) {
        Add-Problem $file.FullName $lines.Count 'W292' '文件结尾缺少换行'
    }

    $insideDocstring = $false
    for ($i = 0; $i -lt $lines.Count; $i++) {
        $line = $lines[$i]
        $lineNo = $i + 1
        # E302：顶层 def/class 之前需要两个空行（flake8 会报，本预检此前漏了这条）
        if ($line -match '^(def|class|async def) ') {
            $blankBefore = 0
            $j = $i - 1
            while ($j -ge 0) {
                $trimmed = $lines[$j].Trim()
                if ($trimmed -eq '') { $blankBefore++; $j--; continue }
                if ($trimmed.StartsWith('#') -or $trimmed.StartsWith('@')) { $j--; continue }
                if ($lines[$j] -match '^\s') { $j--; continue }
                if ($trimmed -notmatch '[A-Za-z0-9_]') { $j--; continue }   # 缩进行：装饰器/表达式续行
                break
            }
            if ($i -gt 0 -and $blankBefore -lt 2) {
                Add-Problem $file.FullName $lineNo 'E302' "顶层定义前需 2 个空行（实际 $blankBefore）"
            }
        }

        if ($line.Length -gt $maxLineLength) {
            Add-Problem $file.FullName $lineNo 'E501' "行长 $($line.Length) > $maxLineLength"
        }
        if ($line -match '^[ ]*\t') {
            Add-Problem $file.FullName $lineNo 'W191' '缩进含 Tab'
        }

        $match = [regex]::Match($line, '^\s*"""(.*)$')
        if (-not $match.Success) { continue }
        $rest = $match.Groups[1].Value
        $indent = $line -replace '\S.*$', ''

        if ($rest -eq '') {
            # 裸 """ 行：可能是多行 docstring 的开，也可能是闭
            if (-not $insideDocstring) {
                $insideDocstring = $true
                continue
            }
            $insideDocstring = $false
            Test-DocstringSpacing $file.FullName $lines $i $indent
            continue
        }

        if ($rest -match '"""\s*$') {
            $body = $rest -replace '"""\s*$', ''
            if ($body -notmatch '[.!?]$') {
                Add-Problem $file.FullName $lineNo 'D400/D415' "单行 docstring 摘要未以 . ! ? 结尾: $body"
            }
            Test-DocstringSpacing $file.FullName $lines $i $indent
        }
        else {
            Add-Problem $file.FullName $lineNo 'D213' "多行 docstring 的摘要必须落到第二行: $rest"
        }
    }
}

# ---- 污染检测：源码里不该出现日志标记 ----
$scanned = @()
$scanned += Get-ChildItem $SrcRoot -Recurse -File -Include *.py, *.xml, *.yaml, *.action, *.srv, *.msg, *.xacro
if (Test-Path $toolsRoot) { $scanned += Get-ChildItem $toolsRoot -Recurse -File }
$docsRoot = Join-Path $repoRoot 'docs'
if (Test-Path $docsRoot) { $scanned += Get-ChildItem $docsRoot -Recurse -File }
$readmePath = Join-Path $repoRoot 'README.md'
if (Test-Path $readmePath) { $scanned += Get-Item $readmePath }

foreach ($file in $scanned) {
    $lines = (Get-Content -Raw -Encoding UTF8 $file.FullName) -split "`n"
    for ($i = 0; $i -lt $lines.Count; $i++) {
        if ($lines[$i] -match '^\s*\[(ok|skip|!)\]') {
            Add-Problem $file.FullName ($i + 1) 'CONTAM' '文件被日志文本污染（Write-Output 返回值污染）'
        }
    }
}

Write-Host "风格预检：扫描 $($pyFiles.Count) 个 Python 文件 + $($scanned.Count) 个文本文件，阈值行长 $maxLineLength" -ForegroundColor Cyan

if ($problems.Count -eq 0) {
    Write-Host '预检通过：docstring / 行长 / 结尾换行 / Tab 缩进 / 污染检测 均无问题' -ForegroundColor Green
    exit 0
}

Write-Host "发现 $($problems.Count) 处问题：" -ForegroundColor Red
$problems | ForEach-Object {
    Write-Host ("  [{0,-11}] {1}  {2}" -f $_.Rule, $_.Display, $_.Detail)
}
exit 1
