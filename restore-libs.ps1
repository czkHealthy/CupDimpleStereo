#Requires -Version 5.1
<#
.SYNOPSIS
    准备 CupDimpleStereo 编译/运行所需的第三方 DLL。

.DESCRIPTION
    1. 从本机海康 MVS 安装目录复制 MvCameraControl.Net.dll；
    2. 从 nuget.org 下载 OpenCvSharp4 和 OpenCvSharp4.runtime.win；
    3. 解压出 OpenCvSharp.dll、OpenCvSharpExtern.dll、
       opencv_videoio_ffmpeg4130_64.dll 到 libs。

    默认不覆盖已存在的文件；使用 -Force 强制覆盖。

.PARAMETER MvsRoot
    海康 MVS 安装根目录，例如 "E:\MVS"。
    不填时依次尝试 MVS_ROOT 环境变量和常见安装路径。

.PARAMETER OpenCvSharpVersion
    OpenCvSharp4 的 NuGet 版本，默认 4.13.0.20260627。

.EXAMPLE
    .\restore-libs.ps1

.EXAMPLE
    .\restore-libs.ps1 -MvsRoot "E:\MVS" -Force
#>
[CmdletBinding()]
param(
    [string]$MvsRoot = "",
    [string]$OpenCvSharpVersion = "4.13.0.20260627",
    [switch]$Force
)

$ErrorActionPreference = "Stop"
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12

$root = if ($PSScriptRoot) { $PSScriptRoot } else { (Get-Location).Path }
$libs = Join-Path $root "libs"
New-Item -ItemType Directory -Force -Path $libs | Out-Null

function Copy-IfNeeded {
    param(
        [Parameter(Mandatory = $true)][string]$Source,
        [Parameter(Mandatory = $true)][string]$Destination
    )
    if (-not (Test-Path -LiteralPath $Source)) {
        throw "缺少源文件: $Source"
    }
    if ((Test-Path -LiteralPath $Destination) -and -not $Force) {
        Write-Host "已存在，跳过: $Destination"
        return
    }
    Copy-Item -LiteralPath $Source -Destination $Destination -Force
    Write-Host "已复制: $Destination"
}

function Find-MvsManagedDll {
    param([string]$Root)

    $relative = @(
        "Development\DotNet\win64\netstandard2.0\MvCameraControl.Net.dll",
        "Development\DotNet\win64\net40\MvCameraControl.Net.dll",
        "Development\DotNet\AnyCpu\netstandard2.0\MvCameraControl.Net.dll",
        "Development\DotNet\AnyCpu\net40\MvCameraControl.Net.dll"
    )
    foreach ($r in $relative) {
        $path = Join-Path $Root $r
        if (Test-Path -LiteralPath $path) { return $path }
    }
    return $null
}

$mvsDll = $null
$roots = New-Object System.Collections.Generic.List[string]
if ($MvsRoot) { $roots.Add($MvsRoot) }
if ($env:MVS_ROOT) { $roots.Add($env:MVS_ROOT) }
$roots.Add("C:\Program Files (x86)\MVS")
$roots.Add("C:\Program Files\MVS")
$roots.Add("D:\MVS")
$roots.Add("E:\MVS")

foreach ($candidate in $roots) {
    if (-not $candidate) { continue }
    if (-not (Test-Path -LiteralPath $candidate)) { continue }
    $mvsDll = Find-MvsManagedDll -Root $candidate
    if ($mvsDll) { break }
}

if (-not $mvsDll) {
    throw @"
未找到 MvCameraControl.Net.dll。
请先安装海康 MVS 客户端，然后用 -MvsRoot 指定安装根目录：
    .\restore-libs.ps1 -MvsRoot "C:\Program Files (x86)\MVS"
或手工把 <MVS>\Development\DotNet\win64\netstandard2.0\MvCameraControl.Net.dll
复制到 $libs
"@
}

Write-Host "使用 MVS SDK: $mvsDll"
Copy-IfNeeded -Source $mvsDll -Destination (Join-Path $libs "MvCameraControl.Net.dll")

$temp = Join-Path ([IO.Path]::GetTempPath()) ("cupdimple-libs-" + [Guid]::NewGuid().ToString("N"))
New-Item -ItemType Directory -Force -Path $temp | Out-Null

try {
    $version = $OpenCvSharpVersion
    $managedUrl = "https://api.nuget.org/v3-flatcontainer/opencvsharp4/$version/opencvsharp4.$version.nupkg"
    $runtimeUrl = "https://api.nuget.org/v3-flatcontainer/opencvsharp4.runtime.win/$version/opencvsharp4.runtime.win.$version.nupkg"

    $managedPkg = Join-Path $temp "opencvsharp4.nupkg"
    $runtimePkg = Join-Path $temp "opencvsharp4.runtime.win.nupkg"
    $managedDir = Join-Path $temp "managed"
    $runtimeDir = Join-Path $temp "runtime"

    Write-Host "下载: $managedUrl"
    Invoke-WebRequest -UseBasicParsing -Uri $managedUrl -OutFile $managedPkg
    Write-Host "下载: $runtimeUrl"
    Invoke-WebRequest -UseBasicParsing -Uri $runtimeUrl -OutFile $runtimePkg

    Add-Type -AssemblyName System.IO.Compression.FileSystem
    [IO.Compression.ZipFile]::ExtractToDirectory($managedPkg, $managedDir)
    [IO.Compression.ZipFile]::ExtractToDirectory($runtimePkg, $runtimeDir)

    $managedDll = Join-Path $managedDir "lib\netstandard2.0\OpenCvSharp.dll"
    $nativeDll = Join-Path $runtimeDir "runtimes\win-x64\native\OpenCvSharpExtern.dll"
    $ffmpegDll = Join-Path $runtimeDir "runtimes\win-x64\native\opencv_videoio_ffmpeg4130_64.dll"

    Copy-IfNeeded -Source $managedDll -Destination (Join-Path $libs "OpenCvSharp.dll")
    Copy-IfNeeded -Source $nativeDll -Destination (Join-Path $libs "OpenCvSharpExtern.dll")
    Copy-IfNeeded -Source $ffmpegDll -Destination (Join-Path $libs "opencv_videoio_ffmpeg4130_64.dll")
}
finally {
    if (Test-Path -LiteralPath $temp) {
        Remove-Item -LiteralPath $temp -Recurse -Force -ErrorAction SilentlyContinue
    }
}

Write-Host ""
Write-Host "依赖已准备到: $libs"
Write-Host "注意：海康原生运行库 MvCameraControl.dll 由 MVS 安装到"
Write-Host "      C:\Program Files (x86)\Common Files\MVS\Runtime\Win64_x64"
Write-Host "      请确认该目录在 PATH 中，或先安装 MVS 客户端。"
Write-Host ""
Write-Host "下一步: .\build.cmd Release"