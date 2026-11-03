# if running this from vscode powershell extension doesnt work, try this in a powershell terminal after cd'ing to the repo root:
# powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\deploy_windows.ps1
param(
    [string]$BuildDirectory = (Join-Path $PSScriptRoot '../build'),
    [string]$VcpkgRoot = ''
)

$ErrorActionPreference = 'Stop'
if (-not $VcpkgRoot) {
    $VcpkgRoot = Split-Path (Get-Command vcpkg -ErrorAction Stop).Source
}
$buildPath = (Resolve-Path -LiteralPath $BuildDirectory).Path
$releasePath = Join-Path $buildPath 'Release'
$executable = Join-Path $releasePath 'CNUBSPathEditor.exe'
$deployTool = Join-Path $VcpkgRoot 'installed/x64-windows/tools/Qt6/bin/windeployqt.exe'
if (-not (Test-Path -LiteralPath $executable)) {
    throw 'Build the GUI first: cmake --build build --config Release'
}
if (-not (Test-Path -LiteralPath $deployTool)) {
    throw "Cannot find the vcpkg Qt deployment tool: $deployTool"
}

# Locate the redistributable CRT rather than relying on the developer's PATH.
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio/Installer/vswhere.exe'
if (-not (Test-Path -LiteralPath $vswhere)) {
    throw 'Visual Studio Installer vswhere.exe is required to locate the Visual C++ runtime.'
}
$vsPath = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vsPath) {
    throw 'Cannot find a Visual Studio installation with the C++ tools.'
}
$redistRoot = Join-Path $vsPath 'VC/Redist/MSVC'
$redistVersion = Get-ChildItem -LiteralPath $redistRoot -Directory |
    Where-Object { $_.Name -match '^\d+\.\d+\.\d+$' } |
    Sort-Object { [version]$_.Name } -Descending | Select-Object -First 1
if (-not $redistVersion) {
    throw 'Cannot find the Visual C++ redistributable runtime in Visual Studio.'
}
$crtDirectory = Get-ChildItem -LiteralPath (Join-Path $redistVersion.FullName 'x64') -Directory |
    Where-Object { $_.Name -like 'Microsoft.VC*.CRT' } | Select-Object -First 1
if (-not $crtDirectory) {
    throw 'Cannot find the x64 Visual C++ CRT DLLs.'
}

# Use a new staging directory so each archive contains only this deployment.
$stageRoot = Join-Path $buildPath ('package-' + [guid]::NewGuid().ToString('N'))
$packagePath = Join-Path $stageRoot 'CNUBSPathEditor'
New-Item -ItemType Directory -Path $packagePath | Out-Null
Copy-Item -LiteralPath $executable -Destination $packagePath
# vcpkg's app-local build step supplies transitive non-Qt dependencies.
Get-ChildItem -LiteralPath $releasePath -Filter '*.dll' -File |
    Copy-Item -Destination $packagePath
Get-ChildItem -LiteralPath $crtDirectory.FullName -Filter '*.dll' -File |
    Copy-Item -Destination $packagePath

& $deployTool --release --no-translations --no-compiler-runtime (Join-Path $packagePath 'CNUBSPathEditor.exe')
if ($LASTEXITCODE -ne 0) {
    throw "windeployqt failed with exit code $LASTEXITCODE"
}
if (-not (Test-Path -LiteralPath (Join-Path $packagePath 'platforms/qwindows.dll'))) {
    throw 'Qt deployment did not produce platforms/qwindows.dll.'
}

# Force Qt to resolve its plugins relative to the portable executable.
Set-Content -LiteralPath (Join-Path $packagePath 'qt.conf') -Encoding Ascii -Value "[Paths]`nPrefix=.`nPlugins=."
$archivePath = Join-Path $buildPath 'CNUBSPathEditor-windows-x64.zip'
Compress-Archive -LiteralPath $packagePath -DestinationPath $archivePath -Force
Write-Output "Portable folder: $packagePath"
Write-Output "Archive: $archivePath"
Write-Output 'Extract the ZIP and keep the entire CNUBSPathEditor folder together when moving the app.'
