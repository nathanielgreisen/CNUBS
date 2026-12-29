# THIS SCRIPT IS AI GENERATED, SO TAKE INFORMATION WITH A GRAIN OF SALT.

# This was built specifically around one of the developer's Windows
# computers, so it may not work on your device.

# We decided to use AI to generate this script because this file was not
# necessary to be hand-written, as we needed to focus our time elsewhere.
# Again, use at your own risk.

[CmdletBinding()]
param(
    [string]$Python,
    [string]$Generator = 'Visual Studio 17 2022'
)

$ErrorActionPreference = 'Stop'

if ($env:OS -ne 'Windows_NT') {
    throw 'build-windows.ps1 must run on Windows.'
}

function Invoke-BuildTool {
    param(
        [string]$Executable,
        [string[]]$Arguments
    )

    & $Executable @Arguments
    if ($LASTEXITCODE -ne 0) {
        throw "$Executable exited with code ${LASTEXITCODE}: $($Arguments -join ' ')"
    }
}

$pythonOptions = @()
if (-not $Python) {
    $Python = 'py'
    $pythonOptions = @('-3.14')
}
if (-not (Get-Command $Python -CommandType Application -ErrorAction SilentlyContinue)) {
    throw 'Install x64 Python 3.14 or pass the path to python.exe with -Python.'
}
if (-not (Get-Command cmake -CommandType Application -ErrorAction SilentlyContinue)) {
    throw 'Install CMake 3.21 or newer and add it to PATH.'
}

& $Python @pythonOptions -c "import sys, sysconfig; sys.exit(not (sys.version_info[:2] == (3, 14) and sysconfig.get_platform() == 'win-amd64'))"
if ($LASTEXITCODE -ne 0) {
    throw 'The build requires x64 Python 3.14. Pass its python.exe with -Python if needed.'
}

$repoRoot = Split-Path -Parent $PSScriptRoot
$workDir = Join-Path (Join-Path $repoRoot 'build') ("package-windows." + [guid]::NewGuid().ToString('N'))

Push-Location -LiteralPath $repoRoot
try {
    $version = (Get-Content -LiteralPath 'VERSION' -Raw).Trim()
    if ($version -notmatch '^\d+\.\d+\.\d+$') {
        throw 'VERSION must contain a number like 1.0.0.'
    }

    New-Item -ItemType Directory -Path $workDir -Force | Out-Null
    $venvDir = Join-Path $workDir 'venv'
    $buildPython = Join-Path $venvDir 'Scripts\python.exe'
    $nativeDir = Join-Path $workDir 'pybind'
    $appDir = Join-Path $workDir 'app'
    $distDir = Join-Path $repoRoot 'dist'

    Invoke-BuildTool $Python ($pythonOptions + @('-m', 'venv', $venvDir))
    Invoke-BuildTool $buildPython @('-m', 'pip', 'install', '-r', 'requirements-build.txt')

    Invoke-BuildTool cmake @(
        '-S', 'motion', '-B', $nativeDir,
        '-G', $Generator, '-A', 'x64',
        "-DPython_EXECUTABLE=$buildPython"
    )
    Invoke-BuildTool cmake @('--build', $nativeDir, '--config', 'Release', '--target', 'motion')
    Invoke-BuildTool $buildPython @(
        '-c', 'import sys; sys.path.insert(0, sys.argv[1]); import motion', $nativeDir
    )

    $appName = 'CNUBS Development Build'
    Invoke-BuildTool $buildPython @(
        '-m', 'PyInstaller', '--noconfirm', '--onedir', '--windowed',
        '--name', $appName, '--icon', (Join-Path $repoRoot 'packaging/CNUBS.ico'),
        # PyInstaller resolves data sources relative to --specpath.
        '--paths', $nativeDir, '--add-data', "$(Join-Path $repoRoot 'resources'):resources",
        '--add-data', "$(Join-Path $repoRoot 'VERSION'):.",
        '--specpath', $workDir, '--workpath', (Join-Path $workDir 'pyinstaller'),
        '--distpath', $appDir, (Join-Path $repoRoot 'src/main.py')
    )

    $executablePath = Join-Path (Join-Path $appDir $appName) "$appName.exe"
    if (-not (Test-Path -LiteralPath $executablePath -PathType Leaf)) {
        throw "PyInstaller did not produce $executablePath."
    }

    $archiveBase = Join-Path $workDir "CNUBS-$version-dev-windows-x64"
    Invoke-BuildTool $buildPython @(
        '-c', "import shutil, sys; shutil.make_archive(sys.argv[1], 'zip', sys.argv[2], sys.argv[3])",
        $archiveBase, $appDir, $appName
    )
    New-Item -ItemType Directory -Path $distDir -Force | Out-Null
    Move-Item -LiteralPath "$archiveBase.zip" -Destination $distDir -Force
    Write-Host "Built $(Join-Path $distDir (Split-Path -Leaf "$archiveBase.zip"))"
}
finally {
    Pop-Location
    if (Test-Path -LiteralPath $workDir) {
        Remove-Item -LiteralPath $workDir -Recurse -Force
    }
}
