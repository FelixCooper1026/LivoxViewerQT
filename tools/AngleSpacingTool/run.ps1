# Run from any directory. Pass all remaining options to the analysis CLI.
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$build = Join-Path $root 'build/cmd-msvc-Release'
$exe = Join-Path $build 'angle-spacing/Release/AngleSpacingTool.exe'
if (-not (Test-Path -LiteralPath $exe -PathType Leaf)) {
    throw "Build first: cmake --build build/cmd-msvc-Release --config Release --target AngleSpacingTool"
}
$cache = Join-Path $build 'CMakeCache.txt'
$qt = (Select-String -LiteralPath $cache -Pattern '^Qt[56]_DIR:PATH=(.+)$' | Select-Object -First 1)
if (-not $qt) { throw 'Qt installation not found in CMakeCache.txt.' }
$qtRoot = (Resolve-Path (Join-Path $qt.Matches[0].Groups[1].Value '../../..')).Path
$oldPath = $env:PATH
$oldPlugins = $env:QT_PLUGIN_PATH
try {
    $env:PATH = (Join-Path $qtRoot 'bin') + ';' + $env:PATH
    $env:QT_PLUGIN_PATH = (Join-Path $qtRoot 'plugins')
    python (Join-Path $PSScriptRoot 'angle_spacing.py') @args --reader $exe
    $code = $LASTEXITCODE
} finally {
    $env:PATH = $oldPath
    $env:QT_PLUGIN_PATH = $oldPlugins
}
exit $code
