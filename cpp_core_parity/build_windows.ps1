param(
    [string]$PfxPath,
    [string]$PfxPassword,
    [string]$TimestampUrl = "http://timestamp.digicert.com"
)

$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$cmake = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\2022\BuildTools\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
if (-not (Test-Path $cmake)) {
    $cmake = (Get-Command cmake.exe -ErrorAction SilentlyContinue).Source
}
if (-not $cmake) {
    throw "CMake was not found"
}
& $cmake -S . -B build -G "Visual Studio 17 2022" -A x64
& $cmake --build build --config Release
Copy-Item .\build\Release\core_cli.exe .\core_cli.exe -Force

if ($PfxPath) {
    $signTool = Get-ChildItem "${env:ProgramFiles(x86)}\Windows Kits\10\bin" `
        -Filter signtool.exe -Recurse -ErrorAction SilentlyContinue |
        Sort-Object FullName -Descending |
        Select-Object -First 1 -ExpandProperty FullName
    if (-not $signTool) {
        throw "SignTool.exe was not found. Install the Windows SDK Signing Tools."
    }
    if (-not (Test-Path $PfxPath)) {
        throw "PFX file not found: $PfxPath"
    }
    $arguments = @(
        "sign",
        "/fd", "SHA256",
        "/f", (Resolve-Path $PfxPath).Path,
        "/td", "SHA256",
        "/tr", $TimestampUrl
    )
    if ($PfxPassword) {
        $arguments += @("/p", $PfxPassword)
    }
    & $signTool @arguments .\core_cli.exe
    if ($LASTEXITCODE -ne 0) {
        throw "Signing failed with exit code $LASTEXITCODE"
    }
    Write-Host "Signed: .\core_cli.exe"
}
