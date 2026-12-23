# SPDX-License-Identifier: Apache-2.0
# Stage only the self-contained Windows App SDK, product binaries and canonical resources.
param([Parameter(Mandatory)][string]$Destination,[switch]$IncludeAssets,
      [ValidateSet('x64','x86','arm64')][string]$Arch='x64')
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot\..\..\..").Path
$triple=@{x86='i686-pc-windows-msvc\';arm64='aarch64-pc-windows-msvc\'}[$Arch]
$from="$root\gui\WinUI3\target\${triple}release"
$built="$root\target\${triple}release"
# The arm64 package runs the x64 worker: see build-winui-rust.ps1.
$worker=if($Arch -eq 'arm64'){"$root\target\x86_64-pc-windows-msvc\release"}else{$built}
$unicorn="$root\.work\r16\win-" + $(if($Arch -eq 'arm64'){'x64-static'}else{$Arch})
$sdk="$from\naui-winappsdk"
if (!(Test-Path -LiteralPath "$sdk\naui-winappsdk.manifest")) {throw 'Build gui/WinUI3 with self-contained support first'}
$null=New-Item -ItemType Directory -Force -Path $Destination,"$Destination\worker","$Destination\Licenses"
foreach($item in Get-ChildItem -LiteralPath $sdk){
    $dir=if($item.Extension -eq '.txt'){"$Destination\Licenses"}else{$Destination}
    Copy-Item -LiteralPath $item.FullName -Destination $dir -Recurse -Force
}
Copy-Item -LiteralPath "$from\sweepersim-winui.exe" -Destination "$Destination\SweeperSim.exe" -Force
Copy-Item -LiteralPath "$built\sweepersim_fw_s50.dll","$built\s50_runtime.dll","$built\native_firmware_example.dll","$worker\unicorn-worker.exe" -Destination $Destination -Force
Copy-Item -LiteralPath "$unicorn\unicorn.dll","$unicorn\timer.dll" -Destination "$Destination\worker" -Force
if($IncludeAssets){
    $null=New-Item -ItemType Directory -Force -Path "$Destination\robots","$Destination\examples\native-firmware\scenes","$Destination\Viewer"
    # Each robot's directory as in the checkout: descriptions and meshes.
    foreach($robot in 's50','s6-pure','mjstg1'){
        Copy-Item -LiteralPath "$root\robots\$robot" -Destination "$Destination\robots" -Recurse -Force
    }
    $defaultScene = "$Destination\scenes\default"
    $null=New-Item -ItemType Directory -Force -Path $defaultScene
    foreach($asset in 'house.json','house.mesh','house.view','surfaces.xml','furniture.xml'){
        Copy-Item -LiteralPath "$root\scenes\default\$asset" -Destination $defaultScene -Force
    }
    Copy-Item -LiteralPath "$root\examples\native-firmware\scenes\room.json" -Destination "$Destination\examples\native-firmware\scenes" -Force
    Copy-Item -LiteralPath "$root\tools\telemetry\telemetry-view.html","$root\tools\telemetry\telemetry-view.js" -Destination "$Destination\Viewer" -Force
}
