# SPDX-License-Identifier: Apache-2.0
# Stage only the self-contained Windows App SDK, product binaries and canonical resources.
param([Parameter(Mandatory)][string]$Destination,[switch]$IncludeAssets)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot\..\..\..").Path
$from="$root\gui\WinUI3\target\release"
$sdk="$from\naui-winappsdk"
if (!(Test-Path -LiteralPath "$sdk\naui-winappsdk.manifest")) {throw 'Build gui/WinUI3 with self-contained support first'}
$null=New-Item -ItemType Directory -Force -Path $Destination,"$Destination\worker","$Destination\Licenses"
foreach($item in Get-ChildItem -LiteralPath $sdk){
    $dir=if($item.Extension -eq '.txt'){"$Destination\Licenses"}else{$Destination}
    Copy-Item -LiteralPath $item.FullName -Destination $dir -Recurse -Force
}
Copy-Item -LiteralPath "$from\sweepersim-winui.exe" -Destination "$Destination\SweeperSim.exe" -Force
Copy-Item -LiteralPath "$root\target\release\sweepersim_fw_s50.dll","$root\target\release\sweepersim_engine.dll","$root\target\release\native_firmware_example.dll","$root\target\release\unicorn-worker.exe" -Destination $Destination -Force
Copy-Item -LiteralPath "$root\.work\allwinner-r16\win-x64\unicorn.dll","$root\.work\allwinner-r16\win-x64\timer.dll" -Destination "$Destination\worker" -Force
if($IncludeAssets){
    $null=New-Item -ItemType Directory -Force -Path "$Destination\robots","$Destination\examples\native-firmware\scenes","$Destination\Viewer"
    # Each robot's directory as in the checkout: descriptions and meshes.
    foreach($robot in Get-Content -LiteralPath "$root\robots\registry.tsv" | Where-Object { $_ -and $_ -notmatch '^#' } | ForEach-Object { ($_ -split "`t")[1] }){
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
