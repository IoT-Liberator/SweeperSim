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
Copy-Item -LiteralPath "$root\target\release\minimal_universal.dll","$root\target\release\sweep_s50.dll","$root\target\release\sweep_k10plus.dll","$root\target\release\sweepersim-unicorn-worker.exe" -Destination $Destination -Force
Copy-Item -LiteralPath "$root\.work\unicorn\win-x64\unicorn.dll","$root\.work\unicorn\win-x64\timer.dll" -Destination "$Destination\worker" -Force
if($IncludeAssets){
    $null=New-Item -ItemType Directory -Force -Path "$Destination\robots","$Destination\scenes","$Destination\Viewer"
    # Each robot's directory as in the checkout: descriptions and meshes.
    foreach($robot in Get-Content -LiteralPath "$root\robots\registry.tsv" | Where-Object { $_ -and $_ -notmatch '^#' } | ForEach-Object { ($_ -split "`t")[1] }){
        $null=New-Item -ItemType Directory -Force -Path "$Destination\robots\$robot"
        Get-ChildItem -LiteralPath "$root\robots\$robot" | Where-Object { $_.PSIsContainer -or $_.Extension -eq '.sdf' } |
            Copy-Item -Destination "$Destination\robots\$robot" -Recurse -Force
    }
    $defaultScene = "$Destination\scenes\default"
    $null=New-Item -ItemType Directory -Force -Path $defaultScene
    foreach($asset in 'house.json','house.mesh','house.view','surfaces.xml','furniture.xml'){
        Copy-Item -LiteralPath "$root\scenes\default\$asset" -Destination $defaultScene -Force
    }
    Copy-Item -LiteralPath "$root\scenes\room.json" -Destination "$Destination\scenes" -Force
    Copy-Item -LiteralPath "$root\tools\telemetry\telemetry-view.html","$root\tools\telemetry\telemetry-view.js" -Destination "$Destination\Viewer" -Force
}
