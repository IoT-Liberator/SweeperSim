# SPDX-License-Identifier: Apache-2.0
# Stage only the self-contained Windows App SDK, product binaries and canonical resources.
param([Parameter(Mandatory)][string]$Destination,[switch]$IncludeAssets)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot\..\..").Path
$from="$root\Desktop.WinUI\target\release"
$sdk="$from\naui-winappsdk"
if (!(Test-Path -LiteralPath "$sdk\naui-winappsdk.manifest")) {throw 'Build Desktop.WinUI with self-contained support first'}
$null=New-Item -ItemType Directory -Force -Path $Destination,"$Destination\worker","$Destination\Licenses"
foreach($item in Get-ChildItem -LiteralPath $sdk){
    $dir=if($item.Extension -eq '.txt'){"$Destination\Licenses"}else{$Destination}
    Copy-Item -LiteralPath $item.FullName -Destination $dir -Recurse -Force
}
Copy-Item -LiteralPath "$from\sweepersim-winui.exe" -Destination "$Destination\SweeperSim.exe" -Force
Copy-Item -LiteralPath "$root\target\release\sweepersim_fw_s50.dll","$root\target\release\s50_runtime.dll","$root\target\release\native_firmware_example.dll","$root\target\release\unicorn-worker.exe" -Destination $Destination -Force
Copy-Item -LiteralPath "$root\.work\r16\win-x64\unicorn.dll","$root\.work\r16\win-x64\timer.dll" -Destination "$Destination\worker" -Force
if($IncludeAssets){
    $null=New-Item -ItemType Directory -Force -Path "$Destination\Models","$Destination\robots","$Destination\examples\native-firmware\scenes","$Destination\Viewer"
    foreach($id in 1,2,4){
        $folder="$Destination\Models\scene\$id"
        $null=New-Item -ItemType Directory -Force -Path $folder
        Copy-Item -Path "$root\models\scene\$id\scene.json","$root\models\scene\$id\mesh.bin","$root\models\scene\$id\diffuse-*.png" -Destination $folder -Force
    }
    foreach($robot in 'roborock-s50','roborock-s6-pure','xiaomi-mjstg1'){
        Copy-Item -LiteralPath "$root\robots\$robot.sdf" -Destination "$Destination\robots" -Force
    }
    $defaultScene = "$Destination\scenes\default"
    $null=New-Item -ItemType Directory -Force -Path $defaultScene
    foreach($asset in 'house.json','house.mesh','house.view','surfaces.xml','furniture.xml'){
        Copy-Item -LiteralPath "$root\scenes\default\$asset" -Destination $defaultScene -Force
    }
    # The default scene names its station as ../../docks/...
    $null=New-Item -ItemType Directory -Force -Path "$Destination\docks"
    Copy-Item -LiteralPath "$root\docks\roborock-s50.sdf" -Destination "$Destination\docks" -Force
    Copy-Item -LiteralPath "$root\examples\native-firmware\scenes\room.json" -Destination "$Destination\examples\native-firmware\scenes" -Force
    Copy-Item -LiteralPath "$root\tools\telemetry-view.html","$root\tools\telemetry-view.js" -Destination "$Destination\Viewer" -Force
}
