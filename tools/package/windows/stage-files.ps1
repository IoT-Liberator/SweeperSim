# SPDX-License-Identifier: Apache-2.0
# Stage only the self-contained Windows App SDK, product binaries and canonical resources.
param([Parameter(Mandatory)][string]$Destination,[switch]$IncludeAssets)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot\..\..\..").Path
$from="$root\gui\WinUI3\target\release"
$sdk="$from\naui-winappsdk"
if (!(Test-Path -LiteralPath "$sdk\naui-winappsdk.manifest")) {throw 'Build gui/WinUI3 with self-contained support first'}
$null=New-Item -ItemType Directory -Force -Path $Destination,"$Destination\worker","$Destination\worker\a64","$Destination\Licenses"
foreach($item in Get-ChildItem -LiteralPath $sdk){
    $dir=if($item.Extension -eq '.txt'){"$Destination\Licenses"}else{$Destination}
    Copy-Item -LiteralPath $item.FullName -Destination $dir -Recurse -Force
}
Copy-Item -LiteralPath "$from\sweepersim-winui.exe" -Destination "$Destination\SweeperSim.exe" -Force
$libraries = Get-Content -LiteralPath "$root\examples\packaged-libraries.txt" | Where-Object { $_ -and $_ -notmatch '^#' }
foreach($library in $libraries){ Copy-Item -LiteralPath "$root\target\release\$library.dll" -Destination $Destination -Force }
Copy-Item -LiteralPath "$root\target\release\sweepersim-unicorn-worker.exe" -Destination $Destination -Force
Copy-Item -LiteralPath "$root\target\release\sweepersim-unicorn-a64-worker.exe" -Destination $Destination -Force
# The command line and MCP server, beside the worker and the libraries it looks for.
Copy-Item -LiteralPath "$root\target\release\sweepersim.exe" -Destination "$Destination\sweepersim-cli.exe" -Force
$null=New-Item -ItemType Directory -Force -Path "$Destination\cli"
Copy-Item -LiteralPath "$PSScriptRoot\sweepersim.cmd" -Destination "$Destination\cli" -Force
Copy-Item -LiteralPath "$root\.work\unicorn\win-x64\unicorn.dll","$root\.work\unicorn\win-x64\timer.dll" -Destination "$Destination\worker" -Force
Copy-Item -LiteralPath "$root\.work\unicorn\win-x64\a64\unicorn.dll" -Destination "$Destination\worker\a64" -Force
if($IncludeAssets){
    $null=New-Item -ItemType Directory -Force -Path "$Destination\robots","$Destination\scenes","$Destination\Viewer"
    # Each model's descriptions and meshes, in their places in the checkout.
    foreach($robot in Get-Content -LiteralPath "$root\robots\registry.tsv" | Where-Object { $_ -and $_ -notmatch '^#' } | ForEach-Object { ($_ -split "`t")[1] }){
        $null=New-Item -ItemType Directory -Force -Path "$Destination\robots\$robot"
        Get-ChildItem -LiteralPath "$root\robots\$robot" | Where-Object { $_.Name -in 'robot','dock' -or $_.Extension -eq '.sdf' } |
            Copy-Item -Destination "$Destination\robots\$robot" -Recurse -Force
    }
    foreach($file in & "$PSScriptRoot\scene-files.ps1"){
        $null=New-Item -ItemType Directory -Force -Path (Split-Path -Parent "$Destination\$file")
        Copy-Item -LiteralPath "$root\$file" -Destination "$Destination\$file" -Force
    }
    Copy-Item -LiteralPath "$root\tools\telemetry\telemetry-view.html","$root\tools\telemetry\telemetry-view.js" -Destination "$Destination\Viewer" -Force
}
