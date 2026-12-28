# SPDX-License-Identifier: Apache-2.0
# The files of the packaged scenes (scenes\packaged.txt, and the list itself),
# relative to the checkout. A scene in a folder of its own takes the whole folder.
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot\..\..\..").Path
'scenes\packaged.txt'
foreach($scene in Get-Content -LiteralPath "$root\scenes\packaged.txt" | Where-Object { $_ -and $_ -notmatch '^#' }){
    if(!(Test-Path -LiteralPath "$root\scenes\$scene" -PathType Leaf)){ throw "scenes\packaged.txt lists $scene, which is missing" }
    if(!$scene.Contains('/')){ "scenes\$scene"; continue }
    Get-ChildItem -LiteralPath "$root\scenes\$(Split-Path -Parent $scene)" -File -Recurse |
        Where-Object { $_.Name -notlike '.*' } |
        ForEach-Object { $_.FullName.Substring($root.Length+1) }
}
