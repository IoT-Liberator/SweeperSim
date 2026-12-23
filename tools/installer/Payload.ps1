# SPDX-License-Identifier: Apache-2.0
# One component per file, with stable ids and per-user HKCU key paths.
param([string]$Payload, [string]$Output)
$ErrorActionPreference = 'Stop'
$sha = [Security.Cryptography.SHA256]::Create()
function Get-InstallId([string]$Path) {
    $b = [Text.Encoding]::UTF8.GetBytes($Path.ToLowerInvariant())
    'r' + ([BitConverter]::ToString($sha.ComputeHash($b))).Replace('-','').Substring(0,32)
}
function Get-FolderId([string]$Path) {
    if (!$Path) { return 'INSTALLFOLDER' }
    Get-InstallId $Path
}
$xml = [Text.StringBuilder]::new()
function Add-Line([string]$Line) { $null = $xml.AppendLine($Line) }
Add-Line '<Wix xmlns="http://wixtoolset.org/schemas/v4/wxs"><Fragment>'
$files = @(Get-ChildItem -LiteralPath $Payload -Recurse -File -Force | Sort-Object FullName)
$folders = @{}
foreach ($directory in Get-ChildItem -LiteralPath $Payload -Directory -Recurse -Force | Sort-Object FullName) {
    $name = $directory.FullName.Substring($Payload.Length+1)
    $parent = Get-FolderId ([IO.Path]::GetDirectoryName($name))
    $id = Get-FolderId $name
    $folders[$id] = $parent
    $escaped = [Security.SecurityElement]::Escape($directory.Name)
    Add-Line ('<DirectoryRef Id="{0}"><Directory Id="{1}" Name="{2}"/></DirectoryRef>' -f $parent,$id,$escaped)
}
Add-Line '<ComponentGroup Id="PayloadFiles">'
foreach ($file in $files) {
    $name = $file.FullName.Substring($Payload.Length+1)
    $allowed = $name -match '^[^\\]+\.(dll|winmd|pri|xbf)$' -or
        $name -match '^(SweeperSim|unicorn-worker|RestartAgent|createdump)\.exe$' -or
        $name -match '^(SweeperSim\.(deps|runtimeconfig)|workloads(\.[\w-]+)?)\.json$' -or
        $name -match '^[\w-]+\\[^\\]+\.mui$' -or
        $name -match '^Microsoft\.UI\.Xaml\\Assets\\(NoiseAsset_256x256_PNG\.png|map\.html)$' -or
        $name -match '^Models\\((Docks\\)?[\w-]+\.sdf|room\.json|robot-s50\.json)$' -or
        $name -match '^Models\\scene\\[1-4]\\(scene\.json|mesh\.bin|diffuse-[0-9]+\.png)$' -or
        $name -match '^naui-winappsdk\.manifest$' -or
        $name -match '^robots\\[\w-]+\.sdf$' -or
        $name -match '^docks\\[\w-]+\.sdf$' -or
        $name -match '^scenes\\default\\(house\.(json|mesh|view)|(surfaces|furniture)\.xml)$' -or
        $name -match '^examples\\native-firmware\\scenes\\room\.json$' -or
        $name -match '^Viewer\\telemetry-view\.(html|js)$' -or
        $name -match '^worker\\(unicorn|timer)\.dll$' -or
        $name -match '^Licenses\\(LICENSE|NOTICE|Worker-source\.zip|[\w.-]+\.txt)$'
    if (!$allowed -or ($file.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
        throw "Unrecognised publish item $name. Check it before adding to the install manifest."
    }
    $id = Get-InstallId $name
    $parent = Get-FolderId ([IO.Path]::GetDirectoryName($name))
    $escaped = [Security.SecurityElement]::Escape($name)
    # WiX cannot generate a GUID for a file with an HKCU registry key path.
    $bytes = $sha.ComputeHash([Text.Encoding]::UTF8.GetBytes('SweeperSim/win-x64/' + $name.ToLowerInvariant()))
    $bytes[7] = ($bytes[7] -band 15) -bor 128
    $bytes[8] = ($bytes[8] -band 63) -bor 128
    $guid = [Guid]::new([byte[]]$bytes[0..15])
    Add-Line ('<Component Id="{0}" Directory="{1}" Guid="{2}">' -f $id,$parent,$guid)
    Add-Line ('<File Id="f{0}" Source="$(var.Payload)\{1}"/>' -f $id,$escaped)
    Add-Line ('<RegistryValue Root="HKCU" Key="Software\IoT Liberator\SweeperSim\Setup\Files" Name="{0}" Type="integer" Value="1" KeyPath="yes"/>' -f $id)
    while ($parent -and $folders[$parent] -ne "done") {
        Add-Line ('<RemoveFolder Id="u{0}" Directory="{0}" On="uninstall"/>' -f $parent)
        $next = $folders[$parent]
        $folders[$parent] = "done"
        $parent = $next
    }
    Add-Line '</Component>'
}
Add-Line '</ComponentGroup></Fragment></Wix>'
$sha.Dispose()
[IO.File]::WriteAllText($Output,$xml.ToString(),[Text.UTF8Encoding]::new($false))
Write-Host "Installer payload $($files.Count) files"
