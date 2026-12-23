# SPDX-License-Identifier: Apache-2.0
# Called by build-windows.ps1 after a successful Windows build.
[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$VisualStudio,
    [ValidatePattern('^(0|[1-9]\d{0,2})\.(0|[1-9]\d{0,2})\.(0|[1-9]\d{0,4})$')]
    [string]$ProductVersion = '0.1.5',
    [switch]$Offline
)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot\..\..\..").Path
$v = [Version]$ProductVersion
if ($v.Major -gt 255 -or $v.Minor -gt 255 -or $v.Build -gt 65535) { throw 'MSI version exceeds 255.255.65535' }
$utf8 = [Text.UTF8Encoding]::new($false)
$stem = "SweeperSim-$ProductVersion-win-x64"
$dist = "$root\target\dist\rust"
# A new publish directory prevents old binaries, local traces and user inputs
# from entering a release. Only this invocation's outputs are harvested.
$job = "$root\target\installer\" + [Guid]::NewGuid().ToString('N').Substring(0,8)
$payload = "$job\payload"
$licenses = "$payload\Licenses"
$cache = if ($env:NUGET_PACKAGES) { $env:NUGET_PACKAGES } else { "$env:USERPROFILE\.nuget\packages" }
$null = New-Item -ItemType Directory -Force -Path $job, $dist
Copy-Item -LiteralPath "$PSScriptRoot\SweeperSim.wixproj","$PSScriptRoot\Package.wxs","$root\gui\WinUI3\SweeperSim.ico" -Destination $job

function Invoke-DotNetStep([string[]]$Arguments) {
    & dotnet.exe @Arguments
    if ($LASTEXITCODE) { throw "dotnet $($Arguments[0]) failed ($LASTEXITCODE)" }
}
function Write-Text([string]$File, [string]$Value) {
    [IO.File]::WriteAllText($File, $Value, $utf8)
}

Push-Location $root
try {
    $restore = @('restore',"$job\SweeperSim.wixproj","-p:ProductVersion=$ProductVersion")
    if ($Offline) {
        foreach ($id in 'wixtoolset.sdk','wixtoolset.ui.wixext') {
            if (!(Test-Path -LiteralPath "$cache\$id\5.0.2")) { throw "Missing $id 5.0.2 in the offline cache" }
        }
        $restore += @('--source',$cache,'-p:NuGetAudit=false')
    }
    Invoke-DotNetStep $restore
    & "$PSScriptRoot\Stage-Rust.ps1" -Destination $payload -IncludeAssets

    $vc = (Get-Content "$VisualStudio\VC\Auxiliary\Build\Microsoft.VCRedistVersion.default.txt" -Raw).Trim()
    $crt = "$VisualStudio\VC\Redist\MSVC\$vc\x64\Microsoft.VC143.CRT"
    if (!(Test-Path "$crt\vcruntime140.dll")) { throw 'VS 2022 x64 redistributable CRT not installed' }
    Copy-Item -Path "$crt\*.dll" -Destination $payload
    $null = New-Item -ItemType Directory -Force -Path $licenses
    Copy-Item -LiteralPath "$root\LICENSE","$root\NOTICE","$root\THIRD-PARTY-NOTICES.txt" -Destination $licenses
    Copy-Item -LiteralPath "$root\crates\cortexsim-core\NOTICE" -Destination "$licenses\cortexsim-core-NOTICE.txt"
    foreach ($crate in 'unicorn-worker','sim-ipc-proto','allwinner-r16','cpu-backend','cortexsim-core') {
        foreach ($file in Get-ChildItem -Path "$root\crates\$crate\LICENSE*" -File) {
            Copy-Item -LiteralPath $file.FullName -Destination "$licenses\$crate-$($file.Name).txt"
        }
    }
    & "$PSScriptRoot\Worker-Sources.ps1" -OutputDirectory $licenses -Work $job -Offline:$Offline

    # Use the actual project and worker licences in the standard WiX dialog.
    $text = (@('NOTICE','LICENSE','cortexsim-core-NOTICE.txt','cortexsim-core-LICENSE.txt','unicorn-worker-LICENSE.txt') | ForEach-Object {
        [IO.File]::ReadAllText("$licenses\$_")
    }) -join [Environment]::NewLine
    $text = $text.Replace('\','\\').Replace('{','\{').Replace('}','\}') -replace '\r?\n','\par '
    Write-Text "$job\Licenses.rtf" ('{\rtf1\ansi{\fonttbl{\f0 Segoe UI;}}\f0\fs18 ' + $text + '}')

    $required = @('SweeperSim.exe','sweepersim_engine.dll','native_firmware_example.dll',
            'sweepersim_fw_s50.dll',
            'Microsoft.ui.xaml.dll','resources.pri','naui-winappsdk.manifest',
            'unicorn-worker.exe','worker\unicorn.dll','worker\timer.dll','vcruntime140.dll',
            'Viewer\telemetry-view.html','Viewer\telemetry-view.js','examples\native-firmware\scenes\room.json',
            'robots\s50\robot.sdf','scenes\default\house.json','scenes\default\house.mesh','scenes\default\house.view','scenes\default\surfaces.xml','scenes\default\furniture.xml','robots\s50\dock.sdf','Licenses\Worker-source.zip','Licenses\WindowsAppSDK-LICENSE.txt')
    foreach ($old in 'RobotStage.dll','SweeperSim.dll','SweeperSim.runtimeconfig.json','MainWindow.xbf') {
        if (Test-Path -LiteralPath "$payload\$old") { throw "Legacy UI file $old in payload" }
    }
    foreach ($name in $required) {
        if (!(Test-Path -LiteralPath "$payload\$name" -PathType Leaf)) { throw "Missing $name" }
    }
    # The program must carry its icon: the task bar and Explorer read it from there.
    $shell = Add-Type -Name IconCount -Namespace Setup -PassThru -MemberDefinition '[DllImport("shell32.dll", CharSet=CharSet.Unicode)] public static extern uint ExtractIconExW(string file, int index, IntPtr large, IntPtr small, uint count);'
    if ($shell::ExtractIconExW("$payload\SweeperSim.exe", -1, [IntPtr]::Zero, [IntPtr]::Zero, 0) -lt 1) { throw 'SweeperSim.exe has no icon' }
    $modelDirs = @(Get-Content -LiteralPath "$root\robots\registry.tsv" | Where-Object { $_ -and $_ -notmatch '^#' } | ForEach-Object { "$root\robots\$(($_ -split "`t")[1])" })
    foreach ($file in Get-ChildItem -LiteralPath $modelDirs -Recurse -File -Include scene.json,mesh.bin,diffuse-*.png) {
        $local = $file.FullName.Substring($root.Length+1)
        if ((Get-FileHash "$payload\$local").Hash -ne (Get-FileHash $file.FullName).Hash) { throw "Mismatched model asset $local" }
    }
    & "$PSScriptRoot\Payload.ps1" -Payload $payload -Output "$job\Files.wxs"
    Invoke-DotNetStep @('build',"$job\SweeperSim.wixproj",'-c','Release','--no-restore',"-p:ProductVersion=$ProductVersion")
    $msi = @(Get-ChildItem -LiteralPath "$job\bin" -File -Recurse -Filter "$stem.msi")
    if ($msi.Count -ne 1) { throw 'WiX did not produce exactly one MSI' }
    $wix = "$cache\wixtoolset.sdk\5.0.2\tools\net472\x64\wix.exe"
    & "$PSScriptRoot\Finalize-Msi.ps1" -Msi $msi[0].FullName -Files "$job\Files.wxs" -Wix $wix
    Copy-Item -LiteralPath $msi[0].FullName -Destination "$dist\$stem.msi"
    $hash = (Get-FileHash "$dist\$stem.msi" -Algorithm SHA256).Hash.ToLowerInvariant()
    Write-Text "$dist\$stem.msi.sha256" "$hash  $stem.msi$([char]10)"
    Write-Host "MSI $dist\$stem.msi"
    Write-Host "SHA-256 $hash"
} finally { Pop-Location }
