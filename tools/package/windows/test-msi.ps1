# SPDX-License-Identifier: Apache-2.0
# Run on a clean Windows desktop account. No existing install is replaced.
param([Parameter(Mandatory)][string]$Msi, [string]$PreviousMsi)
$ErrorActionPreference = 'Stop'
$appDir = Join-Path $env:LOCALAPPDATA 'Programs\SweeperSim'
$shortcut = Join-Path ([Environment]::GetFolderPath('Programs')) 'SweeperSim.lnk'
$setup = 'HKCU:\Software\IoT Liberator\SweeperSim\Setup'
$logs = Join-Path ([IO.Path]::GetTempPath()) ('SweeperSim-Installer-' + [Guid]::NewGuid().ToString('N'))
function Test-EmptyProfile {
    foreach ($item in $appDir,$shortcut,$setup) {
        if (Test-Path -LiteralPath $item) { throw "Expected an empty installation location. Check $item" }
    }
}
function Get-TestPackage([string]$File) {
    $path = (Resolve-Path -LiteralPath $File).Path
    if ([IO.Path]::GetFileName($path) -notmatch '^SweeperSim-\d+\.\d+\.\d+-win-x64\.msi$') { throw 'Expected a SweeperSim MSI.' }
    $expected = ((Get-Content -LiteralPath "$path.sha256" -Raw) -split ' ')[0]
    if ((Get-FileHash -LiteralPath $path -Algorithm SHA256).Hash -ne $expected) { throw 'MSI digest mismatch' }
    $path
}
function Invoke-Installer([string]$Action, [string]$Path, [string]$Step, [int]$Expected = 0) {
    $argsList = '/{0} "{1}" /qn /norestart /l*v "{2}\{3}.log"' -f $Action,$Path,$logs,$Step
    $p = Start-Process -FilePath "$env:SystemRoot\System32\msiexec.exe" -WindowStyle Hidden -ArgumentList $argsList -Wait -PassThru
    Write-Host "$Step returned $($p.ExitCode)"
    if ($p.ExitCode -ne $Expected) { throw "Unexpected Windows Installer result. See $logs\$Step.log" }
}
Test-EmptyProfile
if (Get-Process -Name SweeperSim,sweepersim-unicorn-worker -ErrorAction SilentlyContinue) { throw 'Close SweeperSim and the worker before testing.' }
$Msi = Get-TestPackage $Msi
if ($PreviousMsi) { $PreviousMsi = Get-TestPackage $PreviousMsi }
$null = [IO.Directory]::CreateDirectory($logs)
Write-Host "Installer logs $logs"
$installed = $null
try {
    if ($PreviousMsi) {
        Invoke-Installer i $PreviousMsi 'install-previous'
        $installed = $PreviousMsi
    }
    Invoke-Installer i $Msi 'install'
    $installed = $Msi
    if ($PreviousMsi) {
        Invoke-Installer i $PreviousMsi 'downgrade' 1603
        if (!(Select-String -Path "$logs\downgrade.log" -Pattern 'A newer SweeperSim is already installed' -Quiet)) {
            throw 'Windows Installer did not report the expected downgrade block'
        }
    }
    $checkout = (Resolve-Path "$PSScriptRoot\..\..\..").Path
    $libraries = Get-Content -LiteralPath "$checkout\examples\packaged-libraries.txt" | Where-Object { $_ -and $_ -notmatch '^#' } | ForEach-Object { "$_.dll" }
    $defaultScene = Get-ChildItem -LiteralPath "$checkout\scenes\default" -File | ForEach-Object { "scenes\default\$($_.Name)" }
    foreach ($file in @('SweeperSim.exe','sweepersim-unicorn-worker.exe','worker\unicorn.dll',
        'worker\timer.dll','naui-winappsdk.manifest','robots\s50\dock.sdf','Licenses\worker-source.tar.gz','Viewer\telemetry-view.js') + @($libraries) + @($defaultScene)) {
        if (!(Test-Path -LiteralPath "$appDir\$file")) { throw "Missing $file" }
    }
    $link = (New-Object -ComObject WScript.Shell).CreateShortcut($shortcut)
    if ($link.TargetPath -ne "$appDir\SweeperSim.exe") { throw 'Incorrect Start menu shortcut.' }
    foreach ($probe in '--self-test','--bench-test','--echo-test') {
        $p = Start-Process -FilePath "$appDir\SweeperSim.exe" -WorkingDirectory $logs -ArgumentList $probe -PassThru -WindowStyle Hidden
        if (!$p.WaitForExit(90000)) {
            if (!$p.HasExited) { $p.Kill() }
            throw "Installed $probe timed out"
        }
        if ($p.ExitCode) { throw "Installed $probe failed ($($p.ExitCode))" }
        Write-Host "Installed $probe passed"
    }
} finally {
    if ($installed) { Invoke-Installer x $installed 'uninstall' }
}
Test-EmptyProfile
Write-Host 'Installer tests passed. No installation left on this account.'
