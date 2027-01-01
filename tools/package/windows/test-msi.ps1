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
# The small test of the command line: its version, 20 s of a run with an example
# library, and an MCP client's first two requests, from an empty folder.
function Test-CommandLine {
    $command = "$appDir\cli\sweepersim.cmd"
    $version = (Get-Content -LiteralPath "$PSScriptRoot\..\..\..\VERSION" -Raw).Trim()
    # The guest of the ARM64 run below, written while cargo finds the sources.
    $guest = "$logs\guest"
    Push-Location "$PSScriptRoot\..\..\.."
    try {
        & cargo.exe run --release --locked -p sweepersim-hypervisor-worker --example synthetic_guest -- $guest
        if ($LASTEXITCODE) { throw 'Unable to write the guest' }
    } finally { Pop-Location }
    Push-Location $logs
    try {
        $said = & $command --version
        if ($LASTEXITCODE -or $said -ne "sweepersim $version") { throw "sweepersim --version said $said" }
        & $command run --scene "$appDir\scenes\default\house.json" --processor "all=library:$appDir\minimal_universal.dll" `
            --for '20s' --press-start-at '200ms' --pace max --output "$logs\run.ndjson"
        $summary = Get-Content "$logs\run.ndjson" -Tail 1 | ConvertFrom-Json
        if ($LASTEXITCODE -or $summary.record -ne 'summary' -or $summary.virtual_s -ne 20 -or $summary.exit_code -ne 0) {
            throw 'Incomplete run of the installed command line'
        }
        # The emulated ARM64 processor, from the installed files alone.
        & $command run --robot switchbot_k10_plus --cpu emulate --linux-image "$guest\Image" --device-tree "$guest\tree.dtb" `
            --scene "$appDir\scenes\default\house.json" --for 1s --output "$guest\events"
        if ($LASTEXITCODE -or !(Select-String -LiteralPath "$guest\events" -SimpleMatch '"text":"ready"' -Quiet)) {
            throw 'The installed ARM64 worker did not run the guest'
        }
        $replies = @(
            '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-11-25","capabilities":{},"clientInfo":{"name":"test-msi","version":"1"}}}'
            '{"jsonrpc":"2.0","method":"notifications/initialized"}'
            '{"jsonrpc":"2.0","id":2,"method":"tools/list"}'
            '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"sim_catalog","arguments":{}}}'
        ) | & $command mcp --robot roborock_s50
        if ($LASTEXITCODE) { throw "The installed MCP server ended with $LASTEXITCODE" }
        foreach ($part in 'serverInfo','session_create','minimal_universal','sweep_s50') {
            if (!("$replies".Contains($part))) { throw "The MCP server's replies lack $part" }
        }
    } finally { Pop-Location }
    Write-Host 'Installed command line passed'
}
function Test-OnPath {
    $path = [Environment]::GetEnvironmentVariable('Path', 'User')
    [bool](($path -split ';') -contains "$appDir\cli")
}
if (Get-Process -Name SweeperSim,sweepersim-unicorn-worker,sweepersim-unicorn-a64-worker -ErrorAction SilentlyContinue) { throw 'Close SweeperSim and the worker before testing.' }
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
    $sceneFiles = & "$PSScriptRoot\scene-files.ps1"
    foreach ($file in @('SweeperSim.exe','sweepersim-unicorn-worker.exe','worker\unicorn.dll',
        'worker\timer.dll','sweepersim-unicorn-a64-worker.exe','worker\a64\unicorn.dll','naui-winappsdk.manifest','robots\s50\dock.sdf','Licenses\worker-source.tar.gz','Viewer\telemetry-view.js') + @($libraries) + @($sceneFiles)) {
        if (!(Test-Path -LiteralPath "$appDir\$file")) { throw "Missing $file" }
    }
    if (!(Test-OnPath)) { throw 'The command line is not on the PATH of the user.' }
    Test-CommandLine
    $link = (New-Object -ComObject WScript.Shell).CreateShortcut($shortcut)
    if ($link.TargetPath -ne "$appDir\SweeperSim.exe") { throw 'Incorrect Start menu shortcut.' }
    foreach ($probe in '--self-test','--bench-test','--echo-test') {
        $said = "$logs\$($probe.Trim('-'))"
        $p = Start-Process -FilePath "$appDir\SweeperSim.exe" -WorkingDirectory $logs -ArgumentList $probe -PassThru -WindowStyle Hidden `
            -RedirectStandardOutput "$said.out.txt" -RedirectStandardError "$said.err.txt"
        $ended = $p.WaitForExit(90000)
        if (!$ended -and !$p.HasExited) { $p.Kill() }
        if (!$ended -or $p.ExitCode) {
            Get-Content "$said.out.txt","$said.err.txt" -Tail 40
            # What Windows wrote down of a crash.
            Get-WinEvent -FilterHashtable @{ LogName = 'Application'; Level = 2 } -MaxEvents 3 -ErrorAction SilentlyContinue |
                ForEach-Object { $_.Message }
            if (!$ended) { throw "Installed $probe timed out" }
            throw "Installed $probe failed ($($p.ExitCode))"
        }
        Write-Host "Installed $probe passed"
    }
} finally {
    if ($installed) { Invoke-Installer x $installed 'uninstall' }
}
Test-EmptyProfile
if (Test-OnPath) { throw 'Uninstalling left the command line on the PATH.' }
Write-Host 'Installer tests passed. No installation left on this account.'
