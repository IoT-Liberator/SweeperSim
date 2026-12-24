# SPDX-License-Identifier: Apache-2.0
# Build the WinUI 3 app and what it runs, for Windows x64.
#   .\tools\build-windows.ps1 [-Run] [-Test] [-Extended] [-Offline] [-UiOnly] [-Package]
param([switch]$Test,[switch]$Extended,[switch]$Run,[switch]$Offline,[switch]$UiOnly,[switch]$Package)
$ErrorActionPreference='Stop'
$root=(Resolve-Path "$PSScriptRoot\..").Path
$oldJobs=$env:CARGO_BUILD_JOBS
$oldOffline=$env:CARGO_NET_OFFLINE
$oldPath=$env:PATH
$vswhere = Join-Path ([Environment]::GetFolderPath('ProgramFilesX86')) 'Microsoft Visual Studio\Installer\vswhere.exe'
$vs = & $vswhere -latest -products '*' -version '[17.0,18.0)' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (!$vs) { throw 'MSVC 2022 x64 Build Tools not found' }

function Invoke-BuildStep([string]$Program, [string[]]$Arguments) {
    & $Program @Arguments
    if ($LASTEXITCODE) { throw "$Program failed ($LASTEXITCODE)" }
}

Push-Location $root
try {
    $env:PATH="$env:USERPROFILE\.cargo\bin;$env:LOCALAPPDATA\Microsoft\dotnet;$vs\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin;$env:PATH"
    $env:CARGO_BUILD_JOBS='1'
    $flags=@('--release','--locked','-j','1')
    if($Offline){ $flags+='--offline';$env:CARGO_NET_OFFLINE='true' }
    if(!$UiOnly){
        Invoke-BuildStep 'cargo.exe' (@('build','-p','sweepersim-engine','-p','minimal-universal','-p','sweepersim-unicorn-worker')+$flags)
        Invoke-BuildStep 'cargo.exe' (@('build','--manifest-path','examples/sweep-s50/Cargo.toml','-p','sweep-firmware','--target-dir','target')+$flags)
        Invoke-BuildStep 'cargo.exe' (@('build','--workspace','--manifest-path','firmware/Cargo.toml','--target-dir','target')+$flags)
        & "$PSScriptRoot\unicorn\build.ps1" -Offline:$Offline
    }
    $version=(Get-Content "$root\VERSION" -Raw).Trim()
    $env:SWEEPERSIM_VERSION=$version
    Invoke-BuildStep 'cargo.exe' (@('build','--manifest-path','gui/WinUI3/Cargo.toml')+$flags)
    $target="$root\target\winui"
    & "$PSScriptRoot\package\windows\stage-files.ps1" -Destination $target
    $app="$target\SweeperSim.exe"
    if($Test -or $Extended){
        $oldWorkerDir=$env:SWEEPERSIM_UNICORN_DIR
        try {
            $env:SWEEPERSIM_UNICORN_DIR="$target\worker"
            if ($Extended) {
                Invoke-BuildStep 'cargo.exe' (@('test','--workspace','--no-fail-fast') + $flags + @('--','--test-threads=2'))
            } else {
                Invoke-BuildStep 'cargo.exe' (@('test','-p','sweepersim-worker-link','-p','sweepersim-unicorn-worker') + $flags)
            }
            Invoke-BuildStep 'cargo.exe' (@('test','-p','sweepersim-unicorn-worker') + $flags + @('--','--ignored','--test-threads=1'))
            $lib = "$root\target\winui\minimal_universal.dll"
            Invoke-BuildStep "$root\target\release\sweepersim.exe" @('run','--scene','scenes/room.json',
                '--processor',"all=library:$lib",'--for','3s','--press-start-at','1s','--pace','max','--output',"$root\target\windows-smoke.ndjson")
            $summary = Get-Content "$root\target\windows-smoke.ndjson" -Tail 1 | ConvertFrom-Json
            if ($summary.record -ne 'summary' -or $summary.virtual_s -ne 3 -or $summary.exit_code -ne 0 -or
                    $summary.events_skipped -ne 0 -or $summary.events_written -le 0) { throw 'Incomplete headless run' }
        } finally { $env:SWEEPERSIM_UNICORN_DIR=$oldWorkerDir }
        $oldLib=$env:LIB
        $probePath=$env:PATH
        try {
            $env:LIB="$root\target\release;$oldLib"
            $env:PATH="$root\target\release;$probePath"
            Invoke-BuildStep 'cargo.exe' (@('test','--manifest-path','gui/shared/Cargo.toml','--lib')+$flags)
        } finally {
            $env:LIB=$oldLib
            $env:PATH=$probePath
        }
        Invoke-BuildStep "$root\target\release\verify-sweepersim-fw.exe" @()
        foreach($mode in '--self-test','--bench-test','--echo-test'){
            $probe=Start-Process -FilePath $app -ArgumentList $mode -WorkingDirectory $target -WindowStyle Hidden -PassThru
            if(!$probe.WaitForExit(90000)){
                if(!$probe.HasExited){$probe.Kill()}
                throw "WinUI probe $mode timed out"
            }
            if($probe.ExitCode){throw "WinUI probe $mode failed ($($probe.ExitCode))"}
            Write-Output "WinUI probe $mode passed"
        }
    }
    if($Package){
        & "$PSScriptRoot\package\windows\build-msi.ps1" -VisualStudio $vs -ProductVersion $version -Offline:$Offline
    }
    if($Run){ & $app }
} finally {
    $env:CARGO_BUILD_JOBS=$oldJobs
    $env:CARGO_NET_OFFLINE=$oldOffline
    $env:PATH=$oldPath
    Pop-Location
}
