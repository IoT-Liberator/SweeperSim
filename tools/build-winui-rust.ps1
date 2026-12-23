# SPDX-License-Identifier: Apache-2.0
# Native Rust WinUI 3 front end.
param([switch]$Test,[switch]$Extended,[switch]$Run,[switch]$Offline,[switch]$UiOnly,[switch]$Package,[string]$PackageVersion="0.1.5",
      [ValidateSet('x64','x86','arm64')][string]$Arch="x64")
$ErrorActionPreference='Stop'
# x64 is the host build and keeps the plain target directories. x86 and arm64
# are cross builds. Unicorn has no MSVC ARM64 host backend, so the arm64 package
# carries the x64 worker, which Windows on ARM runs under emulation.
$triple=@{x86='i686-pc-windows-msvc';arm64='aarch64-pc-windows-msvc'}[$Arch]
$tools=if($Arch -eq 'arm64'){'ARM64'}else{'x86.x64'}
if($triple -and ($Test -or $Extended)){ throw "Tests run for x64 only" }
$root=(Resolve-Path "$PSScriptRoot\..").Path
$oldJobs=$env:CARGO_BUILD_JOBS
$oldOffline=$env:CARGO_NET_OFFLINE
$oldPath=$env:PATH
$vswhere = Join-Path ([Environment]::GetFolderPath('ProgramFilesX86')) 'Microsoft Visual Studio\Installer\vswhere.exe'
$vs = & $vswhere -latest -products '*' -version '[17.0,18.0)' -requires "Microsoft.VisualStudio.Component.VC.Tools.$tools" -property installationPath
if (!$vs) { throw "MSVC 2022 $Arch Build Tools not found" }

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
    $hostFlags=$flags
    if($triple){ $flags+=@('--target',$triple) }
    if(!$UiOnly){
        $packages=@('-p','sim-core','-p','native-firmware-example')
        if($Arch -ne 'arm64'){ $packages+=@('-p','unicorn-worker') }
        Invoke-BuildStep 'cargo.exe' (@('build')+$packages+$flags)
        Invoke-BuildStep 'cargo.exe' (@('build','--workspace','--manifest-path','firmware/Cargo.toml','--target-dir','target')+$flags)
        if($Arch -eq 'arm64'){
            # A static C runtime: the package's runtime DLLs are ARM64.
            $oldRustFlags=$env:RUSTFLAGS
            try {
                $env:RUSTFLAGS='-C target-feature=+crt-static'
                Invoke-BuildStep 'cargo.exe' (@('build','-p','unicorn-worker','--target','x86_64-pc-windows-msvc')+$hostFlags)
            } finally { $env:RUSTFLAGS=$oldRustFlags }
            & "$PSScriptRoot\build-unicorn.ps1" -Offline:$Offline -StaticCrt
        } else {
            & "$PSScriptRoot\build-unicorn.ps1" -Offline:$Offline -Arch $Arch
        }
    }
    $env:SWEEPERSIM_VERSION=$PackageVersion
    Invoke-BuildStep 'cargo.exe' (@('build','--manifest-path','gui/WinUI3/Cargo.toml')+$flags)
    $target="$root\target\winui"
    if($triple){ $target+="-$Arch" }
    & "$PSScriptRoot\package\installer\Stage-Rust.ps1" -Destination $target -Arch $Arch
    $app="$target\SweeperSim.exe"
    if($Test -or $Extended){
        $oldWorkerDir=$env:S50_UNICORN_DIR
        try {
            $env:S50_UNICORN_DIR="$target\worker"
            if ($Extended) {
                Invoke-BuildStep 'cargo.exe' (@('test','--workspace','--no-fail-fast') + $flags + @('--','--test-threads=2'))
            } else {
                Invoke-BuildStep 'cargo.exe' (@('test','-p','sim-ipc-proto','-p','unicorn-worker') + $flags)
            }
            Invoke-BuildStep 'cargo.exe' (@('test','-p','unicorn-worker') + $flags + @('--','--ignored','--test-threads=1'))
            $lib = "$root\target\winui\native_firmware_example.dll"
            Invoke-BuildStep "$root\target\release\sweepersim.exe" @('run','--scene','examples/native-firmware/scenes/room.json',
                '--mcu-library',$lib,'--navigation-library',$lib,'--for','3s','--press-start-at','1s','--pace','max','--output',"$root\target\windows-smoke.ndjson")
            $summary = Get-Content "$root\target\windows-smoke.ndjson" -Tail 1 | ConvertFrom-Json
            if ($summary.record -ne 'summary' -or $summary.virtual_s -ne 3 -or $summary.exit_code -ne 0 -or
                    $summary.events_skipped -ne 0 -or $summary.events_written -le 0) { throw 'Incomplete headless run' }
        } finally { $env:S50_UNICORN_DIR=$oldWorkerDir }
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
        & "$PSScriptRoot\package\installer\Build-Msi.ps1" -VisualStudio $vs -ProductVersion $PackageVersion -Offline:$Offline -Arch $Arch
    }
    if($Run){ & $app }
} finally {
    $env:CARGO_BUILD_JOBS=$oldJobs
    $env:CARGO_NET_OFFLINE=$oldOffline
    $env:PATH=$oldPath
    Pop-Location
}
