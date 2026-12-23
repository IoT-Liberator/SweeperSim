# SPDX-License-Identifier: Apache-2.0
# Windows entry point for the Rust WinUI 3 client and the WiX MSI.
param([switch]$Run, [switch]$Test, [switch]$Offline, [switch]$Extended,
      [switch]$Package, [string]$PackageVersion = '0.1.5', [switch]$UiOnly,
      [ValidateSet('x64','x86','arm64')][string]$Arch = 'x64')
$ErrorActionPreference = 'Stop'
& "$PSScriptRoot\build-winui-rust.ps1" @PSBoundParameters
