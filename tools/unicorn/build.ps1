# SPDX-License-Identifier: Apache-2.0
# Windows x64, MSVC. Only sweepersim-unicorn-worker.exe loads these libraries,
# and sweepersim-unicorn-a64-worker.exe the AArch64 one in the folder a64.
param([string]$Destination = "$PSScriptRoot\..\..\.work\unicorn\win-x64", [switch]$Offline)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot\..\..").Path
$work = Join-Path $root '.work\unicorn'
$pin = ConvertFrom-StringData (Get-Content -Raw "$PSScriptRoot\version.env")
$release = "unicorn-$($pin.UNICORN_VERSION)"
$archive = Join-Path $work "$release.tar.gz"
$expected = $pin.UNICORN_SHA256
$patch = Join-Path $PSScriptRoot 'unicorn.patch'
$a64Patch = Join-Path $PSScriptRoot 'a64.patch'
New-Item -ItemType Directory -Force -Path $Destination,$work | Out-Null

# The patched source tree of one library, extracted once for its patches, with
# its shim built into the library.
function Get-Tree([string]$Name, [string[]]$Patches, [string]$Shim, [string]$Guest) {
    $key = (($Patches + $PSCommandPath + "$PSScriptRoot\version.env") |
        ForEach-Object { (Get-FileHash $_).Hash.Substring(0,8) }) -join ''
    $source = Join-Path $work "$Name-$key"
    $tree = Join-Path $source "$release\src"
    if (Test-Path "$source\patched") { return $source }
    New-Item -ItemType Directory -Force -Path $source | Out-Null
    if (!(Test-Path $archive)) {
        if ($Offline) { throw "Offline build needs $archive" }
        curl.exe --fail --location --retry 3 $pin.UNICORN_URL -o "$archive.part"
        if ($LASTEXITCODE) { throw 'Unicorn download failed' }
        if ((Get-FileHash "$archive.part").Hash -ne $expected) { throw 'Unicorn checksum failed' }
        Move-Item -LiteralPath "$archive.part" -Destination $archive
    }
    if ((Get-FileHash $archive).Hash -ne $expected) { throw "Incorrect SHA-256 for $archive" }
    # Windows' own: a GNU tar found first, as from Git Bash, takes C: for a host.
    & "$env:SystemRoot\System32\tar.exe" -xzf $archive -C $source
    if ($LASTEXITCODE) { throw 'Unicorn extraction failed' }
    Push-Location $tree
    try {
        $previousCeiling = $env:GIT_CEILING_DIRECTORIES
        $env:GIT_CEILING_DIRECTORIES = (Split-Path $tree)
        foreach ($each in $Patches) {
            git.exe apply --whitespace=nowarn $each
            if ($LASTEXITCODE) { throw "Unicorn patch failed: $each" }
        }
    } finally {
        $env:GIT_CEILING_DIRECTORIES = $previousCeiling
        Pop-Location
    }
    Add-Content -LiteralPath "$tree\CMakeLists.txt" -Encoding ASCII -Value @"

target_sources(unicorn PRIVATE $Shim)
set_source_files_properties($Shim PROPERTIES
    COMPILE_DEFINITIONS NEED_CPU_H
    COMPILE_OPTIONS "/FI$Guest.h;/I`${CMAKE_CURRENT_SOURCE_DIR}/msvc/$Guest-softmmu;/I`${CMAKE_CURRENT_SOURCE_DIR}/qemu/target/arm")
"@
    New-Item -ItemType File -Path "$source\patched" | Out-Null
    return $source
}

# Builds the library of a tree and returns its folder.
function Build-Unicorn([string]$Source, [string]$Architecture) {
    $tree = Join-Path $Source "$release\src"
    $build = Join-Path $Source 'build'
    cmake.exe -S $tree -B $build -G 'Visual Studio 17 2022' -A x64 "-DUNICORN_ARCH=$Architecture" -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF -DBUILD_SHARED_LIBS=ON | Out-Host
    if ($LASTEXITCODE) { throw 'CMake configure failed' }
    cmake.exe --build $build --config Release --target unicorn --parallel 4 | Out-Host
    if ($LASTEXITCODE) { throw 'Unicorn build failed' }
    return "$build\Release"
}

$source = Get-Tree 'win' @($patch) 'windows_shims.c' 'arm'
$tree = Join-Path $source "$release\src"
Copy-Item "$PSScriptRoot\shims\arm_dispatch.c","$PSScriptRoot\shims\windows_shims.c" $tree
$built = Build-Unicorn $source 'arm'
Copy-Item "$built\unicorn.dll" $Destination
rustc.exe --crate-type cdylib --edition 2021 -O "$PSScriptRoot\shims\timer.rs" -L "native=$built" -l dylib=unicorn-import -o "$Destination\timer.dll"
if ($LASTEXITCODE) { throw 'Timer build failed' }

# The AArch64 library, from a tree of its own: its patch is in no ARM build.
$source = Get-Tree 'win-a64' @($patch, $a64Patch) 'a64.c' 'aarch64'
Copy-Item "$PSScriptRoot\shims\a64.c" (Join-Path $source "$release\src")
$built = Build-Unicorn $source 'aarch64'
New-Item -ItemType Directory -Force -Path "$Destination\a64" | Out-Null
Copy-Item "$built\unicorn.dll" "$Destination\a64"
