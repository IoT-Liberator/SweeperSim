# SPDX-License-Identifier: Apache-2.0
# Windows x64, MSVC. Only sweepersim-unicorn-worker.exe loads these libraries.
param([string]$Destination = "$PSScriptRoot\..\..\.work\unicorn\win-x64", [switch]$Offline)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot\..\..").Path
$work = Join-Path $root '.work\unicorn'
$pin = ConvertFrom-StringData (Get-Content -Raw "$PSScriptRoot\version.env")
$release = "unicorn-$($pin.UNICORN_VERSION)"
$archive = Join-Path $work "$release.tar.gz"
$expected = $pin.UNICORN_SHA256
$patch = Join-Path $PSScriptRoot 'unicorn.patch'
$key = (Get-FileHash $patch).Hash.Substring(0,10) + (Get-FileHash $PSCommandPath).Hash.Substring(0,8) +
    (Get-FileHash "$PSScriptRoot\version.env").Hash.Substring(0,8)
$source = Join-Path $work "win-$key"
$tree = Join-Path $source "$release\src"
$build = Join-Path $source 'build'
New-Item -ItemType Directory -Force -Path $Destination,$source | Out-Null
if (!(Test-Path "$source\patched")) {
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
        git.exe apply --whitespace=nowarn $patch
        if ($LASTEXITCODE) { throw 'Unicorn patch failed' }
    } finally {
        $env:GIT_CEILING_DIRECTORIES = $previousCeiling
        Pop-Location
    }
    Add-Content -LiteralPath "$tree\CMakeLists.txt" -Encoding ASCII -Value @'

target_sources(unicorn PRIVATE windows_shims.c)
set_source_files_properties(windows_shims.c PROPERTIES
    COMPILE_DEFINITIONS NEED_CPU_H
    COMPILE_OPTIONS "/FIarm.h;/I${CMAKE_CURRENT_SOURCE_DIR}/msvc/arm-softmmu;/I${CMAKE_CURRENT_SOURCE_DIR}/qemu/target/arm")
'@
    New-Item -ItemType File -Path "$source\patched" | Out-Null
}
Copy-Item "$PSScriptRoot\shims\arm_dispatch.c","$PSScriptRoot\shims\windows_shims.c" $tree
cmake.exe -S $tree -B $build -G 'Visual Studio 17 2022' -A x64 -DUNICORN_ARCH=arm -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF -DBUILD_SHARED_LIBS=ON
if ($LASTEXITCODE) { throw 'CMake configure failed' }
cmake.exe --build $build --config Release --target unicorn --parallel 4
if ($LASTEXITCODE) { throw 'Unicorn build failed' }
Copy-Item "$build\Release\unicorn.dll" $Destination
rustc.exe --crate-type cdylib --edition 2021 -O "$PSScriptRoot\shims\timer.rs" -L "native=$build\Release" -l dylib=unicorn-import -o "$Destination\timer.dll"
if ($LASTEXITCODE) { throw 'Timer build failed' }
