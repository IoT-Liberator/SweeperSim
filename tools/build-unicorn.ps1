# SPDX-License-Identifier: Apache-2.0
# Windows x64 or x86, MSVC. Only unicorn-worker.exe loads these libraries.
param([string]$Destination, [switch]$Offline,
      [ValidateSet('x64','x86')][string]$Arch = 'x64', [switch]$StaticCrt)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot\..").Path
$flavour = if ($StaticCrt) { "$Arch-static" } else { $Arch }
if (!$Destination) { $Destination = "$root\.work\r16\win-$flavour" }
$work = Join-Path $root '.work\r16'
$archive = Join-Path $work 'unicorn-2.1.4.tar.gz'
$expected = '00567a70e323f749b419cd86bee4f9115beab7ebba32194581c090cbb7c59cff'
$patch = Join-Path $PSScriptRoot 'r16\unicorn-2.1.4-speed.patch'
$key = (Get-FileHash $patch).Hash.Substring(0,10) + (Get-FileHash $PSCommandPath).Hash.Substring(0,8)
$source = Join-Path $work "win-$key"
$tree = Join-Path $source 'unicorn-2.1.4\src'
$build = Join-Path $source "build-$flavour"
New-Item -ItemType Directory -Force -Path $Destination,$source | Out-Null
if (!(Test-Path "$source\patched")) {
    if (!(Test-Path $archive)) {
        if ($Offline) { throw "Offline build needs $archive" }
        $release = Invoke-RestMethod https://pypi.org/pypi/unicorn/2.1.4/json
        $url = ($release.urls | Where-Object packagetype -eq sdist).url
        curl.exe --fail --location --retry 3 $url -o "$archive.part"
        if ($LASTEXITCODE) { throw 'Unicorn download failed' }
        if ((Get-FileHash "$archive.part").Hash -ne $expected) { throw 'Unicorn checksum failed' }
        Move-Item -LiteralPath "$archive.part" -Destination $archive
    }
    if ((Get-FileHash $archive).Hash -ne $expected) { throw "Incorrect SHA-256 for $archive" }
    tar.exe -xzf $archive -C $source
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
Copy-Item "$PSScriptRoot\r16\arm_dispatch.c","$PSScriptRoot\r16\windows_shims.c" $tree
$platform = if ($Arch -eq 'x86') { 'Win32' } else { 'x64' }
$runtime = if ($StaticCrt) { 'MultiThreaded' } else { 'MultiThreadedDLL' }
cmake.exe -S $tree -B $build -G 'Visual Studio 17 2022' -A $platform "-DCMAKE_MSVC_RUNTIME_LIBRARY=$runtime" -DUNICORN_ARCH=arm -DUNICORN_BUILD_TESTS=OFF -DUNICORN_INSTALL=OFF -DBUILD_SHARED_LIBS=ON
if ($LASTEXITCODE) { throw 'CMake configure failed' }
cmake.exe --build $build --config Release --target unicorn --parallel 4
if ($LASTEXITCODE) { throw 'Unicorn build failed' }
Copy-Item "$build\Release\unicorn.dll" $Destination
$rust = @()
if ($Arch -eq 'x86') { $rust += '--target','i686-pc-windows-msvc' }
if ($StaticCrt) { $rust += '-C','target-feature=+crt-static' }
rustc.exe @rust --crate-type cdylib --edition 2021 -O "$PSScriptRoot\r16\timer.rs" -L "native=$build\Release" -l dylib=unicorn-import -o "$Destination\timer.dll"
if ($LASTEXITCODE) { throw 'Timer build failed' }
