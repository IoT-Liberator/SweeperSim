# SPDX-License-Identifier: Apache-2.0
# Preserve rebuild inputs for the separate GPL worker at the point of packaging.
param([string]$OutputDirectory, [string]$Work, [switch]$Offline,
      [ValidateSet('x64','x86','arm64')][string]$Arch = 'x64')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot\..\..\..").Path
$source = "$Work\worker-source"
$archive = "$root\.work\r16\unicorn-2.1.4.tar.gz"
if (!(Test-Path -LiteralPath $archive)) {
    if ($Offline) { throw 'Copy the pinned Unicorn archive to .work\r16 before packaging offline' }
    $release = Invoke-RestMethod https://pypi.org/pypi/unicorn/2.1.4/json
    $url = ($release.urls | Where-Object packagetype -eq sdist).url
    & curl.exe --fail --location --retry 3 $url -o $archive
    if ($LASTEXITCODE) { throw 'Missing Unicorn sources' }
}
if ((Get-FileHash $archive).Hash -ne '00567a70e323f749b419cd86bee4f9115beab7ebba32194581c090cbb7c59cff') {
    throw 'Unexpected Unicorn source archive'
}
foreach ($name in 'unicorn-worker','sim-ipc-proto','r16-soc','cpu-backend') {
    $from = "$root\crates\$name"
    $to = "$source\crates\$name"
    $null = [IO.Directory]::CreateDirectory("$to\src")
    Copy-Item -Path "$from\LICENSE*","$from\Cargo.toml" -Destination $to
    foreach ($f in Get-ChildItem "$from\src" -Recurse -Filter '*.rs' -File) {
        $dest = "$to\" + $f.FullName.Substring($from.Length + 1)
        $null = [IO.Directory]::CreateDirectory((Split-Path $dest))
        Copy-Item -LiteralPath $f.FullName -Destination $dest
    }
}
$null = [IO.Directory]::CreateDirectory("$source\tools\r16")
$null = [IO.Directory]::CreateDirectory("$source\.work\r16")
$null = [IO.Directory]::CreateDirectory("$source\dependencies")
Copy-Item -LiteralPath $archive -Destination "$source\.work\r16"
Copy-Item -LiteralPath "$root\tools\build-unicorn.ps1" -Destination "$source\tools"
foreach ($item in 'arm_dispatch.c','windows_shims.c','timer.rs','unicorn-2.1.4-speed.patch') {
    Copy-Item -LiteralPath "$root\tools\r16\$item" -Destination "$source\tools\r16"
}
Copy-Item -LiteralPath "$root\Cargo.lock","$root\NOTICE" -Destination $source
$manifest = (Get-Content "$root\Cargo.toml" -Raw) -replace '(?m)^members = .*','members = ["crates/sim-ipc-proto","crates/r16-soc","crates/cpu-backend","crates/unicorn-worker"]'
$manifest = $manifest -replace '(?m)^\[profile\.dev\.package\.cortexsim-core\]\r?\nopt-level = 2\r?\n?', ''
[IO.File]::WriteAllText("$source\Cargo.toml",$manifest)
$homeDir = if ($env:CARGO_HOME) { $env:CARGO_HOME } else { "$env:USERPROFILE\.cargo" }
$lock = Get-Content "$root\Cargo.lock" -Raw
$deps = & cargo.exe tree --locked --offline -p unicorn-worker --prefix none --target $(if ($Arch -eq 'x86') { 'i686-pc-windows-msvc' } else { 'x86_64-pc-windows-msvc' })
if ($LASTEXITCODE) { throw 'Unable to list worker dependencies' }
foreach ($line in ($deps | Sort-Object -Unique)) {
    if ($line -notmatch '^([a-zA-Z0-9_-]+) v([0-9a-zA-Z.+-]+)(?: \(\*\))?$') { continue }
    $id,$version = $Matches[1],$Matches[2]
    $file = "$id-$version.crate"
    $files = @(Get-ChildItem "$homeDir\registry\cache\*\$file" -File)
    if (!$files.Count) { throw "Missing $file" }
    $digest = (Get-FileHash $files[0].FullName).Hash.ToLowerInvariant()
    $entry = $lock -split '\[\[package\]\]' | Where-Object { $_.Contains('name = "'+$id+'"') -and $_.Contains('version = "'+$version+'"') }
    if (!$entry -or !$entry.Contains('checksum = "'+$digest+'"')) { throw "Checksum mismatch for $file" }
    Copy-Item -LiteralPath $files[0].FullName -Destination "$source\dependencies"
}
Copy-Item -LiteralPath "$PSScriptRoot\Worker-build.md" -Destination "$source\README.md"
Add-Type -AssemblyName System.IO.Compression.FileSystem
[IO.Compression.ZipFile]::CreateFromDirectory($source,"$OutputDirectory\Worker-source.zip")
