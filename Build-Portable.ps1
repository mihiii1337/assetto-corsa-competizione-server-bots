[CmdletBinding(DefaultParameterSetName='Garage')]
param(
    [Parameter(Mandatory)][string]$OutputPath,
    [Parameter(Mandatory, ParameterSetName='Garage')][string]$UnicornDll,
    [Parameter(Mandatory, ParameterSetName='Independent')][switch]$Independent,
    [Parameter(ParameterSetName='Garage')][string]$CircuitFolder,
    [Parameter(ParameterSetName='Garage')][string]$LocalReferenceFolder,
    [Parameter(ParameterSetName='Garage')][string]$GameFolder,
    [string]$BuildCache
)
$ErrorActionPreference = 'Stop'
$output = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputPath)
if (Test-Path -LiteralPath $output) { throw "Output already exists: $output" }
if (!$Independent) {
    $lib = (Resolve-Path -LiteralPath $UnicornDll).Path
    if ((Get-FileHash -LiteralPath $lib -Algorithm SHA256).Hash -ne '010D85DCE84B8F6FFAEC3D5420F1B5F7768F859EB831BE574C7DA23E656EE8F1') {
        throw 'Use the verified Windows x64 Unicorn 2.1.4 library.'
    }
}
$stage = Join-Path $env:TEMP ('accd-portable-' + [guid]::NewGuid().ToString('N'))
[IO.Directory]::CreateDirectory($stage) | Out-Null
$flags = $env:CARGO_ENCODED_RUSTFLAGS
$oldPath = $env:PATH
$oldPack = $env:SERVER_BOTS_LAYOUT_PACK
$oldReferences = $env:SERVER_BOTS_LOCAL_PACK
try {
    $env:SERVER_BOTS_LAYOUT_PACK = $null
    $env:SERVER_BOTS_LOCAL_PACK = $null
    $package = Join-Path $stage 'package'
    $engine = Join-Path $package 'engine'
    [IO.Directory]::CreateDirectory($package) | Out-Null
    $buildTarget = if ($BuildCache) { $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($BuildCache) } else { Join-Path $stage 'build' }
    $env:CARGO_ENCODED_RUSTFLAGS = "--remap-path-prefix=$env:USERPROFILE=/builder$([char]31)--remap-path-prefix=$PSScriptRoot=/app"
    # Cargo gives both bridge variants the same library name. Keep the
    # game build separate from the independent library in the app.
    $clientTarget = Join-Path $buildTarget 'rust-client'
    $allowed = @('README.txt','LICENSE.txt','THIRD-PARTY.txt')
    $noticeOptions = @()
    if ($Independent) {
        $items = @(@{ crate='rust-client'; bin='circuit-sessions'; dest='Circuit Sessions.exe' })
        $readme = 'Portable-Circuits.txt'
        $noticeOptions += '--independent'
    } else {
        [IO.Directory]::CreateDirectory($engine) | Out-Null
        $items = @(
            @{ crate='rust-bridge'; bin='driver'; dest='engine/driver.exe' },
            @{ crate='rust-client'; bin='assetto-corsa-competizione-server-bots'; dest='Server Bots.exe' }
        )
        $readme = 'Portable-Preview.txt'
        Copy-Item -LiteralPath $lib -Destination (Join-Path $engine 'unicorn.dll')
        Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'rust-bridge/UNICORN-COPYING.txt') -Destination $engine
        $allowed += @('engine/unicorn.dll','engine/UNICORN-COPYING.txt')
    }
    if ($CircuitFolder) {
        $measurements = (Resolve-Path -LiteralPath $CircuitFolder).Path
        $pack = Join-Path $stage 'layouts.bin'
        & cargo run --quiet --locked --release --manifest-path (Join-Path $PSScriptRoot 'rust-client/Cargo.toml') --target-dir $clientTarget --example pack_layouts -- $measurements $pack
        if ($LASTEXITCODE) { throw 'Circuit data compilation failed.' }
        $env:SERVER_BOTS_LAYOUT_PACK = $pack
    }
    if ($LocalReferenceFolder) {
        if (!$GameFolder) { throw 'Set GameFolder to the installation used to prepare the reference files.' }
        $gameRoot = (Resolve-Path -LiteralPath $GameFolder).Path
        $references = (Resolve-Path -LiteralPath $LocalReferenceFolder).Path
        $privatePack = Join-Path $stage 'references.bin'
        & cargo run --quiet --locked --release --manifest-path (Join-Path $PSScriptRoot 'rust-client/Cargo.toml') --target-dir $clientTarget --example pack_references -- $references $privatePack $gameRoot
        if ($LASTEXITCODE) { throw 'Local Game Engine data compilation failed.' }
        $env:SERVER_BOTS_LOCAL_PACK = $privatePack
    }
    foreach ($item in $items) {
        $allowed += $item.dest
        $crateTarget = Join-Path $buildTarget $item.crate
        & cargo build --locked --release --manifest-path (Join-Path $PSScriptRoot "$($item.crate)/Cargo.toml") --bin $item.bin --target-dir $crateTarget
        if ($LASTEXITCODE) { throw "Build failed for $($item.crate)." }
        Copy-Item -LiteralPath (Join-Path $crateTarget "release/$($item.bin).exe") -Destination (Join-Path $package $item.dest)
    }
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot $readme) -Destination (Join-Path $package 'README.txt')
    if ($LocalReferenceFolder) {
        Add-Content -LiteralPath (Join-Path $package 'README.txt') -Encoding utf8 -Value @(
            '', 'Local build', 'This copy of Server Bots.exe contains private Game Engine inputs.',
            'Keep the EXE and ZIP private. Do not upload them.',
            'Select the installed game. Check the source in Change circuit.',
            'Only circuits marked Built in can run without a local profile folder.',
            'For each other circuit, supply a complete profile in data/profiles/<id>/.'
        )
    }
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'LICENSE') -Destination (Join-Path $package 'LICENSE.txt')
    & cargo run --quiet --locked --release --manifest-path (Join-Path $PSScriptRoot 'rust-client/Cargo.toml') --target-dir $clientTarget --example release_notices -- (Join-Path $package 'THIRD-PARTY.txt') @noticeOptions
    if ($LASTEXITCODE) { throw 'Third-party notice generation failed.' }
    $env:PATH = "$env:SystemRoot\System32;$env:SystemRoot"
    foreach ($program in $items.dest) {
        $launch = Start-Process -FilePath (Join-Path $package $program) -WorkingDirectory $package -ArgumentList '--self-test' -WindowStyle Hidden -Wait -PassThru
        if ($launch.ExitCode -ne 0) { throw "Self-test failed for $program." }
    }
    if (!$Independent) {
        $expected = if ($LocalReferenceFolder) { '--check-local-pack' } else { '--check-no-local-pack' }
        $check = Start-Process -FilePath (Join-Path $package 'Server Bots.exe') -WorkingDirectory $package -ArgumentList $expected -WindowStyle Hidden -Wait -PassThru
        if ($check.ExitCode -ne 0) { throw 'The local Game Engine data does not match the build options.' }
    }
    if ($CircuitFolder) {
        $check = Start-Process -FilePath (Join-Path $package 'Server Bots.exe') -WorkingDirectory $package -ArgumentList '--check-circuits' -WindowStyle Hidden -Wait -PassThru
        if ($check.ExitCode -ne 0) { throw 'The executable failed the circuit check.' }
    }
    $paths = Get-ChildItem -LiteralPath $package -File -Recurse -Force | ForEach-Object { $_.FullName.Substring($package.Length+1).Replace('\','/') }
    if (Compare-Object $allowed $paths) { throw 'Unexpected package contents.' }
    [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($output)) | Out-Null
    [IO.Compression.ZipFile]::CreateFromDirectory($package,$output)
    Get-FileHash -LiteralPath $output -Algorithm SHA256
} finally {
    $env:SERVER_BOTS_LAYOUT_PACK = $oldPack
    $env:SERVER_BOTS_LOCAL_PACK = $oldReferences
    $env:PATH = $oldPath
    $env:CARGO_ENCODED_RUSTFLAGS = $flags
    $parent = [IO.Path]::GetFullPath($env:TEMP).TrimEnd('\')
    $resolved = (Resolve-Path -LiteralPath $stage).Path
    if ((Split-Path -Parent $resolved) -eq $parent -and (Split-Path -Leaf $resolved) -match '^accd-portable-[0-9a-f]{32}$') {
        Remove-Item -LiteralPath $resolved -Recurse -Force
    }
}
