param([Parameter(Mandatory)][string]$OutputPath)
$ErrorActionPreference = 'Stop'
$target = 'x86_64-pc-windows-msvc'
$output = [IO.Path]::GetFullPath($OutputPath)
if (Test-Path -LiteralPath $output) { throw "Output already exists: $output" }
$build = Join-Path $PSScriptRoot 'target/standalone'
$manifest = Join-Path $PSScriptRoot 'Cargo.toml'
$flags = $env:CARGO_ENCODED_RUSTFLAGS
try {
    $env:CARGO_ENCODED_RUSTFLAGS = "-Ctarget-feature=+crt-static$([char]31)--remap-path-prefix=$env:USERPROFILE=/builder$([char]31)--remap-path-prefix=$PSScriptRoot=/simulator"
    $options = @('--manifest-path', $manifest, '--target', $target, '--target-dir', $build, '--release', '--locked', '--offline')
    & cargo test @options --all-targets --quiet
    if ($LASTEXITCODE) { throw 'Standalone simulator tests failed.' }
    & cargo build @options --bin server-bots-sim
    if ($LASTEXITCODE) { throw 'Standalone simulator build failed.' }
    $source = Join-Path $build "$target/release/server-bots-sim.exe"
    & $source bench 8
    if ($LASTEXITCODE) { throw 'Standalone simulator smoke test failed.' }
    [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($output)) | Out-Null
    [IO.File]::Copy($source, $output, $false)
    Get-FileHash -LiteralPath $output -Algorithm SHA256
} finally {
    $env:CARGO_ENCODED_RUSTFLAGS = $flags
}
