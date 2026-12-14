param([Parameter(Mandatory)][string]$Destination)
$ErrorActionPreference='Stop'
$directory=[IO.Directory]::CreateDirectory($Destination).FullName
$toolchain=(& rustc --print sysroot).Trim()
$linker=Join-Path $toolchain 'lib/rustlib/x86_64-pc-windows-msvc/bin/rust-lld.exe'
$raceSymbols=((Get-Content -LiteralPath (Join-Path $PSScriptRoot 'race.exports') -Raw).Trim() -split '\s+')
$fieldSymbols=((Get-Content -LiteralPath (Join-Path $PSScriptRoot 'field.exports') -Raw).Trim() -split '\s+')
function Build-Guest([string]$Source,[string]$Name,[string]$Base,[string[]]$Symbols) {
    $object=Join-Path $directory "$Source.obj"
    & rustc --crate-type lib --edition 2021 --target x86_64-pc-windows-msvc -O -C panic=abort --emit=obj -o $object (Join-Path $PSScriptRoot "$Source.rs")
    if ($LASTEXITCODE) { throw "$Source adapter compilation failed" }
    $exports=$Symbols | ForEach-Object {"/export:$_"}
    & $linker -flavor link /machine:x64 /dll /noentry /nodefaultlib /fixed "/base:$Base" /opt:ref "/out:$directory/$Name.dll" @exports $object
    if ($LASTEXITCODE) { throw "$Source guest link failed" }
}
Build-Guest 'race' 'race_formation_numeric' '0x26c000000' $raceSymbols
Build-Guest 'field' 'field_platform_numeric' '0x26a000000' $fieldSymbols
