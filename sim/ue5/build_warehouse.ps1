# Build just the Blocks game module. W: aliases this worktree during UBT only.
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../..").Path
$target = Join-Path $root 'ue5/Blocks/Source/Blocks/Blocks.cpp'
if (Test-Path W:\) { throw 'W: busy' }
$source = Join-Path $PSScriptRoot 'Blocks.cpp'
if ((Get-FileHash $target).Hash -ne (Get-FileHash $source).Hash) {
    $backup = Join-Path $root ('sim/out/Blocks_' + (Get-Date -Format 'dd-MM-yyyy_HHmmss_fff') + '.cpp')
    Copy-Item -LiteralPath $target -Destination $backup
    Copy-Item -LiteralPath $source -Destination $target
}
subst.exe W: $root
if ($LASTEXITCODE) { throw 'Cannot map worktree' }
try {
    & 'C:/Program Files/Epic Games/UE_5.2/Engine/Build/BatchFiles/Build.bat' BlocksEditor Win64 Development '-Project=W:\ue5\Blocks\Blocks.uproject' -Module=Blocks -NoHotReloadFromIDE -WaitMutex -NoUBTMakefiles '-CompilerVersion=14.35.32215'
    if ($LASTEXITCODE) { throw 'Build failed' }
} finally {
    subst.exe W: /D
}
