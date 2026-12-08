# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib
param(
    [ValidateSet('TetCageDxrSample','SkinnedTetCageDXRSample','HybridRasterDXRTetCageSample','TetCageVulkanRTSample','SkinnedTetCageVulkanRTSample')]
    [string]$Viewer = 'SkinnedTetCageDXRSample',
    [string]$BinDirectory
)
$ErrorActionPreference = 'Stop'
$packageRoot = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
if (-not $BinDirectory) {
    $candidates = @('bin/x64/Release','bin/x64/ReleaseD3D12','build/bin/Release',
        'out/build/vs2026-d3d12-dxr/bin/Release','out/build/vs2022-d3d12-dxr/bin/Release')
    foreach ($candidate in $candidates) {
        $directory = Join-Path $packageRoot $candidate
        if (Test-Path -LiteralPath (Join-Path $directory "$Viewer.exe")) { $BinDirectory = $directory; break }
    }
}
if (-not $BinDirectory) { throw 'Build the viewers first, or supply -BinDirectory <build>/bin/Release.' }
$executable = Join-Path (Resolve-Path -LiteralPath $BinDirectory).Path "$Viewer.exe"
$launch = Get-Content -LiteralPath (Join-Path $PSScriptRoot 'launch.json') -Raw | ConvertFrom-Json
$demoArguments = @($launch.$Viewer)
# A viewer is an interactive window. Wait for its actual exit code even when
# invoked from a console host that otherwise launches GUI programs asynchronously.
$viewerProcess = Start-Process -FilePath $executable -ArgumentList $demoArguments `
    -WorkingDirectory $packageRoot -WindowStyle Normal -PassThru -Wait
exit $viewerProcess.ExitCode
