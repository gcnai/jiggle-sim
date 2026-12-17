# Verifies the Unity package inside Unity (batch mode, with a graphics device for the GPU checks).
# Copies unity/JiggleTissue and tools/unity_tests into a throw-away project, runs JiggleTissueVerify.Run with the
# recorded motions (tools/out, from tools/record_reference.mjs) and index.html's two body models, and writes
# verify.txt to the output folder.
#
#   powershell -File tools/unity_verify.ps1 -Project <empty or existing scratch project> [-Out <dir>] [-Unity <Unity.exe>]
param(
    [string]$Extra = '',
    [Parameter(Mandatory = $true)][string]$Project,
    [string]$Out = '',
    [string]$Unity = 'C:\Program Files\Unity\Hub\Editor\2022.3.22f1\Editor\Unity.exe'
)
$ErrorActionPreference = 'Stop'
if (-not $Out) { $Out = Join-Path $PSScriptRoot 'out\unity' }   # Windows PowerShell 5.1 has no $PSScriptRoot in param defaults
$root = Split-Path $PSScriptRoot -Parent
$ref = Join-Path $PSScriptRoot 'out'
if (-not (Test-Path (Join-Path $ref 'variant.output.bin'))) { throw "reference data missing: run 'node tools/record_reference.mjs' first" }
if (-not (Test-Path (Join-Path $Project 'Assets'))) {
    & $Unity -batchmode -nographics -createProject $Project -quit -logFile (Join-Path $Out 'create.log') | Out-Null
}
$assets = Join-Path $Project 'Assets'
foreach ($d in 'JiggleTissue', 'JiggleTissueTests') { $p = Join-Path $assets $d; if (Test-Path $p) { Remove-Item $p -Recurse -Force } }
Copy-Item (Join-Path $root 'unity\JiggleTissue') (Join-Path $assets 'JiggleTissue') -Recurse
Copy-Item (Join-Path $PSScriptRoot 'unity_tests') (Join-Path $assets 'JiggleTissueTests') -Recurse
New-Item -ItemType Directory -Force $Out | Out-Null
$log = Join-Path $Out 'unity.log'
& $Unity -batchmode -projectPath $Project -releaseCodeOptimization -executeMethod JiggleTissueVerify.Run -jtRef $ref -jtOut $Out -logFile $log @($Extra -split ' ' | Where-Object { $_ }) | Out-Null
$code = $LASTEXITCODE
if (Test-Path (Join-Path $Out 'verify.txt')) { Get-Content (Join-Path $Out 'verify.txt') }
else { Select-String -Path $log -Pattern 'error|Exception' | Select-Object -First 30 | ForEach-Object { $_.Line } }
exit $code
