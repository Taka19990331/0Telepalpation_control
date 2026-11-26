param(
  [string]$TeensyPort = 'COM4',
  [string]$LeptrinoPort = 'COM10',
  [ValidateRange(0.1,86400)][double]$Duration = 10,
  [ValidateRange(1,10000)][int]$SyncTrials = 100,
  [string]$OutputDir = 'C:\0Telepalpation_control\data_sync',
  [switch]$SyncOnly
)
$ErrorActionPreference='Stop'
$scriptDir=$PSScriptRoot
$python=Join-Path $env:LOCALAPPDATA 'Python\bin\python.exe'
if(-not (Test-Path -LiteralPath $python)) {
  $cmd=Get-Command python.exe -ErrorAction SilentlyContinue
  if(-not $cmd) { throw 'Python 3 executable was not found. Install Python and pyserial.' }
  $python=$cmd.Source
}
if($SyncOnly) {
  & $python (Join-Path $scriptDir 'sync_logger.py') --teensy-port $TeensyPort --sync-trials $SyncTrials --output-dir $OutputDir --sync-only
} else {
  & $python (Join-Path $scriptDir 'sync_logger.py') --teensy-port $TeensyPort --leptrino-port $LeptrinoPort --duration $Duration --sync-trials $SyncTrials --output-dir $OutputDir
}
if($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
