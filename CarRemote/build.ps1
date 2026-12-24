param([Parameter(Mandatory)][string]$Frame)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
$fx = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319'
$md = Join-Path $env:WINDIR 'System32\WinMetadata'
$out = 'Windows'
if (Test-Path -LiteralPath $out) { $out = 'Windows-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') }
New-Item -ItemType Directory -Path $out -ErrorAction Stop | Out-Null
$dest = Join-Path $out 'CarRemote_Progress.exe'
$refs = @('System','System.Core','System.Drawing','System.Windows.Forms','System.Runtime','System.Runtime.InteropServices.WindowsRuntime','System.Runtime.WindowsRuntime','System.Collections','System.Threading.Tasks')
$libs = @($refs | ForEach-Object { "/r:$fx\$_.dll" }) + @('Foundation','Devices','Storage' | ForEach-Object { "/r:$md\Windows.$_.winmd" })
& "$fx\csc.exe" /nologo /codepage:65001 /platform:x64 /target:winexe /optimize+ /warn:4 "/out:$dest" $libs .\Lang.cs .\Replay.cs .\RoutePanel.cs .\DrawnPath.cs .\RouteChecks.cs .\LinePanel.cs .\PosePanel.cs .\PitchPanel.cs .\Yaw.cs .\YawPanel.cs .\Protocol.cs .\Radio.cs .\Remote.cs .\Telemetry.cs .\Checks.cs
if ($LASTEXITCODE -ne 0) { throw 'Compilation failed' }
Write-Output "Built $dest"
Copy-Item -LiteralPath $Frame -Destination (Join-Path $out 'test-frame.bin')
Copy-Item -LiteralPath (Join-Path (Split-Path $Frame) 'fast.bin') -Destination (Join-Path $out 'fast.bin')
Copy-Item (Join-Path (Split-Path $Frame) 'wheel.bin') $out
Copy-Item (Join-Path (Split-Path $Frame) 'track.bin') $out
Copy-Item (Join-Path (Split-Path $Frame) 'yaw.bin') $out
Copy-Item (Join-Path (Split-Path $Frame) 'loop.bin') $out
Copy-Item (Join-Path (Split-Path $Frame) 'motor.bin') $out
Copy-Item (Join-Path (Split-Path $Frame) 'line.bin') $out
Copy-Item (Join-Path (Split-Path $Frame) 'pose.bin') $out
Copy-Item (Join-Path (Split-Path $Frame) 'pitch.bin') $out
Copy-Item (Join-Path (Split-Path $Frame) 'demo_pitch.txt') $out
$process = Start-Process -FilePath (Join-Path $PSScriptRoot $dest) -ArgumentList '--self-test' -WindowStyle Hidden -PassThru -Wait
$report = [IO.Path]::ChangeExtension($dest,'test.txt')
if (Test-Path -LiteralPath $report) { Get-Content -LiteralPath $report -Encoding UTF8 }
if ($process.ExitCode -ne 0 -or !(Test-Path -LiteralPath $report)) {throw "Offline test failed: $($process.ExitCode)"}
