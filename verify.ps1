$ErrorActionPreference='Stop'
Set-Location $PSScriptRoot
$test=New-Item -Type Directory ("replay_"+(Get-Date -Format yyyyMMddHHmmssfff))
Set-Location $test
foreach($case in 'speed','three','recovery'){
    gcc -O2 -std=c99 -I../tests -I../user -I../my_lib "../tests/$case.c" -o "$case.exe"
    if($LASTEXITCODE){throw "compile $case"}
    if($case -eq 'speed'){
        $logs=(Get-ChildItem .. -Filter 'logged_*.txt').FullName
        & .\speed.exe $logs
    }else{& ".\$case.exe"}
    if($LASTEXITCODE){throw "test $case"}
}
gcc -O2 -std=c99 -I../tests -I../user -I../my_lib ../tests/line.c -o line.exe
if($LASTEXITCODE){throw "line compile"}
.\line.exe
if($LASTEXITCODE){throw "line test"}
gcc -O2 -std=c99 -I../tests -I../user -I../my_lib ../tests/arc.c -o arc.exe
if($LASTEXITCODE){throw "arc compile"}
.\arc.exe
if($LASTEXITCODE){throw "arc test"}
gcc -O2 -std=c99 -I../tests -I../user -I../my_lib ../tests/draw.c -o draw.exe
if($LASTEXITCODE){throw "draw compile"}
.\draw.exe
if($LASTEXITCODE){throw "draw test"}
gcc -O2 -std=c99 -I../tests -I../user -I../my_lib ../tests/pose.c -o pose.exe
if($LASTEXITCODE){throw "pose compile"}
.\pose.exe
if($LASTEXITCODE){throw "pose test"}
gcc -O2 -std=c99 -I../tests -I../user -I../my_lib ../tests/replay.c ../user/app_line.c ../user/app_path.c ../user/app_pose.c ../user/app_motor.c ../user/app_pitch.c ../my_lib/pid.c ../my_lib/qmath.c -o replay.exe
if($LASTEXITCODE){throw 'C build failed'}
gcc -O2 -std=c99 -I../tests -I../user -I../my_lib ../tests/pitch.c ../my_lib/qmath.c -o pitch.exe
if($LASTEXITCODE){throw 'Pitch test compile failed'}
.\pitch.exe
if($LASTEXITCODE){throw 'Pitch test failed'}
.\replay.exe 10 integral
if($LASTEXITCODE){throw "velocity test"}
.\replay.exe 9 route
if($LASTEXITCODE){throw 'Pitch routing failed'}
foreach($n in 0,1,2,3,4,5,6,7,8){
    .\replay.exe $n "pwm$n.bin"
    if($LASTEXITCODE){throw "test $n"}
}
$hashes=Get-FileHash pwm*.bin | Select-Object -ExpandProperty Hash -Unique
if(@($hashes).Count -ne 1){throw 'PWM mismatch'}
Write-Output "PWM identical: $hashes"
& "$PSScriptRoot/CarRemote/build.ps1" -Frame (Join-Path $test.FullName 'frame.bin')


