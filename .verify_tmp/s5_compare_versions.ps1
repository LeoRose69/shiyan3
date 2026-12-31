# Read-only fingerprints of the two known builds.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-read-version-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - read only - compare versions'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$contents = @(Get-Content -LiteralPath $hostFile)
if ($contents.Count -ne 1 -or $contents[0] -notmatch '^192\.168\.137\.27 ssh-ed25519 [a-zA-Z0-9+/=]+$') { throw 'Unexpected host record' }
$show = & $keygen -l -f $hostFile
if ($LASTEXITCODE -ne 0 -or ($show -split ' ')[1] -cne $expected) { throw 'Unexpected host fingerprint' }

$remote = @'
export LC_ALL=C.UTF-8
set -eu
umask 077
exec 2>&1
test "$(hostname -s)" = yq2-pc && test "$(id -un)" = seuauto && test "$HOME" = /home/seuauto || exit 30
cd /home/seuauto/桌面/shiyan3
test "$(pwd -P)" = /home/seuauto/桌面/shiyan3 || exit 31
printf 'HOST '; hostname; date -Is
checkfile() {
  if [ -f "$1" ] && [ ! -L "$1" ] && [ -r "$1" ]; then
    sha256sum -- "$1"
    stat -c 'TIME %n %y' -- "$1"
  else
    printf 'NO_REGULAR_FILE %s\n' "$1"
  fi
}
for f in web_control.cpp web_robot.out web/index.html web/app.js axis.cpp axis.h general_6s_new.cpp general_6s.h roscomm.cpp roscomm.h vision_detect.cpp vision_detect.h ecrt.h httplib.h; do
  checkfile "$f"
done
stage=.s5-v16-WknIwPKu/stage
checkfile "$stage/web_robot_v16.out"
for f in web_control.cpp y_compensation.h web/index.html web/app.js compare.py README.md; do
  checkfile "$stage/experiments/y_comp_v16/$f"
done
echo READ_ONLY_COMPARE_DONE
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-T','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Only enter your Linux password at the OpenSSH password prompt. It will not echo.'
Write-Host 'Read only: file names, checksums and timestamps. No remote changes or controller operations.'
# PowerShell 7.3+ preserves quotes in the fixed remote command.
if ($PSVersionTable.PSVersion -lt [version]'7.3') { throw 'This helper uses PowerShell 7.3 or later.' }
$PSNativeCommandArgumentPassing = 'Standard'
& $ssh @opts "seuauto@$ipc" $remote | Tee-Object -FilePath $report
if ($LASTEXITCODE -ne 0) {
    Write-Host "SSH or report failed: $LASTEXITCODE"
    Start-Sleep -Seconds 10
    exit 1
}
Write-Host "SSH session finished. Local report: $report"
Start-Sleep -Seconds 4
