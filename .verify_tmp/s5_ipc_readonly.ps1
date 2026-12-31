# One-time, read-only checks. No sudo. No remote files created or modified.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-ipc-report-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - SSH read-only diagnostics'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$contents = @(Get-Content -LiteralPath $hostFile)
if ($contents.Count -ne 1 -or $contents[0] -notmatch '^192\.168\.137\.27 ssh-ed25519 [a-zA-Z0-9+/=]+$') { throw 'Unexpected host record' }
$show = & $keygen -l -f $hostFile
if ($LASTEXITCODE -ne 0 -or ($show -split ' ')[1] -cne $expected) { throw 'Unexpected host fingerprint' }

$remote = @'
export LC_ALL=C.UTF-8
printf '\nHOST\n'
hostname; id -un; date -Is; uname -r
printf '\nSPACE\n'
df -h / /boot
for d in /var/cache/apt/archives /var/log /var/crash /boot ~/桌面/shiyan3 ~/.cache ~/.local/share/Trash ~/下载 ~/Downloads; do
  if test -d "$d"; then timeout 12 du -shx "$d" 2>/dev/null; fi
done
journalctl --disk-usage 2>/dev/null
if test -r /etc/default/grub; then grep -E '^GRUB_(DEFAULT|SAVEDEFAULT|TIMEOUT)=' /etc/default/grub; fi
dpkg-query -l 'linux-image-*' 'linux-headers-6.8.0-124*' 'ighethercat*' 'openssh-server' | grep -E '^[ih][^ ]+ ' | cut -c1-115 | tail -30
printf '\nETHERCAT\n'
grep -hE '^BUILD_EXCLUSIVE' /usr/src/ighethercat*/dkms.conf 2>/dev/null | head -10
lsmod | grep -E '^ec_(master|igb|igc|dwmac)' | head -10
printf '\nROBOT PROJECT\n'
cd ~/桌面/shiyan3 || exit 3
sha256sum web_control.cpp draw_path.csv
stat -c '%y %s %n' demo_presented_by_teacher/Kingtrol_for_Codroid_S5/ESTUN_control/test.out
grep -nE 'singleTurnEncoder\[|NeedPowerOn = 1|direction\[' demo_presented_by_teacher/Kingtrol_for_Codroid_S5/ESTUN_control/main.cpp | head -24
grep -nE 'zLimitMm|y_check|0\.020|[.]0005|peakJoint|draw/short-|draw/trace|Ycmd=|g_sample_counter|SCHED_FIFO|clock_nanosleep|cycle % 10|0\.05|0\.40' web_control.cpp | cut -c1-220 | head -75
find . -maxdepth 2 -type f \( -name '*.out' -o -name '*draw*.csv' -o -name '*.log' \) -printf '%s %p\n' | head -40
printf '\nPATH_BEGIN\n'
if test -f draw_path.csv && ! test -L draw_path.csv; then head -n 5001 draw_path.csv | cut -c1-140; fi
printf '\nPATH_END\n'
printf '\nEND_READ_ONLY_REPORT\n'
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-T','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Only enter your Linux password at the OpenSSH password prompt. It will not echo.'
Write-Host 'This checks packages, robot project versions and drawing logs. No robot commands.'
# PowerShell 7.3+ preserves quotes in the fixed remote command.
if ($PSVersionTable.PSVersion -lt [version]'7.3') { throw 'This helper uses PowerShell 7.3 or later.' }
$PSNativeCommandArgumentPassing = 'Standard'
& $ssh @opts "seuauto@$ipc" $remote | Set-Content -LiteralPath $report -Encoding utf8NoBOM
if ($LASTEXITCODE -ne 0) {
    Write-Host "SSH or report failed: $LASTEXITCODE"
    Start-Sleep -Seconds 10
    exit 1
}
Write-Host "SSH session finished. Local report: $report"
Start-Sleep -Seconds 4
