# One-time, read-only checks. No sudo. No remote files created or modified.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-joints-read-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - SSH read-only diagnostics'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$contents = @(Get-Content -LiteralPath $hostFile)
if ($contents.Count -ne 1 -or $contents[0] -notmatch '^192\.168\.137\.27 ssh-ed25519 [a-zA-Z0-9+/=]+$') { throw 'Unexpected host record' }
$show = & $keygen -l -f $hostFile
if ($LASTEXITCODE -ne 0 -or ($show -split ' ')[1] -cne $expected) { throw 'Unexpected host fingerprint' }

$remote = @'
export LC_ALL=C.UTF-8
test "$(hostname)" = "yq2-pc" && test "$(id -un)" = "seuauto" || exit 3
cd "$HOME/桌面/shiyan3" || exit 4
date -Is
sha256sum web_control.cpp axis.cpp general_6s_new.cpp
printf '\nPOSSIBLE OFFLINE FILES\n'
for d in "$HOME/桌面/shiyan3" "$HOME/桌面" "$HOME/下载" "$HOME/Downloads" "$HOME/文档" "$HOME/Documents" /etc/ethercat /opt/ethercat /usr/local/ethercat /usr/share/ethercat; do
  if [ -d "$d" ]; then
    find "$d" -maxdepth 4 -type f \( -iname '*ed31*' -o -iname '*estun*xml' -o -iname '*ethercat*xml' -o -iname '*servo*.xml' -o -iname '*drive*param*' -o -iname '*伺服*' -o -iname '*驱动器*' -o -iname '*酷卓*xml' -o -iname '*滤波*' -o -iname '*埃斯顿*xml' -o -iname '*J2*csv' -o -iname '*J3*csv' -o -iname '*J2*xml' -o -iname '*J3*xml' -o -iname '*.esi' -o -iname '*.eni' -o -iname '*.eds' -o -iname '*.dcf' \) -printf '%p\n' 2>/dev/null | head -n 25
  fi
done
printf '\nMASTER TOOL AND CACHED IDENTIFICATION\n'
command -v ethercat || :
ls -l /dev/EtherCAT0 2>/dev/null || :
if [ -r /dev/EtherCAT0 ] && command -v ethercat >/dev/null; then
  timeout 4s ethercat slaves -m 0 -p 2,3 -v 2>&1 | grep -Ei 'Slave |Alias|State|Vendor|Product|Revision|Name|Type|Error|fail|permission|denied|invalid' | head -50
else
  printf 'No user-readable master metadata. No access changes.\n'
fi
printf '\nEND_S5_DRIVE_INFO\n'
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-T','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Only enter your Linux password at the OpenSSH password prompt. It will not echo.'
Write-Host 'Only looks for local drive files and reads master identification. No SDO or motion.'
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
