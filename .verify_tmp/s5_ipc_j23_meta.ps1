# One-time, read-only checks. Read-only J2/J3 diagnostics. No remote files created or modified.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-j23-meta-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - SSH read-only diagnostics'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$contents = @(Get-Content -LiteralPath $hostFile)
if ($contents.Count -ne 1 -or $contents[0] -notmatch '^192\.168\.137\.27 ssh-ed25519 [a-zA-Z0-9+/=]+$') { throw 'Unexpected host record' }
$show = & $keygen -l -f $hostFile
if ($LASTEXITCODE -ne 0 -or ($show -split ' ')[1] -cne $expected) { throw 'Unexpected host fingerprint' }

$remote = @'
export LC_ALL=C.UTF-8
test "$(hostname)" = "yq2-pc" && test "$(id -un)" = "seuauto" || exit 3
set -o pipefail
printf 'J23_AUTH Wait for sudo prompt. Do not move the robot.\n'
ids=$(sudo -p '[sudo] Password for %u (input hidden):
' /usr/bin/ethercat slaves -m 0 -p 2,3 -v) || exit 4
printf '%s\n' "$ids" | grep -Ei 'Master 0, Slave |State:|Vendor Id|Product code|Revision number|Device name|SDO Info|CoE details|Mailbox protocols' | sed 's/^/J23_ID /'
test "$(printf '%s\n' "$ids" | grep -ic 'Product code: *0xed310001')" = 2 || exit 5
test "$(printf '%s\n' "$ids" | grep -ic 'Vendor Id: *0x0000060a')" = 2 || exit 6
stationary () {
  curl -q -fsS --noproxy '*' --max-time 2 http://127.0.0.1:8080/status | python3 -c 'import json, sys
s=json.load(sys.stdin)
e=s["ethercat"]
ok=(not s["moving"] and not s["busy"] and not s["demo"] and e["link_up"] and e["op_mask"]==255 and e["responding"]==8)
print("J23_INFO status","idle" if ok else "not idle","powered",s["powered"])
sys.exit(0 if ok else 1)'
}
stationary || exit 7
date -Is | sed 's/^/J23_INFO /'
/usr/bin/ethercat sdos --help 2>&1 | head -n 32 | sed 's/^/J23_INFO /'
ps -L -C web_robot.out -o pid,tid,cls,rtprio,psr,pcpu,comm | head -n 12 | sed 's/^/J23_INFO /'
for d in /usr/src/ighethercat-*/tool /usr/src/ethercat-*/tool /opt/ethercat*/tool "$HOME"/ethercat*/tool; do
 if [ -r "$d/CommandSdos.cpp" ]; then
  grep -Ei 'dict|request|fetch|sdo_count|getSdo|option' "$d/CommandSdos.cpp" | head -n 25 | sed 's/^/J23_INFO /'
 fi
done
sudo -n /usr/bin/ethercat domains -m 0 -d 0 | sed 's/^/J23_DOMAIN /'
for p in 2 3; do
 stationary || exit 8
 printf 'J23_DICT slave %d\n' "$p"
 sudo -n /usr/bin/ethercat sdos -m 0 -p "$p" 2>&1 | awk '{n++; if(n<=8 || tolower($0) ~ /gain|filter|follow|smooth|torque|inertia|damp|interpolation|feed.?forward|tracking|load ratio|time constant|position loop|firmware|0x60f[49ab]|0x60c2|0x606[2cd]|abort|failed|error code|not supported/) {if(++shown<=150)print "J23_DICT " substr($0,1,155)}} END {print "J23_DICT lines " n+0}'
 sleep 0.35
done
sudo -n /usr/bin/ethercat domains -m 0 -d 0 | sed 's/^/J23_DOMAIN /'
printf 'J23_END object descriptions only\n'
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-tt','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Enter Linux password at the SSH prompt. Wait, then enter it again at the sudo prompt.'
Write-Host 'Read-only: J2/J3 object descriptions and controller scheduling. No motion, no writes.'
# PowerShell 7.3+ preserves quotes in the fixed remote command.
if ($PSVersionTable.PSVersion -lt [version]'7.3') { throw 'This helper uses PowerShell 7.3 or later.' }
$PSNativeCommandArgumentPassing = 'Standard'
& $ssh @opts "seuauto@$ipc" $remote | ForEach-Object {
    if($_ -match '^J23_(ID|MAP|DOMAIN|DATA|END|INFO|DICT|READ|FAIL) '){
        Add-Content -LiteralPath $report -Value $_ -Encoding utf8NoBOM
    } elseif($_ -match '^J23_AUTH |^\[sudo\] Password|^sudo: |^Sorry, try again|^Failed to |^Invalid '){
        Write-Host $_
    }
}
if ($LASTEXITCODE -ne 0) {
    Write-Host "SSH or report failed: $LASTEXITCODE"
    Start-Sleep -Seconds 10
    exit 1
}
Write-Host "SSH session finished. Local report: $report"
Start-Sleep -Seconds 4
