# One-time, read-only checks. Read-only J2/J3 diagnostics. No remote files created or modified.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-j23-load-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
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
test "$(printf '%s\n' "$ids" | grep -c 'State: OP')" = 2 || exit 8
date -Is | sed 's/^/J23_INFO /'
bus_ok () {
 domain=$(sudo -n /usr/bin/ethercat domains -m 0 -d 0) || return 1
 printf '%s\n' "$domain" | grep -Eq 'WorkingCounter 24/24([^0-9]|$)'
}
bus_ok || exit 9
# SDO upload is a read (device to master). Only known standardized objects, one at a time.
# Unknown optional objects can return a CoE abort. Stop on transport problems.
read_object () {
  stationary >/dev/null && bus_ok || { printf 'J23_FAIL idle or bus check\n'; exit 10; }
  local result rc
  result=$(timeout 3s sudo -n /usr/bin/ethercat upload -m 0 -p "$1" -t "$4" "$2" "$3" 2>&1)
  rc=$?
  if [ "$rc" -eq 0 ]; then
   printf 'J23_READ J%d %s:%s %s %s\n' "$1" "$2" "$3" "$4" "$result" | tr -d '\r' | cut -c1-130
  else
   printf 'J23_FAIL J%d %s:%s rc=%s %s\n' "$1" "$2" "$3" "$rc" "$(printf '%s' "$result" | tr '\r\n' ' ' | cut -c1-210)"
   case "$result" in
     *06020000*|*06090011*|*06010001*|*06010000*|*06070010*|*08000022*) ;;
     *) exit 11 ;;
   esac
  fi
  sleep 0.3
}
show_pose () {
  curl -q -fsS --noproxy '*' --max-time 2 http://127.0.0.1:8080/status | python3 -c 'import sys,json
s=json.load(sys.stdin)
print("J23_INFO pose",s["joints"],"xyz",s["tool_xyz"],"powered",s["powered"])'
}
show_pose || exit 13
for spec in "0x6064 0 int32" "0x6076 0 uint32" "0x6075 0 uint32" "0x6078 0 int16" "0x6074 0 int16" "0x1009 0 string"; do
  for axis in 2 3; do read_object "$axis" $spec; done
done
read_object 3 0x6062 0 int32
read_object 3 0x60f9 0 uint8
for i in 1 2 3 4 5; do
  printf 'J23_INFO torque-pair %d\n' "$i"
  read_object 2 0x6077 0 int16
  read_object 3 0x6077 0 int16
done
read_object 2 0x603f 0 uint16
read_object 3 0x603f 0 uint16
show_pose && stationary && bus_ok || exit 14
date -Is | sed 's/^/J23_INFO /'
printf 'J23_END static load readings. WC 24/24\n'
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-tt','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Enter Linux password at the SSH prompt. Wait, then enter it again at the sudo prompt.'
Write-Host 'Read only: J2/J3 stationary torque, current and ratings, no motion or changes.'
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
