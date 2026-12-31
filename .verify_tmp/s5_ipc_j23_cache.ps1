# One-time, read-only checks. Only the three approved read-only master metadata commands. No remote files created or modified.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-ec-cache-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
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
date -Is
printf 'J23_AUTH Please wait for sudo prompt before entering password.\n'
sudo -p '[sudo] Password for %u (input hidden):
' /usr/bin/ethercat slaves -m 0 -p 2,3 -v | grep -Ei 'Slave |Alias|State|Vendor|Product|Revision|Name|Type|Error|fail|permission|denied|invalid' | sed 's/^/J23_ID /' || exit 5
sudo -n /usr/bin/ethercat pdos -m 0 -p 2,3 | sed 's/^/J23_MAP /' || exit 6
sudo -n /usr/bin/ethercat domains -m 0 -d 0 -v | awk '/^Domain[[:digit:][:space:]]/ {print "J23_DOMAIN " $0}
 /SlaveConfig|Slave configuration|Config [0-9]+:/ {selected=($0 ~ /0:[23]([^0-9]|$)/)}
 selected {print "J23_DATA " $0}' || exit 7
printf 'J23_END cached master snapshot only\n'
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-tt','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Enter Linux password at the SSH prompt. Wait, then enter it again at the sudo prompt.'
Write-Host 'Reads cached IDs, PDO mapping and J2/J3 status. No SDO, servo power or motion.'
# PowerShell 7.3+ preserves quotes in the fixed remote command.
if ($PSVersionTable.PSVersion -lt [version]'7.3') { throw 'This helper uses PowerShell 7.3 or later.' }
$PSNativeCommandArgumentPassing = 'Standard'
& $ssh @opts "seuauto@$ipc" $remote | ForEach-Object {
    if($_ -match '^J23_(ID|MAP|DOMAIN|DATA|END) '){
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
