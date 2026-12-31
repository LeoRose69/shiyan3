# One-time, read-only checks. No sudo. No remote files created or modified.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-ipc-cache-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - Cache check (read only)'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$contents = @(Get-Content -LiteralPath $hostFile)
if ($contents.Count -ne 1 -or $contents[0] -notmatch '^192\.168\.137\.27 ssh-ed25519 [a-zA-Z0-9+/=]+$') { throw 'Unexpected host record' }
$show = & $keygen -l -f $hostFile
if ($LASTEXITCODE -ne 0 -or ($show -split ' ')[1] -cne $expected) { throw 'Unexpected host fingerprint' }

$remote = @'
export LC_ALL=C.UTF-8
printf '\nCACHE_CHECK_V1\n'
hostname; id -un; date -Is; uname -r
printf '\nSPACE_BEFORE\n'
df -B1 / /boot "$HOME" "$HOME/.cache"
df -ih /
printf '\nCACHE_DIRECTORY_TOTALS_KiB\n'
for d in "$HOME/.cache" "$HOME/.local/share/Trash" /var/cache/apt/archives /var/log /var/crash "$HOME/.npm/_cacache" "$HOME/.ccache" "$HOME/.conda/pkgs" "$HOME/miniconda3/pkgs" "$HOME/anaconda3/pkgs"; do
  if test -d "$d" && ! test -L "$d"; then
    timeout 25 nice -n 15 du -skx -- "$d" 2>/dev/null || echo "PARTIAL $d"
  fi
done
printf '\nUSER_CACHE_TOP_KiB\n'
if test -d "$HOME/.cache" && ! test -L "$HOME/.cache"; then
  timeout 40 nice -n 15 du -kx --max-depth=1 -- "$HOME/.cache" 2>/dev/null | sort -nr | head -30
  printf '\nUSER_CACHE_SUBTOTALS_KiB\n'
  for d in "$HOME/.cache"/*; do
    if test -d "$d" && ! test -L "$d"; then
      case "$d" in
        */pip|*/conda|*/torch|*/huggingface|*/thumbnails|*/google-chrome|*/mozilla|*/chromium|*/JetBrains|*/clangd|*/Code|*/uv|*/nvidia|*/yarn|*/gstreamer-1.0|*/ccache|*/pypoetry|*/matplotlib|*/vscode|*/go-build|*/fontconfig|*/mesa_shader_cache|*/bazel|*/ms-playwright)
          timeout 12 nice -n 15 du -kx --max-depth=1 -- "$d" 2>/dev/null | sort -nr | awk '$1>51200' | head -10 ;;
      esac
    fi
  done
  printf '\nUSER_CACHE_FILES_TOTALS\n'
  timeout 35 nice -n 15 find "$HOME/.cache" -xdev -type f -printf '%b %T@ %d\n' 2>/dev/null | awk -v now="$(date +%s)" '{b+=$1; if ($3==1) top+=$1; if (now-$2>2592000) old+=$1; if (now-$2>7776000) older+=$1} END{print "files",NR,"KiB",b/2,"direct_KiB",top/2,"mtime_gt30d_KiB",old/2,"mtime_gt90d_KiB",older/2}'
fi
printf '\nSYSTEM_CACHE_KiB\n'
timeout 18 nice -n 15 du -kx --max-depth=1 /var/cache 2>/dev/null | sort -nr | head -18
find /var/cache/apt/archives -maxdepth 1 -type f -name '*.deb' -printf '%b\n' 2>/dev/null | awk '{n+=$1} END{print "apt_debs",NR,"KiB",n/2}'
journalctl --disk-usage 2>/dev/null
printf '\nSPACE_AFTER\n'
df -h / /boot "$HOME/.cache"
df -B1 /
printf '\nEND_CACHE_CHECK\n'
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-T','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Only enter your Linux password at the OpenSSH password prompt. It will not echo.'
Write-Host 'Read-only: disk space and cache sizes. No file deletions or robot commands.'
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
