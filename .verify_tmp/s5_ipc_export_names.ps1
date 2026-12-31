# One-time, read-only checks. No sudo. No remote files created or modified.
# The Windows OpenSSH client handles authentication in its own console.
$ErrorActionPreference = 'Stop'
$ipc = '192.168.137.27'
$expected = 'SHA256:oO+yU4v4VlhTN1bs0Cslu9KWEQ2REHIutsI2SoOLXi8'
$hostFile = Join-Path $env:TEMP 's5-yq2-20261231-ed25519.known_hosts'
$ssh = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh.exe'
$keygen = Join-Path $env:SystemRoot 'System32\OpenSSH\ssh-keygen.exe'
$report = Join-Path $env:TEMP ('s5-export-check-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '.txt')
$Host.UI.RawUI.WindowTitle = 'S5 - yq2-pc - SSH read-only diagnostics'
[Console]::OutputEncoding = [System.Text.UTF8Encoding]::new($false)
$contents = @(Get-Content -LiteralPath $hostFile)
if ($contents.Count -ne 1 -or $contents[0] -notmatch '^192\.168\.137\.27 ssh-ed25519 [a-zA-Z0-9+/=]+$') { throw 'Unexpected host record' }
$show = & $keygen -l -f $hostFile
if ($LASTEXITCODE -ne 0 -or ($show -split ' ')[1] -cne $expected) { throw 'Unexpected host fingerprint' }

$remote = @'
export LC_ALL=C.UTF-8
test "$(hostname)" = "yq2-pc" && test "$(id -un)" = "seuauto" || exit 3
python3 -I -B - <<'PY'
from pathlib import Path
import datetime,os,re,zipfile
home=Path.home()
print(datetime.datetime.now().astimezone().isoformat())
tag=re.compile(r'codroid|ed310001|[eE]thercatinfo|[.]esi$|[.]eni$|[.]eds$|[.]dcf$|伺服|酷卓|驱动器参数|机械参数|控制器参数|配置导出|[lL]s[Ss]cale|[lL]s[Tt]hresh|global[_ -]?var|全局变量|payload|vibrationsuppression|servo[_-]?param|robot[_-]?param|joint[_-]?param|user[_-]?config',re.I)
zipname=re.compile(r'^(config|configuration|estun|s5[-_]|robot|backup|controller|servo|参数|导出|配置)|用户配置|机器人参数',re.I)
summary=[0,0,0,0]
def clean(name):
    return ''.join(c for c in name if c.isprintable())[:220]
for sub in ('.','桌面','Desktop','Downloads','下载','文档','Documents'):
    root=home/sub
    if not root.is_dir() or root.is_symlink():continue
    for base,dirs,names in os.walk(root):
        dirs[:]=[n for n in dirs if sub!='.' and not n.startswith('.') and n.lower() not in ('eigen','node_modules','__pycache__','build','venv','web') and not (Path(base)/n).is_symlink()]
        if len(Path(base).relative_to(root).parts)>=6:dirs[:]=[]
        for name in names:
            p=Path(base)/name
            if name.startswith('.') or p.is_symlink() or not p.is_file(): continue
            if p.suffix.lower() in ('.xml','.dcf','.eni','.esi','.eds','.conf','.cfg','.par','.json','.csv','.yaml','.ini','.db','.txt') and tag.search(name):
                summary[2]+=1
                if summary[2]<=20:print('PARAM_NAME',clean(str(p.relative_to(home))))
            if not name.lower().endswith('.zip'):continue
            summary[0]+=1
            match=tag.search(name) or zipname.search(name)
            if p.stat().st_size>60000000 or summary[1]>=100:
                if match:print('NAME_ONLY',clean(str(p.relative_to(home))))
                continue
            try:
                with zipfile.ZipFile(p) as z:
                    summary[1]+=1
                    hits=[m for m in z.namelist() if tag.search(m.rsplit('/',1)[-1])]
                    if hits or match:
                        summary[3]+=1
                        print('ARCHIVE',clean(str(p.relative_to(home))),len(z.filelist),'entries',len(hits),'matches')
                        for m in hits[:8]:print('ENTRY',clean(m))
            except (OSError,ValueError,zipfile.BadZipFile): 
                if match:print('NAME_ONLY',clean(str(p.relative_to(home))))
print('ZIP_COUNT ZIP_CHECKED PARAM_NAMES CANDIDATES',*summary)
print('END_S5_EXPORT_CHECK')
PY
'@
$remote = $remote.Replace([string][char]13, '')
$opts = @('-4','-T','-F','none','-o','StrictHostKeyChecking=yes','-o','HostKeyAlgorithms=ssh-ed25519',
    '-o','GlobalKnownHostsFile=none','-o',('UserKnownHostsFile='+$hostFile.Replace('\','/')),
    '-o','ConnectTimeout=8','-o','UpdateHostKeys=no','-o','ForwardAgent=no','-o','ClearAllForwardings=yes',
    '-o','ForwardX11=no','-o','PreferredAuthentications=password','-o','NumberOfPasswordPrompts=1')
Write-Host "Verified host: $show"
Write-Host 'Only enter your Linux password at the OpenSSH password prompt. It will not echo.'
Write-Host 'Checks local export filenames and ZIP directories only. No sudo, EtherCAT or motion.'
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
