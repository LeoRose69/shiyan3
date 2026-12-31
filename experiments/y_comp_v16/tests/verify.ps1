$ErrorActionPreference="Stop"
$flags=@("-std=c++11","-static","-O1","-DS5_LOCAL_DEMO","-pthread","-I.verify_tmp/stub","-I.","-Iexperiments/y_comp_v16","-include",".verify_tmp/stub/compat.h","-D_WIN32_WINNT=0x0A00","-DWINVER=0x0A00")
# 在项目根目录运行。只构建 Windows 演示和虚拟时钟测试，不访问网络。
node --check experiments/y_comp_v16/web/app.js
if ($LASTEXITCODE) { throw 'page syntax failed' }
node experiments/y_comp_v16/tests/ui.cjs
if ($LASTEXITCODE) { throw 'UI test failed' }
foreach ($unit in @("vision_detect","general_6s_new","axis")) {
  clang++ @flags -c "$unit.cpp" -o ".verify_tmp/v16_$unit.o"
  if ($LASTEXITCODE -ne 0) { throw 'compile failed' }
}
clang++ @flags experiments/y_comp_v16/web_control.cpp .verify_tmp/v16_vision_detect.o .verify_tmp/v16_general_6s_new.o .verify_tmp/v16_axis.o -o .verify_tmp/v16_demo.exe -lws2_32 -lcrypt32
if ($LASTEXITCODE -ne 0) { throw 'build failed' }
Get-Item .verify_tmp/v16_demo.exe | Select-Object Length,LastWriteTime
python -B -X utf8 experiments/y_comp_v16/tests/offline.py
if ($LASTEXITCODE) {throw 'test harness failed'}
clang++ @flags .verify_tmp/v16_offline.cpp .verify_tmp/v16_vision_detect.o .verify_tmp/v16_general_6s_new.o .verify_tmp/v16_axis.o -o .verify_tmp/v16_offline.exe -lws2_32 -lcrypt32
if ($LASTEXITCODE) {throw 'compile test failed'}

@'
import subprocess
from pathlib import Path
log=Path('.verify_tmp/v16_offline.log')
with log.open('wb') as out:
    status=subprocess.run(['.verify_tmp/v16_offline.exe'],stdout=out).returncode
data=log.read_text(encoding='utf8')
print(*[line for line in data.splitlines() if line.startswith('PASS ') and 'Y=' not in line],sep='\n')
assert status==0 and data.count("PASS Y=")==20 and data.count('PASS B speed=')==4
'@ | python -B -X utf8 -
if ($LASTEXITCODE) {throw 'offline tests failed'}
foreach($speed in @("1","1.25","1.5","2")) {
  python -B -X utf8 experiments/y_comp_v16/compare.py ".verify_tmp/v16_A_$speed.csv" ".verify_tmp/v16_B_$speed.csv"
  if ($LASTEXITCODE) {throw 'comparison failed'}
}
