# 仅供 Windows PC。读取旧图稿和网页后端源码，只编译临时副本。
# 使用 EtherCAT 模拟桩，没有网络监听、控制器连接或真实使能命令。
$ErrorActionPreference = 'Stop'
if ($env:OS -ne 'Windows_NT' -or $PSVersionTable.PSVersion.Major -lt 7) { throw 'Use Windows PowerShell 7+' }
Push-Location -LiteralPath (Split-Path $PSScriptRoot -Parent)
try {
if ((Get-FileHash 'web_control.cpp').Hash -ne '85776779F3EE21A00D0A1736C4FB57880903ED434AE896FF098A5603A1E54937' -or
    (Get-FileHash '.verify_tmp/stub/ecrt.h').Hash -ne '7AE0E0C39069A8C3206E126C23677D6A50715E78AEBA660F2FED1D5A9C231CA7') { throw 'This test uses the 2026-12-31 PC source and stubs.' }
$dir = Join-Path $env:TEMP ('s5-test-' + [guid]::NewGuid().ToString('N'))
Write-Output $dir
[void][IO.Directory]::CreateDirectory($dir)
$path=(Resolve-Path '.verify_tmp/ipc_path_20261231.csv').Path
if ((Get-FileHash $path).Hash -ne '15432AA07965AC74F5007905906D94CECA1A66A35B90B7BC2BCA2DEAC247F6B1'){throw 'Wrong CSV'}
$src=Get-Content -Raw -Encoding UTF8 -LiteralPath 'web_control.cpp'
$end=$src.IndexOf('int main(int argc, char* argv[])')
if ($end -lt 0 -or !$src.Contains('if (rows.size() >= 2000) rows.pop_front();')) {throw 'Unexpected source'}
$src.Substring(0,$end).Replace('if (rows.size() >= 2000) rows.pop_front();','// Test only - retain all recorded samples for inspection') | Set-Content -Encoding utf8NoBOM -LiteralPath "$dir\s5_pc_drawing.inc"
@'
#if !defined(_WIN32) || !defined(S5_LOCAL_DEMO)
#error Only compile the PC-only test with the demo EtherCAT stubs
#endif
// The include is generated in a temporary directory by the test, without the server entry point.
#include "s5_pc_drawing.inc"
int main(int argc,char** argv) {
    if(argc!=2 || (string(argv[1])!="home" && string(argv[1])!="shortY")) return 2;
    g_demo_mode.store(true);
    g_general_6s = new General_6S();
    setup_robot_params();
    double home[6]={0,0,90,0,-90,0};
    // Feedback row 1, new short Y diagnostic, not the original drawing start.
    double measured[6]={89.9897004,37.9083253,27.0648192,25.0323486,-89.9910732,0.0185398};
    double *q0=string(argv[1])=="home" ? home : measured;
    int inc[6];
    for(int j=0;j<6;j++)g_general_6s->angleToInc(q0[j],inc[j],j);
    g_general_6s->set_act_inc(inc);
    PowerStatus.store(true);
    publishStatus(false);
    int n=0;
    string error;
    if(!parseDrawCsv(g_draw_path,n,error)||n!=914||g_draw_path.size()!=21){
        cerr<<"bad input "<<error<<endl;return 3;
    }
    MotionCmd cmd;
    cmd.speed=30; cmd.lift_m=0.010; cmd.pen_down_z_m=0.288; cmd.press_m=0;
    cout<<"PC_ONLY mode="<<argv[1]<<" points="<<n<<" segments="<<g_draw_path.size()<<endl;
    cout<<"Before start Z "; double q[6],xyz[3],rpy[3]; getSnapshotJoints(q);
    if (!calcToolPose(q,xyz,rpy)) return 4;
    cout<<xyz[2]*1000<<" mm"<<endl;
    thread rt(cyclic_task);rt.detach();
    long long t0=steadyUs();
    bool ok=executeDraw(cmd);
    getSnapshotJoints(q);calcToolPose(q,xyz,rpy);
    ofstream file("simulated.csv"); file<<drawTraceCsv();file.close();
    cout<<"PC_ONLY completed="<<ok<<" samples="<<g_sample_counter.load()<<" time_s="<<(steadyUs()-t0)*1e-6
        <<" final_mm="<<xyz[0]*1000<<","<<xyz[1]*1000<<","<<xyz[2]*1000<<endl;
    cout.flush();cerr.flush();
    std::_Exit(ok ? 0 : 5);
}
'@ | Set-Content -LiteralPath "$dir\full_sim.cpp" -Encoding utf8NoBOM
clang++ -std=c++11 -static -O1 -DS5_LOCAL_DEMO -pthread -I.verify_tmp/stub -I. -include .verify_tmp/stub/compat.h -D_WIN32_WINNT=0x0A00 -DWINVER=0x0A00 "$dir\full_sim.cpp" vision_detect.cpp general_6s_new.cpp axis.cpp -o "$dir\full_sim.exe" -lws2_32 -lcrypt32
if ($LASTEXITCODE) {throw "compile failed"}
$source=Get-Content -LiteralPath "$dir\s5_pc_drawing.inc" -Raw -Encoding UTF8
$start=$source.IndexOf('            if (PowerStatus.load() && g_general_6s->get_angle_deque().size() >= 6) {')
$end=$source.IndexOf('            updateRemaining();',$start)
if ($start -lt 0 -or $end -le $start -or !$source.Substring($start,$end-$start).Contains('把目标点当作实际位置')){throw 'unexpected demo'}
$change=@'
            // Windows-only offline probe. Hold the last simulated setpoint also between moves.
            static double target[6],model[6];
            static bool initialized=false;
            if (!initialized) {
                for(int j=0;j<6;++j) target[j]=model[j]=g_general_6s->getActPositionAngle(j);
                initialized=true;
            }
            const double tau[6]={75,145,75,77,75,75};
            if(PowerStatus.load() && g_general_6s->get_angle_deque().size()>=6){
                for(int j=0;j<6;++j) {
                    int pos=g_general_6s->set_target_pos_to_servo(j);
                    g_general_6s->incToAngle(pos,target[j],j);
                }
                g_sample_counter.fetch_add(1);
            }
            int inc[6];
            for(int j=0;j<6;++j){
                model[j]+=(1-exp(-1.0/tau[j]))*(target[j]-model[j]);
                g_general_6s->angleToInc(model[j],inc[j],j);
            }
            g_general_6s->set_act_inc(inc);
'@
$source=$source.Substring(0,$start)+$change+[Environment]::NewLine+$source.Substring($end)
$source | Set-Content -LiteralPath "$dir\s5_first_order.inc" -Encoding utf8NoBOM
$main=Get-Content -LiteralPath "$dir\full_sim.cpp" -Raw -Encoding UTF8
$main.Replace('s5_pc_drawing.inc','s5_first_order.inc') | Set-Content -LiteralPath "$dir\lag_sim.cpp" -Encoding utf8NoBOM
clang++ -std=c++11 -static -O1 -DS5_LOCAL_DEMO -pthread -I.verify_tmp/stub -I. -include .verify_tmp/stub/compat.h -D_WIN32_WINNT=0x0A00 -DWINVER=0x0A00 "$dir\lag_sim.cpp" vision_detect.cpp general_6s_new.cpp axis.cpp -o "$dir\lag_sim.exe" -lws2_32 -lcrypt32
if ($LASTEXITCODE) {throw "compile failed"}
$src=Get-Content -Encoding utf8 -LiteralPath 'web_control.cpp' -Raw
$a=$src.IndexOf('struct DrawIkPoint {'); $b=$src.IndexOf('// 保护比较始终',$a)
if($a -lt 0 -or $b -le $a){throw 'no function'}
$src.Substring($a,$b-$a) | Set-Content -LiteralPath "$dir\ipc_plan.inc" -Encoding utf8NoBOM
$replay=Get-Content -Raw -Encoding UTF8 -LiteralPath '.verify_tmp\replay_ipc_path.cpp'
$sweep=@'
        // Purely offline sensitivity study, no real-time thread and no motor commands.
        // One velocity-profile pass per speed, all strokes begin at rest in the model.
        for (int speed : {1,2,3,5,10,20,30}) {
            deque<double> trial;
            if (!buildDrawStrokeTraj(path,speed,trial)) return 3;
            long n=long(trial.size()/6);
            auto height=[](double b,double c,double d,double e){
                double rad=M_PI/180;
                return 425*cos(rad*b)+330*cos(rad*(b+c))+164*cos(rad*(b+c+d))
                       +166.5*sin(rad*e)*sin(rad*(b+c+d));
            };
            double tau[]={75,145,75,77,75,75},alpha[6],state[6];
            for(int j=0;j<6;j++){alpha[j]=1.-exp(-1./tau[j]);state[j]=trial[j];}
            double peaks[3]={},maxdev=0;
            long crossed[3]={};
            for(long k=0;k<n;++k) {
                auto sample=[&](long skip,int j){return trial[6*max(0L,k-skip)+j];};
                double z=height(sample(0,1),sample(0,2),sample(0,3),sample(0,4));
                maxdev=max(maxdev,fabs(z-288));
                for (int j=1;j<=4;j++)state[j]+=alpha[j]*(sample(0,j)-state[j]);
                double dz[]={
                    height(sample(75,1),sample(75,2),sample(75,3),sample(75,4))-z,
                    height(sample(145,1),sample(75,2),sample(77,3),sample(75,4))-z,
                    height(state[1],state[2],state[3],state[4])-z
                };
                for (int j=0;j<3;j++){
                    if(fabs(peaks[j])<fabs(dz[j]))peaks[j]=dz[j];
                    if(!crossed[j] && fabs(dz[j])>.5)crossed[j]=k+1;
                }
                if(speed==30&&m==0&&(k==5||k==105||k==205))
                    printf("logcheck k=%ld lag=%+.4f filter=%+.4f\n",k+1,dz[1],dz[2]);
            }
            assert(maxdev<.001 && fabs(peaks[0])<.002);
            printf("SWEEP,%d,%zu,%ld,%.7f,%+.7f,%+.7f,%+.7f,%ld,%ld\n",
                   speed,m+1,n,maxdev,peaks[0],peaks[1],peaks[2],crossed[1],crossed[2]);
        }

'@
$replay.Replace('        deque<double> plan;', $sweep + [Environment]::NewLine + '        deque<double> plan;') | Set-Content "$dir\sweep.cpp" -Encoding utf8NoBOM
clang++ -std=c++11 -static -O2 -I. -I"$dir" "$dir\sweep.cpp" general_6s_new.cpp axis.cpp -o "$dir\sweep.exe"
if ($LASTEXITCODE -ne 0){throw 'build failed'}
$sweepProcess = Start-Process -FilePath "$dir\sweep.exe" -ArgumentList '.verify_tmp/ipc_path_20261231.csv' -WorkingDirectory $PWD.Path -WindowStyle Hidden -RedirectStandardOutput "$dir\sweep.txt" -PassThru -Wait
if ($sweepProcess.ExitCode -ne 0){throw 'replay failed'}
Get-Content "$dir\sweep.txt" -Encoding UTF8 -Head 14
Get-Content "$dir\sweep.txt" -Encoding UTF8 -Tail 9
$replay=Get-Content .verify_tmp/replay_ipc_path.cpp -Raw -Encoding UTF8
$replay.Replace('        deque<double> plan;', '#include "offline_lead_study.inc"'+[Environment]::NewLine+'        deque<double> plan;') | Set-Content -LiteralPath "$dir\lead.cpp" -Encoding utf8NoBOM
clang++ -std=c++11 -static -O2 -I. -I.verify_tmp -I"$dir" "$dir\lead.cpp" general_6s_new.cpp axis.cpp -o "$dir\lead.exe"
if ($LASTEXITCODE) {throw "Lead test compile failed"}
clang++ -std=c++11 -static -O1 -DS5_LOCAL_DEMO -pthread -I.verify_tmp/stub -I. -I"$dir" -include .verify_tmp/stub/compat.h -D_WIN32_WINNT=0x0A00 -DWINVER=0x0A00 .verify_tmp/draw_approach_test.cpp vision_detect.cpp general_6s_new.cpp axis.cpp -o "$dir\approach.exe" -lws2_32 -lcrypt32
if ($LASTEXITCODE) {throw "Approach test compile failed"}
$guard=Start-Process -FilePath "$dir\approach.exe" -WindowStyle Hidden -WorkingDirectory $dir -RedirectStandardOutput "$dir\approach.log" -RedirectStandardError "$dir\approach-err.log" -Wait -PassThru
Get-Content "$dir\approach.log" -Encoding UTF8
Get-Content "$dir\approach-err.log" -Encoding UTF8
if ($guard.ExitCode -ne 0) {throw 'approach test failed'}
$lead=Start-Process -FilePath "$dir\lead.exe" -ArgumentList '.verify_tmp/ipc_path_20261231.csv' -WindowStyle Hidden -WorkingDirectory $PWD.Path -RedirectStandardOutput "$dir\lead.log" -RedirectStandardError "$dir\lead-err.log" -Wait -PassThru
if ($lead.ExitCode -ne 0) {throw 'lead study failed'}
Get-Content "$dir\lead.log" -Head 3
Get-Content "$dir\lead.log" -Tail 3
if ((Select-String -LiteralPath "$dir\lead.log" -Pattern '^LEAD,').Count -ne 525) {throw 'Incomplete sensitivity study'}
foreach($model in @('full','lag')){
    foreach($mode in @('home','shortY')){
        $wk=Join-Path $dir "$model-$mode"
        [void][IO.Directory]::CreateDirectory($wk)
        Copy-Item -LiteralPath $path -Destination "$wk\draw_path.csv"
        $proc=Start-Process -FilePath (Join-Path $dir ($model + '_sim.exe')) -ArgumentList $mode -WorkingDirectory $wk -WindowStyle Hidden -PassThru -Wait -RedirectStandardOutput "$wk\demo.log" -RedirectStandardError "$wk\demo-err.log"
        $data=Import-Csv -LiteralPath "$wk\simulated.csv"
        $log=Get-Content -LiteralPath "$wk\demo.log" -Encoding UTF8
        $moves=@($log | Where-Object { $_.StartsWith('[绘画过渡]') })
        if (!$moves.Count) {throw 'No drawing transitions'}
        $firstXY=$false
        foreach ($line in $moves) {
            if ($line -notmatch 'Z\(mm\) ([-.0-9]+) -> ([-.0-9]+)$') {throw $line}
            $z0=[double]$Matches[1]; $z1=[double]$Matches[2]
            if ($line.Contains('起点移动')) {
                if ($z0 -ne $z1) {throw "Non-horizontal approach: $line"}
                $firstXY=$true
            }
            if (!$firstXY -and $z1 -lt $z0) {throw "Premature descent: $line"}
        }
        if (!$firstXY -or ($mode -eq 'shortY' -and !$moves[0].Contains('起点移动')) -or
            ($mode -eq 'home' -and !$moves[0].Contains('抬笔到横移高度'))) {throw 'Unexpected approach'}
        if (!$data -or ($data | Where-Object { $_.source -ne 'demo' -or $_.mode -ne 'D' })) { throw 'Invalid simulation trace' }
        if ($model -eq 'full') {
            if ($proc.ExitCode -ne 0 -or ($log | Select-String 'maxAbsDZ=').Count -ne 21 -or
                ($log | Select-String '完成抬笔 完成').Count -ne 13 -or ($log | Select-String '段 落笔 完成').Count -ne 13 -or
                ($log | Select-String '起点移动 完成').Count -ne 13) { throw "Incomplete simulation $mode" }
        } else {
            $trips=@($data | Where-Object phase -eq 'trip')
            if ($proc.ExitCode -ne 5 -or $trips.Count -ne 1 -or $trips[0].stroke -ne '1' -or [double]$trips[0].dZ_mm -ge -0.5 -or
                $data[-1].phase -ne 'after_stop' -or ($log | Select-String '完成抬笔|尝试抬笔')) { throw "Unexpected simulated stop $mode" }
        }
        Write-Output "$model $mode $($log[-1])"
    }
}
} finally {
    Pop-Location
}
