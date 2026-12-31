"""PC-only comparison of WTX geometry, the original 05c22a3 residual loop and current commands.
Only numeric planning, kinematics and mocks are used. No server, fieldbus or robot runtime.
"""
import csv
import difflib
import hashlib
import io
from pathlib import Path
import subprocess
import uuid
from contextlib import contextmanager

ROOT = Path(__file__).resolve().parents[1]
WTX = ROOT / 'demo_presented_by_teacher/wtx-demo-robot-arm-control-system-main/robot-arm-control-system-main'
DATA = ROOT / 'assets/diagnostics/20261231'
NODE = r"""
const assert=require('assert'), fs=require('fs'), vm=require('vm');
const stubs={fs:{},path:{},mathjs:{},winston:{createLogger:()=>({info(){}}),
    format:{simple(){}},transports:{File:class {}}}};
function offline(name){
    const module={exports:{}};
    const source=fs.readFileSync('backend/controllers/'+name+'.js','utf8');
    vm.runInNewContext(source,{module,require(id){assert(Object.hasOwn(stubs,id));return stubs[id]}},
                      {timeout:1000});
    return new module.exports();
}
(async()=>{
    const engine=offline('HandwritingEngine'), planner=offline('MotionPlanner');
    const line=engine.generateTrajectory('I',{fontSize:24.196});
    assert(line.length>=3 && !line[0].penUp && !line[1].penUp);
    assert(line[0].z===0 && line[1].z===0);
    const dx=line[1].x-line[0].x,dy=line[1].y-line[0].y;
    assert(dx===0 && Math.abs(dy+24.196)<1e-9);
    let moves=0;
    await assert.rejects(planner.executeTrajectory({async moveJoints(){moves++}},line),
                         /Cartesian handwriting execution is not implemented/);
    assert.strictEqual(moves,0);
    console.log(dx,dy,line[1].z-line[0].z,line[1].speed,moves);
})().catch(e=>{console.error(e);process.exitCode=1});
"""


def planning(s):
    a = s.index('struct DrawIkPoint {')
    b = s.index('\n}', s.index('static bool buildDrawStrokeTraj', a)) + 2
    return s[a:b]


def verify_release(current):
    """Recover only the local-demo and HTTP changes from the newer PC tree.
    Validate the whole file against the actual IPC deployment manifest before using it.
    """
    before = subprocess.check_output(['git','show','00116da:web_control.cpp'],cwd=ROOT)
    a=before.decode('utf-8').splitlines(True)
    b=current.splitlines(True)
    pieces=[]
    for kind,i,j,m,n in difflib.SequenceMatcher(None,a,b,autojunk=False).get_opcodes():
        use_pc = kind!='equal' and (i+1 in (11,2450,2487) or i+1>=3014)
        pieces.extend(b[m:n] if use_pc else a[i:j])
    deployed=''.join(pieces)
    h=hashlib.sha256(deployed.encode('utf-8')).hexdigest()
    assert h=='55992e659a5d7d08c663650d1afb7c10132bebb22ef5d4cfb300d6d988613fca', (
        'Use the 2026-12-31 13:17 PC source to reconstruct the archived release')
    def stream(s):
        start=s.index('static bool streamDrawStroke(')
        return s[start:s.index('\n}',start)+2]
    assert stream(deployed)==stream(current) and planning(deployed)==planning(current)
    print('PASS: 12:29 release hash, planner and streaming loop',h)


@contextmanager
def scratch():
    # Use an ordinary project subdirectory to inherit the Windows workspace ACL.
    folder = ROOT/'.verify_tmp'/('s5-compare-'+uuid.uuid4().hex)
    folder.mkdir()
    try:
        yield folder
    finally:
        for item in ['old_loop.inc','draw_plan.inc','compare.exe','curve.csv']:
            (folder/item).unlink(missing_ok=True)
        folder.rmdir()


def keep(name, text):
    dest=DATA/name
    if dest.exists():
        assert dest.read_text(encoding='utf-8')==text, 'Existing report differs, inspect before replacing'
    else:
        with dest.open('x',encoding='utf-8',newline='\n') as f:
            f.write(text)


def main():
    values = subprocess.check_output(['node', '-e', NODE], cwd=WTX, text=True)
    dx, dy, dz, speed, moves = map(float,values.split())
    assert speed == 20 and dx == dz == moves == 0
    with (ROOT/'.verify_tmp/ipc_path_20261231.csv').open(encoding='utf-8-sig') as f:
        first = [r for r in csv.DictReader(f) if r['stroke']=='1' and r['action']!='up']
    x, y = float(first[0]['x_mm']), float(first[0]['y_mm'])
    assert all(float(r['x_mm'])==x for r in first)
    assert abs(y+dy-float(first[-1]['y_mm']))<1e-8
    print('WTX I: delta (mm), speed, mock motion calls:', values.strip())
    old = subprocess.check_output(['git','show','05c22a3:web_control.cpp'],cwd=ROOT)
    assert hashlib.sha256(old).hexdigest()=='255ba34f16cda6778959ad3afa84202e55be340974e781cc58a038c6ddeb4ffb'
    old = old.decode('utf-8')
    current = (ROOT/'web_control.cpp').read_text(encoding='utf-8')
    verify_release(current)
    assert planning(old)==planning(current)
    assert 'nom[(enqueued + k) * 6 + j] + corr[j]' not in current
    assert 'enqueueTraj(deque<double>(traj.begin()+6*sent,traj.begin()+6*next))' in current
    # Extract the unmodified 100 ms loop. Never compile the historical program entry point.
    a = old.index('const size_t CHUNK = 100;')
    b = old.index('if (!chunkOk) { ok = false;',a)
    loop = old[a:b]
    assert 'corrDes[j] = desired;' in loop and 'enqueueTraj(chunk);' in loop
    with scratch() as folder:
        (folder/'old_loop.inc').write_text(loop,encoding='utf-8')
        (folder/'draw_plan.inc').write_text(planning(current),encoding='utf-8')
        exe=folder/'compare.exe'
        subprocess.run(['clang++','-std=c++11','-O1','-static','-I.','-I'+str(folder),
                        '.verify_tmp/compare_wtx_trace.cpp','general_6s_new.cpp','axis.cpp',
                        '-o',str(exe)],cwd=ROOT,check=True)
        out=subprocess.check_output([str(exe),str(x),str(y),str(dy),str(speed)],cwd=folder,text=True)
        curve=(folder/'curve.csv').read_text(encoding='utf-8')
    records=list(csv.DictReader(io.StringIO(out)))
    assert len(records)==60
    for r in records:
        if r['method']=='current':
            assert abs(float(r['zcmd_peak_mm']))<0.01
        assert r['old_abort']=='0'
    for direction,sign in (('+Y',1),('-Y',-1)):
        for r in records:
            if r['line']!='long' or r['direction']!=direction or r['method']!='05c22a3':
                continue
            end = sign * float(r['zcmd_end_mm'])
            if r['j2_lag_ms']=='25': assert end>5
            if r['j3_lag_ms']=='25': assert end< -5
            if r['j2_lag_ms']==r['j3_lag_ms']: assert abs(end)<.02
    keep('wtx-comparison.csv',out)
    keep('wtx-long-simulation.csv',curve)
    print('PASS: 60 offline comparisons and long-line traces')


if __name__=='__main__':
    main()
