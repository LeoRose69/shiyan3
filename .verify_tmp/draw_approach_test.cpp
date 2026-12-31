// 离线测试。仅使用 Windows 模拟桩，无 HTTP 或真实驱动。
#if !defined(_WIN32) || !defined(S5_LOCAL_DEMO)
#error Only for the PC simulator
#endif
#include "s5_pc_drawing.inc"
#include <cassert>
int main() {
    g_demo_mode.store(true);
    g_general_6s = new General_6S();
    setup_robot_params();
    double home[6]={0,0,90,0,-90,0};
    int inc[6];
    for(int j=0;j<6;++j) g_general_6s->angleToInc(home[j],inc[j],j);
    g_general_6s->set_act_inc(inc);
    MotionCmd cmd;
    cmd.lift_m=.010; cmd.pen_down_z_m=.288; cmd.press_m=0;
    DrawStrokePath stroke;
    stroke.pts={{.494,.191},{.494,.192}};
    g_draw_path.push_back(stroke);
    publishStatus(false);
    assert(!executeDraw(cmd) && !NeedPowerOn.load());
    PowerStatus.store(true);
    publishStatus(false);
    double p[3],r[3];
    getSnapshotPose(p,r);
    assert(drawPosition(p));
    g_robot_status.sample_us=steadyUs()-101000;
    assert(!drawPosition(p) && !waitDrawArrival(p));
    publishStatus(false);
    g_robot_status.is_demo=false;
    assert(!drawPosition(p));
    publishStatus(false);
    assert(!moveToDrawPoint(DrawMove::Lower,p[0]+.001,p[1],p[2]-.01,10,"off target"));
    assert(!moveToDrawPoint(DrawMove::Travel,p[0]+.001,p[1],p[2]+.001,10,"too low"));
    assert(!g_sample_counter.load() && g_pending_traj.empty());
    // 验证已在正上方时跳过零长度 MoveL，并且仍然检查新的静止反馈。
    thread rt(cyclic_task); rt.detach();
    assert(moveToDrawPoint(DrawMove::Travel,p[0],p[1],p[2],10,"zero travel"));
    assert(moveToDrawPoint(DrawMove::Raise,p[0],p[1],p[2],10,"zero raise"));
    assert(!g_sample_counter.load() && g_pending_traj.empty());
    thread stop([]{ usleep(20000); cancelPendingMotion(); });
    assert(!waitDrawArrival(p));
    stop.join();
    assert(!moveToDrawPoint(DrawMove::Lower,p[0],p[1],p[2]-.01,10,"cancelled"));
    assert(!NeedPowerOn.load() && !g_sample_counter.load() && g_pending_traj.empty());
    cout<<"PASS unpowered, stale, bus, XY, Z, zero travel, zero raise, STOP"<<endl;
    std::_Exit(0);
}
