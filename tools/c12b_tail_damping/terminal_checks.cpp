#include "terminal_damping.h"
#include <iostream>
#include <stdexcept>
using namespace microi_mpc;
void require(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
int main()
{
    try
    {
        robot_model::JointLimit limits;limits.dof=6;
        for(int j=0;j<6;++j){limits.position_min[j]=-10;limits.position_max[j]=10;}
        JointPosition q{},v{},a{},goal{};goal[0]=1;
        cbf::CbfRow wall;wall.grad[0]=-.1;wall.h=0;wall.active=true;
        experiment::TerminalDamping s;experiment::TerminalDampingObservation o;
        for(int i=0;i<100;++i)o=s.update(q,v,a,goal,0,.01,{wall},limits);
        require(o.weight==0,"safe endpoint acquired damping");
        v[0]=.2;
        for(int i=0;i<100;++i)o=s.update(q,v,a,goal,0,-.01,{wall},limits);
        require(o.weight==0,"moving approach acquired terminal damping");
        v[0]=0;goal[1]=1;
        for(int i=0;i<100;++i)o=s.update(q,v,a,goal,0,-.01,{wall},limits);
        require(o.weight==0 && o.projected_ratio>.49,"available tangent progress was suppressed");
        s.reset();goal[1]=0;v[0]=-.00625;
        for(int i=0;i<100;++i)
        {
            q[0]=-.0001*i;wall.h=.00001*i;
            o=s.update(q,v,a,goal,wall.h,-.01,{wall},limits);
        }
        require(o.weight==0,"moving away with growing error was classified as terminal");
        q={};v={};wall.h=0;
        s.reset();goal[1]=0;
        for(int i=0;i<41;++i)o=s.update(q,v,a,goal,0,-.01,{wall},limits);
        require(o.weight==0,"insufficient sustained evidence latched");
        o=s.update(q,v,a,goal,0,-.01,{wall},limits);
        require(o.weight>0 && o.weight<.0003,"terminal ramp failed");
        for(int i=0;i<16;++i)o=s.update(q,v,a,goal,0,-.01,{wall},limits);
        require(o.weight==.0003 && o.latched,"terminal damping did not persist");
        s.reset();goal={};goal[0]=4;goal[1]=1;
        for(int i=0;i<80;++i)o=s.update(q,v,a,goal,0,-.01,{wall},limits);
        require(o.latched,"new test target failed to enter local terminal mode");
        v[1]=.0625;
        for(int i=1;i<=60;++i)
        {
            q[1]=.001*i;wall.h=0;
            o=s.update(q,v,a,goal,wall.h,-.01,{wall},limits);
        }
        require(o.weight==0 && !o.latched && o.release_count==1,"renewed motion failed to release damping");
        q={};v={};wall.h=0;
        for(int i=0;i<80;++i)o=s.update(q,v,a,goal,0,-.01,{wall},limits);
        require(o.weight==.0003 && o.latched && o.release_count==1,"terminal cost did not rearm after renewed motion");
        v[1]=.0625;
        for(int i=1;i<=60;++i){q[1]=.001*i;o=s.update(q,v,a,goal,0,-.01,{wall},limits);}
        require(o.latched && o.release_count==1,"regaining previously lost progress caused a repeated release loop");
        s.reset();q={};v={};a={};wall.h=0;
        for(int i=0;i<80;++i)
        {
            const double sign=i%2?1.:-1.;q[0]=sign*.00005;v[0]=sign*.004;a[0]=sign*.55;
            wall.h=-.1*q[0];o=s.update(q,v,a,goal,wall.h,-.01,{wall},limits);
        }
        require(o.weight==.0003 && o.latched,"small position oscillation incorrectly required low acceleration before damping");
        q={};v={};a={};wall.h=0;
        s.reset();o=s.update(q,v,a,goal,0,-.01,{wall},limits);
        require(o.weight==0 && !o.latched,"new goal inherited old terminal latch");
        std::cout<<"Safe endpoint, moving approach, tangent progress, dwell/ramp, progress release/rearm and reset checks passed\n";
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
