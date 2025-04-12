clc
clear
syms thetawl(t) thetawr(t) s(t) sb(t) thetal(t) thetar(t) phi(t) psi(t) %广义坐标
syms thetawl_dot(t) thetawr_dot(t) s_dot(t) sb_dot(t) thetal_dot(t) thetar_dot(t) phi_dot(t) psi_dot(t) %广义速度
syms thetawl_ddot thetawr_ddot s_ddot sb_ddot thetal_ddot thetar_ddot phi_ddot psi_ddot
syms mb mw ml Jz Jl Jb Jw%车体 车轮 腿质量 机器人z轴转动惯量 腿绕转轴转动惯量 车体俯仰转动惯量 轮转动惯量
syms Rl Rw %驱动轮距离/2 车轮半径
syms ll lr llw lrw llb lrb lb %腿长 驱动轮到腿质心距离 腿质心到摆杆距离 车体质心到摆杆转轴距离
syms Twl Twr Tpl Tpr
syms g
%速度
v_legxl=thetawl_dot*Rw+llw*thetal_dot*cos(thetal);
v_legxr=thetawr_dot*Rw+lrw*thetar_dot*cos(thetar);
v_legyl=llw*sin(thetal)*thetal_dot;
v_legyr=lrw*sin(thetar)*thetar_dot;
v_bxl=thetawl_dot*Rw+ll*thetal_dot*cos(thetal);
v_bxr=thetawr_dot*Rw+lr*thetar_dot*cos(thetar);
yaw_dot=(v_bxr-v_bxl)/(2*Rl);
v_bodyx=0.5*(v_bxl+v_bxr)-lb*psi_dot*cos(psi);
v_bodyy=0.5*(-sin(thetal)*thetal_dot-sin(thetar)*thetar_dot)*ll;
%广义力
Q_thetal=-Tpl+Twl;
Q_thetar=-Tpr+Twr;
Q_psi=Tpl+Tpr;
Q_thetawl=-Twl;
Q_thetawr=-Twr;
%系统动能
Tw=0.5*mw*(thetawl_dot*Rw)^2+0.5*mw*(thetawr_dot*Rw)^2+0.5*Jw*(thetawl_dot^2+thetawr_dot^2);
Tll=0.5*Jl*thetal_dot^2+0.5*ml*(v_legxl^2+v_legyl^2);
Tlr=0.5*Jl*thetar_dot^2+0.5*ml*(v_legxr^2+v_legyr^2);
Tl=Tll+Tlr;
Tb=0.5*Jb*psi_dot^2+0.5*mb*(v_bodyx^2+v_bodyy^2);
Tz=0.5*Jz*yaw_dot^2;
T=Tw+Tl+Tb+Tz;
%系统势能
Vl=ml*g*llw*cos(thetal)+ml*g*lrw*cos(thetar);
Vb=mb*g*(0.5*(ll*cos(thetal)+lr*cos(thetar))+lb*cos(psi));
V=Vl+Vb;
%拉格朗日量
L=T-V;
eq1=diff(diff(L,thetawl_dot),t)-diff(L,thetawl)==Q_thetawl;
eq2=diff(diff(L,thetawr_dot),t)-diff(L,thetawr)==Q_thetawr;
eq3=diff(diff(L,thetal_dot),t)-diff(L,thetal)==Q_thetal;
eq4=diff(diff(L,thetar_dot),t)-diff(L,thetar)==Q_thetar;
eq5=diff(diff(L,psi_dot),t)-diff(L,psi)==Q_psi;
eq6=subs(eq1,{diff(thetawl(t),t),diff(thetawl_dot(t),t),diff(thetawr(t),t),diff(thetawr_dot(t),t),diff(psi(t),t),diff(psi_dot(t),t),diff(thetal_dot(t), t),diff(thetar_dot(t), t),diff(thetal(t), t),diff(thetar(t),t)},{thetawl_dot,thetawl_ddot,thetawr_dot,thetawr_ddot,psi_dot,psi_ddot,thetal_ddot,thetar_ddot,thetal_dot,thetar_dot});
eq7=subs(eq2,{diff(thetawl(t),t),diff(thetawl_dot(t),t),diff(thetawr(t),t),diff(thetawr_dot(t),t),diff(psi(t),t),diff(psi_dot(t),t),diff(thetal_dot(t), t),diff(thetar_dot(t), t),diff(thetal(t), t),diff(thetar(t),t)},{thetawl_dot,thetawl_ddot,thetawr_dot,thetawr_ddot,psi_dot,psi_ddot,thetal_ddot,thetar_ddot,thetal_dot,thetar_dot});
eq8=subs(eq3,{diff(thetawl(t),t),diff(thetawl_dot(t),t),diff(thetawr(t),t),diff(thetawr_dot(t),t),diff(psi(t),t),diff(psi_dot(t),t),diff(thetal_dot(t), t),diff(thetar_dot(t), t),diff(thetal(t), t),diff(thetar(t),t)},{thetawl_dot,thetawl_ddot,thetawr_dot,thetawr_ddot,psi_dot,psi_ddot,thetal_ddot,thetar_ddot,thetal_dot,thetar_dot});
eq9=subs(eq4,{diff(thetawl(t),t),diff(thetawl_dot(t),t),diff(thetawr(t),t),diff(thetawr_dot(t),t),diff(psi(t),t),diff(psi_dot(t),t),diff(thetal_dot(t), t),diff(thetar_dot(t), t),diff(thetal(t), t),diff(thetar(t),t)},{thetawl_dot,thetawl_ddot,thetawr_dot,thetawr_ddot,psi_dot,psi_ddot,thetal_ddot,thetar_ddot,thetal_dot,thetar_dot});
eq10=subs(eq5,{diff(thetawl(t),t),diff(thetawl_dot(t),t),diff(thetawr(t),t),diff(thetawr_dot(t),t),diff(psi(t),t),diff(psi_dot(t),t),diff(thetal_dot(t), t),diff(thetar_dot(t), t),diff(thetal(t), t),diff(thetar(t),t)},{thetawl_dot,thetawl_ddot,thetawr_dot,thetawr_ddot,psi_dot,psi_ddot,thetal_ddot,thetar_ddot,thetal_dot,thetar_dot});
eqns=[eq6,eq7,eq8,eq9,eq10];
vars=[thetawl_ddot,thetal_ddot,thetar_ddot,thetawr_ddot,psi_ddot];
[thetawl_ddot,thetal_ddot,thetar_ddot,thetawr_ddot,psi_ddot]=solve(eqns,vars)