syms theta_wl theta_wr  %驱动轮转角
syms theta_wl_dot theta_wr_dot %驱动轮转角一阶导数
syms theta_wl_ddot theta_wr_ddot %驱动轮转角二阶导数
syms theta_ll theta_lr  %腿倾斜角
syms theta_ll_dot theta_lr_dot  %腿倾斜角一阶导数
syms theta_ll_ddot theta_lr_ddot  %腿倾斜角二阶导数
syms theta_b %机体倾斜角
syms theta_b_ddot %机体倾斜角二阶导数
syms phi phi_dot phi_ddot %偏航角
syms Rw %驱动轮半径
syms Rl %驱动轮轮距
syms Mw %驱动轮质量
syms Mb %机体质量
syms Ml %腿部质量
syms Ll Lr %腿长
syms Lbl Lbr %机体质心到腿部质心距离
syms Lwl Lwr %驱动轮到腿部质心距离
syms Lc %机体质心到腿部关节距离
syms Iw %驱动轮转动惯量
syms Ill Ilr %腿部转动惯量
syms Ib %机体转动惯量
syms Iz %机器人z轴转动惯量
syms Twl Twr %驱动轮转矩
syms Tbl Tbr %腿部转矩
syms g %重力加速度
syms s s_dot s_ddot %水平方向移动距离
syms hb hd_dot hb_ddot %机体竖直方向移动距离
syms sll sll_dot sll_ddot slr slr_dot slr_ddot  %腿部质心水平水平方向移动距离
syms hlr hll hll_dot hll_ddot hlr_dot hlr_ddot%腿部质心竖直方向移动距离
syms sb sb_dot sb_ddot%机体质心水平方向移动距离
syms fl fr %地面对驱动轮摩擦力
syms Fwsl Fwsr %驱动轮对腿水平方向作用力
syms Fwhl Fwhr %驱动轮对腿竖直方向作用力
syms Fbsl Fbsr %腿对机体水平方向作用力
syms Fbhl Fbhr %腿对机体竖直方向作用力
syms theta_wl_ddot_1 theta_wr_ddot_1 theta_ll_ddot_1 theta_lr_ddot_1 theta_b_ddot_1
%运动学方程
s=0.5*Rw*(theta_wl+theta_wr);  %2.1
hb=0.5*(Ll*cos(theta_ll)+Lr*cos(theta_lr)); %2.2
sll=Rw*theta_wl+Lwl*sin(theta_ll); %2.3
slr=Rw*theta_wr+Lwr*sin(theta_lr);
hll=hb-Lbl*cos(theta_ll); %2.4
hlr=hb-Lbr*cos(theta_lr);
phi=0.5*Rw/Rl*(-theta_wl+theta_wr)-0.5*Ll/Rl*sin(theta_ll)+0.5*Lr/Rl*sin(theta_lr); %2.7
sb=0.5*Rw*(theta_wl+theta_wr)+0.5*Ll*sin(theta_ll)+0.5*Lr*sin(theta_lr); %2.8
%求导
s_dot=0.5*Rw*(theta_wl_dot+theta_wr_dot);
s_ddot=0.5*Rw*(theta_wl_ddot+theta_wr_ddot);

phi_dot=0.5*Rw/Rl*(-theta_wl_dot+theta_wr_dot)-0.5*Ll/Rl*cos(theta_ll)*theta_ll_dot+0.5*Lr/Rl*cos(theta_lr)*theta_lr_dot;
phi_ddot=0.5*Rw/Rl*(-theta_wl_ddot+theta_wr_ddot)-0.5*Ll/Rl*cos(theta_ll)*theta_ll_ddot+0.5*Lr/Rl*cos(theta_lr)*theta_lr_ddot+0.5*Ll/Rl*sin(theta_ll)*theta_ll_dot*theta_ll_dot-0.5*Lr/Rl*sin(theta_lr)*theta_lr_dot*theta_lr_dot;

sb_dot=0.5*Rw*(theta_wl_dot+theta_wr_dot)+0.5*Ll*cos(theta_ll)*theta_ll_dot+0.5*Lr*cos(theta_lr)*theta_lr_dot;
sb_ddot=0.5*Rw*(theta_wl_ddot+theta_wr_ddot)+0.5*Ll*cos(theta_ll)*theta_ll_ddot+0.5*Lr*cos(theta_lr)*theta_lr_ddot-0.5*Ll*sin(theta_ll)*theta_ll_dot*theta_ll_dot-0.5*Lr*sin(theta_lr)*theta_lr_dot*theta_lr_dot;

hb_dot=-0.5*(Ll*sin(theta_ll)*theta_ll_dot+Lr*sin(theta_lr)*theta_lr_dot);
hb_ddot=-0.5*Ll*sin(theta_ll)*theta_ll_ddot-0.5*Lr*sin(theta_lr)*theta_lr_ddot-0.5*Ll*sin(theta_ll)*theta_ll_dot*theta_ll_dot-0.5*Lr*sin(theta_lr)*theta_lr_dot*theta_lr_dot;

sll_dot=Rw*theta_wl_dot+Lwl*cos(theta_ll)*theta_ll_dot;
slr_dot=Rw*theta_wr_dot+Lwr*cos(theta_lr)*theta_lr_dot;
sll_ddot=Rw*theta_wl_ddot+Lwl*cos(theta_ll)*theta_ll_ddot-Lwl*sin(theta_ll)*theta_ll_dot*theta_ll_dot;
slr_ddot=Rw*theta_wr_ddot+Lwr*cos(theta_lr)*theta_lr_ddot-Lwr*sin(theta_lr)*theta_lr_dot*theta_lr_dot;

hll_dot=hb_dot+Lbl*sin(theta_ll)*theta_ll_dot;
hlr_dot=hb_dot+Lbr*sin(theta_lr)*theta_lr_dot;
hll_ddot=hb_ddot+Lbl*sin(theta_ll)*theta_ll_ddot+Lbl*cos(theta_ll)*theta_ll_dot*theta_ll_dot;
hlr_ddot=hb_ddot+Lbr*sin(theta_lr)*theta_lr_ddot+Lbr*cos(theta_lr)*theta_lr_dot*theta_lr_dot;

%动力学约束方程
eq6=Fwsl==Fbsl+Ml*sll_ddot;
eq7=Fbsr==Fwsr-Ml*slr_ddot;
eq8=fl==Mw*Rw*theta_wl_ddot+Fwsl;
eq9=fr==phi_ddot/Rl*Iz+fl;
eq10=Fwsr==Mw*Rw*theta_wr_ddot-fr;
eq11=Fbsl==Mb*sb_ddot-Fbsr;
eq12=Fbhl==Mb*hb_ddot-Fbhr+Mb*g;
eq13=Fbhr==Ml*hll_ddot-Ml*hlr_ddot+Fbhl;
eq14=Fwhl==Ml*hll_ddot+Fbhl+Ml*g;
eq15=Fwhr==Ml*hlr_ddot+Fbhr+Ml*g;

eq1=Iw*theta_wl_ddot==Twl-fl*Rw;
eq2=Iw*theta_wr_ddot==Twr-fr*Rw;
eq3=Ill*theta_ll_ddot==(Fwhl*Lwl+Fbhl*Lbl)*sin(theta_ll)-(Fwsl*Lwl+Fbsl*Lbl)*cos(theta_ll)-Twl+Tbl;
eq4=Ilr*theta_lr_ddot==(Fwhr*Lwr+Fbhr*Lbr)*sin(theta_lr)-(Fwsr*Lwr+Fbsr*Lbr)*cos(theta_lr)-Twr+Tbr;
eq5=Ib*theta_b_ddot==-(Tbl+Tbr)-(Fbsl+Fbsr)*Lc*cos(theta_b)+(Fbhl+Fbhr)*Lc*sin(theta_b);
[fl,fr,Fwsl,Fwsr,Fwhl,Fwhr,Fbsl,Fbsr,Fbhl,Fbhr,theta_wl_ddot,theta_wr_ddot,theta_ll_ddot,theta_lr_ddot,theta_b_ddot]=solve([eq1,eq2,eq3,eq4,eq5,eq6,eq7,eq8,eq9,eq10,eq11,eq12,eq13,eq14,eq15],[fl,fr,Fwsl,Fwsr,Fwhl,Fwhr,Fbsl,Fbsr,Fbhl,Fbhr,theta_wl_ddot,theta_wr_ddot,theta_ll_ddot,theta_lr_ddot,theta_b_ddot]);

% eqA=(Iw*Ll/Rw+Mw*Rw*Ll+Ml*Rw*Lbl)*theta_wl_ddot_1+(Ml*Lwl*Lbl-Ill)*theta_ll_ddot_1+(Ml*Lwl+0.5*Mb*Ll)*g*theta_ll+Tbl-Twl*(1+Ll/Rw)==0;
% eqB=(Iw*Lr/Rw+Mw*Rw*Lr+Ml*Rw*Lbr)*theta_wr_ddot_1+(Ml*Lwr*Lbr-Ilr)*theta_lr_ddot_1+(Ml*Lwr+0.5*Mb*Lr)*g*theta_lr+Tbr-Twr*(1+Lr/Rw)==0;
% eqC=-(Mw*Rw*Rw+Iw+Ml*Rw*Rw+0.5*Mb*Rw*Rw)*theta_wl_ddot_1-(Mw*Rw*Rw+Iw+Ml*Rw*Rw+0.5*Mb*Rw*Rw)*theta_wr_ddot_1-(Ml*Rw*Lwl+0.5*Mb*Rw*Ll)*theta_ll_ddot_1-(Ml*Rw*Lwr+0.5*Mb*Rw*Lr)*theta_lr_ddot_1+Twl+Twr ==0;
% eqD=(Mw*Rw*Lc+Iw*Lc/Rw+Ml*Rw*Lc)*theta_wl_ddot_1+(Mw*Rw*Lc+Iw*Lc/Rw+Ml*Rw*Lc)*theta_wr_ddot_1+Ml*Lwl*Lc*theta_ll_ddot_1+Ml*Lwr*Lc*theta_lr_ddot_1-Ib*theta_b_ddot_1+Mb*g*Lc*theta_b-(Twl+Twr)*Lc/Rw-(Tbl+Tbr)==0;
% eqE=(0.5*Iz*Rw/Rl+Iw*Rl/Rw)*theta_wl_ddot_1-(0.5*Iz*Rw/Rl+Iw*Rl/Rw)*theta_wr_ddot_1+0.5*Iz*Ll/Rl*theta_ll_ddot_1-0.5*Iz*Lr/Rl*theta_lr_ddot_1-Twl*Rl/Rw+Twr*Rl/Rw==0;
% [theta_wl_ddot_1,theta_wr_ddot_1,theta_ll_ddot_1,theta_lr_ddot_1,theta_b_ddot_1]=solve([eqA,eqB,eqC,eqD,eqE],[theta_wl_ddot_1,theta_wr_ddot_1,theta_ll_ddot_1,theta_lr_ddot_1,theta_b_ddot_1]);

A25=0.5*Rw*(diff(theta_wl_ddot,theta_ll)+diff(theta_wr_ddot,theta_ll));
A27=0.5*Rw*(diff(theta_wl_ddot,theta_lr)+diff(theta_wr_ddot,theta_lr));
A29=0.5*Rw*(diff(theta_wl_ddot,theta_b)+diff(theta_wr_ddot,theta_b));

A45=0.5*Rw/Rl*(-diff(theta_wl_ddot,theta_ll)+diff(theta_wr_ddot,theta_ll))-0.5*Ll/Rl*diff(theta_ll_ddot,theta_ll)+0.5*Lr/Rl*diff(theta_lr_ddot,theta_ll);
A47=0.5*Rw/Rl*(-diff(theta_wl_ddot,theta_lr)+diff(theta_wr_ddot,theta_lr))-0.5*Ll/Rl*diff(theta_ll_ddot,theta_lr)+0.5*Lr/Rl*diff(theta_lr_ddot,theta_lr);
A49=0.5*Rw/Rl*(-diff(theta_wl_ddot,theta_b)+diff(theta_wr_ddot,theta_b))-0.5*Ll/Rl*diff(theta_ll_ddot,theta_b)+0.5*Lr/Rl*diff(theta_lr_ddot,theta_b);

A65=collect(diff(theta_ll_ddot,theta_ll));
A67=collect(diff(theta_ll_ddot,theta_lr));
A69=collect(diff(theta_ll_ddot,theta_b));

A85=collect(diff(theta_lr_ddot,theta_ll));
A87=collect(diff(theta_lr_ddot,theta_lr));
A89=collect(diff(theta_lr_ddot,theta_b));

A105=collect(diff(theta_b_ddot,theta_ll));
A107=collect(diff(theta_b_ddot,theta_lr));
A109=collect(diff(theta_b_ddot,theta_b));

B21=0.5*Rw*(diff(theta_wl_ddot,Twl)+diff(theta_wr_ddot,Twl));
B22=0.5*Rw*(diff(theta_wl_ddot,Twr)+diff(theta_wr_ddot,Twr));
B23=0.5*Rw*(diff(theta_wl_ddot,Tbl)+diff(theta_wr_ddot,Tbl));
B24=0.5*Rw*(diff(theta_wl_ddot,Tbr)+diff(theta_wr_ddot,Tbr));

B41=0.5*Rw/Rl*(-diff(theta_wl_ddot,Twl)+diff(theta_wr_ddot,Twl))-0.5*Ll/Rl*diff(theta_ll_ddot,Twl)+0.5*Lr/Rl*diff(theta_lr_ddot,Twl);
B42=0.5*Rw/Rl*(-diff(theta_wl_ddot,Twr)+diff(theta_wr_ddot,Twr))-0.5*Ll/Rl*diff(theta_ll_ddot,Twr)+0.5*Lr/Rl*diff(theta_lr_ddot,Twr);
B43=0.5*Rw/Rl*(-diff(theta_wl_ddot,Tbl)+diff(theta_wr_ddot,Tbl))-0.5*Ll/Rl*diff(theta_ll_ddot,Tbl)+0.5*Lr/Rl*diff(theta_lr_ddot,Tbl);
B44=0.5*Rw/Rl*(-diff(theta_wl_ddot,Tbr)+diff(theta_wr_ddot,Tbr))-0.5*Ll/Rl*diff(theta_ll_ddot,Tbr)+0.5*Lr/Rl*diff(theta_lr_ddot,Tbr);

B61=collect(diff(theta_ll_ddot,Twl));
B62=collect(diff(theta_ll_ddot,Twr));
B63=collect(diff(theta_ll_ddot,Tbl));
B64=collect(diff(theta_ll_ddot,Tbr));

B81=collect(diff(theta_lr_ddot,Twl));
B82=collect(diff(theta_lr_ddot,Twr));
B83=collect(diff(theta_lr_ddot,Tbl));
B84=collect(diff(theta_lr_ddot,Tbr));

B101=collect(diff(theta_b_ddot,Twl));
B102=collect(diff(theta_b_ddot,Twr));
B103=collect(diff(theta_b_ddot,Tbl));
B104=collect(diff(theta_b_ddot,Tbr));
