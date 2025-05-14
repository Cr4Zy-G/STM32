load("wheelleg.mat");
sb_ddot = 0.5*( thetawl_ddot*Rw + thetawr_ddot*Rw + ll*(-sin(thetal) * thetal_dot^2 + cos(thetal) * thetal_ddot) + lr*(-sin(thetar) * thetar_dot^2 + cos(thetar) * thetar_ddot));
phi_ddot = (-thetawl_ddot*Rw + thetawr_ddot*Rw -ll*(-sin(thetal) * thetal_dot^2 + cos(thetal) * thetal_ddot) +lr*(-sin(thetar) * thetar_dot^2 + cos(thetar) * thetar_ddot))/2/Rl;

% x_dot=[sb_dot;sb_ddot;phi_dot;phi_ddot;psi_dot;psi_ddot;thetal_dot;thetal_ddot;thetar_dot;thetar_ddot];
x_dot=[sb_dot;sb_ddot;phi_dot;phi_ddot;psi_dot;psi_ddot;thetal_dot;thetal_ddot;thetar_dot;thetar_ddot];
para={16.768,0.584,1.197,0.6441414,0.122068511,0.325872468,0.2175,0.060,0.2,0.2,0.079,0.079,0.121,0.121,0.165,9.8,0.00065736};
%para={14.286,0.600,1.849,0.3951302,0.122068511,0.330229263,0.25,0.075,0.2,0.2,0.151,0.151,0.199,0.199,0.02,9.8,0.0021408};
% para={16.768,0.215,1.59,0.6441414,0.0645659,0.325872468,0.2175,0.060,0.2,0.2,0.079,0.079,0.121,0.121,0.165,9.8,0.003259/2};

x_dot=subs(x_dot,{mb,mw,ml,Jz,Jl,Jb,Rl,Rw,ll,lr,llw,lrw,llb,lrb,lb,g,Jw},para);
A1=diff(x_dot,sb);
A2=diff(x_dot,sb_dot);
A3=diff(x_dot,phi);
A4=diff(x_dot,phi_dot);
A5=diff(x_dot,psi);
A6=diff(x_dot,psi_dot);
A7=diff(x_dot,thetal);
A8=diff(x_dot,thetal_dot);
A9=diff(x_dot,thetar);
A10=diff(x_dot,thetar_dot);

B1=diff(x_dot,Twl);
B2=diff(x_dot,Twr);
B3=diff(x_dot,Tpl);
B4=diff(x_dot,Tpr);

A1 = subs(A1,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A2 = subs(A2,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A3 = subs(A3,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A4 = subs(A4,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A5 = subs(A5,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A6 = subs(A6,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A7 = subs(A7,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A8 = subs(A8,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A9 = subs(A9,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
A10 = subs(A10,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});

B1 = subs(B1,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
B2 = subs(B2,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
B3 = subs(B3,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});
B4 = subs(B4,{psi,psi_dot,thetal,thetal_dot,thetar,thetar_dot},{0,0,0,0,0,0});

A1 = simplify(collect(A1));
A2 = simplify(collect(A2));
A3 = simplify(collect(A3));
A4 = simplify(collect(A4));
A5 = simplify(collect(A5));
A6 = simplify(collect(A6));
A7 = simplify(collect(A7));
A8 = simplify(collect(A8));
A9 = simplify(collect(A9));
A10 = simplify(collect(A10));

B1 = simplify(collect(B1));
B2 = simplify(collect(B2));
B3 = simplify(collect(B3));
B4 = simplify(collect(B4));

A = zeros(10,10);
A(1:end,1) = A1;
A(1:end,2) = A2;
A(1:end,3) = A3;
A(1:end,4) = A4;
A(1:end,5) = A5;
A(1:end,6) = A6;
A(1:end,7) = A7;
A(1:end,8) = A8;
A(1:end,9) = A9;
A(1:end,10) = A10;
A = A

B = zeros(10,4);
B(1:end,1) = B1;
B(1:end,2) = B2;
B(1:end,3) = B3;
B(1:end,4) = B4;
B = B
