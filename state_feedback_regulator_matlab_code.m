t=0:0.01:10; % Specifying the time range
% Defining the closed loop poles
v1=[-0.8326+0.2689i;-0.8326-0.2689i];
v2=[-1.6652+0.5378i;-1.6652-0.5378i];
% State Feedback Regulator for Roll Channel of Hexarotor
A=[0 1;
    0 0];
B=[0 133.33]';
C=[1 0];
D=zeros(1,1);
P1=ctrb(A,B); % Finding controllability 
% Using Ackermann pole placement formula
K1=acker(A,B,v1);
K2=acker(A,B,v2);
% Determining the closed loop response of the system
sysCL1=ss(A-B*K1,zeros(2,1),C,D);
[y1,t,X1]=initial(sysCL1,[1 0.01]',t);
sysCL2=ss(A-B*K2,zeros(2,1),C,D);
[y2,t,X2]=initial(sysCL2,[1 0.01]',t);
figure(1)
plot(t,y1,LineWidth=2,LineStyle="-");
hold on
plot(t,y2,LineWidth=1,LineStyle="--");
title("Closed Loop Response of Roll Angle");
xlabel("Time(sec)");
ylabel("Roll Angle(radians)");
legend("v1=[-0.8326+0.2689i;-0.8326-0.2689i]","v2=[-1.6652+0.5378i;-1.6652-0.5378i]");
ylim([-0.25,1]);
% State Feedback Regulator for Pitch Channel of Hexarotor
A=[0 1;
    0 0];
B=[0 133.33]';
C=[1 0];
D=zeros(1,1);
P2=ctrb(A,B); % Finding controllability 
% Using Ackermann pole placement formula
K1=acker(A,B,v1);
K2=acker(A,B,v2);
% Determining the closed loop response of the system
sysCL1=ss(A-B*K1,zeros(2,1),C,D);
[y1,t,X1]=initial(sysCL1,[1 0.01]',t);
sysCL2=ss(A-B*K2,zeros(2,1),C,D);
[y2,t,X2]=initial(sysCL2,[1 0.01]',t);
figure(2)
plot(t,y1,LineWidth=2,LineStyle="-");
hold on
plot(t,y2,LineWidth=1,LineStyle="--");
title("Closed Loop Response of Pitch Angle");
xlabel("Time(sec)");
ylabel("Pitch Angle(radians)");
legend("v1=[-0.8326+0.2689i;-0.8326-0.2689i]","v2=[-1.6652+0.5378i;-1.6652-0.5378i]");
ylim([-0.25,1]);
% State Feedback Regulator for Yaw Channel of Hexarotor
A=[0 1;
    0 0];
B=[0 76.92]';
C=[1 0];
D=zeros(1,1);
P3=ctrb(A,B); % Finding controllability 
% Using Ackermann pole placement formula
K1=acker(A,B,v1);
K2=acker(A,B,v2);
% Determining the closed loop response of the system
sysCL1=ss(A-B*K1,zeros(2,1),C,D);
[y1,t,X1]=initial(sysCL1,[0.1 0.001]',t);
sysCL2=ss(A-B*K2,zeros(2,1),C,D);
[y2,t,X2]=initial(sysCL2,[0.1 0.001]',t);
figure(3)
plot(t,y1,LineWidth=2,LineStyle="-");
hold on
plot(t,y2,LineWidth=1,LineStyle="--");
title("Closed Loop Response of Yaw Angle");
xlabel("Time(sec)");
ylabel("Yaw Angle(radians)");
legend("v1=[-0.8326+0.2689i;-0.8326-0.2689i]","v2=[-1.6652+0.5378i;-1.6652-0.5378i]");
ylim([-0.025,0.1]);
