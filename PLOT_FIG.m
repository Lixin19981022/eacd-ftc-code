clc;clear;close all;
load eMatrix0.mat;load VKrMatrix0;
load eMatrix1.mat;load VKrMatrix1;
load eMatrix2.mat;load VKrMatrix2;

L = 0:length(eMatrix1)-1;

figure(1)
subplot(2,1,1),plot(L,eMatrix0(1,:),L,eMatrix1(1,:),L,eMatrix2(1,:));
legend('ADP','ADP with MN','Fault tolerant ADP');grid on;
subplot(2,1,2),plot(L,eMatrix0(2,:),L,eMatrix1(2,:),L,eMatrix2(2,:));
legend('ADP','ADP with MN','Fault tolerant ADP');grid on;

L2 = 0:length(VKrMatrix0)-1;
figure(2)
plot(L2,VKrMatrix0,L2,VKrMatrix1,L2,VKrMatrix2);
legend('ADP','ADP with MN','Fault tolerant ADP');grid on;

%% 故障系数辨识+MN
clc;clear;close all;
load eMatrix_t0;load xMatrix_t0;load rMatrix_t0;load ueMatrix_t0;load udMatrix_t0;load VKrMatrix_t0;
%load eMatrix_t1.mat;load VKrMatrix_t1;load eMatrix_t2.mat;load VKrMatrix_t2;
load eMatrix_t1;load xMatrix_t1;load rMatrix_t1;load ueMatrix_t1;load udMatrix_t1;load VKrMatrix_t1;
load eMatrix_t2;load xMatrix_t2;load rMatrix_t2;load ueMatrix_t2;load udMatrix_t2;load VKrMatrix_t2;
load kj;load aMatrix;load bMatrix;




L = 0:length(eMatrix_t0)-1;
L1 = 0:length(eMatrix_t0)-2;

y = -0.6:0.025:0.6;
k_f=60*ones(1,length(y));
k_d=62*ones(1,length(y));

kJ=kj(2:length(kj));
AMatrix=[1 aMatrix(kJ)];
BMatrix=[0 bMatrix(kJ)];

figure(1)
subplot(2,1,1),plot(L,xMatrix_t0(1,:),L,xMatrix_t1(1,:),L,xMatrix_t2(1,:),L,rMatrix_t2(1,:),LineWidth=1);
xlabel('Time steps'),ylabel('$s^{[1]}_k$','Interpreter','latex');grid on;hold on;
legend('$s^{[1]}_k$ for OTC-CL','$s^{[1]}_k$ for FTC-CL','$s^{[1]}_k$ for FTC-ECL','$d^{[1]}_k$','fontsize',10,'Interpreter','latex');
subplot(2,1,1),plot(k_f,y,'--k',LineWidth=1);hold on;

subplot(2,1,2),plot(L,xMatrix_t0(2,:),L,xMatrix_t1(2,:),L,xMatrix_t2(2,:),L,rMatrix_t2(2,:),LineWidth=1);
xlabel('Time steps'),ylabel('$s^{[2]}_k$','Interpreter','latex');grid on;hold on;
legend('$s^{[2]}_k$ for OTC-CL','$s^{[2]}_k$ for FTC-CL','$s^{[2]}_k$ for FTC-ECL','$d^{[2]}_k$','fontsize',10,'Interpreter','latex');
subplot(2,1,2),plot(k_f,y,'--k',LineWidth=1);hold on;

figure(2)
subplot(2,1,1),plot(L,eMatrix_t0(1,:),L,eMatrix_t1(1,:),L,eMatrix_t2(1,:),LineWidth=1);
xlabel('Time steps'),ylabel('$z^{[1]}_k$','Interpreter','latex');grid on;hold on;
legend('$z^{[1]}_k$ for OTC-CL','$z^{[1]}_k$ for FTC-CL','$z^{[1]}_k$ for FTC-ECL','fontsize',10,'Interpreter','latex');
subplot(2,1,1),plot(k_f,y,'--k',LineWidth=1);hold on;

subplot(2,1,2),plot(L,eMatrix_t0(2,:),L,eMatrix_t1(2,:),L,eMatrix_t2(2,:),LineWidth=1);
xlabel('Time steps'),ylabel('$z^{[2]}_k$','Interpreter','latex');grid on;hold on;
legend('$z^{[2]}_k$ for OTC-CL','$z^{[2]}_k$ for FTC-CL','$z^{[2]}_k$ for FTC-ECL','fontsize',10,'Interpreter','latex');
subplot(2,1,2),plot(k_f,y,'--k',LineWidth=1);hold on;

figure(3)
subplot(2,1,1),plot(L1,ueMatrix_t0(1,:),L1,ueMatrix_t1(1,:),L1,ueMatrix_t2(1,:),LineWidth=1);
xlabel('Time steps'),ylabel('${\mu _k}$','Interpreter','latex');grid on;hold on;
legend('${\mu _k}$ for OTC-CL','${\mu _k}$ for FTC-CL','${\mu _k}$ for FTC-ECL','fontsize',10,'Interpreter','latex');
subplot(2,1,1),plot(k_f,y,'--k',LineWidth=1);hold on;

subplot(2,1,2),plot(L1,udMatrix_t0(1,:),L1,udMatrix_t1(1,:),L1,udMatrix_t2(1,:),LineWidth=1);
xlabel('Time steps'),ylabel('${\nu _k}$','Interpreter','latex');grid on;hold on;
legend('${\nu _k}$ for OTC-CL','${\nu _k}$ for FTC-CL','${\nu _k}$ for FTC-ECL','fontsize',10,'Interpreter','latex');
subplot(2,1,2),plot(k_f,y,'--k',LineWidth=1);hold on;

F_gama = 0.5;%执行器故障后的衰减系数
F_beta = 0;  %执行器故障后的偏置系数
L3 = 0:length(aMatrix)-1;
a_goal = F_gama*ones(1,length(aMatrix));a_goal(1:61)=ones(1,61);
b_goal = F_beta*ones(1,length(bMatrix));b_goal(1:61)=zeros(1,61);

figure(4)
plot(L3,aMatrix,L3,bMatrix,L3,a_goal,'--',L3,b_goal,'--',LineWidth=1);
xlabel('Time steps'),ylabel('Estimated Values of Fault Coefficients','Interpreter','latex');grid on;hold on;
legend('${{\hat \alpha }_k}$','${{\hat \beta }_k}$','${\alpha}$','${\beta}$','fontsize',10,'Interpreter','latex');
plot(k_f,y,'--k',LineWidth=1);hold on;
plot(k_d,y,'--',LineWidth=1);hold on;
plot(kj,AMatrix,'--o',kj,BMatrix,'--o',LineWidth=1);hold on;
% L4 = 1:length(kj)
% figure(4)
% plot(L3,kj,LineWidth=1);

% L2 = 0:length(VKrMatrix_t0)-1;
% figure(5)
% plot(L2,VKrMatrix_t0,L2,VKrMatrix_t1,L2,VKrMatrix_t2);
% legend('ADP','ADP with MN','Fault tolerant ADP');grid on;
% 
% figure(6)
% plot(L2,VKrMatrix_t1,L2,VKrMatrix_t2);
% legend('ADP with MN','Fault tolerant ADP');grid on;

