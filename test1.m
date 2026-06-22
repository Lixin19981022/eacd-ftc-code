clc;clear all;close all;
n=2;m=1;
Q=2*eye(n);R=1;
% beta=0.2;
N=1;
rng(0);
emax = 0.3;
emin = -0.3;
load W11;load B11;load W12;load B12;
numiter=40;
WC1Matrix=[];WC2Matrix=[];BC1Matrix=[];BC2Matrix=[];
WA1Matrix=[];WA2Matrix=[];BA1Matrix=[];BA2Matrix=[];
VMatrix=[];

%% 误差样本生成
a=0.5;b=0.02;
[e1,e2]=meshgrid(-a:b:a,-a:b:a);
E1=reshape(e1,1,[]);
E2=reshape(e2,1,[]);
E=[E1;E2];
numsamp=size(E,2);
%% 轨迹样本生成
BEI=1;
a=BEI*a;b=BEI*b;
[s1,s2]=meshgrid(-a:b:a,-a:b:a);
S1=reshape(s1,1,[]);
S2=reshape(s2,1,[]);
S=[S1;S2];
SNext = [1 0.1;-0.2492 0.9888]*S;

%% 状态样本生成
X=E+S;


%% 创建评判网络
% B0 = log(emax./(emax-E(2,:))) + log(emin./(emin-E(2,:))) - E(2,:)/emax - E(2,:)/emin;
J0=0*sum(diag(Q).*E.*E,1);

CN = newff(minmax(E),[20 1],{'logsig','purelin'},'trainlm');
CN.divideFcn = '';
CN.trainParam.showWindow = false;
CN.trainParam.lr=0.002;
CN.trainParam.epochs=200;
CN.trainParam.goal=1e-12;
[CN,tr1]=train(CN,E,J0);
V=sim(CN,E);
VMatrix=[VMatrix V(200)];

WC1=CN.iw{1,1};%隐层权值
BC1=CN.b{1};%隐层阈值
WC2=CN.lw{2,1};%输出层权值
BC2=CN.b{2};%输出层阈值
WC1Matrix=[WC1Matrix norm(WC1)];WC2Matrix=[WC2Matrix norm(WC2)];
BC1Matrix=[BC1Matrix norm(BC1)];BC2Matrix=[BC2Matrix norm(BC2)];
%% 创建执行网络
AN = newff(minmax(E),[15 1],{'tansig','purelin'},'trainlm');
AN.divideFcn = '';
%AN.trainParam.show=200;
AN.trainParam.showWindow = false;
AN.trainParam.lr=0.002;
AN.trainParam.epochs=200;
AN.trainParam.goal=1e-12;

%% 稳定控制输入计算
ud = 0.1*rands(m,numsamp);
for i=1:numsamp
    d = [0.1];
    options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
    %d=fsolve(@(d)W12*tansig(W11*[S(:,i);d]+B11)+B12-SNext(:,i),d,options);
    d=fsolve(@(d)controlledsystem2(S(:,i),d)-SNext(:,i),d,options);
    ud(:,i)=d;
end

ue=sim(AN,E);
u=ud+ue;

%XNext = W12*tansig(W11*[X;u]+B11)+B12;%controlledsystem1(X,u);
XNext = controlledsystem2(X,u);
SNext = [1 0.1;-0.2492 0.9888]*S;
ENext = XNext - SNext;

%% 迭代计算
for i = 1:numiter
    i
    ud = 0.1*rands(m,numsamp);
    for i=1:numsamp
        d = [0.1];
        options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
        %d=fsolve(@(d)W12*tansig(W11*[S(:,i);d]+B11)+B12-SNext(:,i),d,options);
        d=fsolve(@(d)controlledsystem2(S(:,i),d)-SNext(:,i),d,options);
        ud(:,i)=d;
    end
    ue=sim(AN,E);
    u=ud+ue;
    % XNext = controlledsystem2(X,u);
    % SNext = [1 0.1;-0.2492 0.9888]*S;
    % ENext = XNext - SNext;

    for i=1:numsamp
        zh1=WC1*ENext(:,i)+BC1;
        zh2=logsig(zh1);
        dVnew = WC1' * (WC2' .* dlogsig(zh1,zh2));

        xh1 = W11*[X(:,i);u(:,i)]+B11;
        xh2 = tansig(xh1);
        G = W12 * diag( dtansig( xh1,xh2 ) ) * W11;
        gx = G(:,3);
        ur(:,i)=-0.5*inv(R)*gx'*dVnew;
    end
    [AN,tr2]=train(AN,E,ur);
    WA1=AN.iw{1,1};%隐层权值
    BA1=AN.b{1};%隐层阈值
    WA2=AN.lw{2,1};%输出层权值
    BA2=AN.b{2};%输出层阈值
    WA1Matrix=[WA1Matrix norm(WA1)];WA2Matrix=[WA2Matrix norm(WA2)];
    BA1Matrix=[BA1Matrix norm(BA1)];BA2Matrix=[BA2Matrix norm(BA2)];

    ue=sim(AN,E);
    % ud = 0.1*rands(m,numsamp);
    % for i=1:numsamp
    %     d = [0.1];
    %     options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
    %     %d=fsolve(@(d)W12*tansig(W11*[S(:,i);d]+B11)+B12-SNext(:,i),d,options);
    %     d=fsolve(@(d)controlledsystem2(S(:,i),d)-SNext(:,i),d,options);
    %     ud(:,i)=d;
    % end
    u=ud+ue;
    %XNext = W12*tansig(W11*[X;u]+B11)+B12;%controlledsystem1(X,u);
    XNext = controlledsystem2(X,u);
    %SNext = [1 0.1;-0.2492 0.9888]*S;
    
    ENext = XNext-SNext;

    Xlast=X;
    Slast=S;
    Elast=E;
    U=zeros(1,numsamp);
    for L=1:N
        %B = log(emax./(emax-Elast(2,:))) + log(emin./(emin-Elast(2,:))) - Elast(2,:)/emax - Elast(2,:)/emin;
        U=U+sum(diag(Q).*Elast.*Elast,1)+R*sum(ue.*ue,1);
        %XNew = W12*tansig(W11*[Xlast;u]+B11)+B12;%controlledsystem1(X,u);
        XNew = controlledsystem2(Xlast,u);
        SNew = [1 0.1;-0.2492 0.9888]*Slast;
        ENew = XNew-SNew;
        ue=sim(AN,ENew);
        ud = 0.1*rands(m,numsamp);
        for i=1:numsamp
            d = [0.1];
            options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
            %d=fsolve(@(d)W12*tansig(W11*[Slast(:,i);d]+B11)+B12-SNew(:,i),d,options);
            d=fsolve(@(d)controlledsystem2(SNew(:,i),d)-[1 0.1;-0.2492 0.9888]*SNew(:,i),d,options);
            ud(:,i)=d;
        end
        u=ud+ue;
        Xlast=XNew;
        Slast=SNew;
        Elast=ENew;
    end
    Vnext = sim(CN,ENew);
    Vtarget = U + Vnext;
    Vtarget=Vtarget-min(min(Vtarget));
    %Vtarget = max(0,Vtarget);
    [CN,tr1]=train(CN,E,Vtarget);
    V=sim(CN,E);
    VMatrix=[VMatrix V(200)];
    WC1=CN.iw{1,1};%隐层权值
    BC1=CN.b{1};%隐层阈值
    WC2=CN.lw{2,1};%输出层权值
    BC2=CN.b{2};%输出层阈值
    WC1Matrix=[WC1Matrix norm(WC1)];WC2Matrix=[WC2Matrix norm(WC2)];
    BC1Matrix=[BC1Matrix norm(BC1)];BC2Matrix=[BC2Matrix norm(BC2)];


    figure(1)
    mesh(e1,e2,reshape(V,size(e1)));hold on;
    % EE=sim(CN,ENew)-Vnext;
    % EE=sum(EE.*EE);
    % EEMatrix=[EEMatrix EE];
    % if EE<2
    %     flag=1
    %     break;
    % end
end

iter=1:length(WC1Matrix);
iter1=1:length(WC1Matrix)-1;
figure(2);
subplot(2,2,1),plot(iter,WC1Matrix),ylabel('WC1');grid on;
subplot(2,2,2),plot(iter,WC2Matrix),ylabel('WC2');grid on;
subplot(2,2,3),plot(iter1,WA1Matrix),ylabel('WA1');grid on;
subplot(2,2,4),plot(iter1,WA2Matrix),ylabel('WA2');grid on;
figure(3);
plot(iter,VMatrix),ylabel('V');grid on;

V3=VMatrix;
AN0=AN;
CN0=CN;
% save('AN0.mat','AN0')
% save('CN0.mat','CN0')

%% 状态调节器离线测试
xMatrix=[];rMatrix=[];eMatrix=[];
ueMatrix=[];udMatrix=[];uxMatrix=[];
VKMatrix=[];VKrMatrix=[];
x=[0.3;0.6];
r=[-0.1;0.2];
E=x-r;
reward=0;
xMatrix=[xMatrix x];
rMatrix=[rMatrix r];
eMatrix=[eMatrix E];
Ntimestep=100; %根据需要选择响应的时间步数
for itimestep=1:Ntimestep
    ue=sim(AN,E);%ANN output
    %u=[0;0];
    %[1 0.1;-0.2492 0.9888]
    rnew = [1 0.1;-0.2492 0.9888]*r;  
    ud = [0.1];
    options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
    %ud=fsolve(@(ud)W12*tansig(W11*[r;ud]+B11)+B12-rnew,ud,options);
    ud=fsolve(@(ud)controlledsystem2(r,ud)-rnew,ud,options);
    V=sim(CN,E);

    
    %r=rnew;
    %e=x-r;
    %ud = [0;0];
    %ue = [0;0];
    ux = ue + ud;

    ueMatrix=[ueMatrix ue];
    uxMatrix=[uxMatrix ux];
    udMatrix=[udMatrix ud];

    
    reward=reward+E'*Q*E+ue'*R*ue;
    VKrMatrix=[VKrMatrix reward];
    VKMatrix=[VKMatrix V];
    
    x=controlledsystem2(x,0.7*ux);%new system state
    r=rnew;
    E=x-r;
    xMatrix=[xMatrix x];
    rMatrix=[rMatrix r];
    eMatrix=[eMatrix E];
end

VKrMatrix=VKrMatrix(Ntimestep)-VKrMatrix;
k=0:Ntimestep-1;
figure(5);
subplot(2,2,1),plot(k,xMatrix(1,1:Ntimestep),k,rMatrix(1,1:Ntimestep)),ylabel('System state');grid on;
subplot(2,2,2),plot(k,xMatrix(2,1:Ntimestep),k,rMatrix(2,1:Ntimestep)),ylabel('System state');grid on;
subplot(2,2,3),plot(k,eMatrix(1,1:Ntimestep)),ylabel('Tracking error');grid on;
subplot(2,2,4),plot(k,eMatrix(2,1:Ntimestep)),ylabel('Tracking error');grid on;
figure(6)
plot(k,ueMatrix(:,1:Ntimestep),'-b.'),ylabel('control input');grid on;
figure(7);
plot(k,VKrMatrix,k,VKMatrix)
legend('real','CN')

%% 状态调节器离线测试
NN=120;
rng(0);
x=0.5*rands(2,NN);
rng(5);
r=0.5*rands(2,NN);
e=x-r;
j=0;
for i=1:NN
    if e(2,i)<emax & e(2,i)>emin & e(1,i)<emax & e(1,i)>emin
        j=j+1;
        sx(:,j)=x(:,i);
        sr(:,j)=r(:,i);
        se(:,j)=e(:,i);
    end
end
SSS=j;
for j=1:SSS
    xMatrix=[];rMatrix=[];eMatrix=[];
    ueMatrix=[];udMatrix=[];uxMatrix=[];
    VKMatrix=[];
    
    x=sx(:,j);
    r=sr(:,j);
    E=se(:,j);


    xMatrix=[xMatrix x];
    rMatrix=[rMatrix r];
    eMatrix=[eMatrix E];
    Ntimestep=100; %根据需要选择响应的时间步数
    for itimestep=1:Ntimestep
        ue=sim(AN,E);%ANN output

        rnew = [1 0.1;-0.2492 0.9888]*r;
        ud = [0.1];
        options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
        %ud=fsolve(@(ud)W12*tansig(W11*[r;ud]+B11)+B12-rnew,ud,options);
        ud=fsolve(@(ud)controlledsystem2(r,ud)-rnew,ud,options);
        V=sim(CN,E);

        ux = ue + ud;

        % ueMatrix=[ueMatrix ue];
        % uxMatrix=[uxMatrix ux];
        % udMatrix=[udMatrix ud];

        % VKMatrix=[VKMatrix V];

        x=controlledsystem2(x,ux);%new system state
        r=rnew;
        E=x-r;
        % xMatrix=[xMatrix x];
        % rMatrix=[rMatrix r];
        eMatrix=[eMatrix E];
    end

    figure(8);
    plot(eMatrix(1,:),eMatrix(2,:),'-o','MarkerIndices',1:150:length(eMatrix(2,:)),LineWidth=1);
    xlabel('$e^{[1]}_k$','fontsize',10,'Interpreter','latex'),ylabel('$e^{[2]}_k$','fontsize',10,'Interpreter','latex');
    grid on;hold on;
    
    
end
t1=-0.6:0.01:0.6;
t2=0.45*ones(1,length(t1));
t3=-0.5*ones(1,length(t1));
figure(8);
plot(t1,t2,'-k',t1,t3,'-k',LineWidth=1);
xlabel('$e^{[1]}_k$','fontsize',10,'Interpreter','latex'),ylabel('$e^{[2]}_k$','fontsize',10,'Interpreter','latex');
grid on;hold on;