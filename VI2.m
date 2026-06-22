function [CN,AN]=VI2(CN,AN,net_mn,a,b)
n=2;m=1;
Q=2*eye(n);R=1;
% beta=0.2;
N=1;
%rng(0);
load W11;load B11;load W12;load B12;
numiter=10;
WC1Matrix=[];WC2Matrix=[];BC1Matrix=[];BC2Matrix=[];
WA1Matrix=[];WA2Matrix=[];BA1Matrix=[];BA2Matrix=[];
VMatrix=[];

% 误差样本生成
a1=0.5;b1=0.05;
[e1,e2]=meshgrid(-a1:b1:a1,-a1:b1:a1);
E1=reshape(e1,1,[]);
E2=reshape(e2,1,[]);
E=[E1;E2];
numsamp=size(E,2);
% 轨迹样本生成
BEI=1;
a1=BEI*a1;b1=BEI*b1;
[s1,s2]=meshgrid(-a1:b1:a1,-a1:b1:a1);
S1=reshape(s1,1,[]);
S2=reshape(s2,1,[]);
S=[S1;S2];
SNext = [1 0.1;-0.2492 0.9888]*S;

% 状态样本生成
X=E+S;


% 创建评判网络

% J0=0*sum(diag(Q).*E.*E,1);
% 
% CN = newff(minmax(E),[20 1],{'logsig','purelin'},'trainlm');
% CN.divideFcn = '';
% CN.trainParam.showWindow = false;
% CN.trainParam.lr=0.002;
% CN.trainParam.epochs=200;
% CN.trainParam.goal=1e-12;
% [CN,tr1]=train(CN,E,J0);
V=sim(CN,E);
VMatrix=[VMatrix V(20)];

WC1=CN.iw{1,1};%隐层权值
BC1=CN.b{1};%隐层阈值
WC2=CN.lw{2,1};%输出层权值
BC2=CN.b{2};%输出层阈值
WC1Matrix=[WC1Matrix norm(WC1)];WC2Matrix=[WC2Matrix norm(WC2)];
BC1Matrix=[BC1Matrix norm(BC1)];BC2Matrix=[BC2Matrix norm(BC2)];
% 创建执行网络
% AN = newff(minmax(E),[15 1],{'tansig','purelin'},'trainlm');
% AN.divideFcn = '';
% %AN.trainParam.show=200;
% AN.trainParam.showWindow = false;
% AN.trainParam.lr=0.002;
% AN.trainParam.epochs=200;
% AN.trainParam.goal=1e-12;

% 稳定控制输入计算
ud = 0.1*rands(m,numsamp);
for i=1:numsamp
    d = [0.1];
    options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
    %d=fsolve(@(d)W12*tansig(W11*[S(:,i);d]+B11)+B12-SNext(:,i),d,options);
    d=fsolve(@(d)controlledsystem2(S(:,i),a*d+b)-SNext(:,i),d,options);
    ud(:,i)=d;
end

ue=sim(AN,E);
u=ud+ue;

%XNext = W12*tansig(W11*[X;u]+B11)+B12;%controlledsystem1(X,u);
XNext = controlledsystem2(X,a*u+b);
SNext = [1 0.1;-0.2492 0.9888]*S;
ENext = XNext - SNext;

% 迭代计算
for i = 1:numiter
    i;
    ud = 0.1*rands(m,numsamp);
    for i=1:numsamp
        d = [0.1];
        options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
        %d=fsolve(@(d)W12*tansig(W11*[S(:,i);d]+B11)+B12-SNext(:,i),d,options);
        d=fsolve(@(d)controlledsystem2(S(:,i),a*d+b)-SNext(:,i),d,options);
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

        xh1 = W11*[X(:,i);a*u(:,i)+b]+B11;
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
    % WA1Matrix=[WA1Matrix norm(WA1)];WA2Matrix=[WA2Matrix norm(WA2)];
    % BA1Matrix=[BA1Matrix norm(BA1)];BA2Matrix=[BA2Matrix norm(BA2)];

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
    XNext = controlledsystem2(X,a*u+b);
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
        XNew = controlledsystem2(Xlast,a*u+b);
        SNew = [1 0.1;-0.2492 0.9888]*Slast;
        ENew = XNew-SNew;
        ue=sim(AN,ENew);
        ud = 0.1*rands(m,numsamp);
        for i=1:numsamp
            d = [0.1];
            options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
            %d=fsolve(@(d)W12*tansig(W11*[Slast(:,i);d]+B11)+B12-SNew(:,i),d,options);
            d=fsolve(@(d)controlledsystem2(SNew(:,i),a*d+b)-[1 0.1;-0.2492 0.9888]*SNew(:,i),d,options);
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
    VMatrix=[VMatrix V(20)];
    WC1=CN.iw{1,1};%隐层权值
    BC1=CN.b{1};%隐层阈值
    WC2=CN.lw{2,1};%输出层权值
    BC2=CN.b{2};%输出层阈值
    % WC1Matrix=[WC1Matrix norm(WC1)];WC2Matrix=[WC2Matrix norm(WC2)];
    % BC1Matrix=[BC1Matrix norm(BC1)];BC2Matrix=[BC2Matrix norm(BC2)];


    % figure(1)
    % mesh(e1,e2,reshape(V,size(e1)));hold on;
    % EE=sim(CN,ENew)-Vnext;
    % EE=sum(EE.*EE);
    % EEMatrix=[EEMatrix EE];
    % if EE<2
    %     flag=1
    %     break;
    % end
end
% 
% iter=1:length(WC1Matrix);
% iter1=1:length(WC1Matrix)-1;
% figure(2);
% subplot(2,2,1),plot(iter,WC1Matrix),ylabel('WC1');grid on;
% subplot(2,2,2),plot(iter,WC2Matrix),ylabel('WC2');grid on;
% subplot(2,2,3),plot(iter1,WA1Matrix),ylabel('WA1');grid on;
% subplot(2,2,4),plot(iter1,WA2Matrix),ylabel('WA2');grid on;
% figure(3);
% plot(iter,VMatrix),ylabel('V');grid on;



