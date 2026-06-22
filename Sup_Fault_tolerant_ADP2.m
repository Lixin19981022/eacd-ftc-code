% 仅有衰减故障
for S_N=1:3
    
    %S_N=3

    F_gama = 0.5;%执行器故障后的衰减系数
    F_beta = 0;  %执行器故障后的偏置系数
    F_time = 60;
    % 控制过程中发生执行器故障
    xMatrix=[];rMatrix=[];eMatrix=[];
    ueMatrix=[];udMatrix=[];uxMatrix=[];
    VKMatrix=[];VKrMatrix=[];F_data=[];
    x=[0.3;0.6];
    r=[-0.1;0.2];
    E=x-r;
    reward=0;
    xMatrix=[xMatrix x];
    rMatrix=[rMatrix r];
    eMatrix=[eMatrix E];
    kj = [0];
    aMatrix=[1];
    bMatrix=[0];
    Ntimestep=150; %根据需要选择响应的时间步数
    n=2;m=1;
    Q=2*eye(n);R=1;


    gama = 1;%执行器衰减系数，初始为1，表示无故障
    beta =0;%执行器偏置系数，初始为0，表示无故障
    a = 1;
    b = 0;
    bp = b;
    ap = a;
    la = 0.05;
    lb = 0.02;
    flag = 0;

    load net_mn;
    load AN0;
    load CN0;
    AN = AN0;CN = CN0;
    % 提取网络参数
    input_weights = net_mn.IW{1,1};   % W1 (30x5)
    hidden_bias = net_mn.b{1};        % b1 (30x1)
    output_weights = net_mn.LW{2,1};  % W2 (1x30)
    output_bias = net_mn.b{2};        % b2 (1x1)

    % 提取归一化参数
    input_xmin = net_mn.input.processSettings{1}.xmin;  % (5x1)
    input_xmax = net_mn.input.processSettings{1}.xmax;  % (5x1)
    output_ymin = net_mn.output.processSettings{1}.xmin; % 标量
    output_ymax = net_mn.output.processSettings{1}.xmax; % 标量

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    if S_N==1
        
        for itimestep=1:Ntimestep
            ue=sim(AN,E);%ANN output
            %u=[0;0];
            %[1 0.1;-0.2492 0.9888]
            rnew = [1 0.1;-0.2492 0.9888]*r;
            ud = 0.1;
            options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
            %ud=fsolve(@(ud)W12*tansig(W11*[r;ud]+B11)+B12-rnew,ud,options);
            ud=fsolve(@(ud)controlledsystem2(r,a*ud+b)-rnew,ud,options);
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

            %发生故障
            if itimestep > F_time
                gama = F_gama;
                beta = F_beta;
            end
            x0 = x;
            xp=net_mn([x;a*ux+b]);%用于判断是否发生故障
            x=controlledsystem2(x,gama*ux+beta);%new system state

            r=rnew;
            E=x-r;
            xMatrix=[xMatrix x];
            rMatrix=[rMatrix r];
            eMatrix=[eMatrix E];
        end

        eMatrix_t0 = eMatrix;
        save('eMatrix_t0.mat','eMatrix_t0');

        xMatrix_t0 = xMatrix;
        rMatrix_t0 = rMatrix;
        eMatrix_t0 = eMatrix;
        ueMatrix_t0 = ueMatrix;
        udMatrix_t0 = udMatrix;
        save('eMatrix_t0.mat','eMatrix_t0');
        save('xMatrix_t0.mat','xMatrix_t0');
        save('rMatrix_t0.mat','rMatrix_t0');
        save('ueMatrix_t0.mat','ueMatrix_t0');
        save('udMatrix_t0.mat','udMatrix_t0');

        VKrMatrix=VKrMatrix(Ntimestep)-VKrMatrix;
        VKrMatrix_t0=VKrMatrix;
        save('VKrMatrix_t0.mat','VKrMatrix_t0');
    end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    if S_N==2
        
        for itimestep=1:Ntimestep
            ue=sim(AN,E);%ANN output
            %u=[0;0];
            %[1 0.1;-0.2492 0.9888]
            rnew = [1 0.1;-0.2492 0.9888]*r;
            ud = 0.1;
            options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
            %ud=fsolve(@(ud)W12*tansig(W11*[r;ud]+B11)+B12-rnew,ud,options);
            ud=fsolve(@(ud)controlledsystem2(r,a*ud+b)-rnew,ud,options);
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

            %发生故障
            if itimestep > F_time
                gama = F_gama;
                beta = F_beta;
            end
            x0 = x;
            xp=net_mn([x;a*ux+b]);%用于判断是否发生故障
            x=controlledsystem2(x,gama*ux+beta);%new system state
            EEE = abs(xp - x);
            if max(abs(EEE)) > 0.02 && max(abs(E)) > 0.02
                flag = flag +1;
                itimestep;
            end

            if flag > 1
                F_data = [F_data [x0;ux]];
                %对参数gama进行辨识，也就是对神经网络进行微调
                L = size(F_data,2);
                for T = 1:L
                    x0 = F_data(1:n,T);
                    ux = F_data(n+1:n+m,T);
                    for num = 1:500
                        xL = net_mn([x0;a*ux+b]);%用于判断是否发生故障
                        xr = controlledsystem2(x0,gama*ux+beta);%new system state
                        error = xL - xr;
                        %EE = 0.5*sum(error.^2);
                        dxL_dxu = grad(x0, ux, input_weights,hidden_bias,output_weights,output_bias,input_xmin,input_xmax,output_ymin,output_ymax);
                        %dxp_da = dxp_dxu(m,n+m);
                        dEE_da = error' * dxL_dxu(:,n+m) * ux;
                        dEE_db = error' * dxL_dxu(:,n+m);

                        a = a - la * dEE_da;
                        b = b - la * dEE_db;

                        if abs(dEE_da) < 10^-5 && abs(dEE_db) < 10^-5
                            break
                        end
                    end
                end

            end

            r=rnew;
            E=x-r;
            xMatrix=[xMatrix x];
            rMatrix=[rMatrix r];
            eMatrix=[eMatrix E];
        end
        xMatrix_t1 = xMatrix;
        rMatrix_t1 = rMatrix;
        eMatrix_t1 = eMatrix;
        ueMatrix_t1 = ueMatrix;
        udMatrix_t1 = udMatrix;
        save('eMatrix_t1.mat','eMatrix_t1');
        save('xMatrix_t1.mat','xMatrix_t1');
        save('rMatrix_t1.mat','rMatrix_t1');
        save('ueMatrix_t1.mat','ueMatrix_t1');
        save('udMatrix_t1.mat','udMatrix_t1');
        
        VKrMatrix=VKrMatrix(Ntimestep)-VKrMatrix;
        VKrMatrix_t1=VKrMatrix;
        save('VKrMatrix_t1.mat','VKrMatrix_t1');
    end
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    if S_N==3

        for itimestep=1:Ntimestep
            ue=sim(AN,E);%ANN output
            %u=[0;0];
            %[1 0.1;-0.2492 0.9888]
            rnew = [1 0.1;-0.2492 0.9888]*r;
            ud = 0.1;
            options = optimset('Display','off','TolX',eps,'TolFun',eps,'LargeScale','on','Algorithm','Levenberg-Marquardt');
            %ud=fsolve(@(ud)W12*tansig(W11*[r;ud]+B11)+B12-rnew,ud,options);
            ud=fsolve(@(ud)controlledsystem2(r,a*ud+b)-rnew,ud,options);
            V=sim(CN,E);

            itimestep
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

            %发生故障
            if itimestep > F_time
                gama = F_gama;
                beta = F_beta;
            end
            x0 = x;
            xp=net_mn([x;a*ux+b]);%用于判断是否发生故障
            x=controlledsystem2(x,gama*ux+beta);%new system state
            EEE = abs(xp - x);
            if max(abs(EEE)) > 0.02 && max(abs(E)) > 0.02
                flag = flag +1;
                t_jiance=itimestep
            end

            if flag > 1
                F_data = [F_data [x0;ux]];
                %对参数gama进行辨识，也就是对神经网络进行微调
                L = size(F_data,2);
                for T = 1:L
                    x0 = F_data(1:n,T);
                    ux = F_data(n+1:n+m,T);
                    for num = 1:500
                        xL = net_mn([x0;a*ux+b]);
                        xr = controlledsystem2(x0,gama*ux+beta);%new system state
                        error = xL - xr;
                        %EE = 0.5*sum(error.^2);
                        dxL_dxu = grad(x0, ux, input_weights,hidden_bias,output_weights,output_bias,input_xmin,input_xmax,output_ymin,output_ymax);
                        %dxp_da = dxp_dxu(m,n+m);
                        dEE_da = error' * dxL_dxu(:,n+m) * ux;
                        %dEE_db = error' * dxL_dxu(:,n+m);

                        a = a - la * dEE_da;
                        %b = b - la * dEE_db;
                        
                        %if abs(dEE_da) < 10^-5 && abs(dEE_db) < 10^-5
                        if abs(dEE_da) < 10^-5
                            break
                        end
                    end
                end
                % aMatrix = [aMatrix a];
                % bMatrix = [bMatrix b];
                
                %if abs(ap-a)>0.05 || abs(bp-b)>0.02
                if abs(ap-a)>0.02
                    kj = [kj itimestep];
                    ap=a;
                    %bp = b;
                    %基于模型网络完成一次值迭代
                    [CN,AN]=VI2(CN,AN,net_mn,a,b);
                    %itimestep
                    %a
                    %b
                end

            end
            aMatrix = [aMatrix a];
            bMatrix = [bMatrix b];

            r=rnew;
            E=x-r;
            xMatrix=[xMatrix x];
            rMatrix=[rMatrix r];
            eMatrix=[eMatrix E];
        end
        xMatrix_t2 = xMatrix;
        rMatrix_t2 = rMatrix;
        eMatrix_t2 = eMatrix;
        ueMatrix_t2 = ueMatrix;
        udMatrix_t2 = udMatrix;
        save('kj.mat','kj');
        save('aMatrix.mat','aMatrix');
        save('bMatrix.mat','bMatrix');

        save('eMatrix_t2.mat','eMatrix_t2');
        save('xMatrix_t2.mat','xMatrix_t2');
        save('rMatrix_t2.mat','rMatrix_t2');
        save('ueMatrix_t2.mat','ueMatrix_t2');
        save('udMatrix_t2.mat','udMatrix_t2');
        VKrMatrix=VKrMatrix(Ntimestep)-VKrMatrix;
        VKrMatrix_t2=VKrMatrix;
        save('VKrMatrix_t2.mat','VKrMatrix_t2');
    end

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

    clear;clc
end