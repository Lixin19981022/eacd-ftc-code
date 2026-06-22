%该程序用于完成被控系统的模型辨识
clear all;clc;close all
n = 2;m = 2;

%训练数据生成
sample_num = 8000;
x = 2*rands(n,sample_num);
u = 2*rands(m,sample_num);
xu = [x;u];
y = controlledsystem1(x,u);

%开始训练
net_m1 = newff(minmax(xu),[40 2],{'tansig','purelin'},'trainlm'); %  建议使用旧版本newff(）函数，可以直接根据公式计算输出
% net_m1 = newff(P1,T1,8,{'tansig','purelin'},'trainlm'); % 新版本newff(）函数考虑了输入数据的归一化
net_m1.divideFcn = '';
net_m1.trainParam.show=50;% 
net_m1.trainParam.lr=0.01;
net_m1.trainParam.epochs=1000;
net_m1.trainParam.goal=1e-12;
[net_m1,~]=train(net_m1,xu,y);

%参数提取并保存
W11=net_m1.iw{1,1};%隐层权值 
B11=net_m1.b{1};%隐层阈值 
W12=net_m1.lw{2,1};%输出层权值 
B12=net_m1.b{2};%输出层阈值
save('W11.mat','W11')
save('W12.mat','W12')
save('B11.mat','B11')
save('B12.mat','B12')

%测试数据生成
test_num = 500;
X = rands(n,test_num);
U = rands(m,test_num);
XU = [X;U];
Y = controlledsystem1(X,U);

%测试误差
YY=W12*tansig(W11*XU+B11)+B12;
% %%%训练效果%%%%%
% XX=sim(net_m1,xu);
%Em=abs(XX-T1);
e=YY-Y;

%dFdXU=W12 * diag(1-tansig(B11+W11*XU(:,1)).^2)*W11
%dFdXU=W12 * diag(dtansig(W11*XU(:,1)+B11,tansig(W11*XU(:,1)+B11)))*W11;
%gx1 = W12 * (dtansig(W11*XU(:,1)+B11,tansig(W11*XU(:,1)+B11)).* W11);
gx2 = W12 * (dtansig(W11*XU(:,1)+B11,tansig(W11*XU(:,1)+B11))*ones(1,m).* W11(:,n+1:n+m))
figure()
subplot(2,1,1),plot(e(1,:));
subplot(2,1,2),plot(e(2,:));

e = abs(e);
figure(2);
subplot(2,1,1),plot(e(1,:),'LineWidth',1),xlabel('Samples'),ylabel('Testing error','fontsize',10);grid on;
legend('$e_{m1}$','fontsize',10,'Interpreter','latex');
subplot(2,1,2),plot(e(2,:),'LineWidth',1),xlabel('Time steps'),ylabel('Testing error','fontsize',10);grid on;
legend('$e_{m2}$','fontsize',10,'Interpreter','latex');
%%
%该程序用于完成被控系统的模型辨识
clear all;clc;close all
n = 2;m = 1;
%训练数据生成
sample_num = 8000;
x = 2*rands(n,sample_num);
u = 2*rands(m,sample_num);
xu = [x;u];
y = controlledsystem2(x,u);

%开始训练
net_m1 = newff(minmax(xu),[40 2],{'tansig','purelin'},'trainlm'); %  建议使用旧版本newff(）函数，可以直接根据公式计算输出
net_m1.divideFcn = '';
net_m1.trainParam.show=50;
net_m1.trainParam.lr=0.005;
net_m1.trainParam.epochs=1500;
net_m1.trainParam.goal=1e-12;
[net_m1,tr]=train(net_m1,xu,y);

%
% net_critic = feedforwardnet(40,'trainbr');
% net_critic.layers{1}.transferFcn = 'logsig';
% net_critic.trainParam.epochs=2000; %最大训练次数
% net_critic.trainParam.goal=1e-8; %停止误差
% %net_critic.trainParam.showWindow = false;
% %net_critic.trainParam.showCommandLine = false;
% %net_critic.performParam.regularization=0.01;
% net_critic.inputs{1}.processFcns = {}; % 清空输入层预处理函数
% net_critic.outputs{end}.processFcns = {}; % 清空输出层预处理函数
% net_critic.divideParam.trainRatio = 0.6;
% net_critic.divideParam.valRatio = 0.2;
% net_critic.divideParam.testRatio = 0.2;
% [net_critic,trgd]=train(net_critic,[x;mu],Reward);
%

%参数提取并保存
W11=net_m1.iw{1,1};%隐层权值 
B11=net_m1.b{1};%隐层阈值 
W12=net_m1.lw{2,1};%输出层权值 
B12=net_m1.b{2};%输出层阈值
save('W11.mat','W11')
save('W12.mat','W12')
save('B11.mat','B11')
save('B12.mat','B12')

%测试数据生成
test_num = 500;
X = rands(n,test_num);
U = rands(m,test_num);
XU = [X;U];
Y = controlledsystem2(X,U);

%测试误差
YY=W12*tansig(W11*XU+B11)+B12;
% %%%训练效果%%%%%
% XX=sim(net_m1,xu);
%Em=abs(XX-T1);
e=YY-Y;

%gx1 = W12 * (dtansig(W11*XU(:,1)+B11,tansig(W11*XU(:,1)+B11)).* W11);
gx2 = W12 * (dtansig(W11*XU(:,1)+B11,tansig(W11*XU(:,1)+B11))*ones(1,m).* W11(:,n+1:n+m))

G = W12 * diag( dtansig( W11*XU(:,1)+B11,tansig(W11*XU(:,1)+B11) ) ) * W11;
gx = G(:,3);

figure()
subplot(2,1,1),plot(e(1,:));
subplot(2,1,2),plot(e(2,:));

e = abs(e);
figure(2);
subplot(2,1,1),plot(e(1,:),'LineWidth',1),xlabel('Samples'),ylabel('Testing error','fontsize',10);grid on;
legend('$e_{m1}$','fontsize',10,'Interpreter','latex');
subplot(2,1,2),plot(e(2,:),'LineWidth',1),xlabel('Time steps'),ylabel('Testing error','fontsize',10);grid on;
legend('$e_{m2}$','fontsize',10,'Interpreter','latex');
%%
clear all;clc;close all
n = 4;m = 1;
%训练数据生成
sample_num = 8000;
x = 0.4*rand(n,sample_num)-0.2;
u = 0.6*rand(m,sample_num)-0.3;
xu = [x;u];
y = controlledsystem1(x,u);

net_mn = feedforwardnet(30,'trainbr');
net_mn.layers{1}.transferFcn = 'tansig';
net_mn.trainParam.epochs=2000; %最大训练次数
net_mn.trainParam.goal=1e-10; %停止误差
net_mn.trainParam.min_grad = 1e-8;
net_mn.divideParam.trainRatio = 0.6;
net_mn.divideParam.valRatio = 0.2;
net_mn.divideParam.testRatio = 0.2;
[net_mn,trgd]=train(net_mn,xu,y);

%net_critic.trainParam.showWindow = false;
%net_critic.trainParam.showCommandLine = false;
%net_critic.performParam.regularization=0.01;

%net_mn.inputs{1}.processFcns = {}; % 清空输入层预处理函数
%net_mn.outputs{end}.processFcns = {}; % 清空输出层预处理函数

x_test = 0.2*rands(n,sample_num);
u_test = 0.2*rands(m,sample_num);
xu_test = [x_test;u_test];
y_test = controlledsystem1(x_test,u_test);
testOutput_mn = net_mn(xu_test);
e = testOutput_mn - y_test;
figure(1)
subplot(2,2,1),plot(e(1,:));
subplot(2,2,2),plot(e(2,:));
subplot(2,2,3),plot(e(3,:));
subplot(2,2,4),plot(e(4,:));

%连续预测测试
% N_time = 40;
% x = 0.5*rand(4,1)-0.25;
% u = 0.6*rand(4,N_time)-0.3;
% xP = x;xR=x;
% X_P = [x];
% X_R = [x];
% a = 1;
% for k = 1:N_time
%     xP = net_mn([xP;u(k)]);
%     X_P = [X_P xP];
%     xR = controlledsystem1(xR,a*u(k));
%     X_R = [X_R xR];
% end
% E = X_P - X_R;
% figure(2)
% subplot(2,2,1),plot(E(1,:));
% subplot(2,2,2),plot(E(2,:));
% subplot(2,2,3),plot(E(3,:));
% subplot(2,2,4),plot(E(4,:));
%%
% 提取网络参数
input_weights = net_mn.IW{1,1};   % W1 (30x5)
hidden_bias = net_mn.b{1};        % b1 (30x1)
output_weights = net_mn.LW{2,1};  % W2 (1x30)
output_bias = net_mn.b{2};        % b2 (1x1)

% 提取归一化参数
input_xmin = net_mn.input.processSettings{1}.xmin;  % (5x1)
input_xmax = net_mn.input.processSettings{1}.xmax;  % (5x1)
output_ymin = net_mn.output.processSettings{1}.ymin; % 标量
output_ymax = net_mn.output.processSettings{1}.ymax; % 标量

% 输入样本（以第一个样本为例）
xu_raw = xu(:,1);  % 原始输入 (5x1)

% --- 步骤1：前向传播计算中间变量 ---
% 归一化输入
xu_norm = (xu_raw - input_xmin) ./ (input_xmax - input_xmin) * 2 - 1; % (5x1)

% 隐藏层输入/输出
z1 = input_weights * xu_norm + hidden_bias; % (30x1)
a1 = tansig(z1);                            % (30x1)

% 输出层输入（归一化后的输出）
z2 = output_weights * a1 + output_bias;     % (1x1)

% --- 步骤2：计算导数 ---
% 输出层导数 dy/dz2
dy_dz2 = (output_ymax - output_ymin) / 2;   % 标量

% 隐藏层→输出层权值 (W2)
dz2_da1 = output_weights;                    % (1x30)

% 激活函数导数 da1/dz1 = 1 - tanh^2(z1)
da1_dz1 = 1 - a1.^2;                        % (30x1)

% 输入层→隐藏层权值 (W1)
dz1_dxnorm = input_weights;                  % (30x5)

% 归一化导数 dxnorm/dxu
dxnorm_dxu = diag(2 ./ (input_xmax - input_xmin)); % (5x5)

% --- 链式求导 ---
% 组合所有导数
gradient = dy_dz2 * dz2_da1 * diag(da1_dz1) * dz1_dxnorm * dxnorm_dxu; % (1x5)

% 显示结果
disp('输出对输入xu的梯度:');
disp(gradient);

%%
% 提取网络参数（含归一化参数）
input_weights = net_mn.IW{1,1};   % 输入层到隐藏层的权值 (30x5)
hidden_bias = net_mn.b{1};        % 隐藏层偏置 (30x1)
output_weights = net_mn.LW{2,1};  % 隐藏层到输出层的权值 (1x30)
output_bias = net_mn.b{2};        % 输出层偏置 (1x1)

% 提取输入输出归一化参数
[A,input_processParams] = mapminmax(xu);    % 输入处理函数（应包含 'mapminmax'）
[B,output_processParams] = mapminmax(y); 

% 手动验证示例（以第一个样本为例）
raw_sample = xu(:,1:10);  % 原始输入样本 (5x1)

% ---- 关键步骤1：输入归一化 ----
% 使用与训练时相同的归一化参数处理输入
normalized_sample = mapminmax('apply', raw_sample, input_processParams);

% ---- 关键步骤2：手动前向传播 ----
hidden_input = input_weights * normalized_sample + hidden_bias; % 隐藏层输入 (30x1)
hidden_output = tansig(hidden_input);                           % 激活函数 (30x1)
manual_output_normalized = output_weights * hidden_output + output_bias; % 归一化后的输出 (1x1)

% ---- 关键步骤3：输出反归一化 ----
manual_output = mapminmax('reverse', manual_output_normalized, output_processParams);

% ---- 对比结果 ----
matlab_output = y(:,1);  % 真实输出（假设 y 是未归一化的原始数据）
% 或 matlab_output = net_mn(raw_sample); 直接获取网络输出（已自动反归一化）

disp('手动计算输出:');
disp(manual_output);
disp('MATLAB网络输出:');
disp(matlab_output);
disp('误差:');
disp(abs(manual_output - matlab_output));
%% 手动验证
% 测试数据生成 (与训练数据同分布)
test_num = 1000;
x_test = 0.2*rands(n, test_num);
u_test = 0.2*rands(m, test_num);
xu_test = [x_test; u_test];
y_test_true = controlledsystem1(x_test, u_test); % 真实系统输出

% MATLAB网络预测
y_test_matlab = net_mn(xu_test);

% 导出权值和偏置
IW = net_mn.IW{1};  % 输入层到隐藏层权值 (30×5矩阵, 4状态+1输入)
b1 = net_mn.b{1};    % 隐藏层偏置 (30×1)
LW = net_mn.LW{2,1}; % 隐藏层到输出层权值 (1×30)
b2 = net_mn.b{2};    % 输出层偏置 (1×1)

% 导出归一化参数
% input_processParams = net_mn.inputs{1}.processParams{1}; % 输入归一化参数
% output_processParams = net_mn.outputs{2}.processParams{1}; % 输出反归一化参数
input_processSettings = net_mn.inputs{1}.processSettings{1}; % 通常存储归一化参数
output_processSettings = net_mn.outputs{2}.processSettings{1};

[A,input_processParams] = mapminmax(xu);    % 输入处理函数（应包含 'mapminmax'）
[B,output_processParams] = mapminmax(y);

% 手动计算预测
y_test_manual = manual_forward(IW, b1, LW, b2, input_processParams, output_processParams, xu_test);

% 计算误差
abs_error = abs(y_test_matlab - y_test_manual);
max_error = max(abs_error, [], 'all');
mse_error = mean(abs_error.^2, 'all');

disp(['最大误差: ', num2str(max_error)]);
disp(['均方误差(MSE): ', num2str(mse_error)]);

% 绘制部分结果对比
sample_points = 1:50;
figure;
plot(y_test_matlab(sample_points), 'b-o', 'LineWidth', 1.5, 'DisplayName', 'MATLAB net()');
hold on;
plot(y_test_manual(sample_points), 'r--x', 'LineWidth', 1, 'DisplayName', '手动计算');
plot(y_test_true(sample_points), 'k-.', 'LineWidth', 1, 'DisplayName', '真实系统');
legend;
title('MATLAB网络 vs 手动计算 vs 真实系统');
xlabel('样本点');
ylabel('输出');
grid on;
