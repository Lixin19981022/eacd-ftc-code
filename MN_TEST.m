%% 训练网络
clear all;clc;close all
n = 2;m = 1;

%训练数据生成
sample_num = 8000;
% x = 0.4*rand(n,sample_num)-0.2;
% u = 0.6*rand(m,sample_num)-0.3;
x = 1*rand(n,sample_num)-0.5;
u = 1*rand(m,sample_num)-0.5;

a=0.4;b=0.08;
noise_amp_theta = 0.1;noise_amp_theta_dot = 0.1;
noise_amp_u = 0.1;  % 控制噪声幅度

s1=-a:b:a;
s2=-a:b:a;
c=-a:b:a;
[x1,x2,u] = ndgrid(s1,s2,c);
x1 = reshape(x1,1,[]);

x2 = reshape(x2,1,[]);

u = reshape(u,1,[]);

x=[x1;x2];
xu = [x;u];
y = controlledsystem1(x,u);

x1 = x1 + noise_amp_theta * randn(size(x1));
x2 = x2 + noise_amp_theta_dot * randn(size(x2));
u = u + noise_amp_u * randn(size(u));  % 含噪控制信号
y = y + [noise_amp_theta * randn(size(y(1,:)));noise_amp_theta_dot * randn(size(y(2,:)))];

%训练参数配置
net_mn = feedforwardnet(30,'trainbr');%trainlm
net_mn.layers{1}.transferFcn = 'tansig';
net_mn.trainParam.epochs=2000; %最大训练次数
net_mn.trainParam.goal=1e-9; %停止误差
net_mn.trainParam.min_grad = 1e-8;
net_mn.divideParam.trainRatio = 0.6;
net_mn.divideParam.valRatio = 0.2;
net_mn.divideParam.testRatio = 0.2;

[net_mn,trgd]=train(net_mn,xu,y);


%%
%%%%%%%%%%%%%%%
% 计算测试集的MSE（使用测试集索引）
train_mse = trgd.perf(1:trgd.best_epoch+1); % 训练集MSE
test_mse = trgd.tperf(1:trgd.best_epoch+1); % 测试集MSE
goal = trgd.goal*ones(1,length(train_mse));
figure(1);
plot(1:length(train_mse), train_mse, 'b-', 1:length(test_mse), test_mse, 'r--', 1:length(test_mse), goal, 'k--','LineWidth', 1);
grid on;
xlabel('Epoch', 'FontSize', 12);
ylabel('MSE', 'FontSize', 12);
legend('训练集', '测试集', 'Goal');

%save('net_mn.mat','net_mn')
%% 根据权值参数手动验证
% 提取网络参数
input_weights = net_mn.IW{1,1};   % 输入层到隐藏层权值 (30x5)
hidden_bias = net_mn.b{1};        % 隐藏层偏置 (30x1)
output_weights = net_mn.LW{2,1};  % 隐藏层到输出层权值 (1x30)
output_bias = net_mn.b{2};        % 输出层偏置 (1x1)

% 提取归一化参数
input_processParams = net_mn.input.processSettings{1}; 
output_processParams = net_mn.output.processSettings{1};

% 输入归一化
raw_sample = xu(:,1:5);  % 原始输入样本 (5x1)
normalized_sample = mapminmax('apply', raw_sample, input_processParams);

% 手动前向传播 ----
hidden_input = input_weights * normalized_sample + hidden_bias; % (30x1)
hidden_output = tansig(hidden_input);                           % (30x1)
manual_output_normalized = output_weights * hidden_output + output_bias; % (1x1)

% 输出反归一化
manual_output = mapminmax('reverse', manual_output_normalized, output_processParams);

% ---- 对比结果 ----
matlab_output = net_mn(raw_sample);  % MATLAB网络输出

disp('手动计算输出:');
disp(manual_output);
disp('MATLAB网络输出:');
disp(matlab_output);
disp('误差:');
disp(abs(manual_output - matlab_output));
%% 梯度计算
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

% 输入样本（以第一个样本为例）
xu_raw = xu(:,2);  % 原始输入 (5x1)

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
gradient = diag(dy_dz2) * (dz2_da1 * diag(da1_dz1) * dz1_dxnorm * dxnorm_dxu); % (1x5)

% 显示结果
disp('网络辨识的输出对输入xu的梯度:');
disp(gradient);

%真实梯度
disp('真实的输出对输入xu的梯度:');
disp(0.5*0.05*cos(xu_raw(3,:)));
