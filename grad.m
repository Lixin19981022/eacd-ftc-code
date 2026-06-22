function gradient = grad(x, u, input_weights,hidden_bias,output_weights,output_bias,input_xmin,input_xmax,output_ymin,output_ymax)
% 梯度计算
% % 提取网络参数
% input_weights = net_mn.IW{1,1};   % W1 (30x5)
% hidden_bias = net_mn.b{1};        % b1 (30x1)
% output_weights = net_mn.LW{2,1};  % W2 (1x30)
% output_bias = net_mn.b{2};        % b2 (1x1)
% 
% % 提取归一化参数
% input_xmin = net_mn.input.processSettings{1}.xmin;  % (5x1)
% input_xmax = net_mn.input.processSettings{1}.xmax;  % (5x1)
% output_ymin = net_mn.output.processSettings{1}.xmin; % 标量
% output_ymax = net_mn.output.processSettings{1}.xmax; % 标量

xu = [x;u];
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
gradient = diag(dy_dz2) * (dz2_da1 * diag(da1_dz1) * dz1_dxnorm * dxnorm_dxu); % (1x5)

