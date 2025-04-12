%获取文件数据
filename = 'data3.csv';
data = readtable(filename); 

%数据传递
P = data{:,1}(:);%读取功率
rpm = data{:,2}(:);%电机转子转速
current = data{:,3}(:);%发送电流

Ct = 1.996e-6;

% 定义拟合模型的目标函数
% Ppre = Ct*Icmd*w + k1*rpm^2 + k2*Icmd^2
model = @(b, x) Ct.*x(:,1).*x(:,2) + b(1)*x(:,1).^2 + b(2)*x(:,2).^2;

% 构造设计矩阵 x，其中每行是 (rpm, current)
x = [rpm, current];

%初始值猜测（随意赋值）
initial_guess = [0.00019464, 758.6597]; % 初始值：k1, k2

% 使用最小二乘拟合函数进行拟合
options = optimset('Display', 'off'); % 不显示中间过程
[b, resnorm, residual, exitflag, output] = lsqcurvefit(model, initial_guess, x, P, [], [], options);

% 输出拟合结果
disp('拟合系数：');
disp(['k1 = ', num2str(b(1)),';']);
disp(['k2 = ', num2str(b(2)),';']);

% 计算拟合结果 Ppre
Ppre_raw = model(b, x);
Ppre = abs(Ppre_raw);

% 可视化拟合效果
figure;
scatter3(rpm, current, P, 'r', 'filled'); % 原始数据
hold on;
scatter3(rpm, current, Ppre, 'b', 'filled'); % 拟合数据
xlabel('rpm');
ylabel('current');
zlabel('P');
legend('原始数据', '拟合数据');
title('曲线拟合');
grid on;