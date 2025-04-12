%获取文件数据
filename = 'data2.csv';
data = readtable(filename); 

%数据传递
P = data{:,1}(:);%读取功率
rpm0 = data{:,2}(:);%电机转子转速
rpm1 = data{:,4}(:);
current0 = data{:,3}(:);%发送电流
current1 = data{:,5}(:);

Ct = 1.996e-6;

% 定义拟合模型的目标函数
% Ppre = Ct*Icmd0*w0 + k1*rpm0^2 + k2*Icmd0^2 + Ct*Icmd1*w1 + k1*rpm1^2 + k2*Icmd1^2
model = @(b, x) (Ct.*x(:,1).*x(:,2) + b(1)*x(:,1).^2 + b(2)*x(:,2).^2)+(Ct.*x(:,3).*x(:,4) + b(3)*x(:,3).^2 + b(4)*x(:,4).^2);

% 构造设计矩阵 x，其中每行是 (rpm0, current0,rpm1, current1)
x = [rpm0, current0,rpm1, current1];

%初始值猜测（随意赋值）
initial_guess = [0.00019464, 758.6597,0.00019464, 758.6597]; % 初始值：k10, k20, k11, k21

% 使用最小二乘拟合函数进行拟合
options = optimset('Display', 'off'); % 不显示中间过程
[b, resnorm, residual, exitflag, output] = lsqcurvefit(model, initial_guess, x, P, [], [], options);

% 输出拟合结果
disp('拟合系数：');
disp(['k10 = ', num2str(b(1)),';']);
disp(['k20 = ', num2str(b(2)),';']);
disp(['k11 = ', num2str(b(3)),';']);
disp(['k21 = ', num2str(b(4)),';']);

% 计算拟合结果 Ppre
Ppre_raw = model(b, x);
Ppre = abs(Ppre_raw);

% 可视化拟合效果
figure;
scatter3(rpm0, rpm1, P, 'r', 'filled'); % 原始数据
hold on;
scatter3(rpm0, rpm1, Ppre, 'b', 'filled'); % 拟合数据
xlabel('rpm0');
ylabel('rpm1');
zlabel('P');
legend('原始数据', '拟合数据');
title('曲线拟合');
grid on;