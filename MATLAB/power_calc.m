filename = 'data3.csv';
data = readtable(filename); 

P = data{:,1}(:);
rpm0 = data{:,2}(:);
current0 = data{:,3}(:);
rpm1 = -data{:,4}(:);
current1 = -data{:,5}(:);

KT = 0.01562;
It0 = 20/16384*current0;
It1 = 20/16384*current1;
T0 = KT * It0;
T1 = KT * It1;
Pm0 = T0 * rpm0' /9.55;
Pm1 = T1 * rpm1' /9.55;

% 定义拟合模型的目标函数
% Ppre = Pm0 + Pm1 + k10*rpm0^2 + k20*T0^2 + k11*rpm1^2 + k21*T1^2 + c
%model = @(b, x) Pm0 + Pm1 + b(1)*x(:,1).^2 + b(2)*x(:,2).^2 + b(3)*x(:,3).^2 + b(4)*x(:,4).^2 + b(5);
model = @(b, x) (b(1)*x(:,1).^2 + b(2)*x(:,2).^2 + b(3)*x(:,3).^2 + b(4)*x(:,4).^2 + b(5)) + ...
                 (KT * 20 / 16384 * x(:,1) .* x(:,2)) / 9.55 + (KT * 20 / 16384 * x(:,3) .* x(:,4)) / 9.55;

% 构造设计矩阵 x，其中每行是 (rpm0, T0, rpm1, T1)
x = [rpm0, T0, rpm1, T1];

% disp('目标数据 P的维度：');
% disp(size(P));
% disp('设计矩阵 x的维度：');
% disp(size(x));

%K10,K20,K11,K21,c
initial_guess = [0.00019464, 758.6597, 0.00024501, 590.11, 4.653]; % 初始值：k10, k20, k11, k21, c

% 使用最小二乘拟合函数进行拟合
options = optimset('Display', 'off'); % 不显示中间过程
[b, resnorm, residual, exitflag, output] = lsqcurvefit(model, initial_guess, x, P, [], [], options);

% 输出拟合结果
disp('拟合系数：');
disp(['k10 = ', num2str(b(1)),';']);
disp(['k20 = ', num2str(b(2)),';']);
disp(['k11 = ', num2str(b(3)),';']);
disp(['k21 = ', num2str(b(4)),';']);
disp(['c = ', num2str(b(5)),';']);

% 计算拟合结果 Ppre
Ppre = model(b, x);

% % 绘制原始功率 P 的三维散点图
% figure;
% hold on;
% grid on;
% xlabel('RPM0');
% ylabel('RPM1');
% zlabel('Power');
% % 原始数据P的散点图
% scatter3(rpm0, rpm1, P, 'filled', 'r'); % 使用红色表示原始数据P
% % 拟合结果Ppre的散点图
% scatter3(rpm0, rpm1, Ppre, 'filled', 'b'); % 使用蓝色表示拟合结果Ppre
% % 添加图例
% legend('Original Power (P)', 'Fitted Power (Ppre)');
% title('Comparison of Original and Fitted Power in 3D Space');
% hold off;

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