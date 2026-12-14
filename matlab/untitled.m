% Run from any MATLAB working directory. Units: rad, N*m.
folder = fileparts(mfilename('fullpath'));
T = readtable(fullfile(folder, 'paired_gravity.csv'));
q = T.q_mean_rad;
y = T.tau_average_Nm;
X = [cos(q), sin(q)];
coef = X \ y;
fit = X * coef;
fprintf('A=%.6f, B=%.6f N*m; RMSE=%.6f N*m; cond=%.3f\n', ...
    coef(1), coef(2), sqrt(mean((y-fit).^2)), cond(X));
figure;
tiledlayout(2,1);
nexttile;
plot(q,T.tau_forward_Nm,'o-',q,T.tau_reverse_Nm,'s-',q,y,'d-');
hold on;
gridq = linspace(min(q),max(q),200)';
plot(gridq,[cos(gridq),sin(gridq)]*coef,'-');
grid on; xlabel('Encoder position (rad)'); ylabel('Torque (N*m)');
legend('Forward','Reverse','Pair average','Least squares','Location','best');
nexttile;
plot(q,y-fit,'o-'); yline(0); grid on;
xlabel('Encoder position (rad)'); ylabel('Residual (N*m)');
exportgraphics(gcf,fullfile(folder,'gravity_fit.png'),'Resolution',180);
% Preliminary coefficients only: no independent validation has been done.
% Do not extrapolate or deploy directly to motor control.