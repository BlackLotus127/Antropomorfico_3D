function d = meca500_graficos(entrada, pastaFiguras)
% MECA500_GRAFICOS  Graficos exigidos no relatorio (plano v2, secao 5).
%
%   out = sim('Meca500_EL_controle');  meca500_graficos(out)
%   d = meca500_simular_sem_simulink(1); meca500_graficos(d)
%
% Gera: desejado x obtido (q, dq, ddq), erros (e, de, dde), torque de
% controle x torque calculado, termos da dinamica separados (inercial,
% centrifugo, Coriolis, atrito, gravitacional) com a parcela de cada um, e
% o caminho da ponta. As figuras sao salvas em PNG em pastaFiguras.
if nargin < 2, pastaFiguras = fullfile(fileparts(mfilename('fullpath')), 'figuras'); end
if ~exist(pastaFiguras, 'dir'), mkdir(pastaFiguras); end
if isstruct(entrada) && isfield(entrada, 'qd')
    d = entrada;
else
    d = ler_simulink(entrada);
end
t = d.t(:).';
nomesJ = {'J1','J2','J3','J4','J5','J6'};

figura(t, d.qd, d.q, 'q_d (desejado)', 'q (obtido)', '\theta [rad]', ...
    'Posicoes angulares: desejado x obtido', nomesJ, pastaFiguras, '01_q');
figura(t, d.dqd, d.dq, 'dq_d', 'dq', '\omega [rad/s]', ...
    'Velocidades angulares: desejado x obtido', nomesJ, pastaFiguras, '02_dq');
figura(t, d.ddqd, d.ddq, 'ddq_d', 'ddq', '\alpha [rad/s^2]', ...
    'Aceleracoes angulares: desejado x obtido', nomesJ, pastaFiguras, '03_ddq');
figura(t, d.e, [], 'e = q_d - q', '', 'erro [rad]', 'Erro de posicao por junta', ...
    nomesJ, pastaFiguras, '04_erro_q');
figura(t, d.de, [], 'de = dq_d - dq', '', 'erro [rad/s]', 'Erro de velocidade por junta', ...
    nomesJ, pastaFiguras, '05_erro_dq');
figura(t, d.dde, [], 'dde = ddq_d - ddq', '', 'erro [rad/s^2]', 'Erro de aceleracao por junta', ...
    nomesJ, pastaFiguras, '06_erro_ddq');
figura(t, d.tauc, d.taucalc, '\tau_c (saida do controlador)', '\tau calculado em q_d', ...
    '\tau [N.m]', 'Torque de controle x torque calculado', nomesJ, pastaFiguras, '07_torque');

% Termos da dinamica separados
f = figure('Name', 'Termos da dinamica', 'Color', 'w', 'Position', [50 50 1200 800]);
termos = {d.Mddq, d.H1, d.H2, d.D, d.G};
rot = {'inercial M ddq', 'centrifugo H1', 'Coriolis H2', 'atrito D', 'gravitacional G'};
for j = 1:6
    subplot(3, 2, j); hold on; grid on;
    for k = 1:numel(termos), plot(t, termos{k}(j,:), 'LineWidth', 1.2); end
    title(nomesJ{j}); xlabel('t [s]'); ylabel('[N.m]');
    if j == 1, legend(rot, 'Location', 'best'); end
end
salvar(f, pastaFiguras, '08_termos_dinamica');

% Preponderancia: valor RMS de cada termo em cada junta
f = figure('Name', 'Preponderancia dos termos', 'Color', 'w', 'Position', [60 60 900 450]);
rms = zeros(6, numel(termos));
for k = 1:numel(termos), rms(:,k) = sqrt(mean(termos{k}.^2, 2)); end
bar(rms); set(gca, 'YScale', 'log'); grid on;
set(gca, 'XTickLabel', nomesJ); ylabel('valor RMS [N.m] (escala log)');
legend(rot, 'Location', 'bestoutside');
title('Parcela de cada termo da equacao de Euler-Lagrange');
salvar(f, pastaFiguras, '09_preponderancia');
fprintf('\nValor RMS de cada termo [N.m] (linhas J1..J6):\n');
fprintf('%10s %10s %10s %10s %10s\n', 'inercial', 'centrif.', 'Coriolis', 'atrito', 'gravit.');
fprintf('%10.2e %10.2e %10.2e %10.2e %10.2e\n', rms.');

% Caminho da ponta
f = figure('Name', 'Caminho da ponta', 'Color', 'w', 'Position', [70 70 800 600]);
plot3(d.pd(1,:), d.pd(2,:), d.pd(3,:), 'k--', 'LineWidth', 1.5); hold on;
plot3(d.p(1,:), d.p(2,:), d.p(3,:), 'r', 'LineWidth', 1.2);
axis equal; grid on; xlabel('x_0 [m]'); ylabel('y_0 [m]'); zlabel('z_0 [m]');
legend('desejado', 'obtido'); title('Ponta da ferramenta em {0}');
salvar(f, pastaFiguras, '10_caminho');

ep = sqrt(sum((d.p - d.pd).^2, 1));
fprintf('Erro maximo da ponta: %.3e m;  apos 1.5 s: %.3e m\n', max(ep), max(ep(t > 1.5)));
fprintf('Figuras salvas em %s\n', pastaFiguras);
end

function figura(t, A, B, la, lb, yl, tit, nomes, pasta, arq)
f = figure('Name', tit, 'Color', 'w', 'Position', [40 40 1200 800]);
for j = 1:6
    subplot(3, 2, j); hold on; grid on;
    plot(t, A(j,:), 'b', 'LineWidth', 1.4);
    if ~isempty(B), plot(t, B(j,:), 'r--', 'LineWidth', 1.2); end
    title(nomes{j}); xlabel('t [s]'); ylabel(yl);
    if j == 1
        if isempty(B), legend(la); else, legend(la, lb, 'Location', 'best'); end
    end
end
if exist('sgtitle', 'file'), sgtitle(tit); end
salvar(f, pasta, arq);
end

function salvar(f, pasta, nome)
try
    print(f, fullfile(pasta, [nome '.png']), '-dpng', '-r110');
catch
end
end

function d = ler_simulink(out)
% Le os blocos "To Workspace" (variaveis sim_*) do modelo Simulink.
pega = @(n) serie(out, n);
[d.t, d.qd] = pega('sim_q_d');
[~, d.dqd]  = pega('sim_dq_d');  [~, d.ddqd] = pega('sim_ddq_d');
[~, d.q]    = pega('sim_q');     [~, d.dq]   = pega('sim_dq');   [~, d.ddq] = pega('sim_ddq');
[~, d.tauc] = pega('sim_tau_c'); [~, d.taucalc] = pega('sim_tau_calculado');
[~, d.Mddq] = pega('sim_M');     [~, d.H1] = pega('sim_H1'); [~, d.H2] = pega('sim_H2');
[~, d.D]    = pega('sim_D');     [~, d.G]  = pega('sim_G');  [~, d.Qext] = pega('sim_Qext');
[~, d.pd]   = pega('sim_p_d');   [~, d.p]  = pega('sim_p');
[~, d.e]    = pega('sim_e');     [~, d.de] = pega('sim_de'); [~, d.dde] = pega('sim_dde');
end

function [t, X] = serie(out, nome)
ts = out.get(nome);
t = ts.Time(:).';
X = squeeze(ts.Data);
if size(X, 2) ~= numel(t), X = X.'; end
% interpola para a base de tempo de q_d (todas as series no mesmo t)
persistent tbase
if strcmp(nome, 'sim_q_d'), tbase = t; end
if ~isempty(tbase) && numel(t) ~= numel(tbase)
    X = interp1(t, X.', tbase).'; t = tbase;
end
end
