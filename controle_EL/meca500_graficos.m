function d = meca500_graficos(entrada, pastaFiguras, mostrar)
% MECA500_GRAFICOS  Graficos exigidos no relatorio (plano v2, secao 5).
%
%   out = sim('Meca500_EL_controle');  meca500_graficos(out)
%   d = meca500_simular_sem_simulink(1); meca500_graficos(d)
%
% Gera: desejado x obtido (q, dq, ddq), erros (e, de, dde), torque de
% controle x torque calculado, termos da dinamica separados (inercial,
% centrifugo, Coriolis, atrito, gravitacional) com a parcela de cada um, e
% o caminho da ponta, deslocamentos/angulos da ponta (desejado x obtido),
% erro da ponta e a resposta dos ganhos automaticos. As figuras sao salvas em PNG em pastaFiguras.
%
%   meca500_graficos(out, pasta, false)   % so grava os PNG, sem abrir janelas
%                                         % (a central usa assim; para ver,
%                                         %  botao "Ver graficos" -> meca500_ver_graficos)
if nargin < 2 || isempty(pastaFiguras)
    pastaFiguras = fullfile(fileparts(mfilename('fullpath')), 'figuras');
end
if nargin < 3, mostrar = true; end
if ~mostrar
    % figuras criadas invisiveis e fechadas no fim (so ficam os PNG)
    antes = findall(0, 'Type', 'figure');
    padrao = get(0, 'DefaultFigureVisible');
    set(0, 'DefaultFigureVisible', 'off');
    limpar = onCleanup(@() fechar_novas(antes, padrao)); %#ok<NASGU>
end
if ~exist(pastaFiguras, 'dir'), mkdir(pastaFiguras); end
if isstruct(entrada) && isfield(entrada, 'qd')
    d = entrada;
else
    d = ler_simulink(entrada);
end
% Muitos pontos (passo variavel do Simulink) deixam os graficos lentos:
% usa no maximo 3000 instantes, igualmente espacados na lista.
nt0 = numel(d.t);
if nt0 > 3000
    idx = unique(round(linspace(1, nt0, 3000)));
    for c = fieldnames(d).'
        v = d.(c{1});
        if ~isnumeric(v) || isscalar(v), continue, end
        if size(v, 2) == nt0
            d.(c{1}) = v(:, idx);
        elseif size(v, 1) == nt0
            d.(c{1}) = v(idx, :);
        end
    end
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
f = meca500_figura('Termos da dinamica', [1200 800]);
termos = {d.Mddq, d.H1, d.H2, d.D, d.G};
rot = {'inercial M ddq', 'centrifugo H1', 'Coriolis H2', 'atrito D', 'gravitacional G'};
for j = 1:6
    subplot(3, 2, j); hold on; grid on;
    for k = 1:numel(termos), plot(t, termos{k}(j,:), 'LineWidth', 1.2); end
    title(nomesJ{j}); xlabel('t [s]'); ylabel('[N.m]');
    if j == 1, legend(rot, 'Location', 'northeast'); end
end
salvar(f, pastaFiguras, '08_termos_dinamica');

% Preponderancia: valor RMS de cada termo em cada junta
f = meca500_figura('Preponderancia dos termos', [900 450]);
% (para t >= 1.5 s, depois do transitorio do erro inicial, como no relatorio)
apos = t >= 1.5;
if ~any(apos), apos = true(size(t)); end
rms = zeros(6, numel(termos));
for k = 1:numel(termos), rms(:,k) = sqrt(mean(termos{k}(:,apos).^2, 2)); end
bar(rms); set(gca, 'YScale', 'log'); grid on;
set(gca, 'XTickLabel', nomesJ); ylabel('valor RMS [N.m] (escala log)');
legend(rot, 'Location', 'eastoutside');
title('Parcela de cada termo da equacao de Euler-Lagrange (RMS para t >= 1,5 s)');
salvar(f, pastaFiguras, '09_preponderancia');
fprintf('\nValor RMS de cada termo [N.m], t >= 1.5 s (linhas J1..J6):\n');
fprintf('%10s %10s %10s %10s %10s\n', 'inercial', 'centrif.', 'Coriolis', 'atrito', 'gravit.');
fprintf('%10.2e %10.2e %10.2e %10.2e %10.2e\n', rms.');

% Caminho da ponta
f = meca500_figura('Caminho da ponta', [800 600]);
plot3(d.pd(1,:), d.pd(2,:), d.pd(3,:), 'k--', 'LineWidth', 1.5); hold on;
plot3(d.p(1,:), d.p(2,:), d.p(3,:), 'r', 'LineWidth', 1.2);
axis equal; grid on; xlabel('x_0 [m]'); ylabel('y_0 [m]'); zlabel('z_0 [m]');
legend('desejado', 'obtido'); title('Ponta da ferramenta em {0}');
salvar(f, pastaFiguras, '10_caminho');

% Deslocamentos e angulos da ponta (cinematica direta de q_d e de q)
Pc = meca500_parametros(1);   % so a geometria (D-H, ferramenta) e usada aqui
nt = numel(t);
Xd = zeros(6, nt); X = zeros(6, nt); Eo = zeros(3, nt);
for k = 1:nt
    Td = meca500_cd(d.qd(:,k), Pc);  T = meca500_cd(d.q(:,k), Pc);
    Xd(:,k) = [Td(1:3,4); rpy(Td(1:3,1:3))];
    X(:,k)  = [T(1:3,4);  rpy(T(1:3,1:3))];
    Eo(:,k) = 0.5*(cross(T(1:3,1), Td(1:3,1)) + cross(T(1:3,2), Td(1:3,2)) + cross(T(1:3,3), Td(1:3,3)));
end
% Com a ferramenta vertical (tarefa 4: x_T para baixo) o pitch fica em 90 graus,
% singularidade dos angulos RPY (roll e yaw deixam de ser definidos). Nesse
% caso a orientacao e mostrada pelos angulos Z-Y-Z, que la nao sao singulares.
zyz = any(abs(Xd(5,:)) > deg2rad(80));
if zyz
    for k = 1:nt
        Td = meca500_cd(d.qd(:,k), Pc);  T = meca500_cd(d.q(:,k), Pc);
        Xd(4:6,k) = ang_zyz(Td(1:3,1:3));  X(4:6,k) = ang_zyz(T(1:3,1:3));
    end
end
Xd(4:6,:) = unwrap(Xd(4:6,:), [], 2)*180/pi;  X(4:6,:) = unwrap(X(4:6,:), [], 2)*180/pi;
Xd(1:3,:) = 1000*Xd(1:3,:);  X(1:3,:) = 1000*X(1:3,:);
nomesX = {'x [mm]', 'y [mm]', 'z [mm]', 'roll (em x) [graus]', 'pitch (em y) [graus]', 'yaw (em z) [graus]'};
if zyz
    nomesX(4:6) = {'Z-Y-Z: phi (em z) [graus]', 'Z-Y-Z: theta (em y'') [graus]', 'Z-Y-Z: psi (em z'''') [graus]'};
end
figura(t, Xd, X, 'desejado', 'obtido', '', ...
    'Ponta da ferramenta: deslocamentos e angulos (desejado x obtido)', nomesX, pastaFiguras, '11_ponta_xyz_rpy');
Ecart = [Xd(1:3,:) - X(1:3,:); Eo];   % erro de posicao [mm] e de orientacao [rad]
nomesE = {'e_x [mm]', 'e_y [mm]', 'e_z [mm]', 'e_o x [rad]', 'e_o y [rad]', 'e_o z [rad]'};
figura(t, Ecart, [], 'erro (desejado - obtido)', '', '', ...
    'Erro da ponta: posicao e orientacao', nomesE, pastaFiguras, '12_erro_ponta');

% Rotina automatica dos ganhos: resposta do erro de cada junta
c = Pc.ctrl;
f = meca500_figura('Ganhos automaticos', [900 450]);
tt = linspace(0, 3*c.ts, 600);
plot(tt, resposta(tt, c.wn, c.zeta), 'b', 'LineWidth', 1.5); hold on; grid on;
plot(tt([1 end]), c.criterio*[1 1], 'k--', tt([1 end]), -c.criterio*[1 1], 'k--');
plot(c.ts*[1 1], [-0.2 1], 'r:', 'LineWidth', 1.2);
xlabel('t [s]'); ylabel('e(t) / e(0)');
legend('erro normalizado', sprintf('faixa de %g%%', 100*c.criterio), '', ...
    sprintf('t_s = %.2f s', c.ts), 'Location', 'northeast');
title(sprintf('dde + K_d de + K_p e = 0:  \\omega_n = %.2f rad/s, \\zeta = %.2f, K_p = %.1f, K_d = %.2f', ...
    c.wn, c.zeta, c.Kp(1), c.Kd(1)));
salvar(f, pastaFiguras, '13_ganhos');

% Tarefa 4: forca/momento da bolinha na ponta e instante de pega/soltura
if isfield(d, 'FM') && any(d.FM(:) ~= 0)
    f = meca500_figura('Carga da bolinha', [1000 600]);
    subplot(3,1,1); plot(t, d.FM(1:3,:), 'LineWidth', 1.3); grid on;
    ylabel('F [N]'); legend('F_x', 'F_y', 'F_z', 'Location', 'northeast');
    title('Esforco da bolinha na ponta: F = m(g - a), M = r x_T x F  ->  Qext = J^T[F; M]');
    subplot(3,1,2); plot(t, 1000*d.FM(4:6,:), 'LineWidth', 1.3); grid on;
    ylabel('M [N.mm]'); legend('M_x', 'M_y', 'M_z', 'Location', 'northeast');
    subplot(3,1,3); plot(t, d.Qext, 'LineWidth', 1.2); grid on;
    ylabel('Q_{ext} [N.m]'); xlabel('t [s]'); legend(nomesJ, 'Location', 'eastoutside');
    salvar(f, pastaFiguras, '14_carga_bolinha');
end

ep = sqrt(sum((d.p - d.pd).^2, 1));
fprintf('Erro maximo da ponta: %.3e m;  apos 1.5 s: %.3e m\n', max(ep), max(ep(t > 1.5)));
fprintf('Figuras salvas em %s\n', pastaFiguras);
end

function figura(t, A, B, la, lb, yl, tit, nomes, pasta, arq)
f = meca500_figura(tit, [1200 800]);
for j = 1:6
    subplot(3, 2, j); hold on; grid on;
    plot(t, A(j,:), 'b', 'LineWidth', 1.4);
    if ~isempty(B), plot(t, B(j,:), 'r--', 'LineWidth', 1.2); end
    v = A(j,:);  if ~isempty(B), v = [v, B(j,:)]; end
    if ~isempty(B) && max(v) - min(v) < 1e-6   % constante: sem eixo de ruido numerico
        ylim(mean(v) + [-1 1]);
    end
    title(nomes{j}); xlabel('t [s]'); ylabel(yl);
    if j == 1
        if isempty(B), legend(la); else, legend(la, lb, 'Location', 'northeast'); end
    end
end
if exist('sgtitle', 'file'), sgtitle(tit); end
salvar(f, pasta, arq);
end

function a = ang_zyz(R)
% Angulos de Euler Z-Y-Z em rad: R = Rz(phi) Ry(theta) Rz(psi)
a = [atan2(R(2,3), R(1,3)); atan2(sqrt(R(1,3)^2 + R(2,3)^2), R(3,3)); atan2(R(3,2), -R(3,1))];
end

function a = rpy(R)
% Angulos roll-pitch-yaw (Z-Y-X) em rad
a = [atan2(R(3,2), R(3,3)); atan2(-R(3,1), sqrt(R(3,2)^2 + R(3,3)^2)); atan2(R(2,1), R(1,1))];
end

function e = resposta(t, wn, zeta)
% Resposta livre do erro com e(0) = 1, de(0) = 0
x = wn*t;
if abs(zeta-1) < 1e-9
    e = (1 + x).*exp(-x);
elseif zeta < 1
    wd = sqrt(1-zeta^2);
    e = exp(-zeta*x).*(cos(wd*x) + zeta/wd*sin(wd*x));
else
    r1 = -zeta + sqrt(zeta^2-1); r2 = -zeta - sqrt(zeta^2-1);
    e = (r2*exp(r1*x) - r1*exp(r2*x))/(r2 - r1);
end
end

function fechar_novas(antes, padrao)
% Fecha so as figuras de grafico criadas aqui. Nunca fecha janelas que ja
% existiam (a central app_meca500, o visualizador) nem janelas uifigure:
% a comparacao e feita objeto a objeto (setdiff com objetos graficos nao e
% confiavel e chegou a fechar a central).
set(0, 'DefaultFigureVisible', padrao);
todas = findall(0, 'Type', 'figure');
for k = 1:numel(todas)
    h = todas(k);
    if ~ishghandle(h), continue; end
    existia = false;
    for j = 1:numel(antes)
        if ishghandle(antes(j)) && h == antes(j), existia = true; break; end
    end
    if existia || eh_uifigure(h), continue; end
    try, close(h); catch, end
end
end

function sim = eh_uifigure(h)
sim = false;
try
    sim = matlab.ui.internal.isUIFigure(h);
catch
    try, sim = isempty(get(h, 'Number')); catch, end   % uifigure nao tem numero
end
end

function salvar(f, pasta, nome)
try
    meca500_salvar_png(f, fullfile(pasta, [nome '.png']));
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
try, [~, d.FM] = pega('sim_FM'); catch, end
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
