function R = gerar_figuras_matlab(usar_simulink, pasta, arq_resultados)
% GERAR_FIGURAS_MATLAB  Repete no MATLAB/Simulink as simulacoes das figuras do
% relatorio e salva as mesmas figuras, com o nome da figura do Octave + "-matlab".
%
%   gerar_figuras_matlab                     % simula as 5 tarefas no Simulink e desenha
%   gerar_figuras_matlab(true, pasta)        % idem, salvando em outra pasta
%   gerar_figuras_matlab([], [], arq)        % so redesenha a partir do .mat salvo
%
% 1) monta e simula no Simulink (Meca500_EL_controle.slx) os MESMOS casos das
%    figuras do relatorio: ts = 0,5 s, criterio 2 %, zeta = 1, incerteza 0,
%    5a ordem, erro inicial (2, -2, 2, 0, 0, 0) graus e SEM a descida inicial
%    (as figuras do Octave foram geradas antes dela);
% 2) salva os resultados em tempdir/meca500_figuras_matlab.mat;
% 3) desenha e salva cada figura (fundo branco) em relatorio/Figuras;
% 4) imprime a tabela com os numeros do MATLAB ao lado dos do relatorio.
%
% Nao altera nenhum arquivo do programa: a descida e desligada so no modelo
% aberto na memoria (InitFcn), que e fechado sem salvar.
aqui = fileparts(mfilename('fullpath'));
raiz = fileparts(aqui);
addpath(aqui, raiz);
if nargin < 1 || isempty(usar_simulink), usar_simulink = true; end
if nargin < 2 || isempty(pasta), pasta = fullfile(raiz, 'relatorio', 'Figuras'); end
if nargin < 3, arq_resultados = ''; end
if ~exist(pasta, 'dir'), mkdir(pasta); end

% Figuras do relatorio, por tarefa (as demais nao dependem de simulacao)
figs = {{'01_q','04_erro_q','07_torque','08_termos_dinamica','09_preponderancia','10_caminho','11_ponta_xyz_rpy','12_erro_ponta'}, ...
        {'01_q','04_erro_q','07_torque','08_termos_dinamica','09_preponderancia','10_caminho','11_ponta_xyz_rpy','12_erro_ponta'}, ...
        {'01_q','04_erro_q','07_torque','08_termos_dinamica','09_preponderancia','10_caminho','11_ponta_xyz_rpy','12_erro_ponta'}, ...
        {'04_erro_q','09_preponderancia','10_caminho','14_carga_bolinha'}, ...
        {'01_q','04_erro_q','07_torque','08_termos_dinamica','09_preponderancia','10_caminho','11_ponta_xyz_rpy','12_erro_ponta'}};

%% 1) e 2) Simulacoes (ou leitura do .mat)
if ~isempty(arq_resultados)
    S = load(arq_resultados);  R = S.R;
    fprintf('Resultados lidos de %s\n', arq_resultados);
elseif usar_simulink
    R = cell(1, 5);
    for tipo = 1:5
        fprintf('\n=== Tarefa %d: montando e simulando no Simulink ===\n', tipo);
        tic;  d = simular_simulink(tipo);  fprintf('    simulacao: %.0f s\n', toc);
        R{tipo} = posprocessar(d, tipo);
    end
    arq = fullfile(tempdir, 'meca500_figuras_matlab.mat');
    save(arq, 'R');
    fprintf('\nResultados salvos em %s\n(para so redesenhar: gerar_figuras_matlab([], [], ''%s''))\n', arq, arq);
else
    error('Sem Simulink, informe o .mat salvo: gerar_figuras_matlab([], [], arquivo)');
end

%% 3) Figuras
fprintf('\n=== Figuras em %s ===\n', pasta);
for tipo = 1:5
    if isempty(R{tipo}), continue; end
    for k = 1:numel(figs{tipo})
        desenhar(R{tipo}, figs{tipo}{k}, fullfile(pasta, sprintf('t%d_%s-matlab.png', tipo, figs{tipo}{k})));
    end
end

%% 4) Tabela de comparacao
tabela(R);
end

%% ======================= simulacao no Simulink ==========================
function d = simular_simulink(tipo)
o = struct('ts', 0.5, 'criterio', 0.02, 'zeta', 1.0, 'incerteza', 0, ...
    'ordem', 5, 'referenciaisDH', false);
modelo = meca500_montar_simulink(tipo, o);          % monta como a interface
P = sem_descida(evalin('base', 'P'));
assignin('base', 'P_figuras', P);
% O InitFcn recria P a cada simulacao: no fim dele, usa a versao sem descida.
set_param(modelo, 'InitFcn', [get_param(modelo, 'InitFcn') ' P = P_figuras;']);
S = P.tarefa;
set_param(modelo, 'StopTime', num2str(S.tInicio + S.duracao + S.tFinal));
try, set_param(modelo, 'EnablePacing', 'off'); catch, end   % so o ritmo; nao muda resultados
out = sim(modelo);
close_system(modelo, 0);                              % fecha sem salvar
d = ler_sinais(out);
d.P = P;
end

function P = sem_descida(P)
% Mesma linha do tempo das figuras do Octave: 0,5 s parado, percurso, 1 s parado.
S = P.tarefa;
if isfield(S, 'aproximacao') && S.aproximacao.distancia > 0
    S.tInicio = S.tInicio - S.aproximacao.duracao;
    S.aproximacao.distancia = 0;
    P.tarefa = S;
    T0 = meca500_tarefa(0, P);                        % pose inicial do percurso
    q0 = meca500_ci(T0, P, zeros(6,1));
    P.q0 = q0 + P.erroInicial;
    P.qref0 = q0;
end
end

function d = ler_sinais(out)
% Le os blocos To Workspace (sim_*) e passa tudo para uma grade de 5 ms,
% a mesma das simulacoes do Octave.
nomes = {'qd','q_d'; 'dqd','dq_d'; 'ddqd','ddq_d'; 'q','q'; 'dq','dq'; 'ddq','ddq';
         'e','e'; 'de','de'; 'dde','dde'; 'tauc','tau_c'; 'taucalc','tau_calculado';
         'Mddq','M'; 'H1','H1'; 'H2','H2'; 'D','D'; 'G','G'; 'Qext','Qext';
         'pd','p_d'; 'p','p'; 'FM','FM'};
ts = out.get('sim_q_d');
tf = ts.Time(end);
d.t = 0:0.005:tf;
if d.t(end) < tf - 1e-9, d.t(end+1) = tf; end
for k = 1:size(nomes, 1)
    try
        s = out.get(['sim_' nomes{k,2}]);
    catch
        continue
    end
    X = squeeze(s.Data);
    t = s.Time(:);
    if size(X, 1) ~= numel(t), X = X.'; end
    [t, i] = unique(t, 'last');                       % passo variavel: tempos repetidos
    d.(nomes{k,1}) = interp1(t, X(i,:), d.t(:), 'linear', 'extrap').';
end
end

%% ======================= pos-processamento ==============================
function d = posprocessar(d, tipo)
% Deslocamentos, angulos e erro de orientacao da ponta pela cinematica direta
% (as mesmas contas de meca500_graficos).
Pc = meca500_parametros(tipo, 1);
nt = numel(d.t);
Xd = zeros(6, nt);  X = zeros(6, nt);  Eo = zeros(3, nt);
for k = 1:nt
    Td = meca500_cd(d.qd(:,k), Pc);  T = meca500_cd(d.q(:,k), Pc);
    Xd(:,k) = [Td(1:3,4); rpy(Td(1:3,1:3))];  X(:,k) = [T(1:3,4); rpy(T(1:3,1:3))];
    Eo(:,k) = 0.5*(cross(T(1:3,1), Td(1:3,1)) + cross(T(1:3,2), Td(1:3,2)) + cross(T(1:3,3), Td(1:3,3)));
end
d.zyz = any(abs(Xd(5,:)) > deg2rad(80));
if d.zyz
    for k = 1:nt
        Td = meca500_cd(d.qd(:,k), Pc);  T = meca500_cd(d.q(:,k), Pc);
        Xd(4:6,k) = ang_zyz(Td(1:3,1:3));  X(4:6,k) = ang_zyz(T(1:3,1:3));
    end
end
d.Xd = Xd;  d.X = X;  d.Eo = Eo;
if ~isfield(d, 'e'), d.e = d.qd - d.q; end
if ~isfield(d, 'FM'), d.FM = zeros(6, nt); end
d.tipo = tipo;
if isfield(d, 'P'), d = rmfield(d, 'P'); end
end

function a = rpy(R)
a = [atan2(R(3,2), R(3,3)); atan2(-R(3,1), sqrt(R(3,2)^2 + R(3,3)^2)); atan2(R(2,1), R(1,1))];
end

function a = ang_zyz(R)
a = [atan2(R(2,3), R(1,3)); atan2(sqrt(R(1,3)^2 + R(2,3)^2), R(3,3)); atan2(R(3,2), -R(3,1))];
end

%% ======================= figuras ========================================
function desenhar(d, nome, arq)
AZUL = [31 95 191]/255;  VERM = [214 39 40]/255;
CORES5 = [31 95 191; 224 123 0; 42 157 60; 142 68 173; 192 57 43]/255;
J = {'Junta 1','Junta 2','Junta 3','Junta 4','Junta 5','Junta 6'};
t = d.t(:).';
rot5 = {'inercial M q̈', 'centrífugo H_1', 'Coriolis H_2', 'atrito D', 'gravitacional G'};
switch nome
    case '01_q'
        f = seis(t, d.qd, d.q, 'q_d (desejado)', 'q (obtido)', '[rad]', J, AZUL, VERM);
    case '04_erro_q'
        f = seis(t, d.e, [], 'e = q_d - q', '', '[rad]', J, AZUL, VERM);
    case '07_torque'
        f = seis(t, d.tauc, d.taucalc, '\tau_c (saída do controlador)', '\tau calculado em q_d', ...
            '[N·m]', J, AZUL, VERM);
    case '08_termos_dinamica'
        termos = {d.Mddq, d.H1, d.H2, d.D, d.G};
        f = nova_figura(1000, 720);
        h = [];
        for j = 1:6
            ax = subplot(3, 2, j);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'off');
            for k = 1:5
                hk = plot(ax, t, termos{k}(j,:), 'Color', CORES5(k,:), 'LineWidth', 1.3);
                if j == 1, h(end+1) = hk; end %#ok<AGROW>
            end
            title(ax, J{j});  ylabel(ax, '[N·m]');
            if j >= 5, xlabel(ax, 't [s]'); end
            estilo(ax);
        end
        legenda_topo(f, h, rot5);
    case '09_preponderancia'
        termos = {d.Mddq, d.H1, d.H2, d.D, d.G};
        apos = t >= 1.5;
        rms = zeros(6, 5);
        for k = 1:5, rms(:,k) = sqrt(mean(termos{k}(:,apos).^2, 2)); end
        f = nova_figura(900, 420);
        ax = axes('Parent', f, 'Position', [0.08 0.12 0.66 0.82]);
        hb = bar(ax, max(rms, 1e-12), 'grouped');
        for k = 1:5, set(hb(k), 'FaceColor', CORES5(k,:), 'EdgeColor', 'none', 'BaseValue', 1e-9); end
        set(ax, 'YScale', 'log', 'XTick', 1:6, 'XTickLabel', J);
        ylim(ax, [1e-9 10^ceil(log10(max(rms(:))))]);
        ylabel(ax, 'valor RMS [N·m] (escala log)');
        grid(ax, 'on');  set(ax, 'XGrid', 'off', 'YMinorGrid', 'off');  box(ax, 'off');  estilo(ax);
        lg = legend(ax, hb, rot5, 'Location', 'northeastoutside');
        set(lg, 'Box', 'off');
    case '10_caminho'
        pd = 1000*d.pd;  p = 1000*d.p;
        f = nova_figura(700, 560);
        ax = axes('Parent', f);  hold(ax, 'on');  grid(ax, 'on');
        h1 = plot3(ax, pd(1,:), pd(2,:), pd(3,:), '--', 'Color', 'k', 'LineWidth', 1.6);
        h2 = plot3(ax, p(1,:), p(2,:), p(3,:), '-', 'Color', VERM, 'LineWidth', 1.2);
        plot3(ax, p(1,1), p(2,1), p(3,1), 'o', 'Color', VERM, 'MarkerFaceColor', VERM, 'MarkerSize', 4);
        xlabel(ax, 'x_0 [mm]');  ylabel(ax, 'y_0 [mm]');  zlabel(ax, 'z_0 [mm]');
        faixa = (max([pd p], [], 2) - min([pd p], [], 2)).';
        caixa = max(faixa, 0.15*max(faixa));          % eixo muito curto: alonga a caixa
        set(ax, 'DataAspectRatio', max(faixa, 1e-6)./caixa);
        axis(ax, 'tight');
        view(ax, 30, 25);  estilo(ax);
        lg = legend(ax, [h1 h2], {'desejado', 'obtido'}, 'Location', 'northwest');
        set(lg, 'Box', 'off');
    case '11_ponta_xyz_rpy'
        Xd = d.Xd;  X = d.X;
        Xd(4:6,:) = unwrap(Xd(4:6,:), [], 2)*180/pi;  X(4:6,:) = unwrap(X(4:6,:), [], 2)*180/pi;
        Xd(1:3,:) = 1000*Xd(1:3,:);  X(1:3,:) = 1000*X(1:3,:);
        nomesX = {'x [mm]', 'y [mm]', 'z [mm]', 'roll (em x) [°]', 'pitch (em y) [°]', 'yaw (em z) [°]'};
        if d.zyz
            nomesX(4:6) = {'Z-Y-Z: \phi (em z) [°]', 'Z-Y-Z: \theta (em y'') [°]', 'Z-Y-Z: \psi (em z'''') [°]'};
        end
        ordem = [1 4 2 5 3 6];
        f = nova_figura(1000, 720);
        for i = 1:6
            j = ordem(i);
            ax = subplot(3, 2, i);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'off');
            h1 = plot(ax, t, Xd(j,:), '-', 'Color', AZUL, 'LineWidth', 1.5);
            h2 = plot(ax, t, X(j,:), '--', 'Color', VERM, 'LineWidth', 1.2);
            title(ax, nomesX{j});
            faixa = max(max(Xd(j,:)) - min(Xd(j,:)), max(X(j,:)) - min(X(j,:)));
            if faixa < 0.5
                m = 0.5*(mean(Xd(j,:)) + mean(X(j,:)));  ylim(ax, m + [-1 1]);
            end
            if i >= 5, xlabel(ax, 't [s]'); end
            estilo(ax);
            if i == 1, hl = [h1 h2]; end
        end
        legenda_topo(f, hl, {'desejado', 'obtido'});
    case '12_erro_ponta'
        Ep = 1000*(d.Xd(1:3,:) - d.X(1:3,:));
        Eo = d.Eo*180/pi;
        dados = {Ep(1,:), Eo(1,:), Ep(2,:), Eo(2,:), Ep(3,:), Eo(3,:)};
        nomesE = {'e_x [mm]', 'e_{o,x} [°]', 'e_y [mm]', 'e_{o,y} [°]', 'e_z [mm]', 'e_{o,z} [°]'};
        f = nova_figura(1000, 720);
        for i = 1:6
            ax = subplot(3, 2, i);  grid(ax, 'on');  hold(ax, 'on');  box(ax, 'off');
            plot(ax, t, dados{i}, '-', 'Color', AZUL, 'LineWidth', 1.4);
            title(ax, nomesE{i});
            if i >= 5, xlabel(ax, 't [s]'); end
            estilo(ax);
        end
    case '14_carga_bolinha'
        f = nova_figura(900, 700);
        c = {'x', 'y', 'z'};
        dados = {d.FM(1:3,:), 1000*d.FM(4:6,:), d.Qext};
        rots  = {strcat('F_', c), strcat('M_', c), J};
        ylab  = {'F [N]', 'M [N·mm]', 'Q_{ext} [N·m]'};
        for i = 1:3
            y0 = 0.70 - (i-1)*0.30;
            ax = axes('Parent', f, 'Position', [0.10 y0 0.68 0.25]);
            hold(ax, 'on');  grid(ax, 'on');  box(ax, 'off');
            h = [];
            for k = 1:size(dados{i}, 1)
                h(end+1) = plot(ax, t, dados{i}(k,:), 'LineWidth', 1.3); %#ok<AGROW>
            end
            xlim(ax, [t(1) t(end)]);  ylabel(ax, ylab{i});
            if i == 3, xlabel(ax, 't [s]'); else, set(ax, 'XTickLabel', []); end
            estilo(ax);
            lg = legend(ax, h(:), rots{i});
            set(lg, 'Box', 'off', 'Units', 'normalized', 'Location', 'none');
            p = get(lg, 'Position');
            set(lg, 'Position', [0.80, y0 + 0.25 - p(4), p(3), p(4)]);
            set(ax, 'Position', [0.10 y0 0.68 0.25]);   % a legenda nao pode encolher o eixo
        end
    otherwise
        return
end
salvar_figura(f, arq);
end

function f = seis(t, A, B, la, lb, yl, J, AZUL, VERM)
% Seis paineis (3 x 2), um por junta: desejado (azul) x obtido (vermelho tracejado)
f = nova_figura(1000, 720);
h = [];
for j = 1:6
    ax = subplot(3, 2, j);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'off');
    h1 = plot(ax, t, A(j,:), '-', 'Color', AZUL, 'LineWidth', 1.5);
    if ~isempty(B), h2 = plot(ax, t, B(j,:), '--', 'Color', VERM, 'LineWidth', 1.2); end
    title(ax, J{j});  ylabel(ax, yl);
    if j >= 5, xlabel(ax, 't [s]'); end
    estilo(ax);
    if j == 1
        h = h1;  if ~isempty(B), h = [h1 h2]; end
    end
end
if isempty(B), legenda_topo(f, h, {la}); else, legenda_topo(f, h, {la, lb}); end
end

function f = nova_figura(largura, altura)
f = figure('Visible', 'off', 'Color', 'w', 'Position', [50 50 largura altura]);
try, theme(f, 'light'); catch, end   % MATLAB Online em modo escuro
end

function estilo(ax)
set(ax, 'FontSize', 10, 'Color', 'w', 'XColor', [.15 .15 .15], 'YColor', [.15 .15 .15], ...
    'GridAlpha', 0.35, 'TickDir', 'out');
try, set(ax, 'ZColor', [.15 .15 .15]); catch, end
try, set(get(ax, 'Title'), 'FontWeight', 'normal', 'FontSize', 11); catch, end
end

function legenda_topo(f, h, rotulos)
% Uma legenda so, centrada acima dos seis paineis
lg = legend(h(:), rotulos, 'Orientation', 'horizontal');
set(lg, 'Box', 'off', 'Units', 'normalized', 'FontSize', 10);
p = get(lg, 'Position');
set(lg, 'Position', [0.5 - p(3)/2, 0.955, p(3), p(4)]);
end

function salvar_figura(f, arq)
try
    exportgraphics(f, arq, 'Resolution', 220);
catch
    print(f, arq, '-dpng', '-r220');
end
d = dir(arq);
if isempty(d) || d.bytes == 0
    print(f, arq, '-dpng', '-r220');  d = dir(arq);
end
close(f);
if isempty(d), fprintf('  FALHOU: %s\n', arq); return; end
[~, n, e] = fileparts(arq);
fprintf('  figura %s%s (%.0f kB)\n', n, e, d.bytes/1024);
end

%% ======================= tabela =========================================
function tabela(R)
% Valores do relatorio (Tabela de erros: cadeia integrada por RK4, passo de 5 ms)
rel = [8.45 3.44e-8 3.66e-9 3.43e-8;
       7.63 9.97e-8 3.49e-9 8.38e-8;
       7.79 4.83e-8 3.50e-9 6.69e-8;
       7.54 2.02e-8 2.97e-9 3.40e-7;
       7.64 6.17e-8 3.55e-9 2.59e-8];
nomes = {'1 plano', '2 elipsoide', '3 sup. qualquer', '4 esfera A->B', '5 reta'};
fprintf('\n=== Comparacao MATLAB/Simulink x relatorio (Octave) ===\n');
fprintf('Ganhos: wn = 11,67 rad/s, Kp = 136,2, Kd = 23,34 (ts = 0,5 s, 2 %%, zeta = 1)\n');
fprintf('%-16s | %-19s | %-21s | %-21s | %-21s\n', 'Tarefa', 'erro inicial [mm]', ...
    'max|e| t>=1,5 [rad]', 'erro ponta t>=1,5 [m]', 'max|tc-tcalc| [N.m]');
fprintf('%-16s | %9s %9s | %10s %10s | %10s %10s | %10s %10s\n', '', 'MATLAB', 'relat.', ...
    'MATLAB', 'relat.', 'MATLAB', 'relat.', 'MATLAB', 'relat.');
for tipo = 1:5
    d = R{tipo};
    if isempty(d), continue; end
    t = d.t(:).';  apos = t >= 1.5;
    ep = sqrt(sum((d.p - d.pd).^2, 1));
    v = [1000*ep(1), max(max(abs(d.e(:,apos)))), max(ep(apos)), ...
         max(max(abs(d.tauc(:,apos) - d.taucalc(:,apos))))];
    fprintf('%-16s | %9.2f %9.2f | %10.2e %10.2e | %10.2e %10.2e | %10.2e %10.2e\n', ...
        nomes{tipo}, v(1), rel(tipo,1), v(2), rel(tipo,2), v(3), rel(tipo,3), v(4), rel(tipo,4));
end
fprintf('\nValor RMS de cada termo [N.m], t >= 1,5 s (linhas J1..J6; colunas: inercial, centrifugo, Coriolis, atrito, gravitacional)\n');
for tipo = 1:5
    d = R{tipo};
    if isempty(d), continue; end
    apos = d.t(:).' >= 1.5;
    termos = {d.Mddq, d.H1, d.H2, d.D, d.G};
    rms = zeros(6, 5);
    for k = 1:5, rms(:,k) = sqrt(mean(termos{k}(:,apos).^2, 2)); end
    fprintf('Tarefa %d:\n', tipo);
    fprintf('   %9.4f %9.4f %9.4f %9.4f %9.4f\n', rms.');
    fprintf('   max|tau_c| = %.3f N.m\n', max(abs(d.tauc(:))));
end
fprintf('\nCopie esta tabela e mande no chat.\n');
end
