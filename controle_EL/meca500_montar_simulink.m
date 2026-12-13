function modelo = meca500_montar_simulink(superficie)
% MECA500_MONTAR_SIMULINK  Monta Meca500_EL_controle.slx com a cadeia do quadro:
%
%   Planejar a Tarefa -> Cinematica Inversa (q_d, dq_d, ddq_d) -> Controlador
%   (torque computado = dinamica inversa) -> Planta (dinamica direta,
%   Euler-Lagrange) -> Integrador -> Integrador -> q  -> modelo 3D (CAD)
%                         ^________________ q, dq ______________|
%
% Uso (MATLAB Online, na pasta controle_EL):
%   meca500_montar_simulink(1)   % 1 plano inclinado, 2 elipsoide, 3 superficie qualquer
%   (depois clique em Run no Simulink e, ao final, rode meca500_graficos)
%
% Requisitos: Simulink, Simscape, Simscape Multibody. O modelo 3D vem de
% ../meca500_projeto.m (montado automaticamente se ainda nao existir).
% Todas as contas dependentes do tempo ficam DENTRO dos blocos do modelo
% (o codigo das funcoes e copiado para cada bloco MATLAB Function). Os .m
% da pasta servem para os parametros constantes, testes e graficos.
% Nenhuma junta e acionada por trajetoria pronta: o movimento sai da
% integracao de ddq = M^-1(tau_c - H1 - H2 - D - G + Qext). O modelo CAD
% apenas recebe q integrado, para visualizacao 3D.
if nargin < 1, superficie = 1; end
aqui = fileparts(mfilename('fullpath'));
raiz = fileparts(aqui);
addpath(aqui, raiz);

%% Parametros constantes -> workspace base (unico dado vindo de fora)
P = meca500_parametros(superficie);
assignin('base', 'P', P);
fprintf('Ganhos: wn = %.2f rad/s, Kp = %.1f, Kd = %.2f (ts = %.2f s, criterio %g%%)\n', ...
    P.ctrl.wn, P.ctrl.Kp(1), P.ctrl.Kd(1), P.ctrl.ts, 100*P.ctrl.criterio);

%% Modelo 3D de base (CAD)
base = fullfile(raiz, 'Meca500_braco_limpo', 'Meca500_braco_6GL.slx');
if ~isfile(base)
    fprintf('Gerando o modelo 3D a partir do CAD (meca500_projeto)...\n');
    meca500_projeto(0);
end
if bdIsLoaded('Meca500_braco_6GL'), close_system('Meca500_braco_6GL', 0); end

modelo = 'Meca500_EL_controle';
saida = fullfile(aqui, [modelo '.slx']);
if bdIsLoaded(modelo), close_system(modelo, 0); end
if isfile(saida), delete(saida); end
copyfile(base, saida, 'f');
load_system(saida);

%% Remove o acionamento antigo (senoides de teste) e mantem os conversores
remover(modelo, 'Sine Wave');
remover(modelo, 'Scope');
for k = 2:6
    remover(modelo, sprintf('Comando J%d', k));
    remover(modelo, sprintf('Angulo J%d', k));
end
entradas = cell(1,6);
entradas{1} = [modelo '/' sprintf('Simulink-PS\nConverter')];
for k = 2:6
    entradas{k} = sprintf('%s/Entrada J%d em rad', modelo, k);
end
for k = 1:6
    assert(getSimulinkBlockHandle(entradas{k}) > 0, ...
        'Nao encontrei o conversor da junta %d no modelo 3D.', k);
    try, set_param(entradas{k}, 'Unit', 'rad'); catch, end
end

%% Ferramenta a vacuo no CAD (mesma massa/TCP usados na dinamica)
if P.usarFerramenta
    inserir_ferramenta(modelo, fullfile(raiz, 'ferramenta_vacuo_meca500.step'));
end

%% Blocos da cadeia (posicoes em pixels, abaixo do braco)
y0 = 600;
blk = @(n) [modelo '/' n];
add_block('simulink/Sources/Clock', blk('t'), 'Position', [30 y0+80 60 y0+110]);

fn(blk('Planejar a Tarefa'), [120 y0 300 y0+190], codigo_planejar(), {'meca500_tarefa'});
fn(blk('Cinematica Inversa q_d'), [400 y0 580 y0+60], codigo_ci(), {'meca500_ci','meca500_cd','meca500_dh_A'});
fn(blk('Velocidades dq_d = J^-1 [V; W]'), [400 y0+90 580 y0+170], codigo_vel(), {'meca500_jacobiano','meca500_cd','meca500_dh_A'});
fn(blk('Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)'), [400 y0+200 580 y0+300], codigo_acel(), {'meca500_jacobiano','meca500_cd','meca500_dh_A'});
fn(blk('Controlador (dinamica inversa)'), [700 y0 900 y0+300], codigo_controlador(), {'meca500_dinamica','meca500_jacobiano','meca500_cd','meca500_dh_A'});
fn(blk('Planta (dinamica direta)'), [1000 y0 1200 y0+300], codigo_planta(), {'meca500_dinamica','meca500_jacobiano','meca500_cd','meca500_dh_A'});
add_block('simulink/Continuous/Integrator', blk('Integrador dq'), ...
    'Position', [1280 y0+20 1320 y0+60], 'InitialCondition', 'P.dq0');
add_block('simulink/Continuous/Integrator', blk('Integrador q'), ...
    'Position', [1380 y0+20 1420 y0+60], 'InitialCondition', 'P.q0');
fn(blk('Cinematica Direta (q -> 0T_T)'), [1280 y0+120 1460 y0+240], codigo_cd(), {'meca500_cd','meca500_dh_A'});
fn(blk('Torque calculado em q_d'), [700 y0+360 900 y0+460], codigo_torque_calculado(), {'meca500_dinamica','meca500_jacobiano','meca500_cd','meca500_dh_A'});

L = @(a, b) add_line(modelo, a, b, 'autorouting', 'on');
L('t/1', 'Planejar a Tarefa/1');
L('Planejar a Tarefa/1', 'Cinematica Inversa q_d/1');
L('Cinematica Inversa q_d/1', 'Velocidades dq_d = J^-1 [V; W]/1');
L('Planejar a Tarefa/2', 'Velocidades dq_d = J^-1 [V; W]/2');
L('Planejar a Tarefa/3', 'Velocidades dq_d = J^-1 [V; W]/3');
L('Cinematica Inversa q_d/1', 'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/1');
L('Velocidades dq_d = J^-1 [V; W]/1', 'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/2');
L('Planejar a Tarefa/4', 'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/3');
L('Planejar a Tarefa/5', 'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/4');
L('Cinematica Inversa q_d/1', 'Controlador (dinamica inversa)/1');
L('Velocidades dq_d = J^-1 [V; W]/1', 'Controlador (dinamica inversa)/2');
L('Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/1', 'Controlador (dinamica inversa)/3');
L('Integrador q/1', 'Controlador (dinamica inversa)/4');
L('Integrador dq/1', 'Controlador (dinamica inversa)/5');
L('Controlador (dinamica inversa)/1', 'Planta (dinamica direta)/1');
L('Integrador q/1', 'Planta (dinamica direta)/2');
L('Integrador dq/1', 'Planta (dinamica direta)/3');
L('Planta (dinamica direta)/1', 'Integrador dq/1');
L('Integrador dq/1', 'Integrador q/1');
L('Integrador q/1', 'Cinematica Direta (q -> 0T_T)/1');
L('Planejar a Tarefa/1', 'Cinematica Direta (q -> 0T_T)/2');
L('Cinematica Inversa q_d/1', 'Torque calculado em q_d/1');
L('Velocidades dq_d = J^-1 [V; W]/1', 'Torque calculado em q_d/2');
L('Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/1', 'Torque calculado em q_d/3');

%% q integrado -> juntas do modelo 3D
add_block('simulink/Signal Routing/Demux', blk('q para o CAD'), ...
    'Outputs', '6', 'Position', [1500 y0-200 1505 y0+60]);
L('Integrador q/1', 'q para o CAD/1');
for k = 1:6
    pe = get_param(entradas{k}, 'PortHandles');
    pd = get_param(blk('q para o CAD'), 'PortHandles');
    add_line(modelo, pd.Outport(k), pe.Inport(1), 'autorouting', 'on');
end

%% Erros (quadro): dde = ddq_d - ddq, de = dq_d - dq, e = q_d - q
erro(modelo, 'e = q_d - q', 'Cinematica Inversa q_d/1', 'Integrador q/1', [1000 y0+380]);
erro(modelo, 'de = dq_d - dq', 'Velocidades dq_d = J^-1 [V; W]/1', 'Integrador dq/1', [1000 y0+460]);
erro(modelo, 'dde = ddq_d - ddq', 'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/1', ...
    'Planta (dinamica direta)/1', [1000 y0+540]);

%% Scopes e gravacao (To Workspace) de todos os sinais do quadro
x = 1600; yy = y0 - 40;
sinais = {
    'Planejar a Tarefa/6', 's (percurso)';
    'Cinematica Inversa q_d/1', 'q_d';
    'Velocidades dq_d = J^-1 [V; W]/1', 'dq_d';
    'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/1', 'ddq_d';
    'Controlador (dinamica inversa)/1', 'tau_c';
    'Torque calculado em q_d/1', 'tau_calculado';
    'Planta (dinamica direta)/1', 'ddq';
    'Integrador dq/1', 'dq';
    'Integrador q/1', 'q';
    'Planta (dinamica direta)/2', 'M ddq (inercial)';
    'Planta (dinamica direta)/3', 'H1 (centrifugo)';
    'Planta (dinamica direta)/4', 'H2 (Coriolis)';
    'Planta (dinamica direta)/5', 'D (atrito viscoso)';
    'Planta (dinamica direta)/6', 'G (gravitacional)';
    'Planta (dinamica direta)/7', 'Qext';
    'Planejar a Tarefa/7', 'p_d (ponta desejada)';
    'Cinematica Direta (q -> 0T_T)/1', 'p (ponta obtida)';
    'Cinematica Direta (q -> 0T_T)/2', 'ang_RPY (orientacao obtida, graus)';
    'Cinematica Direta (q -> 0T_T)/3', 'e_p (erro de posicao)';
    'Cinematica Direta (q -> 0T_T)/4', 'e_o (erro de orientacao)';
    'Cinematica Direta (q -> 0T_T)/5', 'ang_d_RPY (orientacao desejada, graus)';
    'e = q_d - q/1', 'e';
    'de = dq_d - dq/1', 'de';
    'dde = ddq_d - ddq/1', 'dde'};
for k = 1:size(sinais,1)
    nome = sinais{k,2};
    var = matlab.lang.makeValidName(strtok(nome, ' '));
    sc = blk(['Scope ' nome]);
    add_block('simulink/Sinks/Scope', sc, 'Position', [x yy x+30 yy+30]);
    tw = blk(['Grava ' nome]);
    add_block('simulink/Sinks/To Workspace', tw, 'Position', [x+60 yy x+130 yy+30], ...
        'VariableName', ['sim_' var], 'SaveFormat', 'Timeseries');
    L(sinais{k,1}, ['Scope ' nome '/1']);
    L(sinais{k,1}, ['Grava ' nome '/1']);
    yy = yy + 50;
end
% Comparacoes diretas: desejado x obtido e torque de controle x calculado
comparar(modelo, 'Scope q_d x q', 'Cinematica Inversa q_d/1', 'Integrador q/1', [x+200 y0]);
comparar(modelo, 'Scope dq_d x dq', 'Velocidades dq_d = J^-1 [V; W]/1', 'Integrador dq/1', [x+200 y0+80]);
comparar(modelo, 'Scope ddq_d x ddq', 'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)/1', ...
    'Planta (dinamica direta)/1', [x+200 y0+160]);
comparar(modelo, 'Scope p_d x p', 'Planejar a Tarefa/7', 'Cinematica Direta (q -> 0T_T)/1', [x+200 y0+320]);
comparar(modelo, 'Scope RPY desejado x obtido', 'Cinematica Direta (q -> 0T_T)/5', 'Cinematica Direta (q -> 0T_T)/2', [x+200 y0+400]);
comparar(modelo, 'Scope tau_c x tau calculado', 'Controlador (dinamica inversa)/1', ...
    'Torque calculado em q_d/1', [x+200 y0+240]);

%% Legendas: nome em cada ligacao, subtitulo em cada bloco e titulos das etapas
CI = 'Cinematica Inversa q_d'; VEL = 'Velocidades dq_d = J^-1 [V; W]';
ACE = 'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)';
CTR = 'Controlador (dinamica inversa)'; PLA = 'Planta (dinamica direta)';
CD = 'Cinematica Direta (q -> 0T_T)'; TQ = 'Torque calculado em q_d';
PT = 'Planejar a Tarefa';
sinal = {
    't', 1, 't (tempo)';
    PT, 1, '0T_T desejada';  PT, 2, 'V (vel. linear)';  PT, 3, 'W (vel. angular)';
    PT, 4, 'A (acel. linear)'; PT, 5, 'alfa (acel. angular)'; PT, 6, 's (percurso)';
    PT, 7, 'p_d (ponta desejada)';
    CI, 1, 'q_d';  VEL, 1, 'dq_d';  ACE, 1, 'ddq_d';
    CTR, 1, 'tau_c (torque de controle)';
    PLA, 1, 'ddq';  PLA, 2, 'M ddq';  PLA, 3, 'H1 centrifugo';  PLA, 4, 'H2 Coriolis';
    PLA, 5, 'D atrito';  PLA, 6, 'G gravidade';  PLA, 7, 'Qext';
    'Integrador dq', 1, 'dq';  'Integrador q', 1, 'q';
    CD, 1, 'p (ponta obtida)';  CD, 2, 'RPY obtido (graus)';
    CD, 3, 'e_p (erro de posicao)';  CD, 4, 'e_o (erro de orientacao)';  CD, 5, 'RPY desejado (graus)';
    TQ, 1, 'tau calculado em q_d';
    'e = q_d - q', 1, 'e';  'de = dq_d - dq', 1, 'de';  'dde = ddq_d - ddq', 1, 'dde'};
for k = 1:size(sinal,1)
    rotular(blk(sinal{k,1}), sinal{k,2}, sinal{k,3});
end
for k = 1:6
    rotular(blk('q para o CAD'), k, sprintf('q%d -> junta J%d', k, k));
end
sub = {
    't', 'Relogio da simulacao';
    PT, 'Trajetoria na superficie: z_T = -normal, x_T = tangente, y_T = z_T x x_T';
    CI, 'CINEMATICA INVERSA: 0T_T -> q_d (A cos + B sen = C, punho esferico)';
    VEL, 'Jacobiano geometrico: dq_d = J^-1 [V; W]';
    ACE, 'ddq_d = J^-1([A; alfa] - dJ dq_d)';
    CTR, 'DINAMICA INVERSA (torque calculado): tau_c = M(ddq_d + Kd de + Kp e) + H1 + H2 + D + G - Qext';
    PLA, 'DINAMICA DIRETA (Euler-Lagrange): ddq = M^-1(tau_c - H1 - H2 - D - G + Qext)';
    'Integrador dq', 'Integra ddq -> dq';
    'Integrador q', 'Integra dq -> q';
    CD, 'CINEMATICA DIRETA (D-H): q -> 0T_T obtida, erros de pose';
    TQ, 'Dinamica inversa na trajetoria desejada (comparar com tau_c)';
    'q para o CAD', 'Separa q nas 6 juntas do modelo 3D';
    'e = q_d - q', 'Erro de posicao das juntas';
    'de = dq_d - dq', 'Erro de velocidade das juntas';
    'dde = ddq_d - ddq', 'Erro de aceleracao das juntas'};
for k = 1:size(sub,1)
    set_param(blk(sub{k,1}), 'AttributesFormatString', sub{k,2}, 'Description', sub{k,2});
end
for k = 1:6
    try
        set_param(entradas{k}, 'AttributesFormatString', sprintf('q%d (rad) -> junta J%d do CAD', k, k));
    catch
    end
end
titulos = {
    [100 y0-60],  '1) PLANEJAMENTO DA TAREFA';
    [400 y0-60],  '2) CINEMATICA INVERSA E VELOCIDADES/ACELERACOES DESEJADAS';
    [700 y0-60],  '3) CONTROLE: DINAMICA INVERSA';
    [1000 y0-60], '4) PLANTA: DINAMICA DIRETA + INTEGRADORES';
    [1280 y0+100],'5) CINEMATICA DIRETA (pose obtida)';
    [1000 y0+350],'Erros e = q_d - q, de, dde';
    [1600 y0-80], 'Scopes e gravacao (sim_*) no workspace';
    [1500 y0-240],'q -> modelo 3D (Simscape Multibody)'};
for k = 1:size(titulos,1)
    try
        a = Simulink.Annotation(modelo, titulos{k,2});
        a.Position = [titulos{k,1} titulos{k,1}+[560 24]];
        a.FontWeight = 'bold';
        a.FontSize = 14;
    catch
    end
end

%% Configuracao da simulacao
S = P.tarefa;
set_param(modelo, 'StopTime', num2str(S.tInicio + S.duracao + S.tFinal), ...
    'Solver', 'ode15s', 'RelTol', '1e-5', 'AbsTol', '1e-7', 'MaxStep', '5e-3', ...
    'ReturnWorkspaceOutputs', 'on');
% Ao abrir/rodar: pasta no path e P no workspace (se ainda nao existir).
set_param(modelo, 'InitFcn', ['addpath(fileparts(get_param(bdroot,''FileName'')));' ...
    ' if ~exist(''P'',''var''), P = meca500_parametros(1); end']);
% Nenhum bloco chama arquivo .m externo durante a simulacao: o codigo foi
% copiado para dentro dos blocos (ver fn). O InitFcn so carrega P.
save_system(modelo, saida);
open_system(modelo);
fprintf('Modelo pronto: %s\nClique em Run. Depois: meca500_graficos(out)\n', saida);
end

%% ======================= auxiliares de montagem =========================
function remover(modelo, nome)
b = [modelo '/' nome];
if getSimulinkBlockHandle(b) <= 0, return; end
lh = get_param(b, 'LineHandles');
todas = [lh.Inport(:); lh.Outport(:)];
for h = todas.'
    if h > 0, delete_line(h); end
end
delete_block(b);
end

function inserir_ferramenta(modelo, step)
% Mesmo procedimento de meca500_percurso_ventosa (versao anterior do projeto).
assert(isfile(step), 'Coloque ferramenta_vacuo_meca500.step na raiz do repositorio.');
flange = [modelo '/Origem R do link 6'];
ajuste = [modelo '/Centro da face da flange'];
ferramenta = [modelo '/Ferramenta a vacuo'];
pos = get_param(flange, 'Position');
add_block([modelo '/Segundo ajuste'], ajuste, 'Position', pos + [105 0 105 0]);
set_param(ajuste, 'RotationMethod', 'None', 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', '[76.3536 -51.5490 169.5923]', ...
    'TranslationCartesianOffsetUnits', 'mm');
add_block(flange, ferramenta, 'Position', pos + [225 0 225 0]);
set_param(ferramenta, 'ExtGeomFileName', step, 'UnitType', 'FromFile', ...
    'InertiaType', 'Custom', 'Mass', '0.091377754', 'MassUnits', 'kg', ...
    'CenterOfMass', '[0 0.00117546 30.700158]', 'CenterOfMassUnits', 'mm', ...
    'MomentsOfInertia', '[2.473295e-5 2.990602e-5 1.194105e-5]', ...
    'MomentsOfInertiaUnits', 'kg*m^2', ...
    'ProductsOfInertia', '[-3.264116e-9 0 0]', 'ProductsOfInertiaUnits', 'kg*m^2');
anterior = get_param([modelo '/J6 para Link 6'], 'PortHandles');
a = get_param(ajuste, 'PortHandles');
f = get_param(ferramenta, 'PortHandles');
add_line(modelo, anterior.RConn(1), a.LConn(1), 'autorouting', 'on');
add_line(modelo, a.RConn(1), f.RConn(1), 'autorouting', 'on');
end

function fn(caminho, pos, codigo, arquivos)
% Cria um bloco MATLAB Function. O codigo de TODAS as funcoes usadas
% (cinematica, Jacobiano, dinamica de Euler-Lagrange, planejamento) e
% copiado para DENTRO do bloco como funcoes locais: o modelo .slx fica
% autocontido e toda a conta roda no Simulink. De fora vem so "P"
% (parametros constantes), declarado como parametro do bloco.
pasta = fileparts(mfilename('fullpath'));
codigo = sprintf('%s\nend\n', codigo);   % todas as funcoes terminam com end
for k = 1:numel(arquivos)
    texto = fileread(fullfile(pasta, [arquivos{k} '.m']));
    codigo = sprintf('%s\n\n%%%% ===== %s (copiado de %s.m) =====\n%s', ...
        codigo, arquivos{k}, arquivos{k}, texto);
end
add_block('simulink/User-Defined Functions/MATLAB Function', caminho, 'Position', pos);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', caminho);
ch.Script = codigo;
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'P');
if ~isempty(d), d.Scope = 'Parameter'; end
end

function rotular(bloco, porta, nome)
% Da nome a ligacao que sai da porta indicada (aparece escrito na linha).
ph = get_param(bloco, 'PortHandles');
linha = get_param(ph.Outport(porta), 'Line');
if linha > 0
    set_param(linha, 'Name', nome);
end
end

function erro(modelo, nome, desejado, obtido, pos)
add_block('simulink/Math Operations/Sum', [modelo '/' nome], 'Inputs', '+-', ...
    'Position', [pos pos+[30 30]]);
add_line(modelo, desejado, [nome '/1'], 'autorouting', 'on');
add_line(modelo, obtido, [nome '/2'], 'autorouting', 'on');
end

function comparar(modelo, nome, a, b, pos)
add_block('simulink/Sinks/Scope', [modelo '/' nome], 'NumInputPorts', '2', ...
    'Position', [pos pos+[30 40]]);
add_line(modelo, a, [nome '/1'], 'autorouting', 'on');
add_line(modelo, b, [nome '/2'], 'autorouting', 'on');
end

%% ===================== codigo dos blocos MATLAB Function =================
function c = codigo_planejar()
c = sprintf([ ...
'function [T0T, V, W, A, Alfa, s, p_d] = planejar(t, P)\n' ...
'%% Planejar a tarefa: pose 0T_T, velocidades (V, W) e aceleracoes (A, alfa)\n' ...
'%% da ponta. Referencial da ferramenta: z = -normal, x = tangente, y = z x x.\n' ...
'[T0T, V, W, A, Alfa, s] = meca500_tarefa(t, P);\n' ...
'p_d = T0T(1:3,4);\n']);
end

function c = codigo_ci()
c = sprintf([ ...
'function q_d = cinematica_inversa(T0T, P)\n' ...
'%% Cinematica inversa analitica (A cos + B sen = C), com continuidade.\n' ...
'persistent qant\n' ...
'if isempty(qant), qant = P.qref0; end\n' ...
'[q_d, ok] = meca500_ci(T0T, P, qant);\n' ...
'if ~ok, q_d = qant; end   %% fora do alcance: mantem a ultima solucao\n' ...
'qant = q_d;\n']);
end

function c = codigo_vel()
c = sprintf([ ...
'function dq_d = velocidades(q_d, V, W, P)\n' ...
'%% dq_d = J^-1 * [V; W]  (Jacobiano geometrico 6x6 da ponta)\n' ...
'J = meca500_jacobiano(q_d, zeros(6,1), P);\n' ...
'dq_d = J \\ [V; W];\n']);
end

function c = codigo_acel()
c = sprintf([ ...
'function ddq_d = aceleracoes(q_d, dq_d, A, Alfa, P)\n' ...
'%% ddq_d = J^-1 * ([A; alfa] - dJ*dq_d)\n' ...
'[J, Jp] = meca500_jacobiano(q_d, dq_d, P);\n' ...
'ddq_d = J \\ ([A; Alfa] - Jp*dq_d);\n']);
end

function c = codigo_controlador()
c = sprintf([ ...
'function tau_c = controlador(q_d, dq_d, ddq_d, q, dq, P)\n' ...
'%% Torque computado (usa a DINAMICA INVERSA do modelo do controlador):\n' ...
'%% tau_c = M[ddq_d + Kd(dq_d - dq) + Kp(q_d - q)] + H1 + H2 + D + G - Qext\n' ...
'[M, H1, H2, D, G] = meca500_dinamica(q, dq, P.modelo);\n' ...
'J = meca500_jacobiano(q, zeros(6,1), P);\n' ...
'Qext = J.'' * [P.Fext; P.Mext];\n' ...
'u = ddq_d + P.ctrl.Kd.*(dq_d - dq) + P.ctrl.Kp.*(q_d - q);\n' ...
'tau_c = M*u + H1 + H2 + D + G - Qext;\n']);
end

function c = codigo_planta()
c = sprintf([ ...
'function [ddq, Mddq, H1, H2, D, G, Qext] = planta(tau_c, q, dq, P)\n' ...
'%% Planta (DINAMICA DIRETA por Euler-Lagrange, pseudoinercia):\n' ...
'%% ddq = M^-1 (tau_c - H1 - H2 - D - G + Qext)\n' ...
'[M, H1, H2, D, G] = meca500_dinamica(q, dq, P);\n' ...
'J = meca500_jacobiano(q, zeros(6,1), P);\n' ...
'Qext = J.'' * [P.Fext; P.Mext];   %% Qext = JL''*F + JA''*Mom\n' ...
'ddq = M \\ (tau_c - H1 - H2 - D - G + Qext);\n' ...
'Mddq = M*ddq;\n']);
end

function c = codigo_cd()
c = sprintf([ ...
'function [p, ang, e_p, e_o, ang_d] = cinematica_direta(q, T0T_d, P)\n' ...
'%% CINEMATICA DIRETA: 0T_T = W0T * A1*A2*...*A6 * 6T_T (D-H) com o q\n' ...
'%% integrado (obtido). Compara a pose obtida com a pose desejada.\n' ...
'T = meca500_cd(q, P);\n' ...
'p = T(1:3,4);                       %% posicao da ponta (m)\n' ...
'R = T(1:3,1:3);\n' ...
'%% Angulos RPY (Z-Y-X) da ferramenta, em graus\n' ...
'ang = [atan2(R(2,1), R(1,1)); atan2(-R(3,1), sqrt(R(3,2)^2 + R(3,3)^2)); atan2(R(3,2), R(3,3))]*180/pi;\n' ...
'Rd = T0T_d(1:3,1:3);\n' ...
'ang_d = [atan2(Rd(2,1), Rd(1,1)); atan2(-Rd(3,1), sqrt(Rd(3,2)^2 + Rd(3,3)^2)); atan2(Rd(3,2), Rd(3,3))]*180/pi;\n' ...
'e_p = T0T_d(1:3,4) - p;             %% erro de posicao (m)\n' ...
'%% erro de orientacao: 1/2 (n x n_d + s x s_d + a x a_d)\n' ...
'e_o = 0.5*(cross(R(:,1), Rd(:,1)) + cross(R(:,2), Rd(:,2)) + cross(R(:,3), Rd(:,3)));\n']);
end

function c = codigo_torque_calculado()
c = sprintf([ ...
'function tau = torque_calculado(q_d, dq_d, ddq_d, P)\n' ...
'%% Dinamica inversa ao longo da trajetoria desejada (comparacao com tau_c)\n' ...
'[M, H1, H2, D, G] = meca500_dinamica(q_d, dq_d, P);\n' ...
'J = meca500_jacobiano(q_d, zeros(6,1), P);\n' ...
'tau = M*ddq_d + H1 + H2 + D + G - J.''*[P.Fext; P.Mext];\n']);
end
