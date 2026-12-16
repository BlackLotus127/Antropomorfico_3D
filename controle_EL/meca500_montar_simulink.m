function modelo = meca500_montar_simulink(superficie, opcoes)
% MECA500_MONTAR_SIMULINK  Monta Meca500_EL_controle.slx com a cadeia do quadro:
%
%   Planejar a Tarefa -> Cinematica Inversa (q_d, dq_d, ddq_d) -> Controlador
%   (torque computado = dinamica inversa) -> Planta (dinamica direta,
%   Euler-Lagrange) -> Integrador -> Integrador -> q  -> modelo 3D (CAD)
%                         ^________________ q, dq ______________|
%
% Uso (MATLAB Online, na pasta controle_EL):
%   meca500_montar_simulink(1)   % 1 plano inclinado, 2 elipsoide, 3 superficie qualquer
%   meca500_montar_simulink(4)   % ciclo de pega e solta: bolinha do berco A ao B
%   meca500_montar_simulink(5)   % reta no plano inclinado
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
if nargin < 2, opcoes = struct(); end   % ganhos escolhidos (ver meca500_parametros)
aqui = fileparts(mfilename('fullpath'));
raiz = fileparts(aqui);
addpath(aqui, raiz);
meca500_ambiente();   % temporarios do Simulink fora da pasta do projeto

%% Parametros constantes -> workspace base (unico dado vindo de fora)
P = meca500_parametros(superficie, 1, opcoes);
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

%% Saidas de medicao das juntas que ficaram sem uso -> Terminator
blocos = find_system(modelo, 'SearchDepth', 1, 'Regexp', 'on', 'Name', '^(Medicao|PS-Simulink)');
for k = 1:numel(blocos)
    ph = get_param(blocos{k}, 'PortHandles');
    for m = 1:numel(ph.Outport)
        if get_param(ph.Outport(m), 'Line') == -1
            pos = get_param(ph.Outport(m), 'Position');
            tb = [blocos{k} ' (sem uso)'];
            ht = add_block('simulink/Sinks/Terminator', tb, 'MakeNameUnique', 'on', ...
                'Position', [pos(1)+30 pos(2)-8 pos(1)+46 pos(2)+8]);
            th = get_param(ht, 'PortHandles');
            add_line(modelo, ph.Outport(m), th.Inport(1));
        end
    end
end

%% Ferramenta a vacuo no CAD (mesma massa/TCP usados na dinamica)
if P.usarFerramenta
    inserir_ferramenta(modelo, fullfile(raiz, 'ferramenta_vacuo_meca500.step'));
end

%% Cena: mesa (sempre) e, na tarefa 4, bercos A/B e a bolinha
inserir_cena(modelo, P);

%% Referenciais {1} a {6} da D-H, cada um preso ao seu elo (so visuais).
% Opcionais (opcoes.referenciaisDH = true): por padrao o 3D mostra so {0} e
% {T}, para nao poluir a vista; ligados, ficam menores e sem letras.
if isfield(opcoes, 'referenciaisDH') && opcoes.referenciaisDH
    try
        inserir_referenciais_dh(modelo);
    catch ME
        warning('Referenciais {1}..{6} nao inseridos: %s', ME.message);
    end
end

%% Blocos da cadeia (abaixo do modelo 3D, organizados em colunas)
% Os sinais que voltam (q, dq) ou que vao longe (scopes, CAD) usam blocos
% Goto/From com o nome do sinal: [q], [q_d], [tau_c]... Assim o diagrama
% fica limpo, sem fios cruzando.
todos = find_system(modelo, 'SearchDepth', 1, 'Type', 'Block');
todos = setdiff(todos, {modelo});
pc = cell2mat(get_param(todos, 'Position'));
x0 = min(pc(:,1));
y0 = max(pc(:,4)) + 250;              % primeira linha livre abaixo do CAD
blk = @(n) [modelo '/' n];
PT  = 'Planejar a Tarefa';
CI  = 'Cinematica Inversa q_d';
VEL = 'Velocidades dq_d = J^-1 [V; W]';
ACE = 'Aceleracoes ddq_d = J^-1([A; alfa] - dJ dq_d)';
CTR = 'Controlador (dinamica inversa)';
TQ  = 'Torque calculado em q_d';
PLA = 'Planta (dinamica direta)';
IDQ = 'Integrador dq';
IQ  = 'Integrador q';
CD  = 'Cinematica Direta (q -> 0T_T)';
CG  = 'Carga externa (bolinha)';
cx = x0 + [0 150 650 1150 1650 2050 2250 2600];   % colunas
dina = {'meca500_dinamica','meca500_jacobiano','meca500_cd','meca500_dh_A'};
cine = {'meca500_jacobiano','meca500_cd','meca500_dh_A'};

add_block('simulink/Sources/Clock', blk('t'), 'Position', [cx(1)-150 y0+190 cx(1)-120 y0+220]);
fn(blk(PT),  [cx(2) y0      cx(2)+220 y0+420], codigo_planejar(), {'meca500_tarefa'});
fn(blk(CI),  [cx(3) y0      cx(3)+240 y0+100], codigo_ci(), {'meca500_ci','meca500_cd','meca500_dh_A'});
fn(blk(VEL), [cx(3) y0+170  cx(3)+240 y0+300], codigo_vel(), cine);
fn(blk(ACE), [cx(3) y0+370  cx(3)+240 y0+530], codigo_acel(), cine);
fn(blk(CTR), [cx(4) y0      cx(4)+240 y0+300], codigo_controlador(), dina);
fn(blk(TQ),  [cx(4) y0+400  cx(4)+240 y0+530], codigo_torque_calculado(), dina);
fn(blk(PLA), [cx(5) y0      cx(5)+240 y0+420], codigo_planta(), dina);
add_block('simulink/Continuous/Integrator', blk(IDQ), ...
    'Position', [cx(6) y0+35 cx(6)+40 y0+75], 'InitialCondition', 'P.dq0');
add_block('simulink/Continuous/Integrator', blk(IQ), ...
    'Position', [cx(7) y0+35 cx(7)+40 y0+75], 'InitialCondition', 'P.q0');
fn(blk(CD),  [cx(8) y0      cx(8)+240 y0+300], codigo_cd(), {'meca500_cd','meca500_dh_A'});
fn(blk(CG),  [cx(3) y0+620  cx(3)+240 y0+760], codigo_carga(), {'meca500_carga','meca500_cd','meca500_dh_A'});

% Ligacoes diretas da cadeia principal (fios curtos, da esquerda p/ direita)
L = @(a, b) add_line(modelo, a, b, 'autorouting', 'on');
L('t/1', [PT '/1']);
L([CTR '/1'], [PLA '/1']);
L([PLA '/1'], [IDQ '/1']);
L([IDQ '/1'], [IQ '/1']);

% Saidas com nome (Goto)
saidas = {
    't', 1, 't';
    CG, 1, 'FM';  CG, 2, 'dBola';  CG, 3, 'preso';
    PT, 1, 'T0T_d';  PT, 2, 'V';  PT, 3, 'W';  PT, 4, 'A';  PT, 5, 'alfa';
    PT, 6, 's';  PT, 7, 'p_d';
    CI, 1, 'q_d';  VEL, 1, 'dq_d';  ACE, 1, 'ddq_d';
    CTR, 1, 'tau_c';  TQ, 1, 'tau_calc';
    PLA, 1, 'ddq';  PLA, 2, 'Mddq';  PLA, 3, 'H1';  PLA, 4, 'H2';
    PLA, 5, 'D';  PLA, 6, 'G';  PLA, 7, 'Qext';
    IDQ, 1, 'dq';  IQ, 1, 'q';
    CD, 1, 'p';  CD, 2, 'RPY';  CD, 3, 'e_p';  CD, 4, 'e_o';  CD, 5, 'RPY_d'};
naCadeia = {'t', 'tau_c', 'ddq', 'dq'};   % estes seguem tambem por fio direto
for k = 1:size(saidas,1)
    dy = 0;
    if any(strcmp(saidas{k,3}, naCadeia)), dy = 60; end   % rotulo fora do fio
    if strcmp(saidas{k,3}, 'ddq'), dy = -40; end   % acima (abaixo esta M ddq)
    para_goto(modelo, blk(saidas{k,1}), saidas{k,2}, saidas{k,3}, dy);
end
% Entradas com nome (From)
entradas_blocos = {
    CI, {'T0T_d', 'q'};
    VEL, {'q_d', 'V', 'W'};
    ACE, {'q_d', 'dq_d', 'A', 'alfa'};
    CTR, {'q_d', 'dq_d', 'ddq_d', 'q', 'dq', 'FM'};
    TQ,  {'q_d', 'dq_d', 'ddq_d', 'FM'};
    PLA, {'', 'q', 'dq', 'FM'};      % porta 1 (tau_c) ja ligada direto
    CG,  {'t', 'q', 'A'};
    CD,  {'q', 'T0T_d'}};
for k = 1:size(entradas_blocos,1)
    tags = entradas_blocos{k,2};
    for m = 1:numel(tags)
        if ~isempty(tags{m}), de_from(modelo, blk(entradas_blocos{k,1}), m, tags{m}); end
    end
end

% Sem bolinha (tarefas 1 a 3) o sinal [dBola] nao e usado no 3D
if P.tarefa.tipo ~= 4
    hf = add_block('simulink/Signal Routing/From', blk('De dBola (sem uso)'), 'GotoTag', 'dBola', ...
        'ShowName', 'off', 'Position', [cx(3)+300 y0+800 cx(3)+390 y0+822]);
    ht = add_block('simulink/Sinks/Terminator', blk('dBola sem uso'), ...
        'Position', [cx(3)+430 y0+803 cx(3)+446 y0+819]);
    ligar(modelo, hf, 1, ht, 1);
end

%% Erros (quadro): e = q_d - q, de = dq_d - dq, dde = ddq_d - ddq
ye = y0 + 650;
erros = {'e = q_d - q', 'q_d', 'q', 'e';
         'de = dq_d - dq', 'dq_d', 'dq', 'de';
         'dde = ddq_d - ddq', 'ddq_d', 'ddq', 'dde'};
for k = 1:3
    xs = cx(4) + (k-1)*450;
    nome = erros{k,1};
    add_block('simulink/Math Operations/Sum', blk(nome), 'Inputs', '+-', ...
        'IconShape', 'rectangular', 'Position', [xs+150 ye xs+190 ye+80]);
    de_from(modelo, blk(nome), 1, erros{k,2});
    de_from(modelo, blk(nome), 2, erros{k,3});
    para_goto(modelo, blk(nome), 1, erros{k,4});
end

%% q integrado -> juntas do modelo 3D (Demux + rotulos J1..J6)
add_block('simulink/Signal Routing/Demux', blk('q para o CAD'), ...
    'Outputs', '6', 'Position', [cx(2)+150 ye-20 cx(2)+155 ye+200]);
de_from(modelo, blk('q para o CAD'), 1, 'q');
for k = 1:6
    para_goto(modelo, blk('q para o CAD'), k, sprintf('q%d', k));
    de_from(modelo, entradas{k}, 1, sprintf('q%d', k));
end

%% Scopes e gravacao (To Workspace), numa grade abaixo da cadeia
% {rotulo, nome do scope, variavel sim_*}
sinais = {
    's', 's (percurso)', 's';
    'q_d', 'q_d', 'q_d';     'dq_d', 'dq_d', 'dq_d';     'ddq_d', 'ddq_d', 'ddq_d';
    'q', 'q', 'q';           'dq', 'dq', 'dq';           'ddq', 'ddq', 'ddq';
    'e', 'e', 'e';           'de', 'de', 'de';           'dde', 'dde', 'dde';
    'tau_c', 'tau_c', 'tau_c';  'tau_calc', 'tau_calculado', 'tau_calculado';
    'Mddq', 'M ddq (inercial)', 'M';  'H1', 'H1 (centrifugo)', 'H1';
    'H2', 'H2 (Coriolis)', 'H2';      'D', 'D (atrito viscoso)', 'D';
    'G', 'G (gravitacional)', 'G';    'Qext', 'Qext', 'Qext';
    'p_d', 'p_d (ponta desejada)', 'p_d';  'p', 'p (ponta obtida)', 'p';
    'RPY_d', 'RPY desejado', 'ang_d_RPY';  'RPY', 'RPY obtido', 'ang_RPY';
    'e_p', 'e_p (erro de posicao)', 'e_p';  'e_o', 'e_o (erro de orientacao)', 'e_o';
    'FM', 'F e M da bolinha na ponta', 'FM';  'preso', 'bolinha presa (1) ou solta (0)', 'preso'};
ys = ye + 350;  porColuna = 8;
for k = 1:size(sinais,1)
    c = floor((k-1)/porColuna);  r = mod(k-1, porColuna);
    xs = cx(2) + c*560;  yy = ys + r*120;
    hf = add_block('simulink/Signal Routing/From', blk(['De ' sinais{k,1}]), ...
        'MakeNameUnique', 'on', 'GotoTag', sinais{k,1}, 'Position', [xs yy xs+90 yy+26]);
    hs = add_block('simulink/Sinks/Scope', blk(['Scope ' sinais{k,2}]), ...
        'Position', [xs+170 yy-30 xs+200 yy]);
    hw = add_block('simulink/Sinks/To Workspace', blk(['Grava ' sinais{k,2}]), ...
        'Position', [xs+170 yy+20 xs+290 yy+44], ...
        'VariableName', ['sim_' sinais{k,3}], 'SaveFormat', 'Timeseries');
    ligar(modelo, hf, 1, hs, 1);
    ligar(modelo, hf, 1, hw, 1);
end
% Comparacoes desejado x obtido (duas entradas no mesmo scope)
comp = {'Scope q_d x q', 'q_d', 'q';   'Scope dq_d x dq', 'dq_d', 'dq';
        'Scope ddq_d x ddq', 'ddq_d', 'ddq';  'Scope p_d x p', 'p_d', 'p';
        'Scope RPY desejado x obtido', 'RPY_d', 'RPY';
        'Scope tau_c x tau calculado', 'tau_c', 'tau_calc'};
xc = cx(2) + (ceil(size(sinais,1)/porColuna))*560 + 100;
for k = 1:size(comp,1)
    yy = ys + (k-1)*120;
    hs = add_block('simulink/Sinks/Scope', blk(comp{k,1}), 'NumInputPorts', '2', ...
        'Position', [xc+170 yy xc+210 yy+50]);
    for m = 1:2
        hf = add_block('simulink/Signal Routing/From', blk(['De ' comp{k,1+m}]), ...
            'MakeNameUnique', 'on', 'GotoTag', comp{k,1+m}, ...
            'Position', [xc yy+(m-1)*30 xc+90 yy+(m-1)*30+22]);
        ligar(modelo, hf, 1, hs, m);
    end
end

%% Legendas: nomes nas ligacoes diretas, subtitulo em cada bloco, titulos
rotular(blk('t'), 1, 't (tempo)');
rotular(blk(CTR), 1, 'tau_c');
rotular(blk(PLA), 1, 'ddq');
rotular(blk(IDQ), 1, 'dq');
rotular(blk(IQ), 1, 'q');
sub = {
    't', 'Relogio';
    PT, 'Trajetoria na superficie: x_T = -normal (fura o plano), y_T = tangente, z_T = x_T x y_T';
    CI, 'CINEMATICA INVERSA: 0T_T -> q_d';
    VEL, 'dq_d = J^-1 [V; W]';
    ACE, 'ddq_d = J^-1([A; alfa] - dJ dq_d)';
    CTR, 'DINAMICA INVERSA: tau_c = M(ddq_d + Kd de + Kp e) + H1 + H2 + D + G - Qext';
    TQ, 'Dinamica inversa em q_d (comparar com tau_c)';
    PLA, 'DINAMICA DIRETA: ddq = M^-1(tau_c - H1 - H2 - D - G + Qext)';
    IDQ, 'ddq -> dq';
    IQ, 'dq -> q';
    CD, 'CINEMATICA DIRETA (D-H): q -> 0T_T obtida';
    CG, 'Bolinha na ventosa: F = m(g - a), M = r x_T x F -> Qext = J''[F; M]';
    'q para o CAD', 'q -> 6 juntas do modelo 3D';
    'e = q_d - q', 'Erro de posicao';
    'de = dq_d - dq', 'Erro de velocidade';
    'dde = ddq_d - ddq', 'Erro de aceleracao'};
for k = 1:size(sub,1)
    set_param(blk(sub{k,1}), 'AttributesFormatString', sub{k,2}, 'Description', sub{k,2});
end
titulos = {
    [cx(2) y0-80],      '1) PLANEJAMENTO DA TAREFA';
    [cx(3) y0-80],      '2) CINEMATICA INVERSA';
    [cx(4) y0-80],      '3) CONTROLE (DINAMICA INVERSA)';
    [cx(5) y0-80],      '4) PLANTA (DINAMICA DIRETA) + INTEGRADORES';
    [cx(8) y0-80],      '5) CINEMATICA DIRETA';
    [cx(4) ye-70],      'ERROS ENTRE DESEJADO E OBTIDO';
    [cx(3) y0+580],     'CARGA EXTERNA (tarefa 4: bolinha A -> B)';
    [cx(2) ye-70],      'q PARA O MODELO 3D';
    [cx(2) ys-110],     'SCOPES E GRAVACAO NO WORKSPACE (out.sim_*)';
    [xc ys-110],        'COMPARACOES DESEJADO x OBTIDO'};
for k = 1:size(titulos,1)
    try
        a = Simulink.Annotation(modelo, titulos{k,2});
        a.Position = [titulos{k,1} titulos{k,1}+[600 30]];
        a.FontWeight = 'bold';
        a.FontSize = 16;
    catch
    end
end

%% Configuracao da simulacao
S = P.tarefa;
set_param(modelo, 'StopTime', num2str(S.tInicio + S.duracao + S.tFinal), ...
    'Solver', 'ode15s', 'RelTol', '1e-5', 'AbsTol', '1e-7', 'MaxStep', '5e-3', ...
    'ReturnWorkspaceOutputs', 'on');
% Ritmo da simulacao (Simulation Pacing): o solver de passo variavel avanca
% rapido nos trechos faceis e devagar nos dificeis, e a animacao 3D ao vivo
% fica aos trancos. Com o ritmo limitado ao tempo real (1 s simulado por
% 1 s de relogio), a animacao fica continua. So afeta o ritmo, nao os
% resultados. Se o computador nao der conta do tempo real, nao muda nada.
try
    set_param(modelo, 'EnablePacing', 'on', 'PacingRate', 1);
catch
end
% Ao abrir/rodar: pasta no path e P no workspace (se ainda nao existir).
% O InitFcn recria P com a mesma tarefa e os mesmos ganhos usados na montagem,
% mesmo que o modelo seja aberto direto (sem rodar este script antes).
o = P.ctrl;
% Ao abrir em outro PC/pasta: os solidos do CAD guardam caminho completo, entao
% o PostLoadFcn e o InitFcn reapontam os STEP para a pasta atual do projeto.
cbCAD = ['try, addpath(fileparts(get_param(bdroot,''FileName'')));' ...
    ' meca500_arquivos_cad(bdroot); catch, end; '];
set_param(modelo, 'PostLoadFcn', cbCAD);
extra = '';
if isfield(opcoes, 'retaUV') && numel(opcoes.retaUV) == 4 && P.tarefa.tipo == 5
    extra = sprintf(', ''retaUV'', [%.10g %.10g %.10g %.10g]', opcoes.retaUV);   % pontos escolhidos
end
set_param(modelo, 'InitFcn', sprintf([cbCAD ' addpath(fileparts(get_param(bdroot,''FileName'')));' ...
    ' P = meca500_parametros(%d, 1, struct(''ts'', %.10g, ''criterio'', %.10g,' ...
    ' ''zeta'', %.10g, ''incerteza'', %.10g, ''ordem'', %d%s));'], ...
    P.tarefa.tipo, o.ts, o.criterio, o.zeta, o.incerteza, P.tarefa.ordem, extra));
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
% Ponta da ferramenta: face da flange + 80 mm no z dela (eixo da ventosa).
% O frame deste bloco tem a orientacao da flange no CAD; os eixos de {T}
% (x_T = eixo da ventosa, y_T = x e z_T = y deste frame, P.R_eixosT) sao
% desenhados pela triade abaixo ({W}T_T = {W}T_0 * 0T_6 * 6T_T).
tcp = [modelo '/Ponta da ferramenta {T}'];
add_block('sm_lib/Frames and Transforms/Rigid Transform', tcp, 'Position', pos + [225 90 265 90]);
set_param(tcp, 'RotationMethod', 'None', 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', '[0 0 80]', 'TranslationCartesianOffsetUnits', 'mm');
t = get_param(tcp, 'PortHandles');
add_line(modelo, a.RConn(1), t.LConn(1), 'autorouting', 'on');
triade(modelo, t.RConn(1), 'Eixo {T}', pos(1:2) + [345 90], 50, 'ponta', [0 0 -1], [0 1 0; 0 0 1; 1 0 0]);
end

function inserir_referenciais_dh(modelo)
% Desenha os referenciais {1}..{6} da D-H (mesma triade de {0} e {T}),
% cada um preso ao frame do solido do seu elo no CAD. A transformacao
% frame do elo -> {k} e constante (nao depende de q): foi obtida de
% (W T_elo k)^-1 * W T_0 * 0T_k e conferida em 50 poses (variacao < 1e-5 m,
% arredondamento do CAD). Colunas de R = eixos x, y, z de {k} no frame do elo.
R = cat(3, [1 0 0; 0 0 1; 0 -1 0], ...            % {1}
           [0 0 1; 1 0 0; 0 1 0], ...             % {2}
           [0 -1 0; 1 0 0; 0 0 1], ...            % {3}
           [1 0 0; 0 0 -1; 0 1 0], ...            % {4}
           [0 -1 0; 1 0 0; 0 0 1], ...            % {5}
           [0 1 0; -1 0 0; 0 0 1]);               % {6} (face da flange)
p = [0 0 0; -15.5431 184.3702 0; -15.5431 222.3702 0; ...
     0 0 0; -15.5431 222.3702 120.0014; 76.3536 -51.5404 169.5950];   % [mm]
ref = [modelo '/Segundo ajuste'];
pos0 = get_param(ref, 'Position');
for k = 1:6
    if k == 1
        origem = ref;                                  % J1 -> Link 1
    else
        origem = sprintf('%s/J%d para Link %d', modelo, k, k);
    end
    ph = get_param(origem, 'PortHandles');
    tr = add_block('sm_lib/Frames and Transforms/Rigid Transform', ...
        sprintf('%s/Elo %d para {%d}', modelo, k, k), ...
        'Position', [pos0(1)+(k-1)*400 pos0(2)+520 pos0(1)+(k-1)*400+40 pos0(2)+560]);
    set_param(tr, 'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', mat2str(p(k,:), 8), 'TranslationCartesianOffsetUnits', 'mm');
    [eixo, ang] = eixo_angulo(R(:,:,k));
    if abs(ang) < 1e-9
        set_param(tr, 'RotationMethod', 'None');
    else
        set_param(tr, 'RotationMethod', 'ArbitraryAxis', 'RotationArbitraryAxis', mat2str(eixo.', 10), ...
            'RotationAngle', num2str(rad2deg(ang), 12), 'RotationAngleUnits', 'deg');
    end
    pt = get_param(tr, 'PortHandles');
    add_line(modelo, ph.RConn(1), pt.LConn(1), 'autorouting', 'on');
    % 20 mm, so as barras coloridas (x vermelho, y verde, z azul), sem
    % seta/letra: {4} e {5} tem a mesma origem (centro do punho) e {6} fica
    % junto de {T}; com letras a vista ficava embolada.
    triade(modelo, pt.RConn(1), sprintf('Eixo {%d}', k), ...
        [pos0(1)+(k-1)*400+80 pos0(2)+520], 20, '', [1 1 1]);
end
end

function [e, ang] = eixo_angulo(R)
% Eixo e angulo da rotacao R (para o Rigid Transform, metodo ArbitraryAxis).
ang = acos(max(-1, min(1, (trace(R) - 1)/2)));
if ang < 1e-9
    e = [0; 0; 1];
elseif abs(ang - pi) < 1e-6
    [~, i] = max(diag(R));
    e = R(:,i) + eye(3)*[i==1; i==2; i==3];
    e = e/norm(e);
else
    e = [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)]/(2*sin(ang));
end
end

function triade(modelo, porta, prefixo, xy, L, nomeSTL, normal, E)
% Referencial visivel: tres barras coloridas a partir da origem do frame
% ligado em "porta" (x vermelho, y verde, z azul), de comprimento L [mm],
% com ponta de seta e a letra X, Y ou Z na ponta de cada uma (STL gerado
% por meca500_eixos_stl, no plano de normal "normal" do proprio frame).
% E (opcional): colunas = direcoes dos eixos x, y, z do referencial
% desenhado, escritas no frame da porta (padrao: os proprios eixos).
if nargin < 8, E = eye(3); end
arqs = [];
if ~isempty(nomeSTL)   % nomeSTL vazio: so as barras, sem seta e letra
    try
        arqs = meca500_eixos_stl(L, nomeSTL, normal, [], E);
    catch
        arqs = [];
    end
end
cores = {'[0.90 0.15 0.15]', '[0.15 0.80 0.25]', '[0.20 0.40 0.95]'};
nomes = 'xyz';
eixos = cell(3, 4);
for k = 1:3
    e = abs(E(:,k)).';                  % eixos coordenados (permutacao)
    eixos(k,:) = {nomes(k), 3 + (L - 3)*e, (L/2)*E(:,k).', cores{k}};
end
for k = 1:3
    yk = xy(2) + 60*(k-1);
    tr = add_block('sm_lib/Frames and Transforms/Rigid Transform', ...
        [modelo '/' prefixo ' ' eixos{k,1} ' (posicao)'], 'Position', [xy(1) yk xy(1)+30 yk+30]);
    set_param(tr, 'RotationMethod', 'None', 'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', mat2str(eixos{k,3}), 'TranslationCartesianOffsetUnits', 'mm');
    sb = add_block('sm_lib/Body Elements/Brick Solid', [modelo '/' prefixo ' ' eixos{k,1}], ...
        'Position', [xy(1)+80 yk xy(1)+110 yk+30]);
    try, set_param(sb, 'GraphicType', 'FromGeometry', 'GraphicVisPropType', 'SimpleVisualProperties'); catch, end
    set_param(sb, 'BrickDimensions', mat2str(eixos{k,2}), 'BrickDimensionsUnits', 'mm', ...
        'GraphicDiffuseColor', eixos{k,4});
    try, set_param(sb, 'InertiaType', 'PointMass', 'Mass', '1e-6', 'MassUnits', 'kg'); catch, end
    pt = get_param(tr, 'PortHandles');  ps = get_param(sb, 'PortHandles');
    add_line(modelo, porta, pt.LConn(1), 'autorouting', 'on');
    add_line(modelo, pt.RConn(1), ps.RConn(1), 'autorouting', 'on');
    if ~isempty(arqs)   % seta + letra do eixo, presas no mesmo frame
        try
            visual_stl(modelo, porta, [prefixo ' ' upper(eixos{k,1}) ' (seta e letra)'], ...
                arqs.(eixos{k,1}), eixos{k,4}, 1, [xy(1)+160 yk]);
        catch ME
            warning('Letra do eixo %s nao inserida: %s', eixos{k,1}, ME.message);
        end
    end
end
end

function inserir_cena(modelo, P)
% Mesa com pernas (para o braco nao ficar flutuando), bercos A e B e a
% bolinha, nas mesmas medidas da primeira versao do projeto. Tudo preso ao
% World Frame; a bolinha anda por uma junta cartesiana comandada pelo
% bloco "Carga externa (bolinha)" (sinal [dBola]).
C = P.tarefa.ciclo;
mundo = [modelo '/World Frame'];
if getSimulinkBlockHandle(mundo) <= 0
    warning('Nao achei o World Frame: a cena (mesa/bercos) nao foi inserida.');
    return
end
todos = setdiff(find_system(modelo, 'SearchDepth', 1, 'Type', 'Block'), {modelo});
pc = cell2mat(get_param(todos, 'Position'));
x = min(pc(:,1)) - 1300;  y = min(pc(:,2));
w = get_param(mundo, 'PortHandles');
cinza = '[0.78 0.80 0.83]';  verde = '[0.15 0.65 0.30]';  azul = '[0.10 0.35 0.50]';

% Tampo e quatro pernas
fixo(modelo, w, 'Posicao da mesa', 1000*C.mesaCentroW, 'Mesa', ...
    'sm_lib/Body Elements/Brick Solid', {'BrickDimensions', mat2str(1000*C.mesaDim.'), ...
    'BrickDimensionsUnits', 'mm', 'GraphicDiffuseColor', cinza}, [x y]);
alturaPerna = 400;  topo = 1000*(C.mesaCentroW(3) - C.mesaDim(3)/2);
cantos = [1 1; -1 1; 1 -1; -1 -1];
for k = 1:4
    centro = 1000*C.mesaCentroW + [cantos(k,1)*(500*C.mesaDim(1) - 30); ...
        cantos(k,2)*(500*C.mesaDim(2) - 30); 0];
    centro(3) = topo - alturaPerna/2;
    fixo(modelo, w, sprintf('Posicao da perna %d', k), centro, sprintf('Perna %d', k), ...
        'sm_lib/Body Elements/Brick Solid', {'BrickDimensions', sprintf('[30 30 %d]', alturaPerna), ...
        'BrickDimensionsUnits', 'mm', 'GraphicDiffuseColor', cinza}, [x y+100*k]);
end

% Referencial da base {0} (o da D-H): {W} -> {0} = Rz(-90 graus) e x = -15,543 mm
b0 = add_block('sm_lib/Frames and Transforms/Rigid Transform', [modelo '/Base {0}'], ...
    'Position', [x+500 y+100 x+540 y+140]);
set_param(b0, 'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', ...
    mat2str(1000*P.T_W0(1:3,4).', 8), 'TranslationCartesianOffsetUnits', 'mm', ...
    'RotationMethod', 'ArbitraryAxis', 'RotationArbitraryAxis', '[0 0 1]', ...
    'RotationAngle', '-90', 'RotationAngleUnits', 'deg');
pb = get_param(b0, 'PortHandles');
add_line(modelo, w.RConn(1), pb.LConn(1), 'autorouting', 'on');
triade(modelo, pb.RConn(1), 'Eixo {0}', [x+600 y+100], 80, 'base', [1 1 1]);

% Superficie de teste e caminho desejado da ponta, so visuais (STL gerado na
% hora por meca500_cena_stl), para ver no 3D onde o braco deve passar.
try
    arqs = meca500_cena_stl(P);
    if ~isempty(arqs.superficie)
        visual_stl(modelo, w, 'Superficie da tarefa', arqs.superficie, '[0.95 0.70 0.30]', 0.6, [x y+480]);
    end
    visual_stl(modelo, w, 'Caminho desejado da ponta', arqs.trajetoria, '[0.90 0.10 0.10]', 1, [x+250 y+480]);
    if any(P.tarefa.tipo == [1 3 5])   % pedestal: a placa nao fica flutuando sobre a mesa
        cW = 1000*(P.T_W0(1:3,1:3)*P.tarefa.centro + P.T_W0(1:3,4));
        h = cW(3) - 3 - 1000*(C.mesaCentroW(3) + C.mesaDim(3)/2);
        fixo(modelo, w, 'Posicao do pedestal', [cW(1); cW(2); cW(3) - 3 - h/2], 'Pedestal da superficie', ...
            'sm_lib/Body Elements/Brick Solid', {'BrickDimensions', sprintf('[20 20 %.3f]', h), ...
            'BrickDimensionsUnits', 'mm', 'GraphicDiffuseColor', cinza}, [x+500 y+480]);
    end
catch erroCena
    warning('Nao consegui colocar a superficie/trajetoria no 3D: %s', erroCena.message);
end
if P.tarefa.tipo ~= 4, return; end

% Bercos (anel: raio interno 20 mm, externo 30 mm, altura 15 mm)
anel = {'RevolutionCrossSection', '[20 15; 20 0; 30 0; 30 15]', ...
    'RevolutionCrossSectionUnits', 'mm', 'GraphicDiffuseColor', verde};
fixo(modelo, w, 'Posicao do berco A', 1000*C.bercoAW, 'Berco A', ...
    'sm_lib/Body Elements/Revolved Solid', anel, [x y+600]);
fixo(modelo, w, 'Posicao do berco B', 1000*C.bercoBW, 'Berco B', ...
    'sm_lib/Body Elements/Revolved Solid', anel, [x y+700]);

% Bolinha: World -> centro em A -> junta cartesiana (x, y, z) -> esfera
cA = 1000*(C.bercoAW + [0; 0; C.alturaCentro]);
yb = y + 850;
tr = add_block('sm_lib/Frames and Transforms/Rigid Transform', ...
    [modelo '/Posicao inicial da bolinha (berco A)'], 'Position', [x yb x+40 yb+40]);
set_param(tr, 'RotationMethod', 'None', 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', mat2str(cA.'), 'TranslationCartesianOffsetUnits', 'mm');
jb = add_block('sm_lib/Joints/Cartesian Joint', [modelo '/Movimento da bolinha (x, y, z)'], ...
    'Position', [x+150 yb x+210 yb+80]);
% Movimento prescrito (vem do sinal) e forca calculada automaticamente nas
% tres translacoes. O Simscape exige as duas coisas juntas: com movimento
% por entrada e forca "None", o modelo nem compila. Os nomes/opcoes dos
% parametros mudam entre versoes, entao sao procurados pela lista do bloco.
movOk = atuar_por_movimento(jb);
sb = add_block('sm_lib/Body Elements/Spherical Solid', [modelo '/Bolinha'], ...
    'Position', [x+300 yb x+340 yb+40]);
try, set_param(sb, 'GraphicType', 'FromGeometry', 'GraphicVisPropType', 'SimpleVisualProperties'); catch, end
set_param(sb, 'SphereRadius', num2str(1000*C.raioBola), 'SphereRadiusUnits', 'mm', ...
    'GraphicDiffuseColor', azul);
try
    set_param(sb, 'InertiaType', 'PointMass', 'Mass', num2str(C.massaBola), 'MassUnits', 'kg');
catch
end
pt = get_param(tr, 'PortHandles');  pj = get_param(jb, 'PortHandles');  ps = get_param(sb, 'PortHandles');
add_line(modelo, w.RConn(1), pt.LConn(1), 'autorouting', 'on');
if ~movOk || numel(pj.LConn) < 4
    % sem a junta: a bolinha fica presa no berco A (nao cai nem trava a simulacao)
    delete_block(jb);
    add_line(modelo, pt.RConn(1), ps.RConn(1), 'autorouting', 'on');
    warning(['Nao consegui colocar a junta da bolinha em "movimento por entrada" com forca ' ...
        'calculada: ela fica parada no berco A no 3D (a dinamica da carga continua valendo).']);
    return
end
add_line(modelo, pt.RConn(1), pj.LConn(1), 'autorouting', 'on');
add_line(modelo, pj.RConn(1), ps.RConn(1), 'autorouting', 'on');
% [dBola] (m) -> Demux -> conversores (mesmo tipo das juntas do braco)
dm = add_block('simulink/Signal Routing/Demux', [modelo '/dBola em x, y, z'], ...
    'Outputs', '3', 'Position', [x-150 yb x-145 yb+90]);
hf = add_block('simulink/Signal Routing/From', [modelo '/De dBola'], 'GotoTag', 'dBola', ...
    'ShowName', 'off', 'Position', [x-290 yb+34 x-200 yb+56]);
pf = get_param(hf, 'PortHandles');  pd = get_param(dm, 'PortHandles');
add_line(modelo, pf.Outport(1), pd.Inport(1));
eixos = 'xyz';
for k = 1:3
    cv = add_block([modelo '/Entrada J2 em rad'], [modelo '/Bolinha ' eixos(k) ' em m'], ...
        'Position', [x-80 yb+(k-1)*30 x-65 yb+(k-1)*30+16]);
    try, set_param(cv, 'Unit', 'm'); catch, end
    pc2 = get_param(cv, 'PortHandles');
    add_line(modelo, pd.Outport(k), pc2.Inport(1), 'autorouting', 'on');
    add_line(modelo, pc2.RConn(1), pj.LConn(k+1), 'autorouting', 'on');
end
end

function ok = atuar_por_movimento(jb)
% Px, Py, Pz: movimento "Provided by Input" e forca "Automatically Computed".
op = get_param(jb, 'ObjectParameters');
nomes = fieldnames(op);
nMov = 0;  nForca = 0;
for k = 1:numel(nomes)
    nm = nomes{k};
    if isempty(regexp(nm, '^P[xyz]', 'once')), continue; end
    opcoes = {};
    if isfield(op.(nm), 'Enum'), opcoes = op.(nm).Enum; end
    if ~isempty(regexp(nm, 'MotionActuationMode$', 'once'))
        nMov = nMov + escolher(jb, nm, opcoes, 'Input', 'InputMotion');
    elseif ~isempty(regexp(nm, '(Force|Torque)ActuationMode$', 'once'))
        nForca = nForca + escolher(jb, nm, opcoes, 'Computed', 'ComputedForce');
    end
end
ok = nMov == 3 && nForca == 3;
end

function ok = escolher(blk, nm, opcoes, chave, padrao)
% Coloca no parametro nm a opcao que contem "chave" (ou "padrao").
ok = 0;
candidatos = {padrao, chave};
for i = 1:numel(opcoes)
    if ~isempty(strfind(opcoes{i}, chave)), candidatos = [opcoes(i), candidatos]; break; end %#ok<AGROW>
end
for i = 1:numel(candidatos)
    try
        set_param(blk, nm, candidatos{i});
        if ~isempty(strfind(get_param(blk, nm), chave)), ok = 1; return; end
    catch
    end
end
end

function fixo(modelo, w, nomeT, offset, nomeS, biblioteca, parametros, xy)
% Rigid Transform (translacao em mm a partir do World Frame) + solido.
tr = add_block('sm_lib/Frames and Transforms/Rigid Transform', [modelo '/' nomeT], ...
    'Position', [xy(1) xy(2) xy(1)+40 xy(2)+40]);
set_param(tr, 'RotationMethod', 'None', 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', mat2str(offset(:).', 6), 'TranslationCartesianOffsetUnits', 'mm');
sb = add_block(biblioteca, [modelo '/' nomeS], 'Position', [xy(1)+150 xy(2) xy(1)+190 xy(2)+40]);
try, set_param(sb, 'GraphicType', 'FromGeometry', 'GraphicVisPropType', 'SimpleVisualProperties'); catch, end
set_param(sb, parametros{:});
pt = get_param(tr, 'PortHandles');  ps = get_param(sb, 'PortHandles');
add_line(modelo, w.RConn(1), pt.LConn(1), 'autorouting', 'on');
add_line(modelo, pt.RConn(1), ps.RConn(1), 'autorouting', 'on');
end

function visual_stl(modelo, w, nome, arquivo, cor, opacidade, xy)
% Solido so visual preso a um frame (World Frame, ou a porta de frame "w"
% passada direto). STL em metros, nas coordenadas desse frame. Copia um
% File Solid do braco e troca o arquivo; massa desprezivel (nao entra na dinamica).
if isstruct(w), porta = w.RConn(1); else, porta = w; end
sb = add_block([modelo '/Origem R do link 1'], [modelo '/' nome], ...
    'Position', [xy(1) xy(2) xy(1)+40 xy(2)+40]);
set_param(sb, 'ExtGeomFileName', arquivo);
try, set_param(sb, 'UnitType', 'Custom', 'ExtGeomFileUnits', 'm'); catch, end
try, set_param(sb, 'InertiaType', 'PointMass', 'Mass', '1e-6', 'MassUnits', 'kg'); catch, end
try, set_param(sb, 'GraphicType', 'FromGeometry', 'GraphicVisPropType', 'SimpleVisualProperties'); catch, end
try, set_param(sb, 'GraphicDiffuseColor', cor); catch, end
try, set_param(sb, 'GraphicOpacity', num2str(opacidade)); catch, end
ps = get_param(sb, 'PortHandles');
add_line(modelo, porta, ps.RConn(1), 'autorouting', 'on');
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

function para_goto(modelo, bloco, porta, tag, dy)
% Liga a saida "porta" do bloco a um Goto com o nome do sinal (tag).
% dy > 0 coloca o Goto abaixo do fio (quando a saida tambem segue direto).
if nargin < 5, dy = 0; end
ph = get_param(bloco, 'PortHandles');
pp = get_param(ph.Outport(porta), 'Position');
pp(2) = pp(2) + dy;
h = add_block('simulink/Signal Routing/Goto', [modelo '/Para ' tag], ...
    'MakeNameUnique', 'on', 'GotoTag', tag, 'ShowName', 'off', ...
    'Position', [pp(1)+40 pp(2)-11 pp(1)+130 pp(2)+11]);
hp = get_param(h, 'PortHandles');
add_line(modelo, ph.Outport(porta), hp.Inport(1), 'autorouting', 'on');
end

function de_from(modelo, bloco, porta, tag)
% Liga um From com o nome do sinal (tag) na entrada "porta" do bloco.
ph = get_param(bloco, 'PortHandles');
pp = get_param(ph.Inport(porta), 'Position');
h = add_block('simulink/Signal Routing/From', [modelo '/De ' tag], ...
    'MakeNameUnique', 'on', 'GotoTag', tag, 'ShowName', 'off', ...
    'Position', [pp(1)-130 pp(2)-11 pp(1)-40 pp(2)+11]);
hp = get_param(h, 'PortHandles');
add_line(modelo, hp.Outport(1), ph.Inport(porta));
end

function ligar(modelo, h1, p1, h2, p2)
a = get_param(h1, 'PortHandles');  b = get_param(h2, 'PortHandles');
add_line(modelo, a.Outport(p1), b.Inport(p2), 'autorouting', 'on');
end

function rotular(bloco, porta, nome)
% Da nome a ligacao que sai da porta indicada (aparece escrito na linha).
ph = get_param(bloco, 'PortHandles');
linha = get_param(ph.Outport(porta), 'Line');
if linha > 0
    set_param(linha, 'Name', nome);
end
end

%% ===================== codigo dos blocos MATLAB Function =================
function c = codigo_planejar()
c = sprintf([ ...
'function [T0T, V, W, A, Alfa, s, p_d] = planejar(t, P)\n' ...
'%% Planejar a tarefa: pose 0T_T, velocidades (V, W) e aceleracoes (A, alfa)\n' ...
'%% da ponta. Referencial da ferramenta: x = -normal, y = tangente, z = x x y.\n' ...
'[T0T, V, W, A, Alfa, s] = meca500_tarefa(t, P);\n' ...
'p_d = T0T(1:3,4);\n']);
end

function c = codigo_ci()
c = sprintf([ ...
'function q_d = cinematica_inversa(T0T, q, P)\n' ...
'%% Cinematica inversa analitica (A cos + B sen = C) + punho esferico.\n' ...
'%% Ramo fixo (P.ramo); q1, q4 e q6 vao para o q + 2k*pi mais proximo do\n' ...
'%% q atual do robo (continuidade da trajetoria, sem variavel persistente).\n' ...
'[q_d, ok] = meca500_ci(T0T, P, q);\n' ...
'if ~ok, q_d = q; end   %% fora do alcance: mantem a posicao atual\n']);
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
'function tau_c = controlador(q_d, dq_d, ddq_d, q, dq, FM, P)\n' ...
'%% Torque computado (usa a DINAMICA INVERSA do modelo do controlador):\n' ...
'%% tau_c = M[ddq_d + Kd(dq_d - dq) + Kp(q_d - q)] + H1 + H2 + D + G - Qext\n' ...
'[M, H1, H2, D, G] = meca500_dinamica(q, dq, P.modelo);\n' ...
'J = meca500_jacobiano(q, zeros(6,1), P);\n' ...
'Qext = J.'' * FM;   %% FM = [F; M] externos (bolinha, se houver)\n' ...
'u = ddq_d + P.ctrl.Kd.*(dq_d - dq) + P.ctrl.Kp.*(q_d - q);\n' ...
'tau_c = M*u + H1 + H2 + D + G - Qext;\n']);
end

function c = codigo_planta()
c = sprintf([ ...
'function [ddq, Mddq, H1, H2, D, G, Qext] = planta(tau_c, q, dq, FM, P)\n' ...
'%% Planta (DINAMICA DIRETA por Euler-Lagrange, Jacobianos dos centros de massa):\n' ...
'%% ddq = M^-1 (tau_c - H1 - H2 - D - G + Qext)\n' ...
'[M, H1, H2, D, G] = meca500_dinamica(q, dq, P);\n' ...
'J = meca500_jacobiano(q, zeros(6,1), P);\n' ...
'Qext = J.'' * FM;   %% Qext = JL''*F + JA''*M  (F, M da bolinha)\n' ...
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

function c = codigo_carga()
c = sprintf([ ...
'function [FM, dBola, preso] = carga(t, q, A, P)\n' ...
'%% Esforco externo na ponta. Tarefa 4: bolinha presa na ventosa entre a\n' ...
'%% pega (berco A) e a soltura (berco B). Nas superficies: P.Fext, P.Mext.\n' ...
'[FM, dBola, preso] = meca500_carga(t, q, A, P);\n']);
end

function c = codigo_torque_calculado()
c = sprintf([ ...
'function tau = torque_calculado(q_d, dq_d, ddq_d, FM, P)\n' ...
'%% Dinamica inversa ao longo da trajetoria desejada (comparacao com tau_c)\n' ...
'[M, H1, H2, D, G] = meca500_dinamica(q_d, dq_d, P);\n' ...
'J = meca500_jacobiano(q_d, zeros(6,1), P);\n' ...
'tau = M*ddq_d + H1 + H2 + D + G - J.''*FM;\n']);
end
