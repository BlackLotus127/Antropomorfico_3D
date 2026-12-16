function P = meca500_parametros(superficie, usarFerramenta, opcoes)
% MECA500_PARAMETROS  Parametros CONSTANTES do Meca500 usados no Simulink.
%
%   P = meca500_parametros()          % trajetoria no plano inclinado
%   P = meca500_parametros(2)         % 1 plano, 2 elipsoide, 3 superficie qualquer, 4 ciclo A->B, 5 reta no plano
%   P = meca500_parametros(1, 1, struct('ts', 0.8, 'criterio', 0.05))
%       opcoes (todas opcionais): ts [s], criterio (0.02 ou 0.05), zeta,
%       incerteza (0.1 = modelo do controlador 10% mais pesado),
%       retaUV = [u1 v1 u2 v2] [m]: ponto 1 e ponto 2 da reta da tarefa 5,
%       em coordenadas do plano (escolhidos em meca500_escolher_pontos),
%       ordem = 3, 5 (padrao) ou 7: polinomio da lei temporal s(tau)
%
% Este e o unico ponto em que a "interface" passa dados para o Simulink:
% somente constantes (geometria D-H tirada do CAD, massas, centros de massa,
% inercias, ganhos e a descricao da tarefa). Toda a conta dependente do tempo
% (planejamento, cinematica inversa, controle, dinamica e integracao) roda
% dentro do modelo Meca500_EL_controle.slx.
%
% Unidades SI: m, kg, s, rad. Todos os campos sao numericos para que a
% estrutura possa ser usada como parametro dos blocos MATLAB Function.

if nargin < 1, superficie = 1; end
if nargin < 2, usarFerramenta = 1; end
if nargin < 3, opcoes = struct(); end

%% 1) Cinematica: Denavit-Hartenberg padrao (Niku, Cap. 2)
% A_i = Rot(z,theta_i) * Trans(0,0,d_i) * Trans(a_i,0,0) * Rot(x,alpha_i)
% theta_i = q_i + offset_i. Valores medidos no CAD da Mecademic (STEP) e
% conferidos contra a montagem Simscape (erro < 1e-5 m, ver meca500_testes).
%            d_i [m]       a_i [m]   alpha_i [rad]   offset_i [rad]
P.dh = [ 0.049378163    0.000     -pi/2           0 ;   % J1
         0.000          0.135      0              -pi/2;  % J2
         0.000          0.038     -pi/2           0 ;   % J3
         0.120          0.000      pi/2           0 ;   % J4
         0.000          0.000     -pi/2           0 ;   % J5
         0.070          0.000      0              0 ];  % J6 (face da flange)

% Base {0} em relacao ao mundo {W} do CAD/Simscape: eixo J1, rotacao -90 graus
% em z (no CAD o braco aponta para -y_W; em {0} ele aponta para +x_0).
P.T_W0 = [ 0 1 0 -0.015543071;
          -1 0 0  0;
           0 0 1  0;
           0 0 0  1];

% Ferramenta a vacuo (ferramenta_vacuo_meca500.step): ponta a 80 mm da face
% da flange, ao longo do eixo de aproximacao z_6.
% Referencial da ponta {T} (pedido do professor: x "furando" o plano):
%   x_T = eixo da ventosa (= z_6, entra na superficie pela normal)
%   y_T = tangente a trajetoria,  z_T = x_T x y_T
% {T} = {6} * Rz(90) * Tz(80 mm) * Rp, com Rp = [0 1 0; 0 0 1; 1 0 0]
% (Rp so renomeia os eixos: x_T = z, y_T = x, z_T = y do frame da flange).
P.usarFerramenta = usarFerramenta;
P.R_6T_cad = [0 -1 0; 1 0 0; 0 0 1];          % Rz(90): orientacao da flange no CAD
P.R_eixosT = [0 1 0; 0 0 1; 1 0 0];           % renomeia os eixos da ponta
P.T_6T = [P.R_6T_cad*P.R_eixosT, [0; 0; 0.080*P.usarFerramenta];
          0 0 0 1];

% Limites articulares do Meca500 [rad] (manual do fabricante).
% J6 sem batente mecanico no R4 (giro continuo); aqui limitado a +/-360 graus
% porque o y da ferramenta acompanha a tangente e da uma volta completa.
P.qmin = deg2rad([-175; -70; -135; -170; -115; -360]);
P.qmax = deg2rad([ 175;  90;   70;  170;  115;  360]);

% Ramo da cinematica inversa: +1/-1 (ombro: frente/tras; cotovelo:
% cima/baixo; punho: q5 positivo/negativo).
P.ramo = [1; 1; 1];

%% 2) Dinamica: massas, CM e inercias dos elos (Jacobianos, quadro de 09/11);
%     pseudoinercias (Niku, Cap. 4) so para a conferencia em meca500_testes
[m, cm, Icm] = inercias_cad_em_dh(P);
if P.usarFerramenta
    [m, cm, Icm] = somar_ferramenta(m, cm, Icm, P);
end
P.massa = m;                 % 6x1 [kg]
P.cm    = cm;                % 3x6, centro de massa no referencial D-H do elo
P.Icm   = Icm;               % 3x3x6, tensor de inercia no CM, eixos D-H
P.Jp    = zeros(4,4,6);      % pseudoinercias 4x4 (avaliadas uma unica vez)
for i = 1:6
    P.Jp(:,:,i) = pseudoinercia(m(i), cm(:,i), Icm(:,:,i));
end
P.g    = [0; 0; -9.80665];   % gravidade em {0} (z_0 para cima)
P.B    = 0.01*ones(6,1);     % atrito viscoso D = B.*dq [N.m.s/rad] (estimativa)
% Inercia dos atuadores refletida na junta: Iact = n^2 * Jm (Niku, Cap. 4,
% termo Ii(act) da energia cinetica). A Mecademic nao publica os dados dos
% motores do Meca500, entao os valores abaixo sao ESTIMATIVAS (ordem de
% grandeza de servomotores BLDC pequenos com redutor harmonico):
%   Jm : rotor do motor + gerador de onda do redutor [kg.m^2]
%        J1-J3 (motores maiores) 4e-7; J4-J6 (punho, motores menores) 1e-7
%   n  : reducao 100:1 em todas as juntas
P.Jmotor  = [4e-7; 4e-7; 4e-7; 1e-7; 1e-7; 1e-7];
P.reducao = 100*ones(6,1);
P.Iact = P.reducao.^2 .* P.Jmotor;   % [4 4 4 1 1 1]*1e-3 kg.m^2

% Esforco externo na ponta da ferramenta (em {0}), entra como
% Qext = JL' * F + JA' * Mom (quadro de 09/11).
P.Fext = [0; 0; 0];
P.Mext = [0; 0; 0];

%% 3) Controle por torque computado (quadro de 04/11)
% Ganhos calculados automaticamente: criterio 2% ou 5% e tempo de
% acomodacao desejado. Kp = wn^2, Kd = 2*zeta*wn.
P.ctrl.ts       = 0.5;     % tempo de acomodacao do erro [s]
P.ctrl.criterio = 0.02;    % 0.02 (2%) ou 0.05 (5%)
P.ctrl.zeta     = 1.0;     % amortecimento critico
for campo = {'ts', 'criterio', 'zeta'}      % valores escolhidos na interface
    if isfield(opcoes, campo{1}), P.ctrl.(campo{1}) = opcoes.(campo{1}); end
end
[P.ctrl.Kp, P.ctrl.Kd, P.ctrl.wn] = meca500_ganhos(P.ctrl.ts, P.ctrl.criterio, P.ctrl.zeta);
% Incerteza do modelo usado pelo controlador (0 = modelo perfeito).
% Ex.: 0.10 faz o controlador usar massas/inercias 10% maiores que a planta.
P.ctrl.incerteza = 0.0;
if isfield(opcoes, 'incerteza'), P.ctrl.incerteza = opcoes.incerteza; end
P.modelo = P;              % copia usada pelo controlador (dinamica inversa)
P.modelo = rmfield(P.modelo, {'ctrl'});
P.modelo.massa = P.massa*(1+P.ctrl.incerteza);
P.modelo.Jp    = P.Jp*(1+P.ctrl.incerteza);
P.modelo.Icm   = P.Icm*(1+P.ctrl.incerteza);   % (Jacobianos: m e I do CM escalam juntos)

%% 4) Tarefa (planejamento, Cap. 5): superficie e trajetoria
P.tarefa = meca500_tarefa_padrao(superficie);
if isfield(opcoes, 'ordem') && any(opcoes.ordem == [3 5 7])
    P.tarefa.ordem = opcoes.ordem;
end
if P.tarefa.tipo == 5 && isfield(opcoes, 'retaUV') && numel(opcoes.retaUV) == 4
    P.tarefa = reta_por_pontos(P.tarefa, opcoes.retaUV);
end

%% 5) Condicao inicial: pose inicial da trajetoria (+ erro opcional)
[T0, ~, ~, ~, ~] = meca500_tarefa(0, P);
[q0, ok] = meca500_ci(T0, P, zeros(6,1));
if ~ok
    warning('meca500:alcance', ['A pose inicial da trajetoria esta fora do ' ...
        'espaco de trabalho. Ajuste P.tarefa (veja meca500_workspace).']);
end
P.erroInicial = deg2rad([2; -2; 2; 0; 0; 0]);   % mostra a convergencia do erro
P.q0  = q0 + P.erroInicial;
P.dq0 = zeros(6,1);
P.qref0 = q0;              % semente da cinematica inversa
end

%% ------------------------------------------------------------------------
function [m, cm, Icm] = inercias_cad_em_dh(P)
% Massa, CM e inercias estimadas no CAD (mesmos numeros de meca500_projeto),
% transformadas do referencial de cada elo do STEP para o referencial D-H.
% [massa, CM (mm, eixos do STEP), Ixx Iyy Izz (kg.m^2), Iyz Izx Ixy]
fis = [
0.471444969 0.000671104923 1.25889993 -21.2883387 0.000823247962 0.000418884947 0.000741337802 -1.11070335e-05 -3.81880975e-09 2.06187886e-08;
1.32372974 -15.361188 100.065578 -5.8744239 0.00331303616 0.001479612 0.0039872661 6.64446971e-05 -3.93571734e-07 -4.07870349e-05;
0.765694291 -16.0153539 197.449535 8.63473852 0.000931036913 0.000568196243 0.000755537782 -0.000140599305 -3.2840741e-06 -1.0588046e-05;
0.239269262 0.00190217695 1.2503369 -29.7137497 0.000227324622 0.000140057038 0.000159193389 -5.58920313e-06 1.38337859e-08 7.18437533e-09;
0.340269247 -16.0502602 222.377118 140.510944 0.000239735529 0.000247394737 0.00011416546 1.71885731e-08 -7.20471354e-06 -6.5316622e-09;
0.00658666973 76.3536108 -51.5461835 163.747345 2.33444404e-07 2.27798217e-07 3.38070405e-07 -9.28179224e-11 1.48984236e-13 -2.54141626e-13];
% Referencial do STEP de cada elo escrito no referencial D-H do mesmo elo
% (transformacao constante, obtida comparando as duas cadeias para q = 0).
C = zeros(4,4,6);
C(:,:,1) = [1 0 0 0; 0 0 -1 0; 0 1 0 0; 0 0 0 1];
C(:,:,2) = [0 1 0 -0.18437816; 0 0 1 0; 1 0 0 0.015543071; 0 0 0 1];
C(:,:,3) = [0 1 0 -0.22237816; -1 0 0 -0.015543071; 0 0 1 0; 0 0 0 1];
C(:,:,4) = [1 0 0 0; 0 0 1 0; 0 -1 0 0; 0 0 0 1];
C(:,:,5) = [0 1 0 -0.22237816; -1 0 0 -0.015543071; 0 0 1 -0.120; 0 0 0 1];
C(:,:,6) = [0 -1 0 -0.051543071; 1 0 0 -0.0763536; 0 0 1 -0.1695923; 0 0 0 1];
m = fis(:,1);
cm = zeros(3,6); Icm = zeros(3,3,6);
for i = 1:6
    v = fis(i,:);
    R = C(1:3,1:3,i);
    cm(:,i) = R*(v(2:4).'/1000) + C(1:3,4,i);
    I = [v(5) v(10) v(9); v(10) v(6) v(8); v(9) v(8) v(7)];  % Ixy=v10, Izx=v9, Iyz=v8
    Icm(:,:,i) = R*I*R.';
end
end

function [m, cm, Icm] = somar_ferramenta(m, cm, Icm, P)
% Ventosa rigidamente presa ao elo 6 (dados de meca500_percurso_ventosa).
mt  = 0.091377754;
R6T = P.R_6T_cad;                              % dados da ventosa no frame do CAD
ct  = R6T*[0; 0.00117546; 30.700158]/1000;       % CM da ferramenta em {6} [m]
It  = R6T*diag([2.473295e-5 2.990602e-5 1.194105e-5])*R6T.';
mi = m(6); ci = cm(:,6);
mn = mi + mt;
cn = (mi*ci + mt*ct)/mn;
Icm(:,:,6) = Icm(:,:,6) + mi*steiner(ci-cn) + It + mt*steiner(ct-cn);
m(6) = mn; cm(:,6) = cn;
end

function S = steiner(r)
S = (r.'*r)*eye(3) - r*r.';
end

function J = pseudoinercia(m, c, Icm)
% Matriz de pseudoinercia J = integral( r r^T dm ), r = [x y z 1]^T no
% referencial do elo. Em termos do tensor de inercia no CM:
%   S_cm = 1/2*tr(Icm)*E - Icm   (segundos momentos em torno do CM)
%   S_O  = S_cm + m*c*c'          (translada para a origem do elo)
% o que reproduz a forma do livro: J(1,1) = (-Ixx+Iyy+Izz)/2 + m*xc^2 etc.
Scm = 0.5*trace(Icm)*eye(3) - Icm;
SO  = Scm + m*(c*c.');
J = [SO, m*c; m*c.', m];
end

function S = reta_por_pontos(S, uv)
% Reta da tarefa 5 entre o ponto 1 e o ponto 2 escolhidos no plano.
% uv = [u1 v1 u2 v2] [m] nas coordenadas do plano (u ao longo de e1, v ao
% longo de e2, origem no centro padrao do plano). A reta continua descrita
% por centro, meio comprimento e direcao (o planejamento nao muda).
a1 = S.plano.inclinacao;  a2 = S.plano.rolagem;
Rn = [cos(a1) 0 sin(a1); 0 1 0; -sin(a1) 0 cos(a1)]*[1 0 0; 0 cos(a2) -sin(a2); 0 sin(a2) cos(a2)];
e1 = Rn(:,1);  e2 = Rn(:,2);
A = S.centro + uv(1)*e1 + uv(2)*e2;
B = S.centro + uv(3)*e1 + uv(4)*e2;
d = [uv(3) - uv(1), uv(4) - uv(2)];
L = norm(d);
if L < 1e-6, return, end            % pontos iguais: mantem a reta padrao
S.centro = (A + B)/2;
S.reta.meioComprimento = L/2;
S.reta.direcao = atan2(d(2), d(1));
S.reta.pontos = [A, B];
S.raio = max(S.raio, (L/2 + 0.015)/1.5);   % plano desenhado cobre a reta toda
end
