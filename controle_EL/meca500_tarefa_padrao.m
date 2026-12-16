function S = meca500_tarefa_padrao(tipo)
% MECA500_TAREFA_PADRAO  Descricao numerica das tres superficies de teste
% exigidas no plano (v2, secao 3). Tudo em {0} (z_0 para cima), em metros.
%
%   tipo = 1 : plano inclinado
%   tipo = 2 : elipsoide
%   tipo = 3 : superficie qualquer  z = z0 + Amp*sin(2*pi*(x-xc)/L)*cos(2*pi*(y-yc)/L)
%   tipo = 4 : ciclo de pega e solta: leva a bolinha do berco A ao berco B
%   tipo = 5 : reta no plano inclinado (mesmo plano da tarefa 1)
%
% Posicoes escolhidas com meca500_workspace: toda a volta alcancavel com
% folga minima de ~20 graus em relacao aos limites articulares.
% Em todas, a ferramenta percorre uma volta fechada sobre a superficie
% (parametro geometrico s de 0 a 1), com perfil temporal de 5a ordem.
S.tipo     = tipo;
S.tInicio  = 0.5;     % [s] espera inicial (mostra a convergencia do erro inicial)
S.duracao  = 6.0;     % [s] duracao do percurso
S.tFinal   = 1.0;     % [s] espera final
% Aproximacao (tarefas 1, 2, 3 e 5): o robo comeca afastado da superficie, ao
% longo da normal, e desce ate o ponto inicial do percurso com o mesmo
% polinomio s(tau), mantendo a orientacao. distancia = 0 desliga (o robo
% comeca direto sobre a superficie). A tarefa 4 ja sai da pose de repouso.
S.aproximacao.distancia = 0.040;   % [m] altura inicial acima da superficie
S.aproximacao.duracao   = 1.5;     % [s] duracao da descida
S.ordem    = 5;       % ordem do polinomio s(tau): 3, 5 (padrao) ou 7 (ver meca500_tarefa)
S.raio     = 0.040;   % [m] raio da volta (no plano / projecao horizontal)
S.centro   = [0.140; 0.000; 0.060];   % [m] centro da volta

% Plano inclinado: normal obtida girando z_0 de "inclinacao" em torno de y_0
% e de "rolagem" em torno de x_0.
S.plano.inclinacao = deg2rad(-20);
S.plano.rolagem    = deg2rad(10);

% Reta no plano (tarefa 5): segmento centrado em S.centro, com meio
% comprimento "meioComprimento", na direcao do plano que faz o angulo
% "direcao" com o eixo e1 do plano (e1 = linha de maior declive).
S.reta.meioComprimento = 0.050;
S.reta.direcao         = deg2rad(60);

% Elipsoide: centro abaixo da volta, semi-eixos, e latitude da volta
% (angulo a partir do polo superior).
S.elipsoide.semieixos = [0.080; 0.060; 0.050];
S.elipsoide.latitude  = deg2rad(25);

% Superficie qualquer (ondulada).
% Ondas suaves (inclinacao maxima de ~11 graus): com A = 10 mm e L = 120 mm a
% normal mudava de lado varias vezes por volta e o braco "balancava".
S.ondulada.amplitude = 0.006;
S.ondulada.L         = 0.200;

% Ciclo A -> B (tarefa extra). Mesma cena da primeira versao do projeto:
% mesa 500x400x20 mm, bercos (aneis r = 20..30 mm, 15 mm de altura) e
% esfera de raio 25 mm. Coordenadas do mundo {W} do CAD, em metros:
C.mesaCentroW  = [0; -0.100; -0.09563];   % centro do tampo
C.mesaDim      = [0.500; 0.400; 0.020];
C.bercoAW      = [-0.100; -0.100; -0.08563];   % base do berco A (sobre o tampo)
C.bercoBW      = [ 0.100; -0.100; -0.08563];
C.raioBola     = 0.025;
C.massaBola    = 0.030;                        % [kg] bolinha leve (plastico)
C.alturaCentro = 0.030;   % centro da esfera acima da base do berco (15 + 15 mm)
% {W} -> {0}: p_0 = inv(W_T_0) p_W   (mesma W_T_0 de meca500_parametros)
TW0 = [0 1 0 -0.015543071; -1 0 0 0; 0 0 1 0; 0 0 0 1];
paraBase = @(pW) TW0(1:3,1:3).'*(pW - TW0(1:3,4));
topoA = paraBase(C.bercoAW + [0; 0; C.alturaCentro + C.raioBola]);   % ponta encosta no topo
topoB = paraBase(C.bercoBW + [0; 0; C.alturaCentro + C.raioBola]);
subida = [0; 0; 0.050];                         % aproximacao vertical de 50 mm
casa   = [0.170; 0.5*(topoA(2) + topoB(2)); 0.060];   % pose de repouso
% Trechos (cada um com perfil de 5a ordem: para em cada ponto de passagem)
%  1 casa->acima A | 2 desce A | 3 pega | 4 sobe A | 5 arco A->B
%  6 desce B | 7 solta | 8 sobe B | 9 volta para casa
C.pontos  = [casa, topoA+subida, topoA, topoA, topoA+subida, ...
             topoB+subida, topoB, topoB, topoB+subida, casa];
C.duracoes = [1.5 1.0 0.6 1.0 2.5 1.0 0.6 1.0 1.5];
C.arco     = [0 0 0 0 0.040 0 0 0 0];          % elevacao extra no meio do trecho [m]
C.tPega    = sum(C.duracoes(1:2)) + 0.3;      % instantes relativos a tInicio
C.tSolta   = sum(C.duracoes(1:6)) + 0.3;
S.ciclo = C;

switch tipo
    case 1
        % centro ja esta sobre o plano
    case 2
        % polo superior do elipsoide alinhado com S.centro; a volta fica na latitude
        S.centro = [0.140; 0.000; 0.020 - S.elipsoide.semieixos(3)];  % centro do elipsoide
        S.duracao = 9.0;   % volta mais lenta: a ferramenta inclina e gira bastante
        S.aproximacao.distancia = 0.020;   % volta longe da base: 40 mm sairia do alcance
    case 3
        S.centro = [0.140; 0.000; 0.000];  % centro da projecao; z0 = S.centro(3)
        S.duracao = 8.0;
    case 5
        % mesmo plano e mesmo centro da tarefa 1
    case 4
        S.duracao = sum(C.duracoes);
        S.centro  = casa;
    otherwise
        error('Tarefa desconhecida: use 1, 2, 3 (superficies), 4 (ciclo A -> B) ou 5 (reta no plano).');
end
if tipo == 4
    S.aproximacao.distancia = 0;
end
% Linha do tempo: espera (0.5 s) | descida | percurso | espera final.
% tInicio passa a ser o inicio do percurso sobre a superficie.
if S.aproximacao.distancia > 0
    S.tInicio = S.tInicio + S.aproximacao.duracao;
end
end
