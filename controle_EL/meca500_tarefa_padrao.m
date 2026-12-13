function S = meca500_tarefa_padrao(tipo)
% MECA500_TAREFA_PADRAO  Descricao numerica das tres superficies de teste
% exigidas no plano (v2, secao 3). Tudo em {0} (z_0 para cima), em metros.
%
%   tipo = 1 : plano inclinado
%   tipo = 2 : elipsoide
%   tipo = 3 : superficie qualquer  z = z0 + Amp*sin(2*pi*(x-xc)/L)*cos(2*pi*(y-yc)/L)
%
% Posicoes escolhidas com meca500_workspace: toda a volta alcancavel com
% folga minima de ~20 graus em relacao aos limites articulares.
% Em todas, a ferramenta percorre uma volta fechada sobre a superficie
% (parametro geometrico s de 0 a 1), com perfil temporal de 5a ordem.
S.tipo     = tipo;
S.tInicio  = 0.5;     % [s] espera inicial (mostra a convergencia do erro inicial)
S.duracao  = 6.0;     % [s] duracao do percurso
S.tFinal   = 1.0;     % [s] espera final
S.raio     = 0.040;   % [m] raio da volta (no plano / projecao horizontal)
S.centro   = [0.140; 0.000; 0.060];   % [m] centro da volta

% Plano inclinado: normal obtida girando z_0 de "inclinacao" em torno de y_0
% e de "rolagem" em torno de x_0.
S.plano.inclinacao = deg2rad(-20);
S.plano.rolagem    = deg2rad(10);

% Elipsoide: centro abaixo da volta, semi-eixos, e latitude da volta
% (angulo a partir do polo superior).
S.elipsoide.semieixos = [0.080; 0.060; 0.050];
S.elipsoide.latitude  = deg2rad(25);

% Superficie qualquer (ondulada).
S.ondulada.amplitude = 0.010;
S.ondulada.L         = 0.120;

switch tipo
    case 1
        % centro ja esta sobre o plano
    case 2
        % polo superior do elipsoide alinhado com S.centro; a volta fica na latitude
        S.centro = [0.140; 0.000; 0.020 - S.elipsoide.semieixos(3)];  % centro do elipsoide
    case 3
        S.centro = [0.140; 0.000; 0.000];  % centro da projecao; z0 = S.centro(3)
    otherwise
        error('Superficie desconhecida: use 1, 2 ou 3.');
end
end
