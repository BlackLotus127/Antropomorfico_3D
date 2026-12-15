function [FM, dBola, preso] = meca500_carga(t, q, A, P) %#codegen
% MECA500_CARGA  Bloco "Carga externa (bolinha)".
%
% Na tarefa 4 (ciclo A -> B) a bolinha, enquanto presa na ventosa, e uma
% massa pontual m no centro c = p + r*x_T, abaixo da ponta. A forca que ela
% faz na ferramenta e  F = m (g - a_c)  (peso + inercia; a_c ~ aceleracao
% planejada da ponta, a ferramenta so gira em torno da vertical) e o
% momento em relacao a ponta e  M = (r x_T) x F. Esse par entra na
% dinamica como esforco externo:  Qext = J' [F; M]   (Euler-Lagrange).
%
% Saidas: FM = [F; M] (6x1, em {0}); dBola = deslocamento da esfera em {W}
% a partir do berco A (para o modelo 3D); preso = 1 enquanto esta na ventosa.
FM = [P.Fext; P.Mext];
dBola = zeros(3,1);
preso = 0;
S = P.tarefa;
if S.tipo ~= 4
    return
end
C = S.ciclo;
tau = t - S.tInicio;
TW0 = P.T_W0;
cA = C.bercoAW + [0; 0; C.alturaCentro];      % centro da esfera em A, em {W}
cB = C.bercoBW + [0; 0; C.alturaCentro];
if tau < C.tPega
    cW = cA;
elseif tau > C.tSolta
    cW = cB;
else
    preso = 1;
    T = meca500_cd(q, P);
    c0 = T(1:3,4) + C.raioBola*T(1:3,1);     % centro da esfera em {0} (x_T = eixo da ventosa)
    cW = TW0(1:3,1:3)*c0 + TW0(1:3,4);
    F = C.massaBola*(P.g - A);
    M = cross(C.raioBola*T(1:3,1), F);
    FM = FM + [F; M];
end
dBola = cW - cA;
end
