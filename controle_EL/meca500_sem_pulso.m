function S = meca500_sem_pulso(qa, dqa, P, qPulso)
% MECA500_SEM_PULSO  Versao de 3 GDL do antropomorfico (braco RRR sem
% pulso): juntas 1, 2 e 3 livres; juntas 4, 5 e 6 travadas em qPulso, de
% modo que punho e ferramenta viram parte rigida do elo 3.
%
%   S = meca500_sem_pulso(qa, dqa, P)            % qPulso = [0; 0; 0]
%   S = meca500_sem_pulso(qa, dqa, P, qPulso)
%   qa = meca500_sem_pulso('ci', pc, P, qref)    % inversa de posicao
%
% Com 3 juntas, o braco so controla a POSICAO de um ponto (3 coordenadas);
% a orientacao fica R = 0R3(qa)*3R6(qPulso)*6R_T, sem escolha. O ponto
% usado e o centro do punho pc (origem dos referenciais 4 e 5 da D-H).
%
% Cinematica direta (mesma tabela D-H, so as 3 primeiras linhas + d4):
%   r = a2 s2 + d4 c23 + a3 s23,   s = a2 c2 - d4 s23 + a3 c23
%   pc = [r c1; r s1; d1 + s]
% Inversa: q1 = atan2(pcy, pcx);  A c3 + B s3 = C  (A = 2 a2 a3,
%   B = -2 a2 d4, C = r^2 + s^2 - a2^2 - a3^2 - d4^2), mesma de meca500_ci.
% Jacobiano 3x3 do ponto pc:  Jv(:,i) = z_(i-1) x (pc - o_(i-1)),
%   det Jv = a2 * r * (d4 c3 + a3 s3)      (singular se r = 0 ou no cotovelo)
% Dinamica: travar as juntas 4..6 (dq4..6 = 0) deixa a energia cinetica
%   Ec = 1/2 dqa' Maa dqa, com Maa = bloco 3x3 de M. Pela mesma Euler-Lagrange,
%   tau_a = Maa ddqa + Ha + Da + Ga, com Ha, Da, Ga = linhas 1..3 de
%   H1 + H2, D e G calculados com dq4..6 = 0.
%
% Campos de S: pc, R (orientacao da ponta), pT (ponta da ferramenta),
% Jv, detJv, JvT (Jacobiano 3x3 da ponta), M, H, D, G.
if ischar(qa) && strcmp(qa, 'ci')
    if nargin < 4, qPulso = P.qref0; end    % aqui qPulso faz o papel de qref
    S = ci_posicao(dqa, P, qPulso);
    return
end
if nargin < 4, qPulso = zeros(3,1); end
q  = [qa(:); qPulso(:)];
dq = [dqa(:); zeros(3,1)];
[T0T, T0i] = meca500_cd(q, P);
pc = T0i(1:3,4,5);                          % origem de {4}: centro do punho
Jv = zeros(3,3);
for i = 1:3
    Jv(:,i) = cross(T0i(1:3,3,i), pc - T0i(1:3,4,i));
end
J = meca500_jacobiano(q, dq, P);
[M, H1, H2, D, G] = meca500_dinamica(q, dq, P);

S.pc    = pc;
S.R     = T0T(1:3,1:3);
S.pT    = T0T(1:3,4);
S.Jv    = Jv;
S.detJv = det(Jv);
S.JvT   = J(1:3,1:3);
S.M     = M(1:3,1:3);
S.H     = H1(1:3) + H2(1:3);
S.D     = D(1:3);
S.G     = G(1:3);
end

function qa = ci_posicao(pc, P, qref)
d1 = P.dh(1,1); a2 = P.dh(2,2); a3 = P.dh(3,2); d4 = P.dh(4,1);
qa = zeros(3,1);
if P.ramo(1) >= 0
    qa(1) = atan2(pc(2), pc(1));
else
    qa(1) = atan2(-pc(2), -pc(1));
end
qa(1) = qa(1) + 2*pi*round((qref(1) - qa(1))/(2*pi));
r = cos(qa(1))*pc(1) + sin(qa(1))*pc(2);
s = pc(3) - d1;
A = 2*a2*a3; B = -2*a2*d4; C = r^2 + s^2 - a2^2 - a3^2 - d4^2;
c = max(-1, min(1, C/sqrt(A^2 + B^2)));
if P.ramo(2) >= 0, sg = 1; else, sg = -1; end
qa(3) = atan2(B, A) + sg*acos(c);
qa(3) = atan2(sin(qa(3)), cos(qa(3)));
s3 = sin(qa(3)); c3 = cos(qa(3));
k1 = a2 - d4*s3 + a3*c3;
k2 = d4*c3 + a3*s3;
qa(2) = atan2(k1*r - k2*s, k2*r + k1*s);
end
