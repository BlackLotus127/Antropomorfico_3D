function [dq, info] = meca500_dls(J, b, opcoes)
% MECA500_DLS  Minimos quadrados amortecidos (DLS, "damped least squares")
% para resolver J*dq = b perto de uma singularidade.
%
%   [dq, info] = meca500_dls(J, b)
%   [dq, info] = meca500_dls(J, b, opcoes)
%
% J : Jacobiano 6x6 da ponta ([V; Omega] = J*dq)
% b : lado direito: [V; Omega] (velocidade) ou [A; alpha] - Jp*dq (aceleracao)
%
% Escala: as linhas de translacao sao divididas por um comprimento de
% referencia Lref, para que metros e radianos fiquem comparaveis:
%   A = Sx*J,  bb = Sx*b,  Sx = diag(1/Lref, 1/Lref, 1/Lref, 1, 1, 1)
% Solucao: dq = argmin ||A dq - bb||^2 + mu^2 ||dq||^2
%          (A'A + mu^2 I) dq = A' bb
% Pela SVD A = U S V':  dq = sum_i  sigma_i/(sigma_i^2 + mu^2) * v_i (u_i' bb)
% Longe da singularidade mu = 0 e o resultado e o mesmo de J\b. Perto dela,
% mu cresce suavemente com o menor valor singular sigma_min:
%   s  = limitado a [0,1] de (sigAlto - sigma_min)/(sigAlto - sigBaixo)
%   mu = muBaixo + (muAlto - muBaixo)*(3 s^2 - 2 s^3)
% O ganho em cada direcao fica limitado a 1/(2 mu), e a parte da tarefa que
% nao pode ser feita aparece no residuo, em vez de virar velocidade infinita.
%
% Esta funcao NAO esta na cadeia do Simulink: as trajetorias do trabalho
% foram escolhidas longe das singularidades (|q5| >= 10 graus, ver
% meca500_testes). Ela mostra o tratamento que seria usado se a trajetoria
% passasse perto de uma (teste 8 de meca500_testes).
%
% info.sigmaMin : menor valor singular de A
% info.mu       : amortecimento usado
% info.residuo  : ||A dq - bb||  (erro da tarefa, escalado)
% info.fracao   : sigma_i^2/(sigma_i^2 + mu^2), parte atendida em cada direcao
if nargin < 3, opcoes = struct(); end
op = struct('Lref', 0.1, 'sigBaixo', 0.01, 'sigAlto', 0.10, 'muBaixo', 0, 'muAlto', 0.05);
campos = fieldnames(opcoes);
for k = 1:numel(campos), op.(campos{k}) = opcoes.(campos{k}); end

Sx = diag([1/op.Lref*ones(3,1); ones(3,1)]);
A  = Sx*J;
bb = Sx*b(:);
[U, S, V] = svd(A);
sig = diag(S);
sigMin = min(sig);

s  = min(1, max(0, (op.sigAlto - sigMin)/(op.sigAlto - op.sigBaixo)));
mu = op.muBaixo + (op.muAlto - op.muBaixo)*(3*s^2 - 2*s^3);

ganho = zeros(size(sig));
for i = 1:numel(sig)
    if sig(i)^2 + mu^2 > 0
        ganho(i) = sig(i)/(sig(i)^2 + mu^2);
    end
end
dq = V*(ganho.*(U.'*bb));

info.sigmaMin = sigMin;
info.mu       = mu;
info.residuo  = norm(A*dq - bb);
info.fracao   = sig.^2./(sig.^2 + mu^2 + (sig == 0 & mu == 0));
end
