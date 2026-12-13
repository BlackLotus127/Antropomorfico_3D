function [J, Jp, T0T] = meca500_jacobiano(q, dq, P) %#codegen
% MECA500_JACOBIANO  Jacobiano geometrico da ponta da ferramenta e sua
% derivada temporal (Niku, Cap. 3).
%
%   [V; Omega] = J*dq            -> J = [JL; JA]
%   [A; alpha] = J*ddq + Jp*dq   -> Jp = dJ/dt
%
% Coluna i (junta rotativa, eixo z_(i-1) passando por o_(i-1)):
%   JL_i = z_(i-1) x (p - o_(i-1)),       JA_i = z_(i-1)
% Derivada, com w_(i-1) a velocidade angular do referencial i-1:
%   dz_(i-1) = w_(i-1) x z_(i-1)
%   dJL_i = dz_(i-1) x (p - o_(i-1)) + z_(i-1) x (v_p - v_o(i-1))
%   dJA_i = dz_(i-1)
[T0T, T0i] = meca500_cd(q, P);
p = T0T(1:3,4);
z = zeros(3,6); o = zeros(3,6);
for i = 1:6
    z(:,i) = T0i(1:3,3,i);
    o(:,i) = T0i(1:3,4,i);
end
J = zeros(6,6);
for i = 1:6
    J(1:3,i) = cross(z(:,i), p - o(:,i));
    J(4:6,i) = z(:,i);
end
% Velocidades dos referenciais (recursao direta).
w = zeros(3,7); vo = zeros(3,7);           % w(:,k), vo(:,k): referencial k-1
for k = 1:6
    w(:,k+1)  = w(:,k) + z(:,k)*dq(k);
end
vp = J(1:3,:)*dq;
for k = 2:6
    % velocidade da origem o_(k-1): soma das contribuicoes das juntas anteriores
    vk = zeros(3,1);
    for i = 1:k-1
        vk = vk + cross(z(:,i), o(:,k) - o(:,i))*dq(i);
    end
    vo(:,k) = vk;
end
Jp = zeros(6,6);
for i = 1:6
    dz = cross(w(:,i), z(:,i));
    Jp(1:3,i) = cross(dz, p - o(:,i)) + cross(z(:,i), vp - vo(:,i));
    Jp(4:6,i) = dz;
end
end
