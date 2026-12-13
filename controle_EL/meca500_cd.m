function [T0T, T0i] = meca500_cd(q, P) %#codegen
% MECA500_CD  Cinematica direta pelo metodo de Denavit-Hartenberg.
%   T0T : pose da ponta da ferramenta {T} em {0} (4x4)
%   T0i : 4x4x7, T0i(:,:,k) = 0T_(k-1); T0i(:,:,1) = I, T0i(:,:,7) = 0T_6
%
%   0T_6 = A1*A2*A3*A4*A5*A6,   0T_T = 0T_6 * 6T_T
T0i = zeros(4,4,7);
T0i(:,:,1) = eye(4);
for i = 1:6
    T0i(:,:,i+1) = T0i(:,:,i)*meca500_dh_A(q(i), P.dh(i,:));
end
T0T = T0i(:,:,7)*P.T_6T;
end
