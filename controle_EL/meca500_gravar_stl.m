function mudou = meca500_gravar_stl(arquivo, V, F)
% MECA500_GRAVAR_STL  Grava um STL binario (V: 3xN vertices, F: Mx3 faces),
% mas so se o conteudo mudou. Montar o Simulink de novo gera as mesmas pecas;
% sem esta checagem os arquivos seriam regravados toda vez e, no MATLAB
% Online, entrariam de novo na sincronizacao do MATLAB Drive.
n = size(F, 1);
tri = zeros(12, n, 'single');
for k = 1:n
    a = V(:,F(k,1)); b = V(:,F(k,2)); c = V(:,F(k,3));
    nn = cross(b - a, c - a);  nn = nn/max(norm(nn), eps);
    tri(:,k) = single([nn; a; b; c]);
end
corpo = [reshape(typecast(tri(:).', 'uint8'), 48, n); zeros(2, n, 'uint8')];
bytes = [zeros(80, 1, 'uint8'); typecast(uint32(n), 'uint8').'; corpo(:)];
mudou = true;
if exist(arquivo, 'file')
    fid = fopen(arquivo, 'r');
    if fid >= 0
        antigo = fread(fid, inf, '*uint8');  fclose(fid);
        if isequal(antigo(:), bytes(:)), mudou = false; return; end
    end
end
fid = fopen(arquivo, 'w');
if fid < 0, error('Nao consegui gravar %s', arquivo); end
fwrite(fid, bytes, 'uint8');
fclose(fid);
end
