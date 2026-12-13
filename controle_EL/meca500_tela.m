function area = meca500_tela()
% MECA500_TELA  Area do monitor principal em pixels: [x y largura altura].
% Funciona em Windows, macOS, Linux e MATLAB Online, com um ou mais
% monitores. Se nao conseguir ler (sem tela), devolve 1366 x 768.
area = [1 1 1366 768];
try
    raiz = groot;  unidade = raiz.Units;  raiz.Units = 'pixels';
    mon = raiz.MonitorPositions;  raiz.Units = unidade;
    if isempty(mon) || any(mon(1,3:4) < 200)
        mon = get(0, 'ScreenSize');
    end
    if ~isempty(mon) && all(mon(1,3:4) >= 200)
        area = mon(1,:);
    end
catch
end
end
