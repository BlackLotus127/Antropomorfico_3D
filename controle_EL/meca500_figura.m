function f = meca500_figura(nome, tamanho)
% MECA500_FIGURA  Abre uma figura que cabe em qualquer tela.
%
%   f = meca500_figura('Titulo', [largura altura])
%
% [largura altura] e o tamanho ideal em pixels. Em telas menores a janela
% encolhe (mantendo a proporcao) e fica centralizada; em telas maiores ela
% cresce um pouco. O PNG salvo tem sempre o mesmo tamanho (PaperPosition
% fixo), qualquer que seja o monitor, para o relatorio ficar igual em
% qualquer PC.
area = meca500_tela();
escala = min([1.25, (area(3) - 40)/tamanho(1), (area(4) - 100)/tamanho(2)]);
escala = max(escala, 0.4);
w = round(tamanho(1)*escala);  h = round(tamanho(2)*escala);
pos = [area(1) + (area(3) - w)/2, area(2) + max(10, (area(4) - h)/2 - 20), w, h];
f = figure('Name', nome, 'Color', 'w', 'Units', 'pixels', 'Position', pos, ...
    'PaperUnits', 'inches', 'PaperPositionMode', 'manual', ...
    'PaperPosition', [0 0 tamanho/100]);
end
