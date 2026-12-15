function meca500_escolher_pontos_registrar(fig, u, v)
% MECA500_ESCOLHER_PONTOS_REGISTRAR  Registra um clique (u, v em metros, no
% plano da tarefa 5) na janela de meca500_escolher_pontos. No segundo
% clique, desenha a reta e confere a trajetoria inteira.
estado = getappdata(fig, 'estado');
if size(estado.pontos, 1) >= 2
    % terceiro clique: recomeca a partir deste ponto
    for h = estado.graficos(:).'
        if ishghandle(h), delete(h); end
    end
    estado.pontos = zeros(0, 2);  estado.graficos = [];
end
estado.pontos(end+1, :) = [u v];
k = size(estado.pontos, 1);
h = plot(estado.ax, 1000*u, 1000*v, 'o', 'MarkerSize', 10, 'LineWidth', 2, ...
    'MarkerEdgeColor', [0.1 0.2 0.8], 'MarkerFaceColor', [0.6 0.7 1]);
t = text(estado.ax, 1000*u + 5, 1000*v + 5, sprintf('ponto %d', k), ...
    'FontWeight', 'bold', 'Color', [0.1 0.2 0.8]);
set([h t], 'PickableParts', 'none');   % um clique em cima do ponto continua valendo
estado.graficos = [estado.graficos, h, t];
estado.valida = false;
set(estado.bOk, 'Enable', 'off');
if k == 1
    set(estado.info, 'String', sprintf('Ponto 1: u = %.0f mm, v = %.0f mm.\n\nAgora clique no ponto 2.', ...
        1000*u, 1000*v));
else
    set(estado.info, 'String', 'Conferindo a reta...');  drawnow;
    p = estado.pontos;
    hl = plot(estado.ax, 1000*p(:,1), 1000*p(:,2), '-', 'LineWidth', 2.5, 'Color', [0.1 0.2 0.8]);
    set(hl, 'PickableParts', 'none');
    estado.graficos = [estado.graficos, hl];
    [ok, msg] = meca500_validar_reta(reshape(p.', 1, 4));
    estado.valida = ok;
    if ok
        set(hl, 'Color', [0.05 0.55 0.15]);
        set(estado.bOk, 'Enable', 'on');
        set(estado.info, 'String', sprintf('%s\n\nClique em "Confirmar esta reta" (ou clique de novo no plano para escolher outra).', msg));
    else
        set(hl, 'Color', [0.80 0.10 0.10]);
        set(estado.info, 'String', sprintf('%s\n\nEscolha outros pontos: clique de novo no plano.', msg));
    end
end
setappdata(fig, 'estado', estado);
end
