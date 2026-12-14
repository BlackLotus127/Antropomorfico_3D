function meca500_salvar_png(f, arquivo)
% MECA500_SALVAR_PNG  Grava a figura em PNG do jeito mais rapido disponivel.
% No MATLAB R2020a ou mais novo usa exportgraphics (bem mais rapido que
% print, principalmente no MATLAB Online); nas versoes antigas usa print.
% Nunca interrompe o programa: se falhar, so avisa.
try
    drawnow;
    if exist('exportgraphics', 'file')
        exportgraphics(f, arquivo, 'Resolution', 110);
    else
        print(f, arquivo, '-dpng', '-r110');
    end
catch erro
    warning('Nao consegui salvar %s: %s', arquivo, erro.message);
end
end
