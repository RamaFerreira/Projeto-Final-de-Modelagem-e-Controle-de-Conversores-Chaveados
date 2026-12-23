% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia / Prof. Dr. Leonardo Limongi
% Script     : Exportar_Diagramas_FT2_HD.m
% Objetivo   : Exportar em alta definicao (450 DPI, recorte automatico e
%              realce nitido de linhas para LaTeX/Overleaf) os 3 estagios do
%              modelo Simulink da FT2 (GiL12d):
%                01 - Tela Geral
%                02 - Dentro do bloco "Analise de Bode (IL12/d)"
%                03 - Dentro do bloco "Conversor Boost Modificado VMC LCD"
% =========================================================================
clear; clc;

%% 1. CONFIGURACAO
pasta_base = fileparts(mfilename('fullpath'));
modelo     = 'Boost_Modificado_VMC_LCD___Modelagem_FT2';
arq_mdl    = fullfile(pasta_base, [modelo '.mdl']);
pasta_out  = fullfile(pasta_base, 'Figuras_FT2_iL12d', 'Diagramas_Simulink_HD');

dpi_export     = '-r450';   % Alta definicao na captura do Simulink
largura_max_px = 1600;      % Largura ideal p/ A4 no Overleaf (~260-300 DPI, sem timeout!)
margem_px      = 24;        % Margem branca limpa ao redor do diagrama
realcar_linhas = true;      % Escurece fios/setas cinza claro para impressao/PDF

if ~exist(arq_mdl, 'file')
    error('Arquivo nao encontrado: %s', arq_mdl);
end
if ~exist(pasta_out, 'dir')
    mkdir(pasta_out);
end

%% 2. CARREGA MODELO E LOCALIZA SUBSISTEMAS AUTOMATICAMENTE
fprintf('Carregando modelo: %s ...\n', modelo);
estava_carregado = bdIsLoaded(modelo);
if ~estava_carregado
    load_system(arq_mdl);
end

% Busca segura de subsistemas no nivel raiz (imune a quebra de linha e '/')
subs = find_system(modelo, 'SearchDepth', 1, 'BlockType', 'SubSystem');

blk_bode = localizar_sub(subs, {'Bode', 'IL12'});
blk_conv = localizar_sub(subs, {'Conversor', 'Boost'});

alvos = {
    modelo,   'FT2_01___Tela_Geral.png',                       '01 - Tela Geral (FT2)';
    blk_bode, 'FT2_02___Analise_de_Bode_iL12d.png',            '02 - Dentro de Analise de Bode (IL12/d)';
    blk_conv, 'FT2_03___Conversor_Boost_Modificado_VMC_LCD.png','03 - Dentro de Conversor Boost Modificado VMC LCD'
};

%% 3. EXPORTACAO EM ALTA DEFINICAO + RECORTE + REALCE
fprintf('\nExportando 3 diagramas HD da FT2...\n');
for k = 1:size(alvos, 1)
    caminho = alvos{k, 1};
    nomeArq = alvos{k, 2};
    desc    = alvos{k, 3};

    if isempty(caminho)
        warning('Subsistema nao localizado para: %s', desc);
        continue;
    end

    arq_png = fullfile(pasta_out, nomeArq);
    try
        open_system(caminho, 'force');
        set_param(caminho, 'ZoomFactor', 'FitSystem');
        drawnow;
        print(['-s', caminho], '-dpng', dpi_export, arq_png);

        % Pos-processamento: recorte de bordas + realce de fios + limite p/ Overleaf
        pos_processar_png(arq_png, margem_px, realcar_linhas, largura_max_px);

        info = imfinfo(arq_png);
        fprintf('  [OK] %-48s -> %s (%dx%d px)\n', desc, nomeArq, info.Width, info.Height);
    catch ME
        warning('Falha ao exportar %s: %s', desc, ME.message);
    end
end

if ~estava_carregado
    close_system(modelo, 0);
end

fprintf('\n=========================================================================\n');
fprintf('  [CONCLUIDO] Diagramas FT2 salvos em:\n  %s\n', pasta_out);
fprintf('=========================================================================\n');

%% ==================== FUNCOES AUXILIARES ================================
function alvo = localizar_sub(lista, palavras)
    alvo = '';
    for i = 1:numel(lista)
        txt = lower(strrep(lista{i}, newline, ' '));
        ok  = true;
        for j = 1:numel(palavras)
            if ~contains(txt, lower(palavras{j}))
                ok = false; break;
            end
        end
        if ok
            alvo = lista{i};
            return;
        end
    end
    % Fallback: tenta pela primeira palavra-chave
    for i = 1:numel(lista)
        txt = lower(strrep(lista{i}, newline, ' '));
        if contains(txt, lower(palavras{1}))
            alvo = lista{i};
            return;
        end
    end
end

function pos_processar_png(arq_png, margem_px, realcar_linhas, largura_max_px)
    I = imread(arq_png);
    if size(I, 3) == 1
        I = cat(3, I, I, I);
    end

    % 1) Recorta margens brancas excessivas
    mask = any(I < 250, 3);
    linhas  = find(any(mask, 2));
    colunas = find(any(mask, 1));
    if ~isempty(linhas) && ~isempty(colunas)
        r1 = max(1, linhas(1) - margem_px);
        r2 = min(size(I, 1), linhas(end) + margem_px);
        c1 = max(1, colunas(1) - margem_px);
        c2 = min(size(I, 2), colunas(end) + margem_px);
        I = I(r1:r2, c1:c2, :);
    end

    % 2) Realca fios/setas/simbolos cinza claro mantendo cores intactas
    if realcar_linhas
        Id = double(I);
        cmax = max(Id, [], 3);
        cmin = min(Id, [], 3);
        sat  = cmax - cmin;                    % Baixa saturacao = tons neutros/cinzas
        lum  = 0.299*Id(:,:,1) + 0.587*Id(:,:,2) + 0.114*Id(:,:,3);
        cinza_fio = (sat < 22) & (lum > 15) & (lum < 215);
        % Escurece linhas cinza para preto nitido preservando anti-aliasing suave
        fator = ones(size(lum));
        fator(cinza_fio) = max(0.0, (lum(cinza_fio) - 135) / 80);
        for ch = 1:3
            plano = Id(:,:,ch);
            plano(cinza_fio) = plano(cinza_fio) .* fator(cinza_fio);
            Id(:,:,ch) = plano;
        end
        I = uint8(min(max(Id, 0), 255));
    end

    % 3) Redimensiona suavemente se exceder largura_max_px (ideal p/ Overleaf)
    if (largura_max_px > 0) && (size(I, 2) > largura_max_px)
        escala = largura_max_px / size(I, 2);
        if exist('imresize', 'file')
            I = imresize(I, escala, 'bicubic');
        end
    end

    imwrite(I, arq_png, 'png');
end
