% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : Exportar_04___Diagramas_Simulink_HD.m
% Objetivo   : Exporta em ALTA RESOLUÇÃO (300 DPI, sem menus do Simulink e
%              sem caixa azul de seleção) TODOS os 5 estágios do Simulink:
%                01) Tela Geral
%                02) Dentro do Módulo FV (quando presente no modelo)
%                03) Dentro do Microinversor (Conversor CC/CC)
%                04) Dentro do DSP
%                05) Dentro do Conversor A/D
%              Salva todas as imagens individuais + painel de conferência
%              na pasta 'Diagramas_Simulink_HD/'.
%              (NÃO apaga a variável 'out' do Workspace!)
% =========================================================================
clc; close all;

%% ========================================================================
%  1. CONFIGURAÇÃO — [ESCOLHA OS MODELOS A EXPORTAR]
%  ========================================================================
%  'MS'      -> Somente Malha Simples
%  'MD'      -> Somente Malha Dupla
%  'GMPPT'   -> Somente Malha Dupla + GMPPT (5 estágios completos!)
%  'MS_e_MD' -> Malha Simples + Malha Dupla
%  'TODOS'   -> MS + MD + MD com GMPPT (recomendado agora!)
modo_export  = 'TODOS';
gerar_painel = true;    % true = gera também um painel resumo por modelo

pasta_out = fullfile(pwd, 'Diagramas_Simulink_HD');
if ~exist(pasta_out, 'dir'), mkdir(pasta_out); end

switch upper(modo_export)
    case 'MS'
        modelos = { 'Boost_Modificado_VMC_LCD___Controlado_MS', '01_MS', 'Malha Simples (PID + Polo)' };
    case 'MD'
        modelos = { 'Boost_Modificado_VMC_LCD___Controlado_MD', '02_MD', 'Malha Dupla — PI(MI) + PI(ME)' };
    case 'GMPPT'
        modelos = { 'Boost_Modificado_VMC_LCD___Controlado_MD_e_GMPPT', '03_GMPPT', 'Malha Dupla + GMPPT (Segmental P&J v2)' };
    case 'MS_E_MD'
        modelos = { ...
            'Boost_Modificado_VMC_LCD___Controlado_MS', '01_MS', 'Malha Simples (PID + Polo)'; ...
            'Boost_Modificado_VMC_LCD___Controlado_MD', '02_MD', 'Malha Dupla — PI(MI) + PI(ME)' ...
        };
    otherwise
        modelos = { ...
            'Boost_Modificado_VMC_LCD___Controlado_MS',         '01_MS',    'Malha Simples (PID + Polo)'; ...
            'Boost_Modificado_VMC_LCD___Controlado_MD',         '02_MD',    'Malha Dupla — PI(MI) + PI(ME)'; ...
            'Boost_Modificado_VMC_LCD___Controlado_MD_e_GMPPT', '03_GMPPT', 'Malha Dupla + GMPPT (Segmental P&J v2)' ...
        };
end

fprintf('=========================================================================\n');
fprintf('  EXPORTAÇÃO AUTOMÁTICA EM 300 DPI DOS ESTÁGIOS DO SIMULINK\n');
fprintf('  Pasta de saída: %s\n', pasta_out);
fprintf('=========================================================================\n');

%% ========================================================================
%  2. EXPORTAÇÃO INDIVIDUAL DOS 5 ESTÁGIOS (300 DPI + AUTO-CROP LIMPO)
%  ========================================================================
for m = 1:size(modelos, 1)
    mdl    = modelos{m, 1};
    tag    = modelos{m, 2};
    rotulo = modelos{m, 3};

    fprintf('\n[%d/%d] Processando: %s (%s)...\n', m, size(modelos, 1), mdl, rotulo);
    if ~bdIsLoaded(mdl)
        load_system(mdl);
    end

    % --- ESTÁGIO 01: TELA GERAL ---
    arq_geral = fullfile(pasta_out, sprintf('%s_01___Tela_Geral.png', tag));
    exportar_sistema_hd(mdl, arq_geral);

    % Localiza dinamicamente os subsistemas de nível 1
    subs = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
    path_mod  = '';
    path_conv = '';
    path_dsp  = '';

    for k = 1:numel(subs)
        nome_k = upper(get_param(subs{k}, 'Name'));
        if contains(nome_k, 'MÓDULO') || contains(nome_k, 'MODULO') || ...
           contains(nome_k, 'HALF')   || contains(nome_k, 'CS6W')   || ...
           contains(nome_k, 'PV')     || contains(nome_k, 'FV')
            path_mod = subs{k};
        elseif contains(nome_k, 'CONVERSOR') || contains(nome_k, 'MICROINVERSOR') || ...
               contains(nome_k, 'BOOST')
            path_conv = subs{k};
        elseif strcmp(strtrim(nome_k), 'DSP') || contains(nome_k, 'DSP') || ...
               contains(nome_k, 'CONTROLE')
            path_dsp = subs{k};
        end
    end

    % --- ESTÁGIO 02: DENTRO DO MÓDULO FV (se existir no modelo) ---
    arq_mod = '';
    if ~isempty(path_mod)
        arq_mod = fullfile(pasta_out, sprintf('%s_02___Dentro_Modulo_FV.png', tag));
        exportar_sistema_hd(path_mod, arq_mod);
    else
        fprintf('  [INFO] Modelo sem subsistema Módulo FV (usa fonte de tensão controlada).\n');
    end

    % --- ESTÁGIO 03: DENTRO DO MICROINVERSOR (CONVERSOR CC/CC) ---
    arq_conv = '';
    if ~isempty(path_conv)
        arq_conv = fullfile(pasta_out, sprintf('%s_03___Dentro_Microinversor.png', tag));
        exportar_sistema_hd(path_conv, arq_conv);
    else
        warning('Subsistema CONVERSOR/MICROINVERSOR não encontrado em %s!', mdl);
    end

    % --- ESTÁGIO 04: DENTRO DO DSP ---
    arq_dsp = '';
    path_ad = '';
    if ~isempty(path_dsp)
        arq_dsp = fullfile(pasta_out, sprintf('%s_04___Dentro_DSP.png', tag));
        exportar_sistema_hd(path_dsp, arq_dsp);

        % Localiza automaticamente o Conversor A/D dentro do DSP (bloco com ZeroOrderHold)
        path_ad = encontrar_subsistema_AD(path_dsp);
    else
        warning('Subsistema DSP não encontrado em %s!', mdl);
    end

    % --- ESTÁGIO 05: DENTRO DO CONVERSOR A/D ---
    arq_ad = '';
    if ~isempty(path_ad)
        arq_ad = fullfile(pasta_out, sprintf('%s_05___Dentro_Conversor_AD.png', tag));
        exportar_sistema_hd(path_ad, arq_ad);
    else
        warning('Subsistema Conversor A/D (ZeroOrderHold) não encontrado dentro do DSP em %s!', mdl);
    end

    % --- PAINEL DE CONFERÊNCIA (4 estágios em MS/MD | 5 estágios no GMPPT) ---
    if gerar_painel
        if ~isempty(arq_mod)
            arq_painel = fullfile(pasta_out, sprintf('Painel_%s___5_Estagios.png', tag));
            montar_painel_5_estagios(rotulo, arq_geral, arq_mod, arq_conv, arq_dsp, arq_ad, arq_painel);
        else
            arq_painel = fullfile(pasta_out, sprintf('Painel_%s___4_Estagios.png', tag));
            montar_painel_4_estagios(rotulo, arq_geral, arq_conv, arq_dsp, arq_ad, arq_painel);
        end
    end
end

fprintf('\n=========================================================================\n');
fprintf('  [CONCLUÍDO!] Imagens HD (300 DPI) salvas em:\n');
fprintf('  %s\n', pasta_out);
fprintf('=========================================================================\n');

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function path_ad = encontrar_subsistema_AD(path_dsp)
    path_ad = '';
    subs_dsp = find_system(path_dsp, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'BlockType', 'SubSystem');
    for k = 1:numel(subs_dsp)
        if strcmp(subs_dsp{k}, path_dsp), continue; end
        zoh = find_system(subs_dsp{k}, 'LookUnderMasks', 'all', 'BlockType', 'ZeroOrderHold');
        if ~isempty(zoh)
            path_ad = subs_dsp{k};
            return;
        end
    end
    for k = 1:numel(subs_dsp)
        if strcmp(subs_dsp{k}, path_dsp), continue; end
        nm = upper(get_param(subs_dsp{k}, 'Name'));
        if contains(nm, 'A/D') || contains(nm, 'AD') || contains(nm, 'CONVERSOR')
            path_ad = subs_dsp{k};
            return;
        end
    end
end

function exportar_sistema_hd(sys_path, arq_png)
    % 'force' garante abrir o interior mesmo em subsistemas com máscara gráfica
    try
        open_system(sys_path, 'force');
    catch
        open_system(sys_path);
    end
    pause(0.35);

    % Remove qualquer seleção azul de blocos antes de exportar
    sel_blks = find_system(sys_path, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Selected', 'on');
    for i = 1:numel(sel_blks)
        if ~strcmp(sel_blks{i}, sys_path)
            try set_param(sel_blks{i}, 'Selected', 'off'); catch, end
        end
    end
    try set_param(sys_path, 'PaperOrientation', 'landscape'); catch, end
    try set_param(sys_path, 'PaperPositionMode', 'auto');     catch, end

    % Exportação vetorial nativa do Simulink em 300 DPI
    print(['-s', sys_path], '-dpng', '-r300', arq_png);

    % Auto-crop limpo das bordas brancas excessivas (mantém margem de 24 px)
    autocrop_png(arq_png, 24);
    [~, nm, ext] = fileparts(arq_png);
    fprintf('  [OK] %s%s\n', nm, ext);
end

function autocrop_png(arq_png, margem)
    img = imread(arq_png);
    if size(img, 3) == 3
        mask = any(img < 250, 3);
    else
        mask = img < 250;
    end
    [rows, cols] = find(mask);
    if isempty(rows), return; end
    r1 = max(1, min(rows) - margem);
    r2 = min(size(img, 1), max(rows) + margem);
    c1 = max(1, min(cols) - margem);
    c2 = min(size(img, 2), max(cols) + margem);
    imwrite(img(r1:r2, c1:c2, :), arq_png);
end

function montar_painel_4_estagios(titulo_esq, arq_geral, arq_conv, arq_dsp, arq_ad, arq_out)
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [50 50 1800 1050]);
    tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('Arquitetura no Simulink — %s', titulo_esq), ...
          'FontSize', 16, 'FontWeight', 'bold', 'Color', [0.08 0.14 0.24]);

    plotar_quadro(nexttile(tl, 1), arq_geral, '1. Tela Geral do Sistema');
    plotar_quadro(nexttile(tl, 2), arq_conv,  '2. Dentro do Microinversor (Conversor CC/CC)');
    plotar_quadro(nexttile(tl, 3), arq_dsp,   '3. Dentro do DSP');
    plotar_quadro(nexttile(tl, 4), arq_ad,    '4. Dentro do Conversor A/D');

    drawnow;
    try
        exportgraphics(fig, arq_out, 'Resolution', 300);
    catch
        print(fig, arq_out, '-dpng', '-r300');
    end
    close(fig);
    [~, nm, ext] = fileparts(arq_out);
    fprintf('  [OK] PAINEL 2x2 -> %s%s\n', nm, ext);
end

function montar_painel_5_estagios(titulo_esq, arq_geral, arq_mod, arq_conv, arq_dsp, arq_ad, arq_out)
    fig = figure('Visible', 'off', 'Color', 'w', 'Position', [40 40 2050 1120]);
    tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('Arquitetura Completa no Simulink — %s', titulo_esq), ...
          'FontSize', 16, 'FontWeight', 'bold', 'Color', [0.08 0.14 0.24]);

    plotar_quadro(nexttile(tl, 1), arq_geral, '1. Tela Geral do Sistema');
    plotar_quadro(nexttile(tl, 2), arq_mod,   '2. Dentro do Módulo FV (Half-Cell CS6W-550MS)');
    plotar_quadro(nexttile(tl, 3), arq_conv,  '3. Dentro do Microinversor (Conversor CC/CC)');
    plotar_quadro(nexttile(tl, 4), arq_dsp,   '4. Dentro do DSP (GMPPT + Malha Dupla)');
    plotar_quadro(nexttile(tl, 5), arq_ad,    '5. Dentro do Conversor A/D (50 kHz & 8 ms)');

    ax_vazio = nexttile(tl, 6);
    axis(ax_vazio, 'off');

    drawnow;
    try
        exportgraphics(fig, arq_out, 'Resolution', 300);
    catch
        print(fig, arq_out, '-dpng', '-r300');
    end
    close(fig);
    [~, nm, ext] = fileparts(arq_out);
    fprintf('  [OK] PAINEL 5 ESTÁGIOS -> %s%s\n', nm, ext);
end

function plotar_quadro(ax, arq_img, subt)
    if ~isempty(arq_img) && exist(arq_img, 'file')
        image(ax, imread(arq_img));
        axis(ax, 'image');
    else
        axis(ax, 'off');
    end
    title(ax, subt, 'FontSize', 11.5, 'FontWeight', 'bold', 'Color', [0.12 0.22 0.38]);
    set(ax, 'Box', 'on', 'XTick', [], 'YTick', [], 'LineWidth', 1.0, ...
        'XColor', [0.75 0.78 0.84], 'YColor', [0.75 0.78 0.84]);
end
