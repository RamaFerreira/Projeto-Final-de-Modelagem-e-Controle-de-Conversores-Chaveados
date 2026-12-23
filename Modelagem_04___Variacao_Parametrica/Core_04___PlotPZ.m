function fig = Core_04___PlotPZ(Tabela_Rank, nome_janela, varargin)
% =========================================================================
% CORE_04___PLOTPZ - Plota Polos e Zeros SEPARADOS em 2 quadrantes de
%                    DIMENSÕES IDÊNTICAS, sem título geral na imagem, com
%                    gradiente Vermelho Intenso (Pior #1) -> Azul Escuro (Melhor).
%                    Renderização VETORIZADA (scatter) para colorir até
%                    15.625+ combinações em menos de 1 segundo!
% =========================================================================
% Entradas:
%   Tabela_Rank : Tabela ordenada por Core_03___PZpior (linha 1 = Pior Caso)
%   nome_janela : Nome da janela da figura no MATLAB (não aparece na imagem)
%
% Opções nomeadas (Name-Value):
%   'TopN'      : Quantos piores casos destacar em cores (padrão: todos)
%   'Nominal'   : Struct com campos (P, Z) do ponto nominal para marcar
%   'SalvarPNG' : Caminho completo do arquivo .png para exportar (opcional)
% =========================================================================

    p = inputParser;
    addParameter(p, 'TopN', height(Tabela_Rank), @isnumeric);
    addParameter(p, 'Nominal', [], @(x) isempty(x) || isstruct(x));
    addParameter(p, 'SalvarPNG', '', @ischar);
    addParameter(p, 'Subtitulo', '', @ischar); % Mantido por compatibilidade
    parse(p, varargin{:});

    total_casos = height(Tabela_Rank);
    TopN        = min(max(1, round(p.Results.TopN)), total_casos);
    nom         = p.Results.Nominal;
    arq_png     = p.Results.SalvarPNG;

    nomes     = Tabela_Rank.Properties.VariableNames;
    col_polos = nomes(startsWith(nomes, 'Polo_'));
    col_zeros = nomes(startsWith(nomes, 'Zero_'));

    % Colormap garantido: Vermelho Intenso (#1) -> Azul Escuro (#TopN)
    cmap_full = flipud(jet(256));
    if TopN == 1
        cmap = [0.80 0.00 0.00];
    else
        idx_c = round(linspace(1, 256, TopN));
        cmap  = cmap_full(idx_c, :);
    end

    fig = figure('Name', nome_janela, 'Color', 'w', 'Position', [70 90 1320 560]);

    % Posições EXATAMENTE IGUAIS para o quadrante da esquerda e o da direita!
    pos_esq = [0.065, 0.130, 0.355, 0.780];
    pos_dir = [0.485, 0.130, 0.355, 0.780];
    pos_cb  = [0.865, 0.130, 0.017, 0.780];

    % =====================================================================
    % QUADRANTE ESQUERDO: POLOS (SEMIPLANO ESQUERDO — LHP)
    % =====================================================================
    ax1 = axes('Parent', fig, 'Position', pos_esq); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');

    P_mat = nan(total_casos, length(col_polos));
    for j = 1:length(col_polos), P_mat(:, j) = Tabela_Rank.(col_polos{j}); end
    all_p  = P_mat(~isnan(P_mat));
    xmin_p = min(real(all_p));
    xmax_p = max(0, max(real(all_p)));
    span_x = max(15, xmax_p - xmin_p);
    xL_p   = xmin_p - 0.14*span_x;
    xR_p   = xmax_p + 0.14*span_x;
    yLim_p = 1.14 * max(abs(imag(all_p)));

    % Faixa avermelhada suave no Semiplano Direito (sigma > 0 — região instável)
    if xR_p > 0
        patch(ax1, [0 xR_p xR_p 0], [-yLim_p -yLim_p yLim_p yLim_p], [1 0.93 0.93], ...
              'EdgeColor', 'none', 'HandleVisibility', 'off');
    end

    xline(ax1, 0, '--k', 'LineWidth', 1.3, 'HandleVisibility', 'off');
    yline(ax1, 0, ':',   'Color', [0.5 0.5 0.5], 'LineWidth', 0.9, 'HandleVisibility', 'off');

    % Demais casos (se TopN < total_casos) em cinza claro
    if TopN < total_casos
        P_bg = P_mat(TopN+1:end, :);
        P_bg = P_bg(~isnan(P_bg));
        scatter(ax1, real(P_bg), imag(P_bg), 18, [0.82 0.82 0.82], 'x', ...
                'LineWidth', 0.8, 'HandleVisibility', 'off');
    end

    % Vetorizado: plota do MELHOR (#TopN) para o PIOR (#1) para o vermelho ficar no topo!
    ord_rev = (TopN:-1:1).';
    P_top   = P_mat(ord_rev, :);
    C_rep   = repmat(cmap(ord_rev, :), length(col_polos), 1);
    P_vec   = P_top(:);
    mask_p  = ~isnan(P_vec);
    scatter(ax1, real(P_vec(mask_p)), imag(P_vec(mask_p)), 24, C_rep(mask_p, :), 'x', ...
            'LineWidth', 1.1, 'HandleVisibility', 'off');

    h_leg1 = []; txt_leg1 = {};
    if TopN < total_casos
        h_bg1 = plot(ax1, NaN, NaN, 'x', 'Color', [0.75 0.75 0.75], 'MarkerSize', 7, 'LineWidth', 1.2);
        h_leg1(end+1) = h_bg1; txt_leg1{end+1} = 'Demais casos';
    end
    if ~isempty(nom) && isfield(nom, 'P')
        h_nom = plot(ax1, real(nom.P), imag(nom.P), 'ks', 'MarkerSize', 10, ...
                     'LineWidth', 2.0, 'MarkerFaceColor', 'none');
        h_leg1(end+1) = h_nom; txt_leg1{end+1} = 'Nominal';
    end
    p_pior = P_mat(1, :);
    p_pior = p_pior(~isnan(p_pior));
    h_pior = plot(ax1, real(p_pior), imag(p_pior), 'p', 'MarkerSize', 13, ...
                  'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.85 0 0], 'LineWidth', 1.2);
    h_leg1(end+1) = h_pior; txt_leg1{end+1} = 'Pior Caso (#1)';

    xlim(ax1, [xL_p, xR_p]);
    ylim(ax1, [-yLim_p, yLim_p]);

    title(ax1, 'Migração dos POLOS (Semiplano Esquerdo — LHP)', 'FontSize', 11.5, 'FontWeight', 'bold');
    xlabel(ax1, 'Parte Real \sigma (rad/s)', 'FontSize', 10.5);
    ylabel(ax1, 'Parte Imaginária j\omega (rad/s)', 'FontSize', 10.5);
    legend(ax1, h_leg1, txt_leg1, 'Location', 'southwest', 'FontSize', 9.5);

    % =====================================================================
    % QUADRANTE DIREITO: ZEROS (SPE OU CRUZAMENTO SPE -> SPD / RHPZ)
    % =====================================================================
    ax2 = axes('Parent', fig, 'Position', pos_dir); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');

    Z_mat = nan(total_casos, length(col_zeros));
    for j = 1:length(col_zeros), Z_mat(:, j) = Tabela_Rank.(col_zeros{j}); end
    all_z = Z_mat(~isnan(Z_mat));

    tem_rhp = false;
    tem_zero_remoto = false;
    z_remoto_max = NaN;
    if ~isempty(all_z)
        tem_rhp = any(real(all_z) > 1e-2);
        % Se houver zeros reais muito distantes no SPE (ex.: z < -10 krad/s em Gvpvd),
        % calcula o zoom nos zeros dominantes para não esmagar a nuvem perto de jw!
        mask_remoto = (real(all_z) < -1e4) & (abs(imag(all_z)) < 1);
        z_dom = all_z(~mask_remoto);
        if any(mask_remoto) && ~isempty(z_dom)
            tem_zero_remoto = true;
            z_remoto_max = max(real(all_z(mask_remoto)));
            z_escala = z_dom;
        else
            z_escala = all_z;
        end

        xmin_z = min(0, min(real(z_escala)));
        xmax_z = max(0, max(real(z_escala)));
        if ~tem_rhp && abs(xmax_z - xmin_z) < 1e-2
            xL = -200;
            xR =  200;
        else
            span_z = max(200, xmax_z - xmin_z);
            xL = xmin_z - 0.14*span_z;
            xR = xmax_z + 0.18*span_z;
        end
        ymax_z = max(1000, max(abs(imag(z_escala))));
        yLimZ  = 1.14 * ymax_z;
        if xR > 0
            patch(ax2, [0 xR xR 0], [-yLimZ -yLimZ yLimZ yLimZ], [1 0.94 0.94], ...
                  'EdgeColor', 'none', 'HandleVisibility', 'off');
        end
    end

    xline(ax2, 0, '--k', 'LineWidth', 1.3, 'HandleVisibility', 'off');
    yline(ax2, 0, ':',   'Color', [0.5 0.5 0.5], 'LineWidth', 0.9, 'HandleVisibility', 'off');

    if TopN < total_casos
        Z_bg = Z_mat(TopN+1:end, :);
        Z_bg = Z_bg(~isnan(Z_bg));
        scatter(ax2, real(Z_bg), imag(Z_bg), 16, [0.82 0.82 0.82], 'o', ...
                'filled', 'MarkerEdgeColor', 'none', 'HandleVisibility', 'off');
    end

    % Vetorizado: plota do MELHOR (#TopN) para o PIOR (#1)
    Z_top  = Z_mat(ord_rev, :);
    CZ_rep = repmat(cmap(ord_rev, :), length(col_zeros), 1);
    Z_vec  = Z_top(:);
    mask_z = ~isnan(Z_vec);
    if tem_zero_remoto
        mask_z = mask_z & ~((real(Z_vec) < -1e4) & (abs(imag(Z_vec)) < 1));
    end
    scatter(ax2, real(Z_vec(mask_z)), imag(Z_vec(mask_z)), 20, CZ_rep(mask_z, :), 'o', ...
            'filled', 'MarkerEdgeColor', 'none', 'HandleVisibility', 'off');

    h_leg2 = []; txt_leg2 = {};
    if TopN < total_casos
        h_bg2 = plot(ax2, NaN, NaN, 'o', 'Color', [0.75 0.75 0.75], 'MarkerFaceColor', [0.80 0.80 0.80], 'MarkerSize', 6);
        h_leg2(end+1) = h_bg2; txt_leg2{end+1} = 'Demais casos';
    end
    if ~isempty(nom) && isfield(nom, 'Z') && ~isempty(nom.Z)
        h_nom2 = plot(ax2, real(nom.Z), imag(nom.Z), 'ks', 'MarkerSize', 10, ...
                      'LineWidth', 2.0, 'MarkerFaceColor', 'none');
        h_leg2(end+1) = h_nom2; txt_leg2{end+1} = 'Nominal';
    end
    z_pior = Z_mat(1, :);
    z_pior = z_pior(~isnan(z_pior));
    if ~isempty(z_pior)
        h_pior2 = plot(ax2, real(z_pior), imag(z_pior), 'p', 'MarkerSize', 13, ...
                       'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.85 0 0], 'LineWidth', 1.2);
        h_leg2(end+1) = h_pior2; txt_leg2{end+1} = 'Pior Caso (#1)';
    end

    if ~isempty(all_z)
        xlim(ax2, [xL, xR]);
        ylim(ax2, [-yLimZ, yLimZ]);
        if tem_zero_remoto
            text(ax2, xL + 0.03*(xR - xL), -0.92*yLimZ, ...
                 sprintf('Obs.: zero real LHP nao-dominante em \\sigma \\leq %.0f krad/s (fora de escala)', z_remoto_max/1e3), ...
                 'FontSize', 8.5, 'Color', [0.30 0.30 0.30], 'BackgroundColor', [1 1 1 0.85]);
        end
    end

    if tem_rhp
        title(ax2, 'Migração dos ZEROS (Cruzamento SPE \rightarrow SPD / RHPZ)', 'FontSize', 11.5, 'FontWeight', 'bold');
    elseif ~isempty(all_z) && all(abs(real(all_z)) < 1e-2)
        title(ax2, 'Migração dos ZEROS (Eixo Imaginário j\omega — Notch)', 'FontSize', 11.5, 'FontWeight', 'bold');
    else
        title(ax2, 'Migração dos ZEROS (Semiplano Esquerdo — LHP)', 'FontSize', 11.5, 'FontWeight', 'bold');
    end
    xlabel(ax2, 'Parte Real \sigma (rad/s)', 'FontSize', 10.5);
    ylabel(ax2, 'Parte Imaginária j\omega (rad/s)', 'FontSize', 10.5);
    if ~isempty(h_leg2)
        legend(ax2, h_leg2, txt_leg2, 'Location', 'northwest', 'FontSize', 9.5);
    end

    % Colorbar independente à direita (mantém ax1 e ax2 com larguras 100% iguais!)
    if TopN > 1
        colormap(ax1, cmap_full);
        colormap(ax2, cmap_full);
        cb = colorbar(ax2, 'Position', pos_cb);
        cb.Ticks          = [0, 0.5, 1];
        cb.TickLabels     = {'Pior (#1)', 'Interm.', sprintf('Melhor (#%d)', TopN)};
        cb.Label.String   = 'Ranking (Vermelho = Pior | Azul = Melhor)';
        cb.Label.FontSize = 10;
        cb.FontWeight     = 'bold';
        cb.Direction      = 'reverse';
        set(ax2, 'Position', pos_dir);
    end

    if ~isempty(arq_png)
        [pasta, ~, ~] = fileparts(arq_png);
        if ~isempty(pasta) && ~exist(pasta, 'dir'), mkdir(pasta); end
        exportgraphics(fig, arq_png, 'Resolution', 300);
        fprintf('  [OK] Figura salva em: %s\n', arq_png);
    end
end
