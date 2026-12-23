% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : VP_01___Simultanea_Todos_Parametros.m
% =========================================================================
% O QUE ESTE CÓDIGO FAZ (EXECUÇÃO ÚNICA PARA Gvpvd E GiL12d):
%   1) Varia simultaneamente os passivos (±10%) e o ponto de operação FV
%      (r_pv e D na janela MPPT do NEP BDM-2000) em 100% CCM;
%   2) Calcula e ranqueia AMBAS as FTs (Gvpvd e GiL12d) seguindo a hierarquia:
%        1º -> Presença de RHPZ (Re(z) > 0, quando existir na FT)
%        2º -> Polos mais próximos do eixo imaginário jw (menor |Re(p)|)
%        3º -> Mais afastados do eixo real (maior |Im(p)| -> menor zeta)
%   3) Gera APENAS 2 figuras unificadas em 300 DPI:
%        Fig. 1 -> Polos (Esq.) e Zeros (Dir.) com Gvpvd em cima e GiL12d em baixo
%        Fig. 2 -> Diagramas de Bode lado a lado (Gvpvd à esquerda | GiL12d à direita)
%   4) Exporta 'Planta_Solar_Nominal_e_Pior_Caso.mat' para a Etapa de Controle.
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE PREENCHIMENTO — [PREENCHER AQUI]
%  ========================================================================
%  COMO ESCOLHER A QUANTIDADE DE PONTOS (N_...):
%    N = 1 -> Mantém o parâmetro FIXO no valor nominal
%    N = 3 -> Testa [Mínimo, Nominal, Máximo]
%    N = 5 -> Divide a faixa em 5 pontos igualmente espaçados (5^6 = 15.625)
%  ------------------------------------------------------------------------

Vo_nom  = 400.0;        % Barramento CC regulado pelo inversor [V]
R_load  = 0.10;         % Resistência de desacoplamento do barramento [Ohm]
fs      = 50e3;         % Frequência de chaveamento [Hz]

% --- 1.1 Componentes Passivos com Tolerância (±tol% do Nominal) ---
%                       Nominal      Tol.(%)    Qtd. Pontos
L12_nom = 680e-6;       tol_L12 = 10;   N_L12 = 5;  % [H] L1 = L2 (±10%: 612 → 748 µH)
L3_nom  = 4.7e-3;       tol_L3  = 10;   N_L3  = 5;  % [H] L3      (±10%: 4,23 → 5,17 mH)
C1_nom  = 4.7e-6;       tol_C1  = 10;   N_C1  = 5;  % [F] C1      (±10%: 4,23 → 5,17 µF)
CPV_nom = 470e-6;       tol_CPV = 10;   N_CPV = 5;  % [F] C_PV    (±10%: 423 → 517 µF)

% --- 1.2 Condições de Operação FV (Faixa Livre em 100% CCM) ---
%                       Nominal        Mínimo   Máximo   Qtd. Pontos
rpv_nom = 41.7/13.2;    rpv_min = 2.50; rpv_max = 6.32;  N_rpv = 5;  % [Ohm] r_pv (~50% a ~125% STC)
D_nom   = 0.824825;     D_min   = 0.779; D_max  = 0.900; N_D   = 5;  % Janela MPPT NEP BDM-2000 (22–55 V)

% --- 1.3 Configurações de Gráfico e Salvamento ---
somente_CCM   = true;   % true = garante análise 100% em Modo de Condução Contínua (CCM)
TopN_destaque = Inf;    % Inf = colore TODA a nuvem em degradê (vetorizado via scatter)
salvarPNG     = true;   % true = salva as 2 figuras em 300 DPI (Figuras_VP/)
salvarMAT     = true;   % true = salva arquivo .mat unificado para a Etapa de Controle

%% ========================================================================
%  2. CRIAÇÃO DOS VETORES E RESUMO DA VARREDURA
%  ========================================================================
L12_vec = vetor_tol(L12_nom, tol_L12, N_L12);
L3_vec  = vetor_tol(L3_nom,  tol_L3,  N_L3);
C1_vec  = vetor_tol(C1_nom,  tol_C1,  N_C1);
CPV_vec = vetor_tol(CPV_nom, tol_CPV, N_CPV);
rpv_vec = vetor_faixa(rpv_min, rpv_max, rpv_nom, N_rpv);
D_vec   = vetor_faixa(D_min,   D_max,   D_nom,   N_D);

total_comb = numel(L12_vec)*numel(L3_vec)*numel(C1_vec)* ...
             numel(CPV_vec)*numel(rpv_vec)*numel(D_vec);

fprintf('=========================================================================\n');
fprintf('  VARIAÇÃO PARAMÉTRICA SIMULTÂNEA (MODELO SOLAR) — Gvpvd & GiL12d\n');
fprintf('  Total de combinações avaliadas: %d\n', total_comb);
fprintf('=========================================================================\n');
fprintf('  L12=L1=L2 : %d pts [%.0f -> %.0f uH] (±%g%%)\n', numel(L12_vec), L12_vec(1)*1e6, L12_vec(end)*1e6, tol_L12);
fprintf('  L3        : %d pts [%.2f -> %.2f mH] (±%g%%)\n', numel(L3_vec),  L3_vec(1)*1e3,  L3_vec(end)*1e3,  tol_L3);
fprintf('  C1        : %d pts [%.2f -> %.2f uF] (±%g%%)\n', numel(C1_vec),  C1_vec(1)*1e6,  C1_vec(end)*1e6,  tol_C1);
fprintf('  C_PV      : %d pts [%.0f -> %.0f uF] (±%g%%)\n', numel(CPV_vec), CPV_vec(1)*1e6, CPV_vec(end)*1e6, tol_CPV);
fprintf('  r_pv      : %d pts [%.2f -> %.2f Ohm]\n',        numel(rpv_vec), rpv_vec(1),     rpv_vec(end));
fprintf('  D (MPPT)  : %d pts [%.3f -> %.3f] (Vpv ~ %.1f -> %.1f V)\n', ...
        numel(D_vec), D_vec(1), D_vec(end), ...
        Vo_nom*(1-D_vec(end))/(1+D_vec(end)^2), Vo_nom*(1-D_vec(1))/(1+D_vec(1)^2));
fprintf('=========================================================================\n');

%% ========================================================================
%  3. SIMULAÇÃO UNIFICADA DA NUVEM (Gvpvd + GiL12d), FILTRO CCM E RANKING
%  ========================================================================
% Plantas Nominais de referência (STC: Vpv = 41,7 V | r_pv = 3,159 Ohm | D = 0,8248)
[Gvpvd_nom,  nom_vpv.P,  nom_vpv.Z,  X_nom, ~] = calc_ft_solar( ...
    L12_nom, L3_nom, C1_nom, CPV_nom, rpv_nom, D_nom, Vo_nom, R_load, fs, 'Gvpvd');
[GiL12d_nom, nom_iL12.P, nom_iL12.Z, ~,     ~] = calc_ft_solar( ...
    L12_nom, L3_nom, C1_nom, CPV_nom, rpv_nom, D_nom, Vo_nom, R_load, fs, 'GiL12d');

Nom.L12 = L12_nom; Nom.L3 = L3_nom; Nom.C1 = C1_nom; Nom.CPV = CPV_nom;
Nom.rpv = rpv_nom; Nom.D1 = D_nom;  Nom.Vpv = X_nom(4);
Nom.Pg  = X_nom(4)^2 / rpv_nom;
Nom.P   = nom_vpv.P; Nom.Z_Gvpvd = nom_vpv.Z; Nom.Z_GiL12d = nom_iL12.Z;

% Varredura simultânea rápida (reutiliza A_sys, B_d e polos para ambas as FTs!)
tic;
[Tab_Gvpvd, Tab_GiL12d] = varrer_pz_solar_ambas( ...
    L12_vec, L3_vec, C1_vec, CPV_vec, rpv_vec, D_vec, Vo_nom, R_load, fs);
fprintf('  [OK] Varredura concluida em %.2f s.\n', toc);

% Checagem / filtro de Modo de Condução Contínua (CCM)
n_ccm = sum(Tab_Gvpvd.CCM_ok);
if somente_CCM
    if n_ccm < height(Tab_Gvpvd)
        warning('VP_01:DCMDetectado', ...
                'Atenção: %d/%d pontos entraram em DCM e foram removidos (mantidos %d em CCM).', ...
                height(Tab_Gvpvd)-n_ccm, height(Tab_Gvpvd), n_ccm);
        Tab_Gvpvd  = Tab_Gvpvd(Tab_Gvpvd.CCM_ok, :);
        Tab_GiL12d = Tab_GiL12d(Tab_GiL12d.CCM_ok, :);
    else
        fprintf('  [OK] 100%% das %d combinações operam em CCM (ambos L12 e L3)!\n', n_ccm);
    end
end

% Ranqueamento independente via Core_03___PZpior para cada FT
Rank_Gvpvd  = Core_03___PZpior(Tab_Gvpvd);
Rank_GiL12d = Core_03___PZpior(Tab_GiL12d);

% Extrai o ÚNICO PIOR CASO CCM (#1) de cada FT
Pior_Gvpvd  = Rank_Gvpvd(1, :);
Pior_GiL12d = Rank_GiL12d(1, :);

[Gvpvd_pior,  pior_vpv_P,  pior_vpv_Z,  ~, ~] = calc_ft_solar( ...
    Pior_Gvpvd.L12,  Pior_Gvpvd.L3,  Pior_Gvpvd.C1,  Pior_Gvpvd.CPV,  Pior_Gvpvd.rpv,  Pior_Gvpvd.D1,  Vo_nom, R_load, fs, 'Gvpvd');
[GiL12d_pior, pior_iL12_P, pior_iL12_Z, ~, ~] = calc_ft_solar( ...
    Pior_GiL12d.L12, Pior_GiL12d.L3, Pior_GiL12d.C1, Pior_GiL12d.CPV, Pior_GiL12d.rpv, Pior_GiL12d.D1, Vo_nom, R_load, fs, 'GiL12d');

% Resumos completos no Command Window
imprimir_resumo_solar(Rank_Gvpvd,  Nom, nom_vpv.Z,  pior_vpv_P,  pior_vpv_Z,  'Gvpvd (FT1 — Malha Externa)');
imprimir_resumo_solar(Rank_GiL12d, Nom, nom_iL12.Z, pior_iL12_P, pior_iL12_Z, 'GiL12d (FT2 — Malha Interna)');

%% ========================================================================
%  4. FIGURA 1 DE 2: POLOS E ZEROS COMBINADOS (Gvpvd EM CIMA | GiL12d EM BAIXO)
%  ========================================================================
n_dest = min(TopN_destaque, height(Rank_Gvpvd));
fig1 = figure('Name', 'Polos e Zeros — Gvpvd (Topo) e GiL12d (Base)', ...
              'Color', 'w', 'Position', [50 30 1380 860]);

% Posições simétricas 2x2 + colorbar única à direita
pos_r1_esq = [0.065, 0.545, 0.355, 0.385];   % Gvpvd  — Polos
pos_r1_dir = [0.485, 0.545, 0.355, 0.385];   % Gvpvd  — Zeros
pos_r2_esq = [0.065, 0.080, 0.355, 0.385];   % GiL12d — Polos
pos_r2_dir = [0.485, 0.080, 0.355, 0.385];   % GiL12d — Zeros
pos_cb     = [0.870, 0.080, 0.017, 0.850];   % Colorbar compartilhada

cmap_full = flipud(jet(256));

% Linha Superior: Gvpvd(s)
ax_p1 = plotar_quadrante_pz(fig1, pos_r1_esq, Rank_Gvpvd,  'polos', n_dest, nom_vpv,  cmap_full, ...
    'G_{v_{PV}d}(s) — Migração dos POLOS (SPE / LHP)', false);
ax_z1 = plotar_quadrante_pz(fig1, pos_r1_dir, Rank_Gvpvd,  'zeros', n_dest, nom_vpv,  cmap_full, ...
    'G_{v_{PV}d}(s) — Migração dos ZEROS (SPE \rightarrow SPD / RHPZ)', false);

% Linha Inferior: GiL12d(s)
ax_p2 = plotar_quadrante_pz(fig1, pos_r2_esq, Rank_GiL12d, 'polos', n_dest, nom_iL12, cmap_full, ...
    'G_{i_{L12}d}(s) — Migração dos POLOS (SPE / LHP)', true);
ax_z2 = plotar_quadrante_pz(fig1, pos_r2_dir, Rank_GiL12d, 'zeros', n_dest, nom_iL12, cmap_full, ...
    'G_{i_{L12}d}(s) — Migração dos ZEROS (SPE / LHP — Fase Mínima)', true);

% Colorbar compartilhada à direita
colormap(ax_p1, cmap_full); colormap(ax_z1, cmap_full);
colormap(ax_p2, cmap_full); colormap(ax_z2, cmap_full);
cb = colorbar(ax_z2, 'Position', pos_cb);
cb.Ticks          = [0, 0.5, 1];
cb.TickLabels     = {'Pior (#1)', 'Interm.', sprintf('Melhor (#%d)', n_dest)};
cb.Label.String   = 'Ranking CCM (Vermelho = Pior | Azul = Melhor)';
cb.Label.FontSize = 10.5;
cb.FontWeight     = 'bold';
cb.Direction      = 'reverse';
set(ax_z2, 'Position', pos_r2_dir);

if salvarPNG
    arq1 = fullfile(pwd, 'Figuras_VP', 'VP_01_Fig1_Polos_Zeros_Gvpvd_e_GiL12d.png');
    [pasta, ~, ~] = fileparts(arq1);
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, arq1, 'Resolution', 300);
    fprintf('  [OK] Figura 1 (Polos e Zeros) salva em: %s\n', arq1);
end

%% ========================================================================
%  5. FIGURA 2 DE 2: BODE LADO A LADO (Gvpvd À ESQUERDA | GiL12d À DIREITA)
%  ========================================================================
f_hz = logspace(1, 4.5, 2500);
w    = 2*pi*f_hz;

% Bode Gvpvd (ganho CC negativo -> fase ancorada em +180°)
[m1_nom,  p1_nom]  = bode(Gvpvd_nom,  w); m1_nom  = 20*log10(squeeze(m1_nom));  p1_nom  = squeeze(p1_nom);
[m1_pior, p1_pior] = bode(Gvpvd_pior, w); m1_pior = 20*log10(squeeze(m1_pior)); p1_pior = squeeze(p1_pior);
p1_nom  = p1_nom  - 360*round((p1_nom(1)  - 180)/360);
p1_pior = p1_pior - 360*round((p1_pior(1) - 180)/360);

% Bode GiL12d (ganho CC positivo -> fase ancorada em 0°)
[m2_nom,  p2_nom]  = bode(GiL12d_nom,  w); m2_nom  = 20*log10(squeeze(m2_nom));  p2_nom  = squeeze(p2_nom);
[m2_pior, p2_pior] = bode(GiL12d_pior, w); m2_pior = 20*log10(squeeze(m2_pior)); p2_pior = squeeze(p2_pior);
p2_nom  = p2_nom  - 360*round(p2_nom(1)/360);
p2_pior = p2_pior - 360*round(p2_pior(1)/360);

fig2 = figure('Name', 'Bode Comparativo — Gvpvd (Esq.) vs GiL12d (Dir.)', ...
              'Color', 'w', 'Position', [50 60 1380 700]);

% --- COLUNA ESQUERDA: Gvpvd(s) ---
ax_b1 = subplot(2, 2, 1); hold(ax_b1, 'on'); grid(ax_b1, 'on'); box(ax_b1, 'on');
semilogx(ax_b1, f_hz, m1_nom,  'k-', 'LineWidth', 2.0);
semilogx(ax_b1, f_hz, m1_pior, 'r-', 'LineWidth', 1.8);
yline(ax_b1, 0, '--k', 'LineWidth', 0.9, 'HandleVisibility', 'off');
title(ax_b1, 'G_{v_{PV}d}(s) — Diagrama de Bode (FTMA)', 'FontSize', 11.5, 'FontWeight', 'bold');
ylabel(ax_b1, 'Magnitude (dB)', 'FontSize', 10.5);
legend(ax_b1, ...
       sprintf('Caso Nominal (D = %.3f | r_{pv} = %.2f \\Omega)', D_nom, rpv_nom), ...
       sprintf('Pior Caso CCM (D = %.3f | r_{pv} = %.2f \\Omega | RHPZ)', Pior_Gvpvd.D1, Pior_Gvpvd.rpv), ...
       'Location', 'southwest', 'FontSize', 9);
set(ax_b1, 'XScale', 'log'); xlim(ax_b1, [10 3e4]);

ax_b3 = subplot(2, 2, 3); hold(ax_b3, 'on'); grid(ax_b3, 'on'); box(ax_b3, 'on');
semilogx(ax_b3, f_hz, p1_nom,  'k-', 'LineWidth', 2.0);
semilogx(ax_b3, f_hz, p1_pior, 'r-', 'LineWidth', 1.8);
yline(ax_b3, 0, '--r', 'LineWidth', 0.9, 'HandleVisibility', 'off'); % -180° relativo à fase inicial +180°
xlabel(ax_b3, 'Frequência (Hz)', 'FontSize', 10.5);
ylabel(ax_b3, 'Fase (graus)', 'FontSize', 10.5);
set(ax_b3, 'XScale', 'log'); xlim(ax_b3, [10 3e4]);

% --- COLUNA DIREITA: GiL12d(s) ---
ax_b2 = subplot(2, 2, 2); hold(ax_b2, 'on'); grid(ax_b2, 'on'); box(ax_b2, 'on');
semilogx(ax_b2, f_hz, m2_nom,  'k-', 'LineWidth', 2.0);
semilogx(ax_b2, f_hz, m2_pior, 'r-', 'LineWidth', 1.8);
yline(ax_b2, 0, '--k', 'LineWidth', 0.9, 'HandleVisibility', 'off');
title(ax_b2, 'G_{i_{L12}d}(s) — Diagrama de Bode (FTMA)', 'FontSize', 11.5, 'FontWeight', 'bold');
ylabel(ax_b2, 'Magnitude (dB)', 'FontSize', 10.5);
legend(ax_b2, ...
       sprintf('Caso Nominal (D = %.3f | r_{pv} = %.2f \\Omega)', D_nom, rpv_nom), ...
       sprintf('Pior Caso CCM (D = %.3f | r_{pv} = %.2f \\Omega)', Pior_GiL12d.D1, Pior_GiL12d.rpv), ...
       'Location', 'southwest', 'FontSize', 9);
set(ax_b2, 'XScale', 'log'); xlim(ax_b2, [10 3e4]);

ax_b4 = subplot(2, 2, 4); hold(ax_b4, 'on'); grid(ax_b4, 'on'); box(ax_b4, 'on');
semilogx(ax_b4, f_hz, p2_nom,  'k-', 'LineWidth', 2.0);
semilogx(ax_b4, f_hz, p2_pior, 'r-', 'LineWidth', 1.8);
yline(ax_b4, -180, '--r', 'LineWidth', 0.9, 'HandleVisibility', 'off');
xlabel(ax_b4, 'Frequência (Hz)', 'FontSize', 10.5);
ylabel(ax_b4, 'Fase (graus)', 'FontSize', 10.5);
set(ax_b4, 'XScale', 'log'); xlim(ax_b4, [10 3e4]);

if salvarPNG
    arq2 = fullfile(pwd, 'Figuras_VP', 'VP_01_Fig2_Bode_Gvpvd_e_GiL12d.png');
    [pasta, ~, ~] = fileparts(arq2);
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig2, arq2, 'Resolution', 300);
    fprintf('  [OK] Figura 2 (Bode Lado a Lado) salva em: %s\n', arq2);
end

%% ========================================================================
%  6. EXPORTAÇÃO UNIFICADA PARA A ETAPA DE CONTROLE (.MAT)
%  ========================================================================
if salvarMAT
    % Calcula também o par cruzado (p/ validação robusta da malha dupla em ambos os cantos!)
    [Gvpvd_no_pior_GiL12d,  ~, ~, ~, ~] = calc_ft_solar(Pior_GiL12d.L12, Pior_GiL12d.L3, Pior_GiL12d.C1, Pior_GiL12d.CPV, Pior_GiL12d.rpv, Pior_GiL12d.D1, Vo_nom, R_load, fs, 'Gvpvd');
    [GiL12d_no_pior_Gvpvd,  ~, ~, ~, ~] = calc_ft_solar(Pior_Gvpvd.L12,  Pior_Gvpvd.L3,  Pior_Gvpvd.C1,  Pior_Gvpvd.CPV,  Pior_Gvpvd.rpv,  Pior_Gvpvd.D1,  Vo_nom, R_load, fs, 'GiL12d');

    arq_mat = fullfile(pwd, 'Planta_Solar_Nominal_e_Pior_Caso.mat');
    save(arq_mat, 'Gvpvd_nom', 'Gvpvd_pior', 'GiL12d_nom', 'GiL12d_pior', ...
                  'Gvpvd_no_pior_GiL12d', 'GiL12d_no_pior_Gvpvd', ...
                  'Nom', 'Pior_Gvpvd', 'Pior_GiL12d');
    fprintf('  [OK] Plantas unificadas salvas em: %s\n', arq_mat);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS — MODELO SSA SOLAR (4ª ORDEM) E PLOTAGEM
%  ========================================================================
function v = vetor_tol(v_nom, tol_pct, N)
    if N <= 1
        v = v_nom;
    else
        v = linspace((1 - tol_pct/100)*v_nom, (1 + tol_pct/100)*v_nom, round(N));
    end
end

function v = vetor_faixa(v_min, v_max, v_nom, N)
    if N <= 1
        v = v_nom;
    else
        v = linspace(v_min, v_max, round(N));
    end
end

function [G, P, Z, X, ccm_ok] = calc_ft_solar(L12, L3, C1, CPV, r_pv, D1, Vo, R_load, fs, FT_alvo)
    f_sl = 0.5;
    D2   = 1 - D1;

    Vpv_est = Vo * D2 / (1 + D1^2);
    I_N     = 2.0 * Vpv_est / r_pv;
    U       = [I_N; Vo];

    K  = diag([L12, L3, C1, CPV]);
    A1 = [ 0,   0,      0,  1     ;
           0,  -R_load, 1,  1     ;
           0,  -1,      0,  0     ;
          -2,  -1,      0, -1/r_pv ];
    B1 = [ 0,  0 ;
           0, -1 ;
           0,  0 ;
           1,  0 ];
    A2 = [ 0,   0,     -f_sl,  f_sl  ;
           0,  -R_load, 0,     1     ;
           1,   0,      0,     0     ;
          -1,  -1,      0,    -1/r_pv ];
    B2 = B1;

    if strcmpi(FT_alvo, 'Gvpvd')
        Cs = [0, 0, 0, 1];
    else
        Cs = [1, 0, 0, 0];
    end

    Am = D1*A1 + D2*A2;
    Bm = D1*B1 + D2*B2;
    X  = -Am \ (Bm * U);

    dIL12  = abs(X(4)) * D1 / (L12 * fs);
    dIL3   = abs(X(3) + X(4) - Vo - R_load*X(2)) * D1 / (L3 * fs);
    ccm_ok = (X(1) > 0.5*dIL12) && (X(2) > 0.5*dIL3) && (X(1) > 0) && (X(2) > 0);

    A_sys = K \ Am;
    B_d   = K \ ((A1 - A2)*X + (B1 - B2)*U);

    G = zpk(ss(A_sys, B_d, Cs, 0));
    P = pole(G);
    Z = zero(G);
end

function [Tab_Gvpvd, Tab_GiL12d] = varrer_pz_solar_ambas(L12_vec, L3_vec, C1_vec, CPV_vec, rpv_vec, D_vec, Vo, R_load, fs)
% Varredura ultra-rápida usando eig() e tzero() (calcula ambas FTs de uma vez!)
    N    = numel(L12_vec)*numel(L3_vec)*numel(C1_vec)*numel(CPV_vec)*numel(rpv_vec)*numel(D_vec);
    f_sl = 0.5;

    vL12 = zeros(N,1); vL3 = zeros(N,1); vC1 = zeros(N,1); vCPV = zeros(N,1);
    vrpv = zeros(N,1); vD1 = zeros(N,1); vVpv = zeros(N,1); vPg = zeros(N,1);
    vCCM = false(N,1);
    vRHPZ1 = false(N,1); vRHPZ2 = false(N,1);
    vMaxReP = zeros(N,1); vMaxReZ1 = zeros(N,1); vMaxReZ2 = zeros(N,1);

    Polos  = complex(nan(N, 4));
    Zeros1 = complex(nan(N, 3));
    Zeros2 = complex(nan(N, 3));

    Cs1 = [0, 0, 0, 1];
    Cs2 = [1, 0, 0, 0];
    B1  = [0, 0; 0, -1; 0, 0; 1, 0];

    idx = 0;
    for iL12 = 1:numel(L12_vec)
      L12 = L12_vec(iL12); invL12 = 1/L12;
      for iL3 = 1:numel(L3_vec)
        L3 = L3_vec(iL3); invL3 = 1/L3;
        for iC1 = 1:numel(C1_vec)
          C1 = C1_vec(iC1); invC1 = 1/C1;
          for iCPV = 1:numel(CPV_vec)
            CPV = CPV_vec(iCPV); invCPV = 1/CPV;
            invK = [invL12; invL3; invC1; invCPV];
            for ir = 1:numel(rpv_vec)
              rpv = rpv_vec(ir); inv_rpv = 1/rpv;
              A1 = [ 0,  0,       0,  1       ;
                     0, -R_load,  1,  1       ;
                     0, -1,       0,  0       ;
                    -2, -1,       0, -inv_rpv ];
              A2 = [ 0,  0,      -f_sl,  f_sl ;
                     0, -R_load,  0,     1    ;
                     1,  0,       0,     0    ;
                    -1, -1,       0, -inv_rpv ];
              dA = A1 - A2;
              for iD = 1:numel(D_vec)
                D1 = D_vec(iD); D2 = 1 - D1;
                idx = idx + 1;

                Vpv_est = Vo * D2 / (1 + D1^2);
                U       = [2.0 * Vpv_est * inv_rpv; Vo];
                Am      = D1*A1 + D2*A2;
                X       = -Am \ (B1 * U);

                dIL12  = abs(X(4)) * D1 * invL12 / fs;
                dIL3   = abs(X(3) + X(4) - Vo - R_load*X(2)) * D1 * invL3 / fs;
                ccm_ok = (X(1) > 0.5*dIL12) && (X(2) > 0.5*dIL3) && (X(1) > 0) && (X(2) > 0);

                A_sys = invK .* Am;
                B_d   = invK .* (dA * X);

                P  = eig(A_sys);
                Z1 = tzero(A_sys, B_d, Cs1, 0);
                Z2 = tzero(A_sys, B_d, Cs2, 0);

                [~, op]  = sort(real(P),  'descend'); P  = P(op);
                [~, oz1] = sort(real(Z1), 'descend'); Z1 = Z1(oz1);
                [~, oz2] = sort(real(Z2), 'descend'); Z2 = Z2(oz2);

                vL12(idx) = L12; vL3(idx) = L3; vC1(idx) = C1; vCPV(idx) = CPV;
                vrpv(idx) = rpv; vD1(idx) = D1;
                vVpv(idx) = X(4); vPg(idx) = X(4)^2 * inv_rpv;
                vCCM(idx) = ccm_ok;

                Polos(idx,  1:numel(P))  = P(:).';
                Zeros1(idx, 1:numel(Z1)) = Z1(:).';
                Zeros2(idx, 1:numel(Z2)) = Z2(:).';

                vMaxReP(idx)  = max(real(P));
                vMaxReZ1(idx) = max(real(Z1));
                vMaxReZ2(idx) = max(real(Z2));
                vRHPZ1(idx)   = any(real(Z1) > 1e-2);
                vRHPZ2(idx)   = any(real(Z2) > 1e-2);
              end
            end
          end
        end
      end
    end

    col_names = {'L12','L3','C1','CPV','rpv','D1','Vpv','Pg','CCM_ok','Tem_RHPZ', ...
                 'Max_Re_Polo','Max_Re_Zero', ...
                 'Polo_1','Polo_2','Polo_3','Polo_4', ...
                 'Zero_1','Zero_2','Zero_3'};

    Tab_Gvpvd = table(vL12, vL3, vC1, vCPV, vrpv, vD1, vVpv, vPg, vCCM, vRHPZ1, vMaxReP, vMaxReZ1, ...
                      Polos(:,1), Polos(:,2), Polos(:,3), Polos(:,4), ...
                      Zeros1(:,1), Zeros1(:,2), Zeros1(:,3), 'VariableNames', col_names);

    Tab_GiL12d = table(vL12, vL3, vC1, vCPV, vrpv, vD1, vVpv, vPg, vCCM, vRHPZ2, vMaxReP, vMaxReZ2, ...
                       Polos(:,1), Polos(:,2), Polos(:,3), Polos(:,4), ...
                       Zeros2(:,1), Zeros2(:,2), Zeros2(:,3), 'VariableNames', col_names);
end

function ax = plotar_quadrante_pz(fig, pos, Tabela_Rank, tipo, TopN, nom, cmap_full, titulo_str, mostrar_xlabel)
    ax = axes('Parent', fig, 'Position', pos); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');

    total_casos = height(Tabela_Rank);
    TopN        = min(max(1, round(TopN)), total_casos);
    idx_c       = round(linspace(1, 256, TopN));
    cmap        = cmap_full(idx_c, :);
    ord_rev     = (TopN:-1:1).';

    nomes = Tabela_Rank.Properties.VariableNames;
    if strcmp(tipo, 'polos')
        cols = nomes(startsWith(nomes, 'Polo_'));
    else
        cols = nomes(startsWith(nomes, 'Zero_'));
    end

    M = complex(nan(total_casos, length(cols)));
    for j = 1:length(cols), M(:, j) = Tabela_Rank.(cols{j}); end
    all_v = M(~isnan(M));

    % Zoom automático em zeros dominantes (ignora zero real distante < -10 krad/s na escala)
    tem_zero_remoto = false;
    z_remoto_max    = NaN;
    v_escala        = all_v;
    if strcmp(tipo, 'zeros') && ~isempty(all_v)
        mask_rem = (real(all_v) < -1e4) & (abs(imag(all_v)) < 1);
        v_dom    = all_v(~mask_rem);
        if any(mask_rem) && ~isempty(v_dom)
            tem_zero_remoto = true;
            z_remoto_max    = max(real(all_v(mask_rem)));
            v_escala        = v_dom;
        end
    end

    xmin = min(0, min(real(v_escala)));
    xmax = max(0, max(real(v_escala)));
    span = max(200, xmax - xmin);
    xL   = xmin - 0.14*span;
    xR   = xmax + 0.18*span;
    yLim = 1.14 * max(1000, max(abs(imag(v_escala))));

    % Faixa avermelhada suave no SPD (sigma > 0)
    if xR > 0
        patch(ax, [0 xR xR 0], [-yLim -yLim yLim yLim], [1 0.93 0.93], ...
              'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
    xline(ax, 0, '--k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    yline(ax, 0, ':',   'Color', [0.5 0.5 0.5], 'LineWidth', 0.9, 'HandleVisibility', 'off');

    % Scatter vetorizado do MELHOR (#TopN) para o PIOR (#1)
    M_top = M(ord_rev, :);
    C_rep = repmat(cmap(ord_rev, :), length(cols), 1);
    V_vec = M_top(:);
    mask  = ~isnan(V_vec);
    if tem_zero_remoto
        mask = mask & ~((real(V_vec) < -1e4) & (abs(imag(V_vec)) < 1));
    end

    if strcmp(tipo, 'polos')
        scatter(ax, real(V_vec(mask)), imag(V_vec(mask)), 22, C_rep(mask, :), 'x', ...
                'LineWidth', 1.0, 'HandleVisibility', 'off');
        v_nom  = nom.P;
        loc_lg = 'southwest';
    else
        scatter(ax, real(V_vec(mask)), imag(V_vec(mask)), 18, C_rep(mask, :), 'o', ...
                'filled', 'MarkerEdgeColor', 'none', 'HandleVisibility', 'off');
        v_nom  = nom.Z;
        loc_lg = 'northwest';
    end

    % Nominal (□ preto) e Único Pior Caso (★ vermelha)
    h_nom  = plot(ax, real(v_nom), imag(v_nom), 'ks', 'MarkerSize', 9.5, ...
                  'LineWidth', 1.9, 'MarkerFaceColor', 'none');
    v_pior = M(1, :); v_pior = v_pior(~isnan(v_pior));
    h_pior = plot(ax, real(v_pior), imag(v_pior), 'p', 'MarkerSize', 12.5, ...
                  'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.85 0 0], 'LineWidth', 1.2);

    xlim(ax, [xL, xR]);
    ylim(ax, [-yLim, yLim]);

    if tem_zero_remoto
        text(ax, xL + 0.03*(xR - xL), -0.90*yLim, ...
             sprintf('Obs.: zero real LHP nao-dominante em \\sigma \\leq %.0f krad/s (fora de escala)', z_remoto_max/1e3), ...
             'FontSize', 8.0, 'Color', [0.30 0.30 0.30], 'BackgroundColor', [1 1 1 0.85]);
    end

    title(ax, titulo_str, 'FontSize', 11, 'FontWeight', 'bold');
    ylabel(ax, 'Parte Imaginária j\omega (rad/s)', 'FontSize', 10);
    if mostrar_xlabel
        xlabel(ax, 'Parte Real \sigma (rad/s)', 'FontSize', 10);
    end
    legend(ax, [h_nom, h_pior], {'Nominal', 'Pior Caso (#1)'}, 'Location', loc_lg, 'FontSize', 9);
end

function imprimir_resumo_solar(Tabela_Rank, Nom, nom_Z, pior_P, pior_Z, nome_ft)
    Pior   = Tabela_Rank(1, :);
    n_tot  = height(Tabela_Rank);
    n_rhpz = sum(Tabela_Rank.Tem_RHPZ);

    fprintf('\n-------------------------------------------------------------------------\n');
    fprintf('  RESUMO DA VARIAÇÃO PARAMÉTRICA — %s\n', nome_ft);
    fprintf('-------------------------------------------------------------------------\n');
    fprintf('  Combinações válidas em CCM : %d\n', n_tot);
    fprintf('  Casos com RHPZ (Re(z) > 0) : %d / %d (%.1f%%)\n', n_rhpz, n_tot, 100*n_rhpz/n_tot);
    fprintf('  Potência FV na varredura   : %.1f W  a  %.1f W\n', min(Tabela_Rank.Pg), max(Tabela_Rank.Pg));
    fprintf('-------------------------------------------------------------------------\n');
    fprintf('  PARÂMETRO        |  CASO NOMINAL (STC)  |  ÚNICO PIOR CASO CCM (#1)\n');
    fprintf('  -----------------|----------------------|------------------------------\n');
    fprintf('  L12 (= L1 = L2)  |  %7.1f uH          |  %7.1f uH\n', Nom.L12*1e6, Pior.L12*1e6);
    fprintf('  L3               |  %7.2f mH          |  %7.2f mH\n', Nom.L3*1e3,  Pior.L3*1e3);
    fprintf('  C1               |  %7.2f uF          |  %7.2f uF\n', Nom.C1*1e6,  Pior.C1*1e6);
    fprintf('  C_PV             |  %7.1f uF          |  %7.1f uF\n', Nom.CPV*1e6, Pior.CPV*1e6);
    fprintf('  r_pv             |  %7.3f Ohm         |  %7.3f Ohm\n', Nom.rpv,    Pior.rpv);
    fprintf('  Razão Cíclica D  |  %7.4f             |  %7.4f\n',     Nom.D1,      Pior.D1);
    fprintf('  Tensão V_PV      |  %7.2f V           |  %7.2f V\n',   Nom.Vpv,     Pior.Vpv);
    fprintf('  Potência P_g     |  %7.1f W           |  %7.1f W\n',   Nom.Pg,      Pior.Pg);
    fprintf('-------------------------------------------------------------------------\n');
    fprintf('  POLOS — Nominal  : %s\n', formatar_raizes(Nom.P));
    fprintf('  POLOS — Pior #1  : %s\n', formatar_raizes(pior_P));
    fprintf('  ZEROS — Nominal  : %s\n', formatar_raizes(nom_Z));
    fprintf('  ZEROS — Pior #1  : %s\n', formatar_raizes(pior_Z));
    fprintf('=========================================================================\n');
end

function s = formatar_raizes(r)
    [~, ord] = sort(real(r), 'descend');
    r = r(ord);
    partes = cell(numel(r), 1);
    for k = 1:numel(r)
        if abs(imag(r(k))) < 1e-3
            partes{k} = sprintf('%.2f', real(r(k)));
        else
            partes{k} = sprintf('%.2f%+.1fj', real(r(k)), imag(r(k)));
        end
    end
    s = strjoin(partes, ' | ');
end
