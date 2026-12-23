% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : MI_I_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA do melhor Controlador I ROBUSTO na Malha
%              Interna de Corrente garantindo estabilidade simultânea nos
%              3 CENÁRIOS CCM (Pior MI D=0,779 | Nominal D=0,825 | Pior ME D=0,900),
%              usando a mesma régua do MI_PI (GM >= 6 dB, PM >= 50°, Mp <= 13%).
%              Gera 2 figuras interativas (bodeplot + stepplot).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
K_dB_min   = -30.0;     % Menor ganho integral testado [dB]
K_dB_max   =  15.0;     % Maior ganho testado [dB] (instabiliza em +8,79 dB)
passo_dB   =   0.1;     % Passo da varredura [dB]

% --- Mesmos critérios de robustez do MI_PI nos 3 cenários ---
GM_min_dB  =  6.0;      % Margem de Ganho mínima [dB]
PM_min_deg = 50.0;      % Margem de Fase mínima [graus]
Mp_max_pct = 13.0;      % Sobressinal máximo [%]
Re_max_lim = -2.0;      % Amortecimento mínimo nos 3 cenários [rad/s]

Vo     = 400.0;         % [V]
R_load = 0.10;          % [Ohm]
fs     = 50e3;          % [Hz]

T_sim_ms  = 350;        % Janela do degrau [ms]
f_min_Hz  = 1;          % Frequência inicial do Bode [Hz]
f_max_Hz  = 50e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva em Figuras_MI_I/

%% ========================================================================
%  2. MODELOS SSA SOLAR (GiL12d) NOS 3 CENÁRIOS + ATRASO PWM DIGITAL (FT_td)
%  ========================================================================
Ts = 1 / fs; td = 3 * Ts / 2;
[nump, denp] = pade(td, 1);
FT_td = tf(nump, denp);
s     = tf('s');

G_PiorMI = (1 / s) * FT_td * planta_giL12d(748e-6, 5.17e-3, 4.23e-6, 517e-6, 6.320,     0.7790,   Vo, R_load);
G_Nom    = (1 / s) * FT_td * planta_giL12d(680e-6, 4.70e-3, 4.70e-6, 470e-6, 41.7/13.2, 0.824825, Vo, R_load);
G_PiorME = (1 / s) * FT_td * planta_giL12d(612e-6, 4.23e-3, 4.23e-6, 517e-6, 6.320,     0.9000,   Vo, R_load);

%% ========================================================================
%  3. VARREDURA AUTOMÁTICA DE K_dB ROBUSTA NOS 3 CENÁRIOS
%  ========================================================================
K_vec  = K_dB_min : passo_dB : K_dB_max;
N      = length(K_vec);
t_eval = linspace(0, 0.50, 3000);

v_ok = false(1, N); v_GM = -Inf(1, N); v_PM = -Inf(1, N);
v_Mp = Inf(1, N);   v_Ts = Inf(1, N);

fprintf('Buscando o melhor MI_I ROBUSTO (3 cenários) entre %.1f e %.1f dB (%d pts)...\n', ...
        K_dB_min, K_dB_max, N);

for i = 1:N
    Klin = 10^(K_vec(i)/20);

    % Portão 0: Estabilidade simultânea nos 3 cenários CCM
    if max(real(pole(feedback(Klin * G_PiorME, 1, -1)))) >= Re_max_lim, continue; end
    if max(real(pole(feedback(Klin * G_Nom,    1, -1)))) >= Re_max_lim, continue; end

    FTMA_i = Klin * G_PiorMI;
    MF_i   = feedback(FTMA_i, 1, -1);
    if max(real(pole(MF_i))) >= Re_max_lim, continue; end

    v_ok(i) = true;
    S = allmargin(FTMA_i);
    if ~isempty(S.GainMargin),  v_GM(i) = 20*log10(min(S.GainMargin)); else, v_GM(i) = Inf; end
    if ~isempty(S.PhaseMargin), v_PM(i) = min(S.PhaseMargin);          else, v_PM(i) = Inf; end
    [y_i, t_i] = step(MF_i, t_eval);
    info_i  = stepinfo(y_i, t_i, 1.0, 'SettlingTimeThreshold', 0.02);
    v_Mp(i) = info_i.Overshoot;
    v_Ts(i) = info_i.SettlingTime * 1e3;
end

cand = find(v_ok & (v_GM >= GM_min_dB) & (v_PM >= PM_min_deg) & (v_Mp <= Mp_max_pct));
if isempty(cand)
    error('Nenhum ganho MI_I robusto nos 3 cenários atendeu os critérios!');
end

[~, pos]  = min(v_Ts(cand));
idx_best  = cand(pos);
K_best_dB = K_vec(idx_best);
Ki_best   = 10^(K_best_dB / 20);
FTMA_best = Ki_best * G_PiorMI;
MF_best   = feedback(FTMA_best, 1, -1);
MF_nom_b  = feedback(Ki_best * G_Nom,    1, -1);
MF_pme_b  = feedback(Ki_best * G_PiorME, 1, -1);

S_best = allmargin(FTMA_best);
[GM_best, f_cg_b, PM_best, f_cf_b] = extrair_margens(S_best);
ess_best   = abs(1 - dcgain(MF_best)) * 100;
[y_b, t_b] = step(MF_best, t_eval);
info_best  = stepinfo(y_b, t_b, 1.0, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO AUTOMÁTICO — MELHOR MI_I ROBUSTO (ESTÁVEL NOS 3 CENÁRIOS)\n');
fprintf('=========================================================================\n');
fprintf('  Critérios MI    : GM >= %.1f dB | PM >= %.1f° | Mp <= %.1f%% (3 cenários)\n', ...
        GM_min_dB, PM_min_deg, Mp_max_pct);
fprintf('  Melhor Ganho    : K_dB = %.2f dB  (Ki = %.6f)\n', K_best_dB, Ki_best);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.2f Hz)\n', PM_best, f_cf_b);
fprintf('  Erro Estac.     : ess  = %.2f%%\n', ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);
fprintf('-------------------------------------------------------------------------\n');
fprintf('  VERIFICAÇÃO NOS 3 CENÁRIOS:\n');
fprintf('    (1) Pior Caso MI (D=0,779) : ESTÁVEL (max Re = %+.2f rad/s)\n', max(real(pole(MF_best))));
fprintf('    (2) Nominal STC  (D=0,825) : ESTÁVEL (max Re = %+.2f rad/s)\n', max(real(pole(MF_nom_b))));
fprintf('    (3) Pior Caso ME (D=0,900) : ESTÁVEL (max Re = %+.2f rad/s)\n', max(real(pole(MF_pme_b))));
fprintf('=========================================================================\n');

%% ========================================================================
%  4. FIGURAS INTERATIVAS (BODE + STEP)
%  ========================================================================
options = bodeoptions;
options.FreqUnits = 'Hz'; options.PhaseMatching = 'on'; options.Grid = 'on';
options.XLim = {[f_min_Hz, f_max_Hz]};
options.Title.String = sprintf('Diagrama de Bode (MI) - Controlador I (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'MI Controlador I Robusto (Automatico) - Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA_best, options);
try showCharacteristic(h_bode, 'AllStabilityMargins'); catch, end

opts_s = timeoptions;
opts_s.Grid = 'on'; opts_s.TimeUnits = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (MI) - Controlador I (K = %.2f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                              K_best_dB, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'MI Controlador I Robusto (Automatico) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF_best, T_sim_ms*1e-3, opts_s);
try
    showCharacteristic(h_step, 'PeakResponse');
    showCharacteristic(h_step, 'SettlingTime');
    showCharacteristic(h_step, 'SteadyState');
catch
end

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_MI_I');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, fullfile(pasta, 'MI_I_02_Automatico_Bode.png'),   'Resolution', 300);
    exportgraphics(fig2, fullfile(pasta, 'MI_I_02_Automatico_Degrau.png'), 'Resolution', 300);
    fprintf('  [OK] Figuras salvas em: %s\n', pasta);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function sys = planta_giL12d(L12, L3, C1, CPV, r_pv, D1, Vo, R_load)
    D2 = 1 - D1; f_sl = 0.5;
    Vpv = Vo * D2 / (1 + D1^2); U = [2.0 * Vpv / r_pv; Vo];
    Kmat = diag([L12, L3, C1, CPV]);
    A1 = [0, 0, 0, 1; 0, -R_load, 1, 1; 0, -1, 0, 0; -2, -1, 0, -1/r_pv];
    B1 = [0, 0; 0, -1; 0, 0; 1, 0];
    A2 = [0, 0, -f_sl, f_sl; 0, -R_load, 0, 1; 1, 0, 0, 0; -1, -1, 0, -1/r_pv];
    Am = D1*A1 + D2*A2; Bm = D1*B1 + D2*B1;
    X  = -Am \ (Bm * U);
    sys = ss(Kmat \ Am, Kmat \ ((A1 - A2)*X), [1, 0, 0, 0], 0);
end

function [GM_dB, f_cg, PM_deg, f_cf] = extrair_margens(S)
    if isempty(S.GainMargin), GM_dB = Inf; f_cg = NaN;
    else, [gm, ig] = min(S.GainMargin); GM_dB = 20*log10(gm); f_cg = S.GMFrequency(ig)/(2*pi); end
    if isempty(S.PhaseMargin), PM_deg = Inf; f_cf = NaN;
    else, [PM_deg, ip] = min(S.PhaseMargin); f_cf = S.PMFrequency(ip)/(2*pi); end
end

function txt = montar_str_margens(S)
    nG = numel(S.GainMargin); nP = numel(S.PhaseMargin); nMax = max(nG, nP);
    if nMax == 0, txt = 'Mg = Inf | Mf = Inf'; return; end
    partes = {};
    for k = 1:nMax
        if k <= nG, partes{end+1} = sprintf('Mg%d = %.1f dB', k, 20*log10(S.GainMargin(k))); end %#ok<AGROW>
        if k <= nP, partes{end+1} = sprintf('Mf%d = %.1f°', k, S.PhaseMargin(k)); end %#ok<AGROW>
    end
    if nG == 0, partes = [{'Mg = Inf'}, partes]; end
    if nP == 0, partes{end+1} = 'Mf = Inf'; end
    txt = strjoin(partes, ' | ');
end
