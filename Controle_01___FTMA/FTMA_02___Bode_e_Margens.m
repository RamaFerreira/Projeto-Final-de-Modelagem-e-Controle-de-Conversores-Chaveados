% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : FTMA_02___Bode_e_Margens.m
% Objetivo   : Diagrama de Bode e Margens de Estabilidade (GM, PM) em Malha
%              Aberta (FTMA), comparando Caso Nominal vs. Pior Caso CCM para:
%                -Gvpvd(s)  (polaridade de controle e_v = v_PV - v_ref)
%                 GiL12d(s) (polaridade natural    e_i = i_ref - i_L12)
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE PREENCHIMENTO — [PREENCHER AQUI]
%  ========================================================================
f_min_Hz  = 10;         % Frequência inicial do Bode [Hz]
f_max_Hz  = 50e3;       % Frequência final do Bode [Hz]
N_pts     = 3000;       % Quantidade de pontos em frequência
salvarPNG = true;       % true = salva figura em Controle_01___FTMA/Figuras_FTMA/

%% ========================================================================
%  2. CARREGAMENTO DAS PLANTAS E MARGENS DE ESTABILIDADE (allmargin)
%  ========================================================================
C    = FTMA_00___Planta_SSA('cenarios');
f_hz = logspace(log10(f_min_Hz), log10(f_max_Hz), N_pts);
w    = 2*pi*f_hz;

fprintf('===================================================================================================\n');
fprintf('  FTMA 02 — BODE E MARGENS DE ESTABILIDADE (MODELO SOLAR: NOMINAL vs. PIOR CASO CCM)\n');
fprintf('  Nota: -Gvpvd(s) adota a polaridade de realimentação negativa e_v = v_PV - v_ref (Kdc > 0).\n');
fprintf('===================================================================================================\n');
fprintf('  %-44s | %9s | %9s | %9s | %9s | %s\n', ...
        'FT / Cenário', 'GM (dB)', 'f_cg (Hz)', 'PM (deg)', 'f_cf (Hz)', 'Estável (K=1)?');
fprintf('---------------------------------------------------------------------------------------------------\n');

imprimir_margens('-Gvpvd ', 'Nominal (D=0,825 | r_pv=3,16 Ohm)',      C.Nom.ss_Gvpvd_ctrl);
imprimir_margens('-Gvpvd ', 'Pior CCM (D=0,900 | r_pv=6,32 | RHPZ)', C.Pior_Gvpvd.ss_Gvpvd_ctrl);
fprintf('---------------------------------------------------------------------------------------------------\n');
imprimir_margens('GiL12d ', 'Nominal (D=0,825 | r_pv=3,16 Ohm)',      C.Nom.ss_GiL12d);
imprimir_margens('GiL12d ', 'Pior CCM (D=0,779 | r_pv=6,32 Ohm)',     C.Pior_GiL12d.ss_GiL12d);
fprintf('===================================================================================================\n');

%% ========================================================================
%  3. PLOTAGEM LIMPA: BODE DE -Gvpvd (ESQ.) vs. GiL12d (DIR.)
%  ========================================================================
fig = figure('Name', 'FTMA 02 - Bode e Margens (-Gvpvd e GiL12d)', ...
             'Color', 'w', 'Position', [50 60 1360 660]);

% --- Coluna Esquerda: -Gvpvd(s) (Malha Externa de Tensão FV) ---
ax1 = subplot(2, 2, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
ax3 = subplot(2, 2, 3); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');

[m1n, p1n] = bode_ancorado(C.Nom.ss_Gvpvd_ctrl,        w, 0);
[m1p, p1p] = bode_ancorado(C.Pior_Gvpvd.ss_Gvpvd_ctrl, w, 0);

semilogx(ax1, f_hz, m1n, 'k-', 'LineWidth', 2.0);
semilogx(ax1, f_hz, m1p, 'r-', 'LineWidth', 1.7);
semilogx(ax3, f_hz, p1n, 'k-', 'LineWidth', 2.0);
semilogx(ax3, f_hz, p1p, 'r-', 'LineWidth', 1.7);

yline(ax1, 0,    '--k', 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(ax3, -180, '--r', 'LineWidth', 1.0, 'HandleVisibility', 'off');
set(ax1, 'XScale', 'log'); xlim(ax1, [f_min_Hz f_max_Hz]);
set(ax3, 'XScale', 'log'); xlim(ax3, [f_min_Hz f_max_Hz]);
title(ax1, '-G_{v_{PV}d}(s) — Diagrama de Bode (FTMA / Polaridade de Controle)', ...
      'FontSize', 11.0, 'FontWeight', 'bold');
ylabel(ax1, 'Magnitude (dB)', 'FontSize', 10.5);
ylabel(ax3, 'Fase (graus)',   'FontSize', 10.5);
xlabel(ax3, 'Frequência (Hz)', 'FontSize', 10.5);
legend(ax1, 'Caso Nominal (D = 0,825 | r_{pv} = 3,16 \Omega)', ...
            'Pior Caso CCM (D = 0,900 | r_{pv} = 6,32 \Omega | RHPZ)', ...
            'Location', 'southwest', 'FontSize', 9.0);

% --- Coluna Direita: GiL12d(s) (Malha Interna de Corrente) ---
ax2 = subplot(2, 2, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
ax4 = subplot(2, 2, 4); hold(ax4, 'on'); grid(ax4, 'on'); box(ax4, 'on');

[m2n, p2n] = bode_ancorado(C.Nom.ss_GiL12d,         w, 0);
[m2p, p2p] = bode_ancorado(C.Pior_GiL12d.ss_GiL12d, w, 0);

semilogx(ax2, f_hz, m2n, 'k-', 'LineWidth', 2.0);
semilogx(ax2, f_hz, m2p, 'r-', 'LineWidth', 1.7);
semilogx(ax4, f_hz, p2n, 'k-', 'LineWidth', 2.0);
semilogx(ax4, f_hz, p2p, 'r-', 'LineWidth', 1.7);

yline(ax2, 0,    '--k', 'LineWidth', 1.0, 'HandleVisibility', 'off');
yline(ax4, -180, '--r', 'LineWidth', 1.0, 'HandleVisibility', 'off');
set(ax2, 'XScale', 'log'); xlim(ax2, [f_min_Hz f_max_Hz]);
set(ax4, 'XScale', 'log'); xlim(ax4, [f_min_Hz f_max_Hz]);
title(ax2, 'G_{i_{L12}d}(s) — Diagrama de Bode (FTMA)', ...
      'FontSize', 11.0, 'FontWeight', 'bold');
ylabel(ax2, 'Magnitude (dB)', 'FontSize', 10.5);
ylabel(ax4, 'Fase (graus)',   'FontSize', 10.5);
xlabel(ax4, 'Frequência (Hz)', 'FontSize', 10.5);
legend(ax2, 'Caso Nominal (D = 0,825 | r_{pv} = 3,16 \Omega)', ...
            'Pior Caso CCM (D = 0,779 | r_{pv} = 6,32 \Omega)', ...
            'Location', 'southwest', 'FontSize', 9.0);

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_FTMA');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    arq = fullfile(pasta, 'FTMA_02_Bode_e_Margens.png');
    exportgraphics(fig, arq, 'Resolution', 300);
    fprintf('  [OK] Figura salva em: %s\n', arq);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function [mag_db, ph_deg] = bode_ancorado(sys, w, ph_alvo_ini)
    [m, p] = bode(sys, w);
    mag_db = 20*log10(squeeze(m));
    ph_deg = squeeze(p);
    ph_deg = ph_deg - 360*round((ph_deg(1) - ph_alvo_ini)/360);
end

function imprimir_margens(tag, rotulo, sys)
    S = allmargin(sys);
    if isempty(S.GainMargin)
        gm_db = Inf; f_cg = NaN;
    else
        [gm_min, idx_g] = min(S.GainMargin);
        gm_db = 20*log10(gm_min);
        f_cg  = S.GMFrequency(idx_g) / (2*pi);
    end
    if isempty(S.PhaseMargin)
        pm_deg = Inf; f_cf = NaN;
    else
        [pm_min, idx_p] = min(S.PhaseMargin);
        pm_deg = pm_min;
        f_cf   = S.PMFrequency(idx_p) / (2*pi);
    end
    est = 'SIM';
    if ~S.Stable, est = 'NAO (INSTAVEL!)'; end
    fprintf('  [%-7s] %-34s | %9.2f | %9.1f | %9.2f | %9.1f | %s\n', ...
            tag, rotulo, gm_db, f_cg, pm_deg, f_cf, est);
end
