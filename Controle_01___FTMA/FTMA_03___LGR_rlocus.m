% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : FTMA_03___LGR_rlocus.m
% Objetivo   : Lugar Geométrico das Raízes (LGR / rlocus) em Malha Aberta
%              (FTMA), comparando Caso Nominal vs. Pior Caso CCM para
%              -Gvpvd(s) e GiL12d(s), com indicação do ganho crítico K_max.
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE PREENCHIMENTO — [PREENCHER AQUI]
%  ========================================================================
salvarPNG = true;       % true = salva figura em Controle_01___FTMA/Figuras_FTMA/

%% ========================================================================
%  2. CARREGAMENTO DAS PLANTAS E GANHO CRÍTICO K_MAX (allmargin)
%  ========================================================================
C = FTMA_00___Planta_SSA('cenarios');

[Kmax_vpv_nom,  fc_vpv_nom]  = ganho_critico(C.Nom.ss_Gvpvd_ctrl);
[Kmax_vpv_pior, fc_vpv_pior] = ganho_critico(C.Pior_Gvpvd.ss_Gvpvd_ctrl);
[Kmax_iL_nom,   fc_iL_nom]   = ganho_critico(C.Nom.ss_GiL12d);
[Kmax_iL_pior,  fc_iL_pior]  = ganho_critico(C.Pior_GiL12d.ss_GiL12d);

fprintf('===========================================================================================\n');
fprintf('  FTMA 03 — LUGAR GEOMÉTRICO DAS RAÍZES (MODELO SOLAR: NOMINAL vs. PIOR CASO CCM)\n');
fprintf('===========================================================================================\n');
fprintf('  %-44s | %14s | %14s\n', 'FT / Cenário', 'K_max (crit.)', 'f_crit (Hz)');
fprintf('-------------------------------------------------------------------------------------------\n');
fprintf('  [-Gvpvd ] %-34s | %14.5f | %11.1f Hz\n', 'Nominal (D=0,825 | r_pv=3,16 Ohm)',      Kmax_vpv_nom,  fc_vpv_nom);
fprintf('  [-Gvpvd ] %-34s | %14.5f | %11.1f Hz\n', 'Pior CCM (D=0,900 | r_pv=6,32 | RHPZ)', Kmax_vpv_pior, fc_vpv_pior);
fprintf('-------------------------------------------------------------------------------------------\n');
fprintf('  [GiL12d ] %-34s | %14.5f | %11.1f Hz\n', 'Nominal (D=0,825 | r_pv=3,16 Ohm)',      Kmax_iL_nom,   fc_iL_nom);
fprintf('  [GiL12d ] %-34s | %14.5f | %11.1f Hz\n', 'Pior CCM (D=0,779 | r_pv=6,32 Ohm)',     Kmax_iL_pior,  fc_iL_pior);
fprintf('===========================================================================================\n');

%% ========================================================================
%  3. PLOTAGEM LIMPA: LINHA 1 = NOMINAL | LINHA 2 = PIOR CASO CCM
%  ========================================================================
fig = figure('Name', 'FTMA 03 - LGR (-Gvpvd e GiL12d: Nominal vs Pior Caso)', ...
             'Color', 'w', 'Position', [50 40 1360 720]);

% --- Linha 1: Caso Nominal ---
subplot(2, 2, 1);
rlocus(C.Nom.ss_Gvpvd_ctrl); grid on; box on;
title(sprintf('-G_{v_{PV}d}(s) — Nominal  (K_{max} = %.4f @ %.0f Hz)', Kmax_vpv_nom, fc_vpv_nom), ...
      'FontSize', 10.5, 'FontWeight', 'bold');
xlim([-600 180]); ylim([-8000 8000]);

subplot(2, 2, 2);
rlocus(C.Nom.ss_GiL12d); grid on; box on;
title(sprintf('G_{i_{L12}d}(s) — Nominal  (K_{max} = %s)', fmt_kmax(Kmax_iL_nom, fc_iL_nom)), ...
      'FontSize', 10.5, 'FontWeight', 'bold');
xlim([-950 150]); ylim([-8000 8000]);

% --- Linha 2: Pior Caso CCM ---
subplot(2, 2, 3);
rlocus(C.Pior_Gvpvd.ss_Gvpvd_ctrl); grid on; box on;
title(sprintf('-G_{v_{PV}d}(s) — Pior Caso CCM c/ RHPZ  (K_{max} = %.4f @ %.0f Hz)', Kmax_vpv_pior, fc_vpv_pior), ...
      'FontSize', 10.5, 'FontWeight', 'bold');
xlim([-600 180]); ylim([-8000 8000]);

subplot(2, 2, 4);
rlocus(C.Pior_GiL12d.ss_GiL12d); grid on; box on;
title(sprintf('G_{i_{L12}d}(s) — Pior Caso CCM  (K_{max} = %s)', fmt_kmax(Kmax_iL_pior, fc_iL_pior)), ...
      'FontSize', 10.5, 'FontWeight', 'bold');
xlim([-950 150]); ylim([-8000 8000]);

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_FTMA');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    arq = fullfile(pasta, 'FTMA_03_LGR_Nominal_vs_Pior.png');
    exportgraphics(fig, arq, 'Resolution', 300);
    fprintf('  [OK] Figura salva em: %s\n', arq);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function [Kmax, f_crit] = ganho_critico(sys)
    S = allmargin(sys);
    if isempty(S.GainMargin)
        Kmax   = Inf;
        f_crit = NaN;
    else
        [Kmax, idx] = min(S.GainMargin);
        f_crit      = S.GMFrequency(idx) / (2*pi);
    end
end

function s = fmt_kmax(Kmax, f_crit)
    if isinf(Kmax)
        s = '\infty (sem cruzamento -180^\circ)';
    else
        s = sprintf('%.4f @ %.0f Hz', Kmax, f_crit);
    end
end
