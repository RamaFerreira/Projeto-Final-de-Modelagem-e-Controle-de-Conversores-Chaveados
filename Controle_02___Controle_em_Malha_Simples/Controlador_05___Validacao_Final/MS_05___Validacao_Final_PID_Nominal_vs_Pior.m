% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : MS_05___Validacao_Final_PID_Nominal_vs_Pior.m
% Objetivo   : Validação Final do Controlador Vencedor da Malha Simples
%              (PID + Polo projetado no Pior Caso CCM), comparando a resposta
%              ao Degrau Unitário (0 -> 1) de -Gvpvd(s) no Caso Nominal (STC)
%              versus o Pior Caso CCM.
%              Gera APENAS 1 figura interativa (stepplot).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — CONTROLADOR VENCEDOR DA MALHA SIMPLES (PID)
%  ========================================================================
% Parâmetros do vencedor encontrado em PID_02___Busca_Automatica.m (MG >= 6 dB | Mp <= 2%):
fz_Hz  =  450.0;        % Frequência natural dos 2 zeros [Hz]
zeta_z =   0.05;        % Amortecimento dos zeros complexos [-]
fp_Hz  =  800.0;        % Frequência do polo de filtro [Hz]
K_dB   = -57.62;        % Ganho do PID + Polo [dB]

% Configurações de simulação e exportação
fs        = 50e3;       % Frequência de chaveamento [Hz]
T_sim_ms  = 35;         % Janela do degrau [ms] (ambos acomodam em < 10 ms)
salvarPNG = true;       % true = salva figura em Figuras_Validacao/

%% ========================================================================
%  2. PLANTAS SOLARES (-Gvpvd): CASO NOMINAL (STC) vs. PIOR CASO CCM
%  ========================================================================
Vo     = 400.0;
R_load = 0.10;

% Caso Nominal (STC: D = 0,8248 | r_pv = 3,159 Ohm | Vpv = 41,7 V)
Gvpvd_nom  = planta_gvpvd_ctrl(680e-6, 4.70e-3, 4.70e-6, 470e-6, 41.7/13.2, 0.824825, Vo, R_load);

% Pior Caso CCM da Malha Externa (D = 0,9000 | r_pv = 6,320 Ohm | RHPZ)
Gvpvd_pior = planta_gvpvd_ctrl(612e-6, 4.23e-3, 4.23e-6, 517e-6, 6.320,     0.9000,   Vo, R_load);

% Atraso digital de amostragem + PWM triangular (td = 3*Ts/2)
Ts = 1 / fs;
td = 3 * Ts / 2;
[nump, denp] = pade(td, 1);
FT_td = tf(nump, denp);

%% ========================================================================
%  3. CONTROLADOR PID VENCEDOR E MALHAS FECHADAS (NOMINAL vs. PIOR CASO)
%  ========================================================================
s    = tf('s');
wz   = 2 * pi * fz_Hz;
wp   = 2 * pi * fp_Hz;
Klin = 10^(K_dB / 20);

Gc = Klin * (s^2 + 2*zeta_z*wz*s + wz^2) / (s * (s + wp));

FTMA_nom  = Gc * FT_td * Gvpvd_nom;
FTMA_pior = Gc * FT_td * Gvpvd_pior;

MF_nom  = feedback(FTMA_nom,  1, -1);
MF_pior = feedback(FTMA_pior, 1, -1);

% Métricas exatas de ambos os cenários
S_nom  = allmargin(FTMA_nom);
S_pior = allmargin(FTMA_pior);

GM_nom  = 20*log10(min(S_nom.GainMargin));   PM_nom  = min(S_nom.PhaseMargin);
GM_pior = 20*log10(min(S_pior.GainMargin));  PM_pior = min(S_pior.PhaseMargin);

info_nom  = stepinfo(MF_nom,  'SettlingTimeThreshold', 0.02);
info_pior = stepinfo(MF_pior, 'SettlingTimeThreshold', 0.02);

ess_nom  = abs(1 - dcgain(MF_nom))  * 100;
ess_pior = abs(1 - dcgain(MF_pior)) * 100;

fprintf('===========================================================================================\n');
fprintf('  VALIDAÇÃO FINAL (MALHA SIMPLES — PID VENCEDOR): NOMINAL vs. PIOR CASO CCM\n');
fprintf('  Controlador: fz = %.0f Hz | zeta = %.2f | fp = %.0f Hz | K = %.1f dB\n', ...
        fz_Hz, zeta_z, fp_Hz, K_dB);
fprintf('===========================================================================================\n');
fprintf('  %-28s | %8s | %8s | %7s | %8s | %9s | %s\n', ...
        'Cenário (-Gvpvd)', 'GM (dB)', 'PM (deg)', 'ess (%)', 'Mp (%)', 'Ts (2%)', 'Estável?');
fprintf('-------------------------------------------------------------------------------------------\n');
fprintf('  %-28s | %8.2f | %8.2f | %7.2f | %8.2f | %6.2f ms | %s\n', ...
        'Caso Nominal (STC)', GM_nom, PM_nom, ess_nom, info_nom.Overshoot, info_nom.SettlingTime*1e3, sim_nao(isstable(MF_nom)));
fprintf('  %-28s | %8.2f | %8.2f | %7.2f | %8.2f | %6.2f ms | %s\n', ...
        'Pior Caso CCM (c/ RHPZ)', GM_pior, PM_pior, ess_pior, info_pior.Overshoot, info_pior.SettlingTime*1e3, sim_nao(isstable(MF_pior)));
fprintf('===========================================================================================\n');

%% ========================================================================
%  4. FIGURA ÚNICA: DEGRAU UNITÁRIO (NOMINAL vs. PIOR CASO CCM) — INTERATIVO
%  ========================================================================
opts_s = timeoptions;
opts_s.Grid         = 'on';
opts_s.TimeUnits    = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PID (Nom: Mp = %.2f%%, Ts = %.1f ms | Pior: Mp = %.2f%%, Ts = %.1f ms)', ...
                              info_nom.Overshoot, info_nom.SettlingTime*1e3, ...
                              info_pior.Overshoot, info_pior.SettlingTime*1e3);

fig = figure('Name', 'Validacao Final Malha Simples (PID) - Nominal vs Pior Caso', ...
             'Color', 'w', 'Position', [100 100 1000 540]);

h_step = stepplot(MF_nom, 'k-', MF_pior, 'r-', T_sim_ms*1e-3, opts_s);
try
    showCharacteristic(h_step, 'PeakResponse');
    showCharacteristic(h_step, 'SettlingTime');
    showCharacteristic(h_step, 'SteadyState');
catch
end

% Ajusta espessura das linhas e legenda limpa
linhas = findall(fig, 'Type', 'line');
for k = 1:numel(linhas)
    if strcmp(get(linhas(k), 'LineStyle'), '-')
        set(linhas(k), 'LineWidth', 1.8);
    end
end
legend(sprintf('Caso Nominal (D = 0,825 | r_{pv} = 3,16 \\Omega | Ts = %.1f ms)', info_nom.SettlingTime*1e3), ...
       sprintf('Pior Caso CCM (D = 0,900 | r_{pv} = 6,32 \\Omega | RHPZ | Ts = %.1f ms)', info_pior.SettlingTime*1e3), ...
       'Location', 'southeast', 'FontSize', 9.5);

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_Validacao');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    arq = fullfile(pasta, 'MS_05_Validacao_PID_Nominal_vs_Pior_Degrau.png');
    exportgraphics(fig, arq, 'Resolution', 300);
    fprintf('  [OK] Figura salva em: %s\n', arq);
end

%% ========================================================================
%  FUNÇÕES AUXILIARES LOCAIS
%  ========================================================================
function sys = planta_gvpvd_ctrl(L12, L3, C1, CPV, r_pv, D1, Vo, R_load)
    D2   = 1 - D1;
    f_sl = 0.5;
    Vpv  = Vo * D2 / (1 + D1^2);
    U    = [2.0 * Vpv / r_pv; Vo];
    Kmat = diag([L12, L3, C1, CPV]);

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

    Am = D1*A1 + D2*A2;
    Bm = D1*B1 + D2*B2;
    X  = -Am \ (Bm * U);
    Bd = Kmat \ ((A1 - A2)*X + (B1 - B2)*U);
    An = Kmat \ Am;

    sys = ss(An, Bd, [0, 0, 0, -1], 0);  % -Gvpvd(s) -> polaridade de controle!
end

function s = sim_nao(flag)
    if flag, s = 'SIM'; else, s = 'NAO'; end
end
