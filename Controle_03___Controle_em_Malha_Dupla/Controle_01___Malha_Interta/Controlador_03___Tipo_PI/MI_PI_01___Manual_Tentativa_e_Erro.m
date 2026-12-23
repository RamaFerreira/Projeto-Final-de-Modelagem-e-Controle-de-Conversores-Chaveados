% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : MI_PI_01___Manual_Tentativa_e_Erro.m
% Objetivo   : Projeto MANUAL do Controlador PI na Malha Interna de Corrente
%              sobre GiL12d(s) * FT_td no PIOR CASO CCM da Malha Interna.
%              Gc(s) = 10^(K_dB/20) * (s + 2*pi*fz) / s  =  Kp + Ki/s.
%              Gera 2 figuras interativas (bodeplot + stepplot).
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
% --- 1.1 AJUSTE MANUAL DO CONTROLADOR PI (VENCEDOR DA MALHA INTERNA) ---
%  Dicas (Pior Caso CCM c/ FT_td):
%    fz_Hz = 130 | K_dB = -28.5 -> Robusto (GM ≈ 14,3 dB | PM ≈ 61,4° | fc ≈ 2,1 kHz | Mp ≈ 4,4%)
%    fz_Hz = 150 | K_dB = -28.0 -> Rápido  (GM ≈ 13,8 dB | PM ≈ 60,1° | fc ≈ 2,2 kHz | Mp ≈ 5,9%)
%    fz_Hz = 217 | K_dB = -26.5 -> Banda larga (GM ≈ 12,3 dB | PM ≈ 55,8° | fc ≈ 2,6 kHz)
fz_Hz = 130.0;          % Frequência do zero do PI [Hz] (altere aqui e rode!)
K_dB  = -28.5;          % Ganho proporcional em dB      (altere aqui e rode!)

% --- 1.2 PARÂMETROS DA PLANTA NO PIOR CASO CCM DA MALHA INTERNA (GiL12d) ---
L12    = 748e-6;        % [H] (+10%)
L3     = 5.17e-3;       % [H] (+10%)
C1     = 4.23e-6;       % [F] (-10%)
CPV    = 517e-6;        % [F] (+10%)
r_pv   = 6.320;         % [Ohm]
D1     = 0.7790;        % [-]
Vo     = 400.0;         % [V]
R_load = 0.10;          % [Ohm]
fs     = 50e3;          % [Hz]

T_sim_ms  = 25;         % Janela do degrau [ms]
f_min_Hz  = 10;         % Frequência inicial do Bode [Hz]
f_max_Hz  = 50e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva em Figuras_MI_PI/

%% ========================================================================
%  2. MODELO SSA SOLAR (GiL12d) + ATRASO PWM DIGITAL (FT_td)
%  ========================================================================
GiL12d = planta_giL12d(L12, L3, C1, CPV, r_pv, D1, Vo, R_load);
Ts = 1 / fs; td = 3 * Ts / 2;
[nump, denp] = pade(td, 1);
FT_td = tf(nump, denp);

%% ========================================================================
%  3. CONTROLADOR PI, FTMA E MALHA FECHADA (MF)
%  ========================================================================
s    = tf('s');
wz   = 2 * pi * fz_Hz;
Kp   = 10^(K_dB / 20);
Ki   = Kp * wz;
Gc   = Kp * (s + wz) / s;
FTMA = Gc * FT_td * GiL12d;
MF   = feedback(FTMA, 1, -1);

estavel = isstable(MF);
S       = allmargin(FTMA);
[GM_dB, f_cg, PM_deg, f_cf] = extrair_margens(S);

fprintf('=========================================================================\n');
fprintf('  MALHA INTERNA — CONTROLADOR PI (MANUAL) — PIOR CASO CCM (GiL12d*FT_td)\n');
fprintf('=========================================================================\n');
fprintf('  Parâmetros PI   : fz = %.1f Hz | K_dB = %.2f dB\n', fz_Hz, K_dB);
fprintf('  Forma Paralela  : Kp_i = %.6f | Ki_i = %.4f\n', Kp, Ki);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_dB, f_cg);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.1f Hz)\n', PM_deg, f_cf);
if estavel
    ess  = abs(1 - dcgain(MF)) * 100;
    info = stepinfo(MF, 'SettlingTimeThreshold', 0.02);
    fprintf('  Status Malha    : ESTÁVEL\n');
    fprintf('  Erro Estac.     : ess  = %.2f%%\n', ess);
    fprintf('  Sobressinal     : Mp   = %.2f%%\n', info.Overshoot);
    fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info.SettlingTime*1e3);
else
    fprintf('  Status Malha    : INSTÁVEL! (Reduza K_dB ou ajuste fz_Hz)\n');
end
fprintf('=========================================================================\n');

%% ========================================================================
%  4. FIGURAS INTERATIVAS (BODE + STEP)
%  ========================================================================
options = bodeoptions;
options.FreqUnits = 'Hz'; options.PhaseMatching = 'on'; options.Grid = 'on';
options.XLim = {[f_min_Hz, f_max_Hz]};
options.Title.String = sprintf('Diagrama de Bode (MI) - Controlador PI (%s)', montar_str_margens(S));

fig1 = figure('Name', 'MI Controlador PI (Manual) - Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA, options);
try showCharacteristic(h_bode, 'AllStabilityMargins'); catch, end

opts_s = timeoptions;
opts_s.Grid = 'on'; opts_s.TimeUnits = 'milliseconds';
if estavel
    opts_s.Title.String = sprintf('Degrau Unitário (MI) - Controlador PI (fz = %.0f Hz | K = %.2f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                                  fz_Hz, K_dB, ess, info.Overshoot, info.SettlingTime*1e3);
else
    opts_s.Title.String = sprintf('Degrau Unitário (MI) - Controlador PI (fz = %.0f Hz | K = %.2f dB | INSTÁVEL!)', fz_Hz, K_dB);
end

fig2 = figure('Name', 'MI Controlador PI (Manual) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF, T_sim_ms*1e-3, opts_s);
if estavel
    try
        showCharacteristic(h_step, 'PeakResponse');
        showCharacteristic(h_step, 'SettlingTime');
        showCharacteristic(h_step, 'SteadyState');
    catch
    end
end

if salvarPNG
    pasta = fullfile(pwd, 'Figuras_MI_PI');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, fullfile(pasta, 'MI_PI_01_Manual_Bode.png'),   'Resolution', 300);
    exportgraphics(fig2, fullfile(pasta, 'MI_PI_01_Manual_Degrau.png'), 'Resolution', 300);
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
