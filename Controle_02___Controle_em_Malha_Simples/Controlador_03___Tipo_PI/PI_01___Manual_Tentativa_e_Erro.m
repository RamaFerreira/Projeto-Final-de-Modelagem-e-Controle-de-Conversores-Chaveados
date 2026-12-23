% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : PI_01___Manual_Tentativa_e_Erro.m
% Objetivo   : Projeto MANUAL (tentativa e erro) do Controlador PI em Malha
%              Simples sobre -Gvpvd(s) no PIOR CASO CCM da Malha Externa,
%              seguindo a Aula 07: Gc(s) = 10^(K_dB/20) * (s + 2*pi*fz) / s.
%              Gera APENAS 2 figuras interativas (bodeplot + stepplot):
%                Fig. 1 -> Diagrama de Bode (ME) com todas as margens
%                Fig. 2 -> Degrau Unitário (ME) em Malha Fechada
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
% --- 1.1 AJUSTE MANUAL DO CONTROLADOR PI: Gc(s) = 10^(K_dB/20)*(s + wz)/s ---
%  Dicas para testar na mão (Pior Caso CCM c/ FT_td e GM ≈ 10 dB):
%    fz_Hz =  100 | K_dB = -63.4 -> Pico em 392 Hz cruza 0 dB (PM ≈ 33°)
%    fz_Hz =  150 | K_dB = -66.8 -> Ponto doce: GM ≈ 10 dB | PM ≈ 96° | Ts ≈ 37 ms
%    fz_Hz =  300 | K_dB = -73.0 -> Zero acima: GM ≈ 10 dB | PM ≈ 93° | Ts ≈ 38 ms
%    fz_Hz = 1000 | K_dB = -83.8 -> Zero alto: aproxima-se do Tipo I (Ts ≈ 41 ms)
fz_Hz = 150.0;          % Frequência do zero do PI [Hz] (altere aqui e rode!)
K_dB  = -66.8;          % Ganho do PI em dB             (altere aqui e rode!)

% --- 1.2 PARÂMETROS DA PLANTA NO PIOR CASO CCM DA MALHA EXTERNA (Gvpvd) ---
L12    = 612e-6;        % Indutor L1 = L2 (-10%) [H]
L3     = 4.23e-3;       % Indutor L3 (-10%) [H]
C1     = 4.23e-6;       % Capacitor C1 (-10%) [F]
CPV    = 517e-6;        % Capacitor de entrada C_PV (+10%) [F]
r_pv   = 6.320;         % Resistência dinâmica FV (mín. irradiância) [Ohm]
D1     = 0.9000;        % Razão cíclica máxima MPPT (Vpv = 22,1 V, RHPZ) [-]
Vo     = 400.0;         % Barramento CC regulado pelo inversor [V]
R_load = 0.10;          % Resistência de desacoplamento do barramento [Ohm]
fs     = 50e3;          % Frequência de chaveamento [Hz]

% --- 1.3 CONFIGURAÇÕES DE SIMULAÇÃO E EXPORTAÇÃO ---
T_sim_ms  = 100;        % Tempo da simulação do degrau [ms]
f_min_Hz  = 1;          % Frequência inicial do Bode [Hz]
f_max_Hz  = 50e3;       % Frequência final do Bode [Hz]
salvarPNG = true;       % true = salva as 2 figuras em Figuras_PI/

%% ========================================================================
%  2. MODELO SSA SOLAR (-Gvpvd) + ATRASO PWM DIGITAL (FT_td — AULA 07)
%  ========================================================================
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

Gvpvd_ctrl = ss(An, Bd, [0, 0, 0, -1], 0);  % -Gvpvd(s) -> ganho CC positivo!

% Atraso do modulador PWM triangular + controlador digital (td = 3*Ts/2)
Ts = 1 / fs;
td = 3 * Ts / 2;
[nump, denp] = pade(td, 1);
FT_td = tf(nump, denp);

%% ========================================================================
%  3. CONTROLADOR TIPO PI, MALHA ABERTA (FTMA) E MALHA FECHADA (MF)
%  ========================================================================
s    = tf('s');
wz   = 2 * pi * fz_Hz;
Kp   = 10^(K_dB / 20);
Ki   = Kp * wz;                 % Equivalente na forma paralela: Kp + Ki/s
Gc   = Kp * (s + wz) / s;       % Forma exata da Aula 07 do professor
FTMA = Gc * FT_td * Gvpvd_ctrl;
MF   = feedback(FTMA, 1, -1);

% Cálculo exato de estabilidade e margens (allmargin pega TODOS os cruzamentos!)
estavel = isstable(MF);
S       = allmargin(FTMA);

if isempty(S.GainMargin)
    GM_dB = Inf; f_cg = NaN;
else
    [gm_min, idx_g] = min(S.GainMargin);
    GM_dB = 20*log10(gm_min);
    f_cg  = S.GMFrequency(idx_g) / (2*pi);
end

if isempty(S.PhaseMargin)
    PM_deg = Inf; f_cf = NaN;
else
    [pm_min, idx_p] = min(S.PhaseMargin);
    PM_deg = pm_min;
    f_cf   = S.PMFrequency(idx_p) / (2*pi);
end

% Resumo no Command Window
fprintf('=========================================================================\n');
fprintf('  CONTROLADOR TIPO PI (MANUAL) — PIOR CASO CCM (-Gvpvd * FT_td)\n');
fprintf('=========================================================================\n');
fprintf('  Parâmetros PI   : fz = %.1f Hz | K_dB = %.2f dB\n', fz_Hz, K_dB);
fprintf('  Forma Paralela  : Kp = %.6e | Ki = %.6f\n', Kp, Ki);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_dB, f_cg);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.2f Hz)\n', PM_deg, f_cf);
if estavel
    y_ss = dcgain(MF);
    ess  = abs(1 - y_ss) * 100;
    info = stepinfo(MF, 'SettlingTimeThreshold', 0.02);
    fprintf('  Status Malha    : ESTÁVEL\n');
    fprintf('  Valor Final     : y_ss = %.4f  (Erro estacionário ess = %.2f%%)\n', y_ss, ess);
    fprintf('  Sobressinal     : Mp   = %.2f%%\n', info.Overshoot);
    fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info.SettlingTime*1e3);
    fprintf('  Undershoot      : %.2f%%\n', info.Undershoot);
else
    fprintf('  Status Malha    : INSTÁVEL! (Reduza K_dB ou aumente fz_Hz)\n');
end
fprintf('=========================================================================\n');

%% ========================================================================
%  4. FIGURA 1 DE 2: DIAGRAMA DE BODE DA FTMA COM MARGENS
%  ========================================================================
options = bodeoptions;
options.FreqUnits     = 'Hz';
options.PhaseMatching = 'on';
options.Grid          = 'on';
options.XLim          = {[f_min_Hz, f_max_Hz]};
options.Title.String  = sprintf('Diagrama de Bode (ME) - Controlador PI (%s)', montar_str_margens(S));

fig1 = figure('Name', 'Controlador PI (Manual) - Diagrama de Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA, options);
try
    showCharacteristic(h_bode, 'AllStabilityMargins');
catch
end

%% ========================================================================
%  5. FIGURA 2 DE 2: RESPOSTA AO DEGRAU UNITÁRIO (0 -> 1) COM MENU INTERATIVO
%  ========================================================================
opts_s = timeoptions;
opts_s.Grid      = 'on';
opts_s.TimeUnits = 'milliseconds';
if estavel
    opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PI (fz = %.0f Hz | K = %.2f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                                  fz_Hz, K_dB, ess, info.Overshoot, info.SettlingTime*1e3);
else
    opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PI (fz = %.0f Hz | K = %.2f dB | INSTÁVEL!)', fz_Hz, K_dB);
end

fig2 = figure('Name', 'Controlador PI (Manual) - Degrau Unitario (MF)', ...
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

%% ========================================================================
%  6. SALVAMENTO DAS 2 FIGURAS EM PNG
%  ========================================================================
if salvarPNG
    pasta = fullfile(pwd, 'Figuras_PI');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, fullfile(pasta, 'PI_01_Manual_Bode.png'),   'Resolution', 300);
    exportgraphics(fig2, fullfile(pasta, 'PI_01_Manual_Degrau.png'), 'Resolution', 300);
    fprintf('  [OK] Figuras salvas em: %s\n', pasta);
end

%% ========================================================================
%  FUNÇÃO AUXILIAR LOCAL — FORMATAÇÃO DAS MARGENS NO TÍTULO
%  ========================================================================
function txt = montar_str_margens(S)
    nG = numel(S.GainMargin);
    nP = numel(S.PhaseMargin);
    nMax = max(nG, nP);
    partes = {};
    if nMax == 0
        txt = 'Mg = Inf | Mf = Inf';
        return;
    end
    for k = 1:nMax
        if k <= nG
            partes{end+1} = sprintf('Mg%d = %.1f dB', k, 20*log10(S.GainMargin(k))); %#ok<AGROW>
        end
        if k <= nP
            partes{end+1} = sprintf('Mf%d = %.1f°', k, S.PhaseMargin(k)); %#ok<AGROW>
        end
    end
    if nG == 0, partes = [{'Mg = Inf'}, partes]; end
    if nP == 0, partes{end+1} = 'Mf = Inf'; end
    txt = strjoin(partes, ' | ');
end
