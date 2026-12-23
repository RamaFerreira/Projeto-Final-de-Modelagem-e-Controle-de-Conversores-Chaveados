% =========================================================================
% Disciplina : PGEE956 - MODELAGEM E CONTROLE DE CONVERSORES CHAVEADOS
% Local      : GEPAE - DEE - UFPE
% Aluno      : Ramatis Barros Madureira Ferreira
% Professor  : Prof. Dr. Fabricio Bradaschia
% Projeto    : Conversor Boost Modificado VMC-LCD — Modelo Solar FV (4ª Ordem)
% Script     : PI_02___Busca_Automatica.m
% Objetivo   : Busca AUTOMÁTICA do melhor Controlador PI (fz e K_dB) em
%              Malha Simples sobre -Gvpvd(s) no PIOR CASO CCM da Malha
%              Externa, seguindo os 4 portões (Estável, GM, PM, Mp -> menor Ts).
%              Gera APENAS 2 figuras interativas (bodeplot + stepplot):
%                Fig. 1 -> Diagrama de Bode (ME) com todas as margens
%                Fig. 2 -> Degrau Unitário (ME) em Malha Fechada
% =========================================================================
clear; clc; close all;

%% ========================================================================
%  1. ÁREA DE CONFIGURAÇÃO — [PREENCHER AQUI]
%  ========================================================================
% --- 1.1 FAIXA DE BUSCA DO ZERO DO PI (fz) E RESOLUÇÃO DE GANHO (K_dB) ---
fz_min_Hz  = 1200.0;    % Menor frequência do zero fz testada [Hz]
fz_max_Hz  = 1300.0;    % Maior frequência do zero fz testada [Hz]
N_fz       = 200;       % Quantidade de zeros fz testados (espaçamento logarítmico)
passo_dB   = 0.1;       % Passo da varredura de ganho K_dB [dB]

% --- 1.2 CRITÉRIOS DE PROJETO (HIERARQUIA DOS 4 PORTÕES) ---
GM_min_dB  =  6.0;      % Margem de Ganho mínima [dB] (10 dB = robusto; 6 dB = mais rápido)
PM_min_deg = 60.0;      % Margem de Fase mínima [graus] (padrão >= 60°)
Mp_max_pct =  2.0;      % Sobressinal máximo aceitável [%]

% --- 1.3 PARÂMETROS DA PLANTA NO PIOR CASO CCM DA MALHA EXTERNA (Gvpvd) ---
L12    = 612e-6;        % Indutor L1 = L2 (-10%) [H]
L3     = 4.23e-3;       % Indutor L3 (-10%) [H]
C1     = 4.23e-6;       % Capacitor C1 (-10%) [F]
CPV    = 517e-6;        % Capacitor de entrada C_PV (+10%) [F]
r_pv   = 6.320;         % Resistência dinâmica FV (mín. irradiância) [Ohm]
D1     = 0.9000;        % Razão cíclica máxima MPPT (Vpv = 22,1 V, RHPZ) [-]
Vo     = 400.0;         % Barramento CC regulado pelo inversor [V]
R_load = 0.10;          % Resistência de desacoplamento do barramento [Ohm]
fs     = 50e3;          % Frequência de chaveamento [Hz]

% --- 1.4 CONFIGURAÇÕES DE SIMULAÇÃO E EXPORTAÇÃO ---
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
FT_td   = tf(nump, denp);
Gplanta = FT_td * Gvpvd_ctrl;
s       = tf('s');

%% ========================================================================
%  3. BUSCA AUTOMÁTICA 2D EM (fz, K_dB) — RÁPIDA E EXATA
%  ========================================================================
fz_vec = logspace(log10(fz_min_Hz), log10(fz_max_Hz), N_fz);

melhor.Ts_ms = Inf;
melhor.achou = false;
total_ok     = 0;

fprintf('Buscando o melhor PI em %d zeros [%.0f -> %.0f Hz]...\n', ...
        N_fz, fz_min_Hz, fz_max_Hz);

for j = 1:N_fz
    fz_j  = fz_vec(j);
    wz_j  = 2 * pi * fz_j;
    Gbase = ((s + wz_j) / s) * Gplanta;

    % Descobre automaticamente o ganho crítico K_crit_dB para este fz
    S0 = allmargin(Gbase);
    if isempty(S0.GainMargin)
        continue;
    end
    K_crit_dB = 20 * log10(min(S0.GainMargin));

    % Varre K_dB automaticamente na janela útil logo abaixo de K_crit_dB - GM_min_dB
    K_top = K_crit_dB - GM_min_dB;
    K_vec = (K_top - 10.0) : passo_dB : K_top;

    for i = 1:length(K_vec)
        K_i    = K_vec(i);
        Kp_i   = 10^(K_i / 20);
        FTMA_i = Kp_i * Gbase;
        MF_i   = feedback(FTMA_i, 1, -1);

        if ~isstable(MF_i)
            continue;
        end

        S = allmargin(FTMA_i);
        if isempty(S.GainMargin) || isempty(S.PhaseMargin)
            continue;
        end
        GM_i = 20 * log10(min(S.GainMargin));
        PM_i = min(S.PhaseMargin);

        if (GM_i < GM_min_dB) || (PM_i < PM_min_deg)
            continue;
        end

        info_i = stepinfo(MF_i, 'SettlingTimeThreshold', 0.02);
        Mp_i   = info_i.Overshoot;
        Ts_i   = info_i.SettlingTime * 1e3;

        if Mp_i > Mp_max_pct
            continue;
        end

        total_ok = total_ok + 1;

        % Como todos têm ess = 0% e passam em GM, PM e Mp, vence o menor Ts!
        if Ts_i < melhor.Ts_ms
            melhor.achou = true;
            melhor.fz_Hz = fz_j;
            melhor.K_dB  = K_i;
            melhor.Ts_ms = Ts_i;
        end
    end
end

if ~melhor.achou
    error(['Nenhum PI na faixa fz = [%.0f, %.0f] Hz atendeu GM >= %.1f dB, PM >= %.1f° e Mp <= %.1f%%. ' ...
           'Relaxe algum critério ou amplie fz_max_Hz.'], ...
           fz_min_Hz, fz_max_Hz, GM_min_dB, PM_min_deg, Mp_max_pct);
end

%% ========================================================================
%  4. RECONSTRUÇÃO E RELATÓRIO DO MELHOR PI ENCONTRADO
%  ========================================================================
fz_best   = melhor.fz_Hz;
wz_best   = 2 * pi * fz_best;
K_best_dB = melhor.K_dB;
Kp_best   = 10^(K_best_dB / 20);
Ki_best   = Kp_best * wz_best;

Gc_best   = Kp_best * (s + wz_best) / s;
FTMA_best = Gc_best * Gplanta;
MF_best   = feedback(FTMA_best, 1, -1);

S_best = allmargin(FTMA_best);
[gm_b, ig]    = min(S_best.GainMargin);  GM_best = 20*log10(gm_b); f_cg_b = S_best.GMFrequency(ig)/(2*pi);
[PM_best, ip] = min(S_best.PhaseMargin); f_cf_b  = S_best.PMFrequency(ip)/(2*pi);

y_ss_best = dcgain(MF_best);
ess_best  = abs(1 - y_ss_best) * 100;
info_best = stepinfo(MF_best, 'SettlingTimeThreshold', 0.02);

fprintf('\n=========================================================================\n');
fprintf('  RESULTADO DA BUSCA AUTOMÁTICA — MELHOR CONTROLADOR PI (PIOR CASO CCM)\n');
fprintf('=========================================================================\n');
fprintf('  Critérios       : GM >= %.1f dB | PM >= %.1f° | Mp <= %.1f%% | Menor Ts\n', ...
        GM_min_dB, PM_min_deg, Mp_max_pct);
fprintf('  Candidatos OK   : %d combinações válidas\n', total_ok);
fprintf('  Melhor PI       : fz = %.1f Hz | K_dB = %.2f dB\n', fz_best, K_best_dB);
fprintf('  Forma Paralela  : Kp = %.6e | Ki = %.6f\n', Kp_best, Ki_best);
fprintf('  Margem de Ganho : GM   = %.2f dB  (@ %.1f Hz)\n', GM_best, f_cg_b);
fprintf('  Margem de Fase  : PM   = %.2f deg (@ %.2f Hz)\n', PM_best, f_cf_b);
fprintf('  Valor Final     : y_ss = %.4f  (Erro estacionário ess = %.2f%%)\n', y_ss_best, ess_best);
fprintf('  Sobressinal     : Mp   = %.2f%%\n', info_best.Overshoot);
fprintf('  Tempo Acomod.   : Ts   = %.2f ms (critério 2%%)\n', info_best.SettlingTime*1e3);
fprintf('  Undershoot      : %.2f%%\n', info_best.Undershoot);
fprintf('=========================================================================\n');

%% ========================================================================
%  5. FIGURA 1 DE 2: DIAGRAMA DE BODE DA FTMA COM MARGENS
%  ========================================================================
options = bodeoptions;
options.FreqUnits     = 'Hz';
options.PhaseMatching = 'on';
options.Grid          = 'on';
options.XLim          = {[f_min_Hz, f_max_Hz]};
options.Title.String  = sprintf('Diagrama de Bode (ME) - Controlador PI (%s)', montar_str_margens(S_best));

fig1 = figure('Name', 'Controlador PI (Automatico) - Diagrama de Bode (FTMA)', ...
              'Color', 'w', 'Position', [70 80 1000 620]);
h_bode = bodeplot(FTMA_best, options);
try
    showCharacteristic(h_bode, 'AllStabilityMargins');
catch
end

%% ========================================================================
%  6. FIGURA 2 DE 2: RESPOSTA AO DEGRAU UNITÁRIO (0 -> 1) COM MENU INTERATIVO
%  ========================================================================
opts_s = timeoptions;
opts_s.Grid         = 'on';
opts_s.TimeUnits    = 'milliseconds';
opts_s.Title.String = sprintf('Degrau Unitário (ME) - Controlador PI (fz = %.0f Hz | K = %.2f dB | ess = %.1f%% | Mp = %.2f%% | Ts = %.1f ms)', ...
                              fz_best, K_best_dB, ess_best, info_best.Overshoot, info_best.SettlingTime*1e3);

fig2 = figure('Name', 'Controlador PI (Automatico) - Degrau Unitario (MF)', ...
              'Color', 'w', 'Position', [130 110 960 520]);
h_step = stepplot(MF_best, T_sim_ms*1e-3, opts_s);
try
    showCharacteristic(h_step, 'PeakResponse');
    showCharacteristic(h_step, 'SettlingTime');
    showCharacteristic(h_step, 'SteadyState');
catch
end

%% ========================================================================
%  7. SALVAMENTO DAS 2 FIGURAS EM PNG
%  ========================================================================
if salvarPNG
    pasta = fullfile(pwd, 'Figuras_PI');
    if ~exist(pasta, 'dir'), mkdir(pasta); end
    exportgraphics(fig1, fullfile(pasta, 'PI_02_Automatico_Bode.png'),   'Resolution', 300);
    exportgraphics(fig2, fullfile(pasta, 'PI_02_Automatico_Degrau.png'), 'Resolution', 300);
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
