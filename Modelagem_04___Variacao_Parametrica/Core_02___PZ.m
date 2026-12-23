function Tabela = Core_02___PZ(L1_vec, L3_vec, C1_vec, C2_vec, R_vec, Vg_vec, D_vec, FT, varargin)
% =========================================================================
% CORE_02___PZ - Motor de Varredura Multi-Paramétrica (Individual ou Total)
%                Conversor Boost Modificado VMC-LCD (4ª Ordem)
% =========================================================================
% Aceita ESCALARES ou VETORES para qualquer parâmetro!
%   - Para variar só L1: passe L1_vec como vetor e os demais como escalares.
%   - Para variar TUDO ao mesmo tempo: passe vetores em todos os parâmetros!
%
% Opções nomeadas (Name-Value):
%   'ModoVg' : 'acoplado' (padrão) -> ajusta Vg = Vo_ref / Gb(D) para manter
%              Vo = 400 V constante enquanto D varia (operação real MPPT).
%              'livre'             -> usa Vg_vec literalmente (útil para
%              testar variação isolada de Vg mantendo D fixo).
%   'Vo_ref' : Tensão de saída regulada [V] (padrão: 400.0 V)
%   'fs'     : Frequência de chaveamento [Hz] (padrão: 50e3 Hz, p/ checar CCM)
%   'MostrarBarra' : true/false (padrão: true se num_casos > 100)
% =========================================================================

    p = inputParser;
    addParameter(p, 'ModoVg', 'acoplado', @ischar);
    addParameter(p, 'Vo_ref', 400.0, @isnumeric);
    addParameter(p, 'fs', 50e3, @isnumeric);
    addParameter(p, 'MostrarBarra', [], @(x) isempty(x) || islogical(x));
    parse(p, varargin{:});

    modo_Vg = lower(strtrim(p.Results.ModoVg));
    Vo_ref  = p.Results.Vo_ref;
    fs      = p.Results.fs;

    % Se modo_Vg == 'acoplado', Vg é determinado por D -> fixa Vg_vec em 1 elemento
    if strcmp(modo_Vg, 'acoplado')
        Vg_grid_in = Vg_vec(1);
    else
        Vg_grid_in = Vg_vec;
    end

    % 1. Cria a grade combinatória com ndgrid
    [gL1, gL3, gC1, gC2, gR, gVg, gD] = ndgrid( ...
        L1_vec, L3_vec, C1_vec, C2_vec, R_vec, Vg_grid_in, D_vec);

    vL1 = gL1(:);  vL3 = gL3(:);  vC1 = gC1(:);  vC2 = gC2(:);
    vR  = gR(:);   vVg = gVg(:);  vD  = gD(:);
    num_casos = length(vL1);

    if strcmp(modo_Vg, 'acoplado')
        Gb_vec = (1 + vD.^2) ./ (1 - vD);
        vVg    = Vo_ref ./ Gb_vec;
    end

    mostrar_barra = p.Results.MostrarBarra;
    if isempty(mostrar_barra)
        mostrar_barra = (num_casos > 150);
    end

    % 2. Descobre número de polos e zeros usando o 1º caso válido
    [~, P0, Z0] = Core_01___FT(vL1(1), vL3(1), vC1(1), vC2(1), vR(1), vVg(1), vD(1), FT);
    nP = length(P0);
    nZ = max(1, length(Z0));

    % Pré-alocação
    Mat_Polos = NaN(num_casos, nP);
    Mat_Zeros = NaN(num_casos, nZ);
    vKdc      = NaN(num_casos, 1);
    vMaxRe    = NaN(num_casos, 1);
    vZeta1    = NaN(num_casos, 1);
    vZeta2    = NaN(num_casos, 1);
    vZetaMin  = NaN(num_casos, 1);
    vFn1      = NaN(num_casos, 1);
    vFn2      = NaN(num_casos, 1);
    vFzRHP    = NaN(num_casos, 1);
    vReRHP    = NaN(num_casos, 1);
    vTsEst    = NaN(num_casos, 1);
    vCCM      = false(num_casos, 1);

    if mostrar_barra
        hb = waitbar(0, sprintf('Simulando %d combinações (%s)...', num_casos, FT));
    end

    % 3. Loop rápido em Espaço de Estados (sem chamar tf/minreal no loop!)
    for i = 1:num_casos
        L1i = vL1(i); L3i = vL3(i); C1i = vC1(i); C2i = vC2(i);
        Ri  = vR(i);  Vgi = vVg(i); Di  = vD(i);
        if Di <= 0 || Di >= 1, continue; end

        [~, P, Z, Kdc] = Core_01___FT(L1i, L3i, C1i, C2i, Ri, Vgi, Di, FT);

        % Ordena polos por |p| crescente e parte imaginária decrescente
        [~, idx_p] = sortrows([abs(P), -imag(P)]);
        P = P(idx_p);
        Mat_Polos(i, 1:length(P)) = P(:).';

        if ~isempty(Z)
            [~, idx_z] = sortrows([abs(Z), -imag(Z)]);
            Z = Z(idx_z);
            Mat_Zeros(i, 1:min(length(Z), nZ)) = Z(1:min(length(Z), nZ)).';
        end

        vKdc(i) = Kdc;

        % Métricas de polos (p1 = baixa freq., p2 = alta freq.)
        p_pos = P(imag(P) >= 0);
        if length(p_pos) >= 2
            p1 = p_pos(1);
            p2 = p_pos(end);
        else
            p1 = P(1); p2 = P(end);
        end
        vMaxRe(i)   = max(real(P));
        vFn1(i)     = abs(p1) / (2*pi);
        vFn2(i)     = abs(p2) / (2*pi);
        vZeta1(i)   = -real(p1) / abs(p1);
        vZeta2(i)   = -real(p2) / abs(p2);
        vZetaMin(i) = min(vZeta1(i), vZeta2(i));
        vTsEst(i)   = (4.0 / abs(vMaxRe(i))) * 1e3;  % [ms]

        % Métricas de zeros RHPZ (Semiplano Direito)
        rhp = Z(real(Z) > 1e-3);
        if ~isempty(rhp)
            vFzRHP(i) = min(abs(rhp)) / (2*pi);
            vReRHP(i) = min(real(rhp));
        else
            vFzRHP(i) = Inf;
            vReRHP(i) = Inf;
        end

        % Verificação exata de CCM (iL1_min > 0 e iL3_min > 0)
        D2i   = 1 - Di;
        Vo_i  = Vgi * (1 + Di^2) / D2i;
        VC1_i = Vgi * (1 + Di)   / D2i;
        IL3_i = Vo_i / Ri;
        IL1_i = (Di / D2i) * IL3_i;
        dIL1  = Vgi * Di / (L1i * fs);
        dIL3  = (Vgi + VC1_i - Vo_i) * Di / (L3i * fs);
        vCCM(i) = (IL1_i - dIL1/2 > 0) && (IL3_i - dIL3/2 > 0);

        if mostrar_barra && (mod(i, 25) == 0 || i == num_casos)
            waitbar(i/num_casos, hb, sprintf('Calculando polos e zeros (%s): %d / %d', FT, i, num_casos));
        end
    end

    if mostrar_barra && ishandle(hb)
        close(hb);
    end

    % 4. Monta a Tabela final organizada
    Tabela = table(vL1, vL3, vC1, vC2, vR, vVg, vD, vKdc, vMaxRe, vFn1, vFn2, ...
                   vZeta1, vZeta2, vZetaMin, vFzRHP, vReRHP, vTsEst, vCCM, ...
        'VariableNames', {'L1', 'L3', 'C1', 'C2', 'R', 'Vg', 'D1', 'Kdc', ...
                          'Max_Re_Polo', 'fn1_Hz', 'fn2_Hz', 'zeta1', 'zeta2', ...
                          'zeta_min', 'fz_RHP_Hz', 'Re_RHP', 'Ts_est_ms', 'CCM_ok'});

    for k = 1:nP
        Tabela.(sprintf('Polo_%d', k)) = Mat_Polos(:, k);
    end
    for k = 1:nZ
        Tabela.(sprintf('Zero_%d', k)) = Mat_Zeros(:, k);
    end
end
