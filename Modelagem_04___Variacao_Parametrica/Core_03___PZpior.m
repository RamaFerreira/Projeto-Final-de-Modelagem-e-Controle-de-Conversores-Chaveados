function Tabela_Rank = Core_03___PZpior(Tabela)
% =========================================================================
% CORE_03___PZPIOR - Ranqueia do PIOR CASO (#1) ao MELHOR CASO (#N) em CCM
%                    seguindo a hierarquia física e os conselhos do professor:
%
%   1º Critério (Fase Não-Mínima — RHPZ):
%       Se a função de transferência possuir combinações com zero no
%       Semiplano Direito (RHPZ, Re(z) > 0), esses casos são sempre
%       priorizados (pois introduzem atraso adicional de fase e limitam
%       a largura de banda do controlador). Se não houver RHPZ (ex.: GiL12d),
%       todos os casos empatam neste critério e seguem direto ao 2º.
%
%   2º Critério (Proximidade ao Eixo Imaginário jw nos POLOS):
%       Menor distância |Re(p)| até o eixo jw -> dinâmica mais lenta / menor
%       margem de estabilidade.
%       - Quando há RHPZ em par complexo (ex.: Gvpvd, onde o par de polos
%         de alta frequência ~950 Hz forma dipolo quase cancelado com os
%         zeros), avalia-se o par de POLOS DOMINANTES de baixa frequência
%         (ressonância principal ~350 Hz que governa o pico do Bode).
%       - Quando todos os zeros estão no SPE (ex.: GiL12d, onde a
%         ressonância de ~950 Hz não é cancelada), avalia-se o polo de
%         menor |Re(p)| entre TODOS os polos.
%
%   3º Critério (Desempate — Mais Afastado do Eixo Real):
%       Em caso de empate na distância ao eixo jw, vence como PIOR o caso
%       com MAIOR |Im(p)| -> menor fator de amortecimento (zeta), maior
%       pico de ressonância e resposta mais oscilatória!
%
%   4º Critério (Desempate Secundário):
%       Menor distância |Re(p)| do segundo par de polos (garante unicidade
%       estrita no canto extremo físico dos parâmetros).
%
% Saída:
%   Tabela_Rank : Tabela ordenada (Linha 1 = Único Pior Caso = Vermelho Intenso;
%                 Última linha = Melhor Caso = Azul Escuro), com coluna 'Rank'.
% =========================================================================

    nomes     = Tabela.Properties.VariableNames;
    col_polos = nomes(startsWith(nomes, 'Polo_'));
    col_zeros = nomes(startsWith(nomes, 'Zero_'));
    num_casos = height(Tabela);

    % Verifica se a FT em análise possui casos com RHPZ na varredura
    todos_zeros = [];
    for j = 1:length(col_zeros)
        todos_zeros = [todos_zeros; Tabela.(col_zeros{j})]; %#ok<AGROW>
    end
    todos_zeros = todos_zeros(~isnan(todos_zeros));
    ft_tem_rhpz = ~isempty(todos_zeros) && any(real(todos_zeros) > 1e-2);

    Crit_RHPZ      = zeros(num_casos, 1);  % 1º: 1 se possui RHPZ, 0 caso contrário
    Crit_Dist_jw   = zeros(num_casos, 1);  % 2º: menor |Re(p)| (mais próximo de jw)
    Crit_Dist_Real = zeros(num_casos, 1);  % 3º: maior |Im(p)| (mais oscilatório / menor zeta)
    Crit_Sec_jw    = zeros(num_casos, 1);  % 4º: menor |Re(p)| do par de polos secundário

    for i = 1:num_casos
        % Coleta polos válidos da combinação i
        polos_i = zeros(1, length(col_polos));
        for j = 1:length(col_polos), polos_i(j) = Tabela.(col_polos{j})(i); end
        polos_i = polos_i(~isnan(polos_i));

        % Coleta zeros válidos da combinação i
        zeros_i = zeros(1, length(col_zeros));
        for j = 1:length(col_zeros), zeros_i(j) = Tabela.(col_zeros{j})(i); end
        zeros_i = zeros_i(~isnan(zeros_i));

        % 1º Critério: Presença de RHPZ (Re(z) > 1e-2)
        if any(real(zeros_i) > 1e-2)
            Crit_RHPZ(i) = 1;
        end

        % Separa par de polos de baixa frequência (dominante) e de alta frequência
        [~, ord_w] = sort(abs(imag(polos_i)), 'ascend');
        polos_ord  = polos_i(ord_w);

        if ft_tem_rhpz && numel(polos_ord) >= 4
            % Para FT com dipolo RHPZ em alta frequência (Gvpvd):
            % o polo dominante (~350 Hz) comanda o pico principal do Bode!
            p_princ = polos_ord(1:2);
            p_sec   = polos_ord(3:end);

            Crit_Dist_jw(i)   = round(min(abs(real(p_princ))), 0); % tol. 1 rad/s p/ desempatar por |Im|
            Crit_Dist_Real(i) = round(max(abs(imag(p_princ))), 1);
            Crit_Sec_jw(i)    = round(min(abs(real(p_sec))),   2);
        else
            % Para FT de fase mínima (GiL12d):
            % o polo mais próximo de jw entre todos os polos governa o pior pico!
            d_min = min(abs(real(polos_i)));
            empatados = polos_i(abs(abs(real(polos_i)) - d_min) < 1e-2);
            restantes = polos_i(abs(abs(real(polos_i)) - d_min) >= 1e-2);

            Crit_Dist_jw(i)   = round(d_min, 2);
            Crit_Dist_Real(i) = round(max(abs(imag(empatados))), 1);
            if ~isempty(restantes)
                Crit_Sec_jw(i) = round(min(abs(real(restantes))), 1);
            end
        end
    end

    % Anexa critérios temporários e ordena do PIOR (#1) para o MELHOR (#N)
    Tabela.Crit_RHPZ      = Crit_RHPZ;
    Tabela.Crit_Dist_jw   = Crit_Dist_jw;
    Tabela.Crit_Dist_Real = Crit_Dist_Real;
    Tabela.Crit_Sec_jw    = Crit_Sec_jw;

    Tabela_Rank = sortrows(Tabela, ...
        {'Crit_RHPZ', 'Crit_Dist_jw', 'Crit_Dist_Real', 'Crit_Sec_jw'}, ...
        {'descend',   'ascend',       'descend',        'ascend'});

    % Remove colunas auxiliares e insere a coluna Rank (1 = Único Pior Caso)
    Tabela_Rank.Crit_RHPZ      = [];
    Tabela_Rank.Crit_Dist_jw   = [];
    Tabela_Rank.Crit_Dist_Real = [];
    Tabela_Rank.Crit_Sec_jw    = [];
    Rank = (1:height(Tabela_Rank)).';
    Tabela_Rank = addvars(Tabela_Rank, Rank, 'Before', 1);
end
