% Dimensionamento do filtro passo-a-passo
% 1) Carregar arquivo do sinal 
% Importar arquivo pelo próprio matlab (matriz).

%2) Plotar sinal parte do sinal

tamanhoVetor=2^nextpow2(32000); %Cortanto uma parte do sinal, na proxima potência 2, de acelerar processamento (o corte diminuirá¡ a resolução da FFT)

sinal_cortado=dadosplanta(1:tamanhoVetor,2);

plot(dadosplanta(1:tamanhoVetor,1),sinal_cortado)

 

%3) Criar uma janela (ex: Hanning) do mesmo tamanho

janela = hanning(tamanhoVetor); 

 

%4) Aplicar a janela ao sinal (multiplição ponto a ponto)

sinal_janelado = sinal_cortado .* janela;

 

%5) Transformar para o dom?nio da frequencia + corte do sinal.

fftsinal=fft(sinal_janelado);

sinal_cortado=dadosplanta(1:tamanhoVetor,2);

 

%6) Descobrir frequencia de amostragem

fsa=120;

fz=(linspace(0,fsa,tamanhoVetor)); % Criando o eixo das frequências.

 

%7) Mostrar o módulo do sinal na frequência

figure()

plot(fz,abs((fftsinal)/tamanhoVetor))

 

%8) Projeto do Filtro
% Será um filtro FIR, de Média móvel, para eliminar ruído branco
%M = 120 amostras -> janela de 1,0 s | fc(-3dB) ? 0,44 Hz | atraso = 0,5 s
M = 120;
b = ones(1, M) / M;                           % Coeficientes do filtro FIR (numerador)
a = 1;                                        % Denominador (filtro não recursivo) 

%9) Aplicando a convolução no filtro
%sinalfiltrado = filter(b, a, dadosplanta - dadosplanta(1)) + dadosplanta(1);
% OU sem atraso de fase (ideal só para extrair a planta offline):
sinalfiltrado = filtfilt(b, a, dadosplanta);
%10) Mostrando o sinal filtrado no tempo 

figure()
plot(dadosplanta(1:tamanhoVetor,1),sinalfiltrado(1:tamanhoVetor))

 

%11) Criar uma janela (ex: Hanning) do mesmo tamanho
sinal_cortado_filt = sinalfiltrado(1:tamanhoVetor);
janela = hanning(tamanhoVetor);

 

%12) Aplicar a janela ao sinal (multiplição ponto a ponto)

sinal_janeladofilrado = detrend(sinal_cortado_filt(:)) .* janela(:);

 

%13) Transformar para o domínio da frequencia + corte do sinal.

fftsinalfiltrado=fft(sinal_janeladofilrado);

 

%14) Mostrar o módulo do sinal na frequência

figure()

plot(fz,abs((fftsinalfiltrado)/tamanhoVetor))